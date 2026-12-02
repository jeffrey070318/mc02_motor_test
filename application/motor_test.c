#include "motor_test.h"
#include "bsp_can.h"
#include "dmmotor.h"
#include "main.h"
#include <math.h>
#include <string.h>

enum {
  MOTOR_TEST_ENABLE_RETRY_MS = 100u,
  MOTOR_TEST_DM_FEEDBACK_ID = 0x11u,
};

static const float kTwoPi = 6.283185307f;
static const float kRpmToRadS = 0.104719755f;
static const float kMaxTemperatureC = 70.0f;
static const float kStallOutputRatio = 0.7f;

static const MotorTestProfile kMotorProfiles[] = {
    [MOTOR_TEST_M3508] =
        {
            .is_dm = 0u,
            .motor_gear_ratio = 3591.0f / 187.0f,
            .max_speed_rad_s = 600.0f,
            .accel_rad_s2 = 400.0f,
            .kp = 80.0f,
            .ki = 120.0f,
            .output_limit = 2000.0f, /* C620 原始电流指令，约 2.44 A */
            .integral_limit = 1000.0f,
            .stall_speed_rad_s = 10.0f,
        },
    [MOTOR_TEST_GM6020] =
        {
            .is_dm = 0u,
            .motor_gear_ratio = 1.0f,
            .max_speed_rad_s = 30.0f,
            .accel_rad_s2 = 20.0f,
            .kp = 1200.0f,
            .ki = 1000.0f,
            .output_limit = 3000.0f, /* 传统 GM6020 电压指令，不是电流 */
            .integral_limit = 1500.0f,
            .stall_speed_rad_s = 0.5f,
        },
    [MOTOR_TEST_DM4310] =
        {
            .is_dm = 1u,
            .motor_gear_ratio = 1.0f,
            .max_speed_rad_s = 25.0f,
            .accel_rad_s2 = 20.0f,
            .kp = 0.15f,
            .ki = 0.3f,
            .output_limit = 0.5f, /* N.m，MIT 力矩指令 */
            .integral_limit = 0.25f,
            .stall_speed_rad_s = 0.5f,
        },
    [MOTOR_TEST_DM8009] =
        {
            .is_dm = 1u,
            .motor_gear_ratio = 1.0f,
            .max_speed_rad_s = 30.0f,
            .accel_rad_s2 = 20.0f,
            .kp = 0.6f,
            .ki = 1.0f,
            .output_limit = 1.5f, /* N.m，MIT 力矩指令 */
            .integral_limit = 0.75f,
            .stall_speed_rad_s = 0.5f,
        },
    [MOTOR_TEST_M2006] =
        {
            .is_dm = 0u,
            .motor_gear_ratio = 36.0f,
            .max_speed_rad_s = 1000.0f,
            .accel_rad_s2 = 600.0f,
            .kp = 50.0f,
            .ki = 100.0f,
            .output_limit = 5000.0f, /* C610 原始电流指令，约 5 A */
            .integral_limit = 2500.0f,
            .stall_speed_rad_s = 20.0f,
        },
};

volatile float motor_test_speed_rad_s = 0.0f;
volatile MotorTestStatus motor_test_status;

/* 单帧邮箱：ISR 只存 8 字节和时间戳，任务在短临界区取一致快照。 */
static volatile uint8_t feedback_mailbox[8];
static volatile uint8_t feedback_pending;
static volatile uint8_t feedback_fault_pending;
static volatile uint32_t feedback_mailbox_tick;
static DM_Motor_t test_motor;
static uint32_t last_feedback_tick;
static uint8_t feedback_seen;
static uint8_t motor_fault;
static uint8_t motor_enabled;
static uint8_t key_raw;
static uint8_t key_stable;
static uint8_t key_armed;
static uint32_t key_change_tick;
static uint32_t last_task_tick;
static uint32_t start_tick;
static uint32_t last_enable_tick;
static float speed_integral;
static uint32_t stall_elapsed_ms;

const MotorTestProfile *MotorTestGetProfile(void) {
  return &kMotorProfiles[MOTOR_TEST_MOTOR];
}

static float TotalGearRatio(void) {
  return MotorTestGetProfile()->motor_gear_ratio *
         (float)(MOTOR_TEST_EXTERNAL_GEAR_RATIO);
}

float MotorTestDefaultSpeedRadS(void) {
  return ((float)(MOTOR_TEST_FIRE_RATE_HZ) /
          (float)(MOTOR_TEST_BULLETS_PER_REV)) *
         kTwoPi * TotalGearRatio();
}

static uint16_t DjiFeedbackId(void) {
  return (MOTOR_TEST_MOTOR == MOTOR_TEST_GM6020)
             ? (0x204u + MOTOR_TEST_MOTOR_ID)
             : (0x200u + MOTOR_TEST_MOTOR_ID);
}

static uint16_t DjiCommandId(void) {
  if (MOTOR_TEST_MOTOR == MOTOR_TEST_GM6020)
    return (MOTOR_TEST_MOTOR_ID <= 4u) ? 0x1ffu : 0x2ffu;
  return (MOTOR_TEST_MOTOR_ID <= 4u) ? 0x200u : 0x1ffu;
}

static float Clamp(float value, float limit) {
  if (value > limit)
    return limit;
  if (value < -limit)
    return -limit;
  return value;
}

static void MotorFeedbackCallback(CANInstance *instance) {
  if (instance->rx_len != 8u)
    return;
  if (MotorTestGetProfile()->is_dm) {
    if ((instance->rx_buff[0] & 0x0fu) != MOTOR_TEST_MOTOR_ID)
      return;
    if ((instance->rx_buff[0] >> 4) >= DM_STATE_ERROR_MIN ||
        instance->rx_buff[6] >= kMaxTemperatureC ||
        instance->rx_buff[7] >= kMaxTemperatureC)
      feedback_fault_pending = 1u;
  } else if (instance->rx_buff[6] >= kMaxTemperatureC) {
    feedback_fault_pending = 1u;
  }
  for (uint8_t i = 0u; i < 8u; ++i)
    feedback_mailbox[i] = instance->rx_buff[i];
  feedback_mailbox_tick = HAL_GetTick();
  feedback_pending = 1u;
}

static uint8_t ReadFeedback(uint8_t *fault_event) {
  uint8_t data[8];
  uint32_t tick = 0u;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint8_t pending = feedback_pending;
  *fault_event = feedback_fault_pending;
  if (pending) {
    for (uint8_t i = 0u; i < 8u; ++i)
      data[i] = feedback_mailbox[i];
    tick = feedback_mailbox_tick;
    feedback_pending = 0u;
    feedback_fault_pending = 0u;
  }
  __set_PRIMASK(primask);
  if (!pending)
    return 0u;

  if (MotorTestGetProfile()->is_dm) {
    if (!DMMotorParseFeedback(&test_motor, data))
      return 0u;
    motor_test_status.feedback_speed_rad_s = test_motor.feedback.vel;
    motor_enabled = test_motor.feedback.state == DM_STATE_ENABLED;
    motor_fault = test_motor.feedback.state >= DM_STATE_ERROR_MIN ||
                  test_motor.feedback.t_mos >= kMaxTemperatureC ||
                  test_motor.feedback.t_rotor >= kMaxTemperatureC;
  } else {
    const int16_t rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    motor_test_status.feedback_speed_rad_s = (float)rpm * kRpmToRadS;
    motor_enabled = 1u;
    motor_fault = data[6] >= kMaxTemperatureC;
  }
  motor_test_status.feedback_fire_rate_hz =
      (motor_test_status.feedback_speed_rad_s /
       (kTwoPi * TotalGearRatio())) *
      (float)(MOTOR_TEST_BULLETS_PER_REV);
  last_feedback_tick = tick;
  feedback_seen = 1u;
  motor_test_status.feedback_count++;
  return 1u;
}

/* 按下消抖后触发一次，松开稳定后才能再次触发；上电按住不启动。 */
static uint8_t KeyPressed(uint32_t now) {
  const uint8_t pressed =
      HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == MOTOR_TEST_KEY_ACTIVE_LEVEL;
  if (pressed != key_raw) {
    key_raw = pressed;
    key_change_tick = now;
  }
  if ((uint32_t)(now - key_change_tick) < MOTOR_TEST_KEY_DEBOUNCE_MS)
    return 0u;
  key_stable = key_raw;
  if (!key_stable) {
    key_armed = 1u;
    return 0u;
  }
  if (key_armed) {
    key_armed = 0u;
    return 1u;
  }
  return 0u;
}

static void ResetController(void) {
  speed_integral = 0.0f;
  stall_elapsed_ms = 0u;
  motor_test_status.reference_speed_rad_s = 0.0f;
  motor_test_status.output = 0.0f;
}

static uint8_t IsStalled(void) {
  const MotorTestProfile *profile = MotorTestGetProfile();
  const float abs_ref = fabsf(motor_test_status.reference_speed_rad_s);
  const float abs_speed = fabsf(motor_test_status.feedback_speed_rad_s);
  const float abs_output = fabsf(motor_test_status.output);
  return abs_ref > profile->stall_speed_rad_s &&
         abs_output >= profile->output_limit * kStallOutputRatio &&
         abs_speed <= profile->stall_speed_rad_s &&
         abs_speed < abs_ref * 0.3f;
}

static void StopTest(MotorTestError error) {
  ResetController();
  key_armed = 0u;
  motor_test_status.error = error;
  motor_test_status.state = error == MOTOR_TEST_ERROR_NONE
                                ? MOTOR_TEST_STOPPED
                                : MOTOR_TEST_FAULT;
}

static uint8_t RecordSend(uint8_t success) {
  if (success)
    motor_test_status.send_success_count++;
  else
    motor_test_status.send_failure_count++;
  return success;
}

static uint8_t SendOutput(float output) {
  if (MotorTestGetProfile()->is_dm)
    return RecordSend(DMMotorTorqueControl(&hcan1, &test_motor, output));

  uint8_t data[8] = {0};
  const uint8_t slot = (MOTOR_TEST_MOTOR_ID - 1u) % 4u;
  const int16_t command =
      (int16_t)Clamp(output, MotorTestGetProfile()->output_limit);
  const uint16_t packed = (uint16_t)command;
  data[2u * slot] = (uint8_t)(packed >> 8);
  data[2u * slot + 1u] = (uint8_t)packed;
  return RecordSend(canx_send_data(&hcan1, DjiCommandId(), data, sizeof(data)));
}

static void SendStop(void) {
  /* 停止必须失能，不能把速度设为零后继续带力矩保持。每周期重试。 */
  if (MotorTestGetProfile()->is_dm)
    (void)RecordSend(DMMotorDisable(&hcan1, &test_motor));
  else
    (void)SendOutput(0.0f);
}

static float SpeedPI(float target, float dt) {
  const MotorTestProfile *profile = MotorTestGetProfile();
  const float max_step = profile->accel_rad_s2 * dt;
  float ref = motor_test_status.reference_speed_rad_s;
  ref += Clamp(target - ref, max_step);
  motor_test_status.reference_speed_rad_s = ref;

  const float error = ref - motor_test_status.feedback_speed_rad_s;
  const float proportional = profile->kp * error;
  const float candidate =
      Clamp(speed_integral + profile->ki * error * dt, profile->integral_limit);
  const float unsaturated = proportional + candidate;
  /* 条件积分：输出饱和时只允许反方向积分消退，且积分本身也限幅。 */
  if (!((unsaturated > profile->output_limit && error > 0.0f) ||
        (unsaturated < -profile->output_limit && error < 0.0f)))
    speed_integral = candidate;
  return Clamp(proportional + speed_integral, profile->output_limit);
}

void MotorTestInit(void) {
  motor_test_status = (MotorTestStatus){0};
  motor_test_speed_rad_s = MotorTestDefaultSpeedRadS();
  feedback_pending = 0u;
  feedback_fault_pending = 0u;
  feedback_seen = 0u;
  motor_fault = 0u;
  motor_enabled = 0u;
  key_armed = 0u;
  key_raw = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == MOTOR_TEST_KEY_ACTIVE_LEVEL;
  key_stable = key_raw;
  key_change_tick = HAL_GetTick();
  last_task_tick = key_change_tick;
  last_enable_tick = 0u;
  ResetController();

  CAN_Init_Config_s config = {
      .can_handle = &hcan1,
      .can_module_callback = MotorFeedbackCallback,
  };
  if (MotorTestGetProfile()->is_dm) {
    const DM_MotorLimits *limits = (MOTOR_TEST_MOTOR == MOTOR_TEST_DM4310)
                                       ? &DM4310_LIMITS
                                       : &DM8009_LIMITS;
    DMMotorInit(&test_motor, MOTOR_TEST_MOTOR_ID, limits);
    config.tx_id = MOTOR_TEST_MOTOR_ID + DM_MIT_MODE;
    config.rx_id = MOTOR_TEST_DM_FEEDBACK_ID;
  } else {
    config.tx_id = DjiCommandId();
    config.rx_id = DjiFeedbackId();
  }
  (void)CANRegister(&config);
  /* 不在初始化时使能电机，首个任务周期只发送停止指令。 */
}

void MotorTestTask(void) {
  const MotorTestProfile *profile = MotorTestGetProfile();
  uint8_t fault_event = 0u;
  uint8_t new_feedback = ReadFeedback(&fault_event);
  /* 先取反馈再取 now，避免中断跨毫秒后反馈时间戳反而大于 now。 */
  const uint32_t now = HAL_GetTick();
  const uint32_t elapsed = now - last_task_tick;
  last_task_tick = now;
  const uint8_t online = feedback_seen && (uint32_t)(now - last_feedback_tick) <
                                              MOTOR_TEST_FEEDBACK_TIMEOUT_MS;
  if (KeyPressed(now)) {
    if (motor_test_status.state == MOTOR_TEST_STARTING ||
        motor_test_status.state == MOTOR_TEST_RUNNING)
      StopTest(MOTOR_TEST_ERROR_NONE);
    else {
      ResetController();
      motor_test_status.error = MOTOR_TEST_ERROR_NONE;
      motor_test_status.state = MOTOR_TEST_STARTING;
      start_tick = now;
      new_feedback = 0u; /* 必须等启动之后的新反馈，不使用停机前的使能状态 */
      last_enable_tick = now - MOTOR_TEST_ENABLE_RETRY_MS;
    }
  }
  float target = motor_test_speed_rad_s; /* 调试器可修改，单次读取后再校验 */

  if (motor_test_status.state == MOTOR_TEST_STARTING ||
      motor_test_status.state == MOTOR_TEST_RUNNING) {
    if (!isfinite(target))
      StopTest(MOTOR_TEST_ERROR_TARGET);
    else if (fault_event || (online && motor_fault))
      StopTest(MOTOR_TEST_ERROR_MOTOR);
    else if (elapsed > MOTOR_TEST_MAX_TASK_GAP_MS)
      StopTest(MOTOR_TEST_ERROR_TIMING);
    else if (motor_test_status.state == MOTOR_TEST_RUNNING &&
             (!online || !motor_enabled))
      StopTest(MOTOR_TEST_ERROR_FEEDBACK);
    else if (motor_test_status.state == MOTOR_TEST_STARTING &&
             (uint32_t)(now - start_tick) >= MOTOR_TEST_START_TIMEOUT_MS)
      StopTest(MOTOR_TEST_ERROR_FEEDBACK);
  }

  if (motor_test_status.state == MOTOR_TEST_STARTING) {
    if (new_feedback && online && motor_enabled)
      motor_test_status.state = MOTOR_TEST_RUNNING;
    else {
      uint8_t success = SendOutput(0.0f);
      if (profile->is_dm && success &&
          (uint32_t)(now - last_enable_tick) >= MOTOR_TEST_ENABLE_RETRY_MS) {
        success = RecordSend(DMMotorEnable(&hcan1, &test_motor));
        last_enable_tick = now;
      }
      if (!success) {
        StopTest(MOTOR_TEST_ERROR_CAN_TX);
        SendStop();
      }
      return;
    }
  }

  if (motor_test_status.state == MOTOR_TEST_RUNNING) {
    target = Clamp(target, profile->max_speed_rad_s);
    motor_test_status.output = SpeedPI(target, (float)elapsed * 0.001f);
    if (IsStalled()) {
      stall_elapsed_ms += elapsed;
      if (stall_elapsed_ms >= MOTOR_TEST_STALL_TIME_MS) {
        StopTest(MOTOR_TEST_ERROR_STALL);
        SendStop();
        return;
      }
    } else {
      stall_elapsed_ms = 0u;
    }
    if (!SendOutput(motor_test_status.output)) {
      StopTest(MOTOR_TEST_ERROR_CAN_TX);
      SendStop();
    }
  } else {
    SendStop();
  }
}
