#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

#include <stdint.h>

#define MOTOR_TEST_M3508 1
#define MOTOR_TEST_GM6020 2
#define MOTOR_TEST_DM4310 3
#define MOTOR_TEST_DM8009 4
#define MOTOR_TEST_M2006 5

/* 只改这里即可切换电机；也支持编译器 -DMOTOR_TEST_MOTOR=...。 */
#ifndef MOTOR_TEST_MOTOR
#define MOTOR_TEST_MOTOR MOTOR_TEST_M2006
#endif

#ifndef MOTOR_TEST_MOTOR_ID
#define MOTOR_TEST_MOTOR_ID 7u
#endif

/* PA15 按下电平需按实板核对，不能使用浮空输入。 */
#ifndef MOTOR_TEST_KEY_ACTIVE_LEVEL
#define MOTOR_TEST_KEY_ACTIVE_LEVEL GPIO_PIN_RESET
#endif

#define MOTOR_TEST_PERIOD_MS 1u

/* 发弹频率与拨弹盘结构参数（支持编译器 -D... 覆盖，单位：Hz、发/圈、传动比）。 */
#ifndef MOTOR_TEST_FIRE_RATE_HZ
#define MOTOR_TEST_FIRE_RATE_HZ 20.0f
#endif
#ifndef MOTOR_TEST_BULLETS_PER_REV
#define MOTOR_TEST_BULLETS_PER_REV 10.0f
#endif
#ifndef MOTOR_TEST_EXTERNAL_GEAR_RATIO
#define MOTOR_TEST_EXTERNAL_GEAR_RATIO 1.0f
#endif

#if MOTOR_TEST_MOTOR < MOTOR_TEST_M3508 || MOTOR_TEST_MOTOR > MOTOR_TEST_M2006
#error "Unsupported MOTOR_TEST_MOTOR"
#elif MOTOR_TEST_MOTOR == MOTOR_TEST_M3508 ||                                  \
    MOTOR_TEST_MOTOR == MOTOR_TEST_M2006
#if MOTOR_TEST_MOTOR_ID < 1 || MOTOR_TEST_MOTOR_ID > 8
#error "M3508/M2006 ID must be 1..8"
#endif
#elif MOTOR_TEST_MOTOR == MOTOR_TEST_GM6020
#if MOTOR_TEST_MOTOR_ID < 1 || MOTOR_TEST_MOTOR_ID > 7
#error "GM6020 ID must be 1..7"
#endif
#elif MOTOR_TEST_MOTOR_ID < 1 || MOTOR_TEST_MOTOR_ID > 15
#error "This DM test uses the 4-bit feedback motor ID (1..15)"
#endif

typedef enum {
  MOTOR_TEST_KEY_DEBOUNCE_MS = 20u,
  MOTOR_TEST_FEEDBACK_TIMEOUT_MS = 100u,
  MOTOR_TEST_START_TIMEOUT_MS = 500u,
  MOTOR_TEST_MAX_TASK_GAP_MS = 20u,
  MOTOR_TEST_STALL_TIME_MS = 500u,
} MotorTestTimingMs;

typedef enum {
  MOTOR_TEST_STOPPED = 0,
  MOTOR_TEST_STARTING,
  MOTOR_TEST_RUNNING,
  MOTOR_TEST_FAULT,
} MotorTestState;

typedef enum {
  MOTOR_TEST_ERROR_NONE = 0,
  MOTOR_TEST_ERROR_FEEDBACK,
  MOTOR_TEST_ERROR_MOTOR,
  MOTOR_TEST_ERROR_CAN_TX,
  MOTOR_TEST_ERROR_TARGET,
  MOTOR_TEST_ERROR_TIMING,
  MOTOR_TEST_ERROR_STALL,
} MotorTestError;

typedef struct {
  uint8_t is_dm;
  float motor_gear_ratio;
  float max_speed_rad_s;
  float accel_rad_s2;
  float kp;
  float ki;
  float output_limit;
  float integral_limit;
  float stall_speed_rad_s;
} MotorTestProfile;

typedef struct {
  MotorTestState state;
  MotorTestError error;
  float feedback_speed_rad_s;
  float feedback_fire_rate_hz;
  float reference_speed_rad_s;
  float output; /* DJI：协议原始值；DM：N.m */
  uint32_t feedback_count;
  uint32_t send_success_count;
  uint32_t send_failure_count;
} MotorTestStatus;

/* 单一目标速度，可在调试器中实时修改；启停不改变设定值。
 * status 仅用于观察，不要写入。 */
extern volatile float motor_test_speed_rad_s;
extern volatile MotorTestStatus motor_test_status;

const MotorTestProfile *MotorTestGetProfile(void);
float MotorTestDefaultSpeedRadS(void);
void MotorTestInit(void);
void MotorTestTask(void);

#endif
