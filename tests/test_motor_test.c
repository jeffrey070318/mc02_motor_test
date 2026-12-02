#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "motor_test.h"
#include "main.h"
#include "bsp_can.h"
#include "dmmotor.h"

#if MOTOR_TEST_MOTOR == MOTOR_TEST_DM4310 || MOTOR_TEST_MOTOR == MOTOR_TEST_DM8009
#define TEST_DM 1
#else
#define TEST_DM 0
#endif

GPIO_TypeDef test_gpio_a;
hcan_t test_can;
static CANInstance instance;
static uint32_t tick;
static uint32_t primask;
static GPIO_PinState key_level;
static uint8_t feedback_available;
static uint8_t send_ok;
static uint8_t enabled;
static uint8_t reported_error;
static float reported_speed;
static uint8_t reported_temperature;
static uint16_t sent_id;
static uint8_t sent_data[8];
static uint32_t send_calls;
static uint32_t enable_calls;

uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1u; }
void __set_PRIMASK(uint32_t value) { primask = value; }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    assert(port == GPIOA && pin == GPIO_PIN_15);
    return key_level;
}

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    instance.can_handle = config->can_handle;
    instance.tx_id = config->tx_id;
    instance.rx_id = config->rx_id;
    instance.can_module_callback = config->can_module_callback;
    return &instance;
}

uint8_t canx_send_data(hcan_t *hcan, uint16_t id, const uint8_t *data, uint32_t len)
{
    assert(hcan == &test_can && len == 8u);
    assert(primask == 0u); /* 不允许在临界区/ISR 中发送 */
    sent_id = id;
    memcpy(sent_data, data, len);
    send_calls++;
    if (data[0] == 0xffu && data[7] == 0xfcu)
    {
        enable_calls++;
        if (send_ok)
            enabled = 1u;
    }
    else if (data[0] == 0xffu && data[7] == 0xfdu && send_ok)
        enabled = 0u;
    return send_ok;
}

static void SetKey(uint8_t pressed)
{
    key_level = pressed ? MOTOR_TEST_KEY_ACTIVE_LEVEL :
                (MOTOR_TEST_KEY_ACTIVE_LEVEL == GPIO_PIN_RESET ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void Feedback(void)
{
    memset(instance.rx_buff, 0, sizeof(instance.rx_buff));
    instance.rx_len = 8u;
#if TEST_DM
    const float vmax = MOTOR_TEST_MOTOR == MOTOR_TEST_DM4310 ? 30.0f : 45.0f;
    float velocity = fminf(vmax, fmaxf(-vmax, reported_speed));
    uint16_t encoded = (uint16_t)((velocity + vmax) * 4095.0f / (2.0f * vmax));
    instance.rx_buff[0] = (uint8_t)((reported_error ? 0x80u : (enabled ? 0x10u : 0u)) | MOTOR_TEST_MOTOR_ID);
    instance.rx_buff[1] = 0x80u;
    instance.rx_buff[3] = (uint8_t)(encoded >> 4);
    instance.rx_buff[4] = (uint8_t)((encoded << 4) | 0x08u);
    instance.rx_buff[6] = reported_temperature;
    instance.rx_buff[7] = reported_temperature;
#else
    int16_t rpm = (int16_t)(reported_speed / 0.104719755f);
    instance.rx_buff[2] = (uint8_t)((uint16_t)rpm >> 8);
    instance.rx_buff[3] = (uint8_t)rpm;
    instance.rx_buff[6] = reported_temperature;
#endif
    const uint32_t before = send_calls;
    instance.can_module_callback(&instance);
    assert(send_calls == before); /* 回调只能投递，不能控制电机 */
}

static void Step(uint32_t count)
{
    while (count--)
    {
        tick++;
        if (feedback_available)
            Feedback();
        MotorTestTask();
        assert(primask == 0u);
    }
}

static void Reset(uint8_t pressed)
{
    tick = 0u;
    primask = 0u;
    feedback_available = 1u;
    send_ok = 1u;
    enabled = 0u;
    reported_error = 0u;
    reported_speed = 0.0f;
    reported_temperature = 25u;
    send_calls = 0u;
    enable_calls = 0u;
    SetKey(pressed);
    MotorTestInit();
    assert(motor_test_speed_rad_s == MotorTestDefaultSpeedRadS());
    assert(motor_test_status.state == MOTOR_TEST_STOPPED);
    assert(send_calls == 0u);
}

static void Press(void)
{
    SetKey(0u);
    Step(MOTOR_TEST_KEY_DEBOUNCE_MS + 1u);
    SetKey(1u);
    Step(MOTOR_TEST_KEY_DEBOUNCE_MS + 2u);
}

static void AssertStoppedOutput(void)
{
    assert(motor_test_status.output == 0.0f);
    assert(motor_test_status.reference_speed_rad_s == 0.0f);
#if TEST_DM
    assert(sent_id == MOTOR_TEST_MOTOR_ID);
    assert(sent_data[7] == 0xfdu);
#else
    for (unsigned i = 0; i < 8; ++i)
        assert(sent_data[i] == 0u);
#endif
}

static void TestButton(void)
{
    Reset(1u);
    Step(4000u);
    assert(motor_test_status.state == MOTOR_TEST_STOPPED);
    assert(enable_calls == 0u);
    AssertStoppedOutput();
    SetKey(0u);
    Step(MOTOR_TEST_KEY_DEBOUNCE_MS + 1u);
    for (unsigned i = 0; i < 6u; ++i)
    {
        SetKey((uint8_t)(i % 2u));
        Step(2u);
    }
    assert(motor_test_status.state == MOTOR_TEST_STOPPED);
    SetKey(0u);
    Step(MOTOR_TEST_KEY_DEBOUNCE_MS + 1u);
    SetKey(1u);
    Step(MOTOR_TEST_KEY_DEBOUNCE_MS);
    assert(motor_test_status.state == MOTOR_TEST_STOPPED);
    Step(1u);
    assert(motor_test_status.state == MOTOR_TEST_STARTING);
    const float default_speed = MotorTestDefaultSpeedRadS();
    Step(1u);
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);
    assert(motor_test_speed_rad_s == default_speed);
    reported_speed = default_speed;
    Step(4000u);
    assert(motor_test_status.state == MOTOR_TEST_RUNNING); /* 按住不重复切换 */
    SetKey(0u);
    Step(MOTOR_TEST_KEY_DEBOUNCE_MS + 1u);
    assert(motor_test_status.state == MOTOR_TEST_RUNNING); /* 松开不切换 */
    Press();
    assert(motor_test_status.state == MOTOR_TEST_STOPPED);
    AssertStoppedOutput();
    reported_speed = 0.0f;
    Step(4000u);
    assert(motor_test_status.state == MOTOR_TEST_STOPPED);
    assert(motor_test_speed_rad_s == default_speed);
    Press();
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);
    assert(motor_test_speed_rad_s == default_speed);
    /* 调试器设置的单速度在启停后保留。 */
    motor_test_speed_rad_s = -default_speed;
    Press();
    assert(motor_test_status.state == MOTOR_TEST_STOPPED);
    Press();
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);
    assert(motor_test_speed_rad_s == -default_speed);
}

static void TestLimitsAndDirection(void)
{
    const MotorTestProfile *profile = MotorTestGetProfile();
    Reset(0u);
    Press();
    motor_test_speed_rad_s = 10000.0f;
    reported_speed = -100.0f;
    const uint32_t ramp_ms =
        (uint32_t)(profile->max_speed_rad_s / profile->accel_rad_s2 * 1000.0f) + 100u;
    Step(ramp_ms);
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);
    assert(fabsf(motor_test_status.reference_speed_rad_s - profile->max_speed_rad_s) < 0.001f);
    assert(motor_test_status.output == profile->output_limit);
    reported_speed = profile->max_speed_rad_s;
    Step(1u);
    /* 长时间正向饱和后误差归零，积分不能仍顶在上限。 */
    assert(fabsf(motor_test_status.output) < profile->output_limit * 0.15f);
    motor_test_speed_rad_s = -10000.0f;
    reported_speed = 100.0f;
    Step(ramp_ms * 2u);
    assert(motor_test_status.output == -profile->output_limit);
#if !TEST_DM
    unsigned slot = (MOTOR_TEST_MOTOR_ID - 1u) % 4u;
    int16_t output = (int16_t)((sent_data[slot * 2u] << 8) | sent_data[slot * 2u + 1u]);
    assert(output == -(int16_t)profile->output_limit);
    for (unsigned i = 0; i < 8; ++i)
        if (i / 2u != slot)
            assert(sent_data[i] == 0u);
#if MOTOR_TEST_MOTOR == MOTOR_TEST_M3508 || MOTOR_TEST_MOTOR == MOTOR_TEST_M2006
    assert(instance.rx_id == 0x200u + MOTOR_TEST_MOTOR_ID);
    assert(sent_id == (MOTOR_TEST_MOTOR_ID <= 4u ? 0x200u : 0x1ffu));
#else
    assert(instance.rx_id == 0x204u + MOTOR_TEST_MOTOR_ID);
    assert(sent_id == (MOTOR_TEST_MOTOR_ID <= 4u ? 0x1ffu : 0x2ffu));
#endif
#endif
}

static void TestFaults(void)
{
    Reset(0u);
    Press();
    feedback_available = 0u;
    Step(MOTOR_TEST_FEEDBACK_TIMEOUT_MS);
    assert(motor_test_status.state == MOTOR_TEST_FAULT);
    assert(motor_test_status.error == MOTOR_TEST_ERROR_FEEDBACK);
    AssertStoppedOutput();
    feedback_available = 1u;
    Step(4000u);
    assert(motor_test_status.state == MOTOR_TEST_FAULT); /* 恢复反馈不能自行重启 */
    Press();
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);
    motor_test_speed_rad_s = NAN;
    Step(1u);
    assert(motor_test_status.error == MOTOR_TEST_ERROR_TARGET);
    AssertStoppedOutput();
    motor_test_speed_rad_s = INFINITY;
    Press();
    assert(motor_test_status.state == MOTOR_TEST_FAULT);
    assert(motor_test_status.error == MOTOR_TEST_ERROR_TARGET);
    AssertStoppedOutput();

    Reset(0u);
    Press();
    send_ok = 0u;
    Step(1u);
    assert(motor_test_status.state == MOTOR_TEST_FAULT);
    assert(motor_test_status.error == MOTOR_TEST_ERROR_CAN_TX);
    assert(motor_test_status.send_failure_count >= 1u);
    send_ok = 1u;
    Step(1u);
    AssertStoppedOutput();

    Reset(0u);
    Press();
    reported_temperature = 80u;
    Feedback();
    reported_temperature = 25u;
    Step(1u); /* 邮箱被正常帧覆盖仍必须保留一次故障事件 */
    assert(motor_test_status.error == MOTOR_TEST_ERROR_MOTOR);
    AssertStoppedOutput();

    Reset(0u);
    Press();
    tick += MOTOR_TEST_MAX_TASK_GAP_MS + 1u;
    MotorTestTask();
    assert(motor_test_status.error == MOTOR_TEST_ERROR_TIMING);
    AssertStoppedOutput();
}

static void TestFeedbackValidation(void)
{
    Reset(0u);
    feedback_available = 0u;
    Press();
    assert(motor_test_status.state == MOTOR_TEST_STARTING);
    Press(); /* 等待反馈时也能短按停止。 */
    assert(motor_test_status.state == MOTOR_TEST_STOPPED);
    AssertStoppedOutput();
    Press();
    assert(motor_test_status.state == MOTOR_TEST_STARTING);
    const uint32_t count = motor_test_status.feedback_count;
    for (unsigned i = 0u; i < MOTOR_TEST_START_TIMEOUT_MS; ++i)
    {
        instance.rx_len = 7u;
        instance.can_module_callback(&instance);
        Step(1u);
    }
    assert(motor_test_status.feedback_count == count);
    assert(motor_test_status.state == MOTOR_TEST_FAULT);
#if TEST_DM
    assert(enable_calls >= 3u);
#endif
    AssertStoppedOutput();
}

static void TestTickWrap(void)
{
    Reset(0u);
    tick = UINT32_MAX - 15u;
    MotorTestInit();
    Press();
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);
    Step(100u);
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);
}

static void TestDMProtocol(void)
{
    const DM_MotorLimits *profiles[] = {&DM4310_LIMITS, &DM8009_LIMITS};
    for (unsigned i = 0u; i < 2u; ++i)
    {
        DM_Motor_t motor;
        DMMotorInit(&motor, 3u, profiles[i]);
        uint8_t frame[8] = {0x13, 0xff, 0xff, 0xff, 0xff, 0xff, 40, 41};
        assert(DMMotorParseFeedback(&motor, frame));
        assert(fabsf(motor.feedback.vel - profiles[i]->velocity_max) < 0.001f);
        assert(fabsf(motor.feedback.tor - profiles[i]->torque_max) < 0.001f);
        frame[0] = 0x14;
        assert(!DMMotorParseFeedback(&motor, frame));
        assert(motor.can_id == 3u);
        send_ok = 1u;
        assert(DMMotorTorqueControl(&test_can, &motor, 1000.0f));
        assert(sent_id == 3u && (sent_data[6] & 0x0fu) == 0x0fu && sent_data[7] == 0xffu);
        assert((sent_data[3] & 0x0fu) == 0u && sent_data[4] == 0u && sent_data[5] == 0u);
        assert((sent_data[6] & 0xf0u) == 0u); /* Kp/Kd 都必须是 0 */
        assert(DMMotorTorqueControl(&test_can, &motor, -1000.0f));
        assert(sent_data[6] == 0u && sent_data[7] == 0u);
        const uint32_t calls = send_calls;
        assert(!DMMotorTorqueControl(&test_can, &motor, NAN));
        assert(send_calls == calls);
        DMMotorEnable(&test_can, &motor);
        assert(sent_data[7] == 0xfcu);
        DMMotorDisable(&test_can, &motor);
        assert(sent_data[7] == 0xfdu);
    }
#if TEST_DM
    Reset(0u);
    Press();
    reported_error = 1u;
    Step(1u);
    assert(motor_test_status.error == MOTOR_TEST_ERROR_MOTOR);
    AssertStoppedOutput();
#endif
}

static void TestStallProtection(void)
{
    const MotorTestProfile *profile = MotorTestGetProfile();
    Reset(0u);
    motor_test_speed_rad_s = profile->max_speed_rad_s;
    Press();
    const uint32_t ramp_ms =
        (uint32_t)(profile->max_speed_rad_s / profile->accel_rad_s2 * 1000.0f) + 100u;
    reported_speed = profile->max_speed_rad_s;
    Step(ramp_ms);
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);

    /* 短时卡滞后恢复旋转：堵转计时应清零，不应误保护。 */
    reported_speed = 0.0f;
    Step(MOTOR_TEST_STALL_TIME_MS / 2u);
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);
    assert(motor_test_status.output > 0.0f);
    reported_speed = profile->max_speed_rad_s;
    Step(50u);
    reported_speed = 0.0f;
    Step(MOTOR_TEST_STALL_TIME_MS - 1u);
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);

    /* 持续堵转达到阈值时间：必须进入 MOTOR_TEST_ERROR_STALL 并停机。 */
    Step(1u);
    assert(motor_test_status.state == MOTOR_TEST_FAULT);
    assert(motor_test_status.error == MOTOR_TEST_ERROR_STALL);
    AssertStoppedOutput();

    /* 排除堵转后按按钮可正常重启；目标速度为 0 时不应误判堵转。 */
    reported_speed = profile->max_speed_rad_s;
    Press();
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);
    motor_test_speed_rad_s = 0.0f;
    reported_speed = 0.0f;
    Step(ramp_ms + MOTOR_TEST_STALL_TIME_MS * 2u);
    assert(motor_test_status.state == MOTOR_TEST_RUNNING);
}

static void TestFireRateConversion(void)
{
    const float default_speed = MotorTestDefaultSpeedRadS();
    assert(default_speed <= MotorTestGetProfile()->max_speed_rad_s);
    Reset(0u);
    Press();
    reported_speed = default_speed;
    Step(10u);
    assert(fabsf(motor_test_status.feedback_fire_rate_hz - (float)MOTOR_TEST_FIRE_RATE_HZ) < 0.2f);
}

int main(void)
{
    TestButton();
    TestLimitsAndDirection();
    TestFaults();
    TestFeedbackValidation();
    TestTickWrap();
    TestDMProtocol();
    TestStallProtection();
    TestFireRateConversion();
    printf("PASS motor=%d id=%u key_active=%d\n", MOTOR_TEST_MOTOR, MOTOR_TEST_MOTOR_ID,
           MOTOR_TEST_KEY_ACTIVE_LEVEL);
    return 0;
}
