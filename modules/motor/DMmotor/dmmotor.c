#include "dmmotor.h"

#include <math.h>
#include <string.h>

const DM_MotorLimits DM4310_LIMITS = {12.5f, 30.0f, 10.0f};
const DM_MotorLimits DM8009_LIMITS = {12.5f, 45.0f, 54.0f};

static float DMUintToFloat(uint16_t value, float max_value, uint8_t bits)
{
    return (float)value * (2.0f * max_value) / (float)((1u << bits) - 1u) - max_value;
}

static uint8_t DMSendCommand(hcan_t *hcan, const DM_Motor_t *motor, uint8_t command)
{
    uint8_t data[8] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, command};
    return canx_send_data(hcan, motor->can_id + DM_MIT_MODE, data, sizeof(data));
}

void DMMotorInit(DM_Motor_t *motor, uint16_t can_id, const DM_MotorLimits *limits)
{
    memset(motor, 0, sizeof(*motor));
    motor->can_id = can_id;
    motor->limits = *limits;
}

uint8_t DMMotorParseFeedback(DM_Motor_t *motor, const uint8_t data[8])
{
    if ((data[0] & 0x0fu) != motor->can_id)
        return 0u;

    motor->feedback.id = data[0] & 0x0fu;
    motor->feedback.state = data[0] >> 4;
    motor->feedback.pos = DMUintToFloat((uint16_t)((data[1] << 8) | data[2]), motor->limits.position_max, 16u);
    motor->feedback.vel = DMUintToFloat((uint16_t)((data[3] << 4) | (data[4] >> 4)), motor->limits.velocity_max, 12u);
    motor->feedback.tor = DMUintToFloat((uint16_t)(((data[4] & 0x0fu) << 8) | data[5]), motor->limits.torque_max, 12u);
    motor->feedback.t_mos = (float)data[6];
    motor->feedback.t_rotor = (float)data[7];
    return 1u;
}

uint8_t DMMotorEnable(hcan_t *hcan, const DM_Motor_t *motor)
{
    return DMSendCommand(hcan, motor, 0xfcu);
}

uint8_t DMMotorDisable(hcan_t *hcan, const DM_Motor_t *motor)
{
    return DMSendCommand(hcan, motor, 0xfdu);
}

uint8_t DMMotorTorqueControl(hcan_t *hcan, const DM_Motor_t *motor, float torque)
{
    const float max_torque = motor->limits.torque_max;
    if (!isfinite(torque) || !isfinite(max_torque) || max_torque <= 0.0f)
        return 0u;
    if (torque > max_torque)
        torque = max_torque;
    else if (torque < -max_torque)
        torque = -max_torque;

    const uint16_t encoded_torque = (uint16_t)((torque + max_torque) * 4095.0f / (2.0f * max_torque));
    /* p=0, v=0, Kp=0, Kd=0；只有最后 12 bit 的前馈力矩生效。 */
    uint8_t data[8] = {0x7f, 0xff, 0x7f, 0xf0, 0x00, 0x00, 0x00, 0x00};
    data[6] = (uint8_t)(encoded_torque >> 8);
    data[7] = (uint8_t)encoded_torque;
    return canx_send_data(hcan, motor->can_id + DM_MIT_MODE, data, sizeof(data));
}
