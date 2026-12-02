#ifndef DMMOTOR_H
#define DMMOTOR_H

#include "bsp_can.h"
#include <stdint.h>

#define DM_MIT_MODE 0x000u
#define DM_STATE_DISABLED 0x00u
#define DM_STATE_ENABLED 0x01u
#define DM_STATE_ERROR_MIN 0x08u

/* 必须与达妙上位机中的 PMAX/VMAX/TMAX 一致；不是应用安全限幅。 */
typedef struct
{
    float position_max;
    float velocity_max;
    float torque_max;
} DM_MotorLimits;

extern const DM_MotorLimits DM4310_LIMITS;
extern const DM_MotorLimits DM8009_LIMITS;

typedef struct
{
    uint16_t id;
    uint8_t state;
    float pos;
    float vel;
    float tor;
    float t_mos;
    float t_rotor;
} DM_Motor_Feedback_t;

typedef struct
{
    uint16_t can_id; /* 控制 ID 不能被反馈帧里的低四位 ID 覆盖 */
    DM_MotorLimits limits;
    DM_Motor_Feedback_t feedback;
} DM_Motor_t;

void DMMotorInit(DM_Motor_t *motor, uint16_t can_id, const DM_MotorLimits *limits);
uint8_t DMMotorParseFeedback(DM_Motor_t *motor, const uint8_t data[8]);
uint8_t DMMotorEnable(hcan_t *hcan, const DM_Motor_t *motor);
uint8_t DMMotorDisable(hcan_t *hcan, const DM_Motor_t *motor);
/* MIT 的 Kp=Kd=0，只执行力矩；速度 PI 在 chassis 任务中运行。 */
uint8_t DMMotorTorqueControl(hcan_t *hcan, const DM_Motor_t *motor, float torque);

#endif
