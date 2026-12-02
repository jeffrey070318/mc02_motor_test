#include "bsp_init.h"
#include "robot.h"
#include "motor_test.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

static void StartMotorTestTask(void const *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;)
    {
        MotorTestTask();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MOTOR_TEST_PERIOD_MS));
    }
}

void RobotInit(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    BSPInit();
    MotorTestInit();
    osThreadDef(robottask, StartMotorTestTask, osPriorityNormal, 0, 1024);
    if (osThreadCreate(osThread(robottask), NULL) == NULL)
        Error_Handler();
    __set_PRIMASK(primask);
}
