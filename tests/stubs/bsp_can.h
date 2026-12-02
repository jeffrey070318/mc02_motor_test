#ifndef TEST_STUB_BSP_CAN_H
#define TEST_STUB_BSP_CAN_H

#include "fdcan.h"

typedef FDCAN_HandleTypeDef hcan_t;
extern hcan_t test_can;
#define hcan1 test_can

typedef struct CANInstance
{
    hcan_t *can_handle;
    uint32_t tx_id;
    uint32_t rx_id;
    uint8_t rx_buff[8];
    uint8_t rx_len;
    void (*can_module_callback)(struct CANInstance *);
    void *id;
} CANInstance;

typedef struct
{
    hcan_t *can_handle;
    uint32_t tx_id;
    uint32_t rx_id;
    void (*can_module_callback)(CANInstance *);
    void *id;
} CAN_Init_Config_s;

CANInstance *CANRegister(CAN_Init_Config_s *config);
uint8_t canx_send_data(hcan_t *hcan, uint16_t id, const uint8_t *data, uint32_t len);

#endif
