#ifndef TEST_STUB_FDCAN_H
#define TEST_STUB_FDCAN_H

#include <stdint.h>

typedef struct
{
    uint32_t marker;
} FDCAN_HandleTypeDef;

uint32_t HAL_GetTick(void);

#endif
