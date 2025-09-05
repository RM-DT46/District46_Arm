#ifndef BOARDCOMM_H
#define BOARDCOMM_H

#include "bsp_usart.h"
#include "seasky_protocol.h"
#include "arm_math.h"
#define Board_size 13u // 当前为固定值,36字节

typedef struct
{
    float yaw;  // 改为float类型
    float pitch;
    float roll;

    float x;
    float y;
    float z;
    uint16_t reserve0;    // 2字节
    uint32_t reserve1;    // 4字节
}CustomControl_s;

CustomControl_s *BoardCommInit(UART_HandleTypeDef *_handle);

#endif