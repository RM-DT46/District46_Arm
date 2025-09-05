// #ifndef MT6816_H
// #define MT6816_H
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include "gpio.h"
#include "bsp_spi.h"


typedef struct 
{
    unsigned int Angle;
    float final_angle;
    uint8_t Spi_TxData[4];
    uint8_t Spi_pRxData[4];
} Mt6816_s;

void Mt6816Init();

/**
 * 绝对值 编码器初始化
 */

 unsigned int ReadMt6816Angle();
