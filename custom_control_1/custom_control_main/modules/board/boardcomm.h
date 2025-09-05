#ifndef BOARDCOMM_H
#define BOARDCOMM_H

#include "bsp_usart.h"
#include "board_protocol.h"

#define Board_Recv_Size 36u // 当前为固定值,36字节
#define Board_Send_Size 14u
#define SEND_ID 0xA5

#define BOARD0
// #define BOARD1
// #define BOARD2
// #define BOARD3
// #define BOARD4
// #define BOARD5


#pragma pack(1)
typedef struct
{
    #ifndef BOARD5
    uint8_t header;  // 帧头，固定为0x5A
    #endif // !BOARD5
    #ifdef BOARD0
    float joint5_angle;
    float joint4_angle;
    float joint3_angle;
    float joint2_angle;
    float joint1_angle;
    #endif
    #ifdef BOARD1
    float joint5_angle;
    float joint4_angle;
    float joint3_angle;
    float joint2_angle;
    #endif
    #ifdef BOARD2
    float joint5_angle;
    float joint4_angle;
    float joint3_angle;
    #endif
    #ifdef BOARD3
    float joint5_angle;
    float joint4_angle;
    #endif
    #ifdef BOARD4
    float joint5_angle;
    #endif
} Board_Recv_s;

typedef struct
{
    uint8_t header;  // 帧头，固定为0x5A

    #ifdef BOARD0
    uint16_t joint5_angle;
    uint16_t joint4_angle;
    uint16_t joint3_angle;
    uint16_t joint2_angle;
    uint16_t joint1_angle;
    uint16_t joint0_angle;
    #endif

    #ifdef BOARD1
    float joint5_angle;
    float joint4_angle;
    float joint3_angle;
    float joint2_angle;
    float joint1_angle;
    #endif

    #ifdef BOARD2
    float joint5_angle;
    float joint4_angle;
    float joint3_angle;
    float joint2_angle;
    #endif

    #ifdef BOARD3
    float joint5_angle;
    float joint4_angle;
    float joint3_angle;
    #endif
    
    #ifdef BOARD4
    float joint5_angle;
    float joint4_angle;
    #endif

    #ifdef BOARD5
     float joint5_angle;
    #endif // !BOARD5
}Board_Send_s;

#pragma pack()


Board_Recv_s *BoardRecvInit(UART_HandleTypeDef *_handle);

void BoardSendInit(UART_HandleTypeDef *_handle);

void SendBoardData();
  


void SetSendAngle(unsigned int angle);

#endif // !MASTER_PROCESS_H