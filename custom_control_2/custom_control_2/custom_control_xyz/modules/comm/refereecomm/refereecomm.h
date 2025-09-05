#ifndef REFEREE_COMM_H
#define REFEREE_COMM_H

#include "usart.h"
#include "bsp_usart.h"
#include "seasky_protocol.h"
#include "boardcomm.h"
#define Referee_Send_Size 39u

typedef struct
{
    uint8_t header;
    uint16_t angle0;
    uint16_t angle1;
    uint16_t angle2;
    uint16_t angle3;
    uint16_t angle4;
    uint16_t angle5;

} __attribute__((packed)) Referee_Send_s;

void RefereeInit(UART_HandleTypeDef *referee_usart_handle);
void RefereeSend();
void get_protocol_send_referee_data(uint16_t cmd_id,        // 信号id(裁判系统是0x0302)
                            CustomControl_s *tx_data,          // 待发送的float数据
                            uint8_t *tx_buf);         // 待发送的数据帧
void SetSendData(float yaw, float pitch, float roll, float x, float y, float z);

#endif // !REFEREE_H