#include "refereecomm.h"
#include "string.h"
#include "crc_ref.h"

static USARTInstance *referee_usart_instance; // 裁判系统串口实例
static CustomControl_s custom_send_data;
uint8_t seq;

void RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
	USART_Init_Config_s conf;
	conf.usart_handle = referee_usart_handle;
	conf.recv_buff_size = Referee_Send_Size;
	referee_usart_instance = USARTRegister(&conf);
}

void SetSendData(float yaw, float pitch, float roll, float x, float y, float z)
{
    custom_send_data.yaw=yaw;
    custom_send_data.pitch=pitch;
    custom_send_data.roll=roll;
    custom_send_data.x=x;
    custom_send_data.y=y;
    custom_send_data.z=z;
}
void get_protocol_send_referee_data(uint16_t cmd_id,        // 信号id(裁判系统是0x0302)
                            CustomControl_s *tx_data,          // 待发送的float数据
                            uint8_t *tx_buf)         // 待发送的数据帧
{
    static uint16_t crc16;
    static uint16_t data_len;
    data_len =  30;
    /*帧头部分*/
    tx_buf[0] = SEND_REFEREE_ID;
    /*数据段*/
    tx_buf[1] = data_len & 0xff;        // 低位在前
    tx_buf[2] = (data_len >> 8) & 0xff; // 低位在前
	tx_buf[3] = seq;
    Append_CRC8_Check_Sum(&tx_buf[0], 5);   // 获取CRC8校验位

    /*数据的信号id*/
    tx_buf[5] = cmd_id & 0xff;        //0x302 02
    tx_buf[6] = (cmd_id >> 8) & 0xff; //      03
	memcpy(&tx_buf[7], &tx_data->yaw, 4);
    memcpy( &tx_buf[11],&tx_data->pitch, 4);
    memcpy( &tx_buf[15],&tx_data->roll, 4);
    memcpy( &tx_buf[19],&tx_data->x, 4);
    memcpy( &tx_buf[23],&tx_data->y, 4);
    memcpy( &tx_buf[27],&tx_data->z, 4);
    memcpy( &tx_buf[31],&tx_data->reserve0, 2);
    memcpy( &tx_buf[33],&tx_data->reserve1, 4);

    /*整包校验*/
    Append_CRC16_Check_Sum(&tx_buf[0], 39);

	seq++;
	if(seq >= 255)
	{
		seq = 0;
	}
}

void RefereeSend()
{
	static uint8_t send_buff[Referee_Send_Size];

	get_protocol_send_referee_data(0x302,&custom_send_data,send_buff);
	USARTSend(referee_usart_instance, send_buff, 39, USART_TRANSFER_DMA);
}