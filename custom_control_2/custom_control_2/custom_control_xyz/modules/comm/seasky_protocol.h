#ifndef __MINIPC_PROTOCOL_H
#define __MINIPC_PROTOCOL_H

#include <stdio.h>
#include <stdint.h>
#define PROTOCOL_CMD_ID 0xA5
#define SEND_REFEREE_ID 0xA5

uint8_t Get_CRC8_Check(uint8_t *pchMessage,uint16_t dwLength);
uint32_t CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);
typedef struct
{
	struct
	{
		uint8_t sof;
		uint16_t data_length;
		uint8_t crc_check; // 帧头CRC校验
        uint8_t seq;
	} header;			   // 数据帧头
	uint16_t cmd_id;	   // 数据ID
	uint16_t frame_tail;   // 帧尾CRC校验
} protocol_rm_struct;

uint8_t protocol_header_Check(protocol_rm_struct *pro, uint8_t *rx_buf);

#endif
