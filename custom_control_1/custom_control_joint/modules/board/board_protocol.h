#ifndef __BOARD_PROTOCOL_H
#define __BOARD_PROTOCOL_H

#include <stdio.h>
#include <stdint.h>
#define PROTOCOL_CMD_ID 0x5A

uint8_t protocol_header_Check(uint8_t *rx_buf);



#endif
