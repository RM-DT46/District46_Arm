#include "board_protocol.h"

#include "memory.h"

/*检验数据帧头*/
uint8_t protocol_header_Check(uint8_t *rx_buf)
{
    if (rx_buf[0] == PROTOCOL_CMD_ID)
    {
        return 1;
    }
    return 0;
}
