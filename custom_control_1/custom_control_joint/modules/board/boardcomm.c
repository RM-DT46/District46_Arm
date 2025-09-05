#include "boardcomm.h"
#include "stdio.h"
#include "bsp_usart.h"
#include <string.h>
static Board_Recv_s board_recv_data;
static Board_Send_s board_send_data;
static USARTInstance *board_usart_recv_instance;
static USARTInstance *board_usart_send_instance;

/*****SEND_DATA*****/
void BoardSendInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.recv_buff_size = Board_Send_Size;
    conf.usart_handle = _handle;
    board_usart_send_instance = USARTRegister(&conf);
}

void SetSendAngle(unsigned int angle)
{
    board_send_data.joint0_angle = (uint16_t)(angle*360.0/16384.0);
    board_send_data.joint1_angle = 1;
    board_send_data.joint2_angle = 1;
    board_send_data.joint3_angle = 1;
    board_send_data.joint4_angle = 1;
    board_send_data.joint5_angle = 1;
}

static void get_protocol_send_Board_data(
                            Board_Send_s *tx_data,          // 待发送的float数据
                            uint8_t *tx_buf         )     
{
    /*帧头部分*/
    tx_buf[0] = SEND_ID;
    /*数据段*/
    memcpy( &tx_buf[1], &tx_data->joint0_angle,sizeof(uint16_t));
    memcpy( &tx_buf[3], &tx_data->joint1_angle,sizeof(uint16_t));
    memcpy( &tx_buf[5], &tx_data->joint2_angle,sizeof(uint16_t));  
    memcpy( &tx_buf[7], &tx_data->joint3_angle,sizeof(uint16_t));
    memcpy( &tx_buf[9], &tx_data->joint4_angle,sizeof(uint16_t));
    memcpy( &tx_buf[11], &tx_data->joint5_angle,sizeof(uint16_t));
}

/**
 * @brief 发送函数
 *
 */
void SendBoardData()
{
    // buff和txlen必须为static,才能保证在函数退出后不被释放,使得DMA正确完成发送
    // 析构后的陷阱需要特别注意!
    static uint8_t send_buff[Board_Send_Size];
    get_protocol_send_Board_data(&board_send_data,  send_buff);
    USARTSend(board_usart_send_instance,send_buff, Board_Send_Size, USART_TRANSFER_DMA);
    USARTSend(board_usart_recv_instance,send_buff, Board_Send_Size, USART_TRANSFER_DMA); 
 
}

/*****RECV_DATA*****/

static void get_protocol_info_board(uint8_t *rx_buf, 
                        Board_Recv_s *recv_data)
{
    if (protocol_header_Check(rx_buf)==1) 
    {
        recv_data->header = rx_buf[0];
        memcpy(&recv_data->joint1_angle, &rx_buf[1], sizeof(float));
    }
}

/**
 * @brief 接收解包回调函数,将在bsp_usart.c中被usart rx callback调用
 */
static void DecodeBoardData()
{
    get_protocol_info_board(board_usart_recv_instance->recv_buff, &board_recv_data);
}

Board_Recv_s *BoardRecvInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = DecodeBoardData;
    conf.recv_buff_size = Board_Recv_Size;
    conf.usart_handle = _handle;
    board_usart_recv_instance = USARTRegister(&conf);
    return &board_recv_data;
}





