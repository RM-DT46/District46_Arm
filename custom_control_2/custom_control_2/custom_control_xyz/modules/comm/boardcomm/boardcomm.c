#include "daemon.h"
#include "boardcomm.h"
static CustomControl_s custom_recv_data;
static DaemonInstance *board_daemon_instance;
static USARTInstance *board_usart_instance;


static void BoardOfflineCallback(void *id)
{
    USARTServiceInit(board_usart_instance);
}



static void get_protocol_info_board(uint8_t *rx_buf, CustomControl_s *recv_data)
{
    static protocol_rm_struct pro;
    static uint16_t date_length;
    if (protocol_header_Check(&pro, rx_buf)==1) 
    {
        {
            // 将接收到的数据复制到Nav_Recv_s结构体中
            pro.header.sof = rx_buf[0];
            memcpy( &recv_data->x, &rx_buf[1], sizeof(float));
            memcpy( &recv_data->y, &rx_buf[5],sizeof(float));   
            memcpy( &recv_data->z, &rx_buf[9], sizeof(float));   
        }
    }
}

static void DecodeBoard()
{
    DaemonReload(board_daemon_instance); // 喂狗
    get_protocol_info_board(board_usart_instance->recv_buff,&custom_recv_data);
}

CustomControl_s *BoardCommInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = DecodeBoard;
    conf.recv_buff_size = Board_size;
    conf.usart_handle = _handle;
    board_usart_instance = USARTRegister(&conf);

    // 为master process注册daemon,用于判断小电脑通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = BoardOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = board_usart_instance,
        .reload_count = 10,
    };
    board_daemon_instance = DaemonRegister(&daemon_conf);

    return &custom_recv_data;
}




