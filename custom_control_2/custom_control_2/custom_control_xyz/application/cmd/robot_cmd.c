// app
#include "robot_cmd.h"
#include "cmsis_os.h"

// module
#include "general_def.h"

// bsp
#include "bsp_dwt.h"

#include "refereecomm.h"
#include "boardcomm.h"
#include "ins_task.h"
/* cmd应用包含的模块实例指针和交互信息存储*/
/************************************** HuartUsed **************************************/
static CustomControl_s *custom_recv_data;         //小电脑接收数据,初始化时返回
static attitude_t *IMU_data; // 云台IMU数据


/********************************************************************************************
***************************************      Init     ***************************************
*********************************************************************************************/
void RobotCMDInit()
{
    IMU_data = INS_Init(); 
    custom_recv_data=BoardCommInit(&huart1);
    RefereeInit(&huart6);
}



/*********************************************************************************************
***************************************      TASK      ***************************************
**********************************************************************************************/
void RobotCMDTask()
{
    static TickType_t xLastWakeTime;
    SetSendData(IMU_data->Yaw, IMU_data->Pitch, IMU_data->Roll, custom_recv_data->x, custom_recv_data->y,custom_recv_data->z);

    RefereeSend();
    vTaskDelayUntil(&xLastWakeTime, 40);
}
