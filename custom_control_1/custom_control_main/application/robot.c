#include "robot.h"
#include "mt6816.h"
#include "boardcomm.h"
// static Board_Send_s *send_data;
static Board_Recv_s *recv_data;

void RobotInit()
{
    Mt6816Init();
    // send_data=BoardSendInit(&huart1);
    recv_data=BoardRecvInit(&huart1);
    BoardSendInit(&huart2);
}


void RobotTask()
{
    SetSendAngle(ReadMt6816Angle());
    SendBoardData();
}