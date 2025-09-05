//app
#include "robot_cmd.h"
#include "robot_def.h"
//module
#include "remote_control.h"
#include "referee_task.h"
#include "referee_UI.h"
#include "message_center.h"
#include "trajectory_planning.h"

#include "arm_solution.h"
/************************************** HuartUsed **************************************/
static RC_ctrl_t *rc_data;                              // 遥控器数据,初始化时返回（串口5）
static referee_info_t *cc_data;                         // 自定义控制器数据
static Referee_Interactive_info_t ui_data;              // UI数据                  (串口1)

/**************************************ChassisUsed**************************************/
static Publisher_t *chassis_cmd_pub;                    // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub;                  // 底盘反馈信息订阅者
static Chassis_Ctrl_Cmd_s chassis_cmd_send;             // 发送给底盘应用的信息

/************************************** ArmUsed **************************************/
static Publisher_t *arm_cmd_pub;                     // 臂控制消息发布者
static Subscriber_t *arm_feed_sub;                   // 臂反馈信息订阅者
static Arm_Ctrl_Cmd_s arm_cmd_send;                  // 传递给臂的控制信息
static Arm_Upload_Data_s arm_fetch_data;
static Planning_Data_s planning_data;





static Task_s task;
void RobotCMDInit()
{
    rc_data = RemoteControlInit(&huart5);           // 遥控器串口
    // cc_data= RefereeTaskInit(&huart1,&ui_data);    // 自定义控制器串口

    arm_cmd_pub = PubRegister("arm_cmd", sizeof(Arm_Ctrl_Cmd_s));     // 创建臂控制消息发布者
    arm_feed_sub = SubRegister("arm_feed", sizeof(Arm_Upload_Data_s));//创建臂反馈信息订阅者
}


static void CalcOffsetAngle()
{
    static float angle;
    angle = arm_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
}

//让机械臂保持静止
static void ControlArmStatic()
{
    arm_cmd_send.arm_mode =  ARM_KEEP_MODE;
    task.task_mode        =  FREE_MODE;
}
static void AnythingStop()
{
    arm_cmd_send.arm_mode=ARM_STOP_MODE;
    task.task_mode=FREE_MODE;
    arm_cmd_send.init_finish_flag=0;
}

//准备控制机械臂
//1.按步先给两个大pitch设置角度，然后给yaw设置角度 最后给小roll和pitch设置角度
static void PrepareControlArm()
{
    if(task.into_flag[0]==0)
    {
        task.into_flag[0]=1;
        task.into_flag[1]=0;
        task.into_flag[2]=0;
        task.state=0;
    }

    if(arm_cmd_send.init_finish_flag==0)
    {
        arm_cmd_send.arm_mode =  ARM_INIT_MODE;
    }
    else
    {
        arm_cmd_send.arm_mode =  ARM_KEEP_MODE;
    }

    task.task_mode=  FREE_MODE;

    if(task.function_init_flag == 0)
    {
        arm_cmd_send.arm_mode =  ARM_INIT_MODE;
        planning_data.last_angle[0]=arm_fetch_data.yaw_4310_angle;
        planning_data.last_angle[1]=arm_fetch_data.pitchb_8009_angle;
        planning_data.last_angle[2]=arm_fetch_data.pitchf_8009_angle;
        arm_cmd_send.diff_init_flag = 0;
        //清空计时器
        planning_data.time_clock = 0;
        task.finish_flag = 0;
        task.state = 0;
        task.function_init_flag = 1;
    }
    if (task.state==0)
    {
        arm_cmd_send.pitchb_8009_angle  = CubicPlanning(planning_data.last_angle[1],45, 300, planning_data.time_clock,&task.finish_flag);
        arm_cmd_send.pitchf_8009_angle  = CubicPlanning(planning_data.last_angle[2],45, 300, planning_data.time_clock,&task.finish_flag);

        planning_data.time_clock+=1;
        if(task.finish_flag==1)
        {
            planning_data.time_clock = 0;
            task.finish_flag = 0;
            task.state += 1;
        }        
    }
    else if(task.state == 1)
    {
        arm_cmd_send.yaw_4310_angle = CubicPlanning(planning_data.last_angle[0],0, 200, planning_data.time_clock,&task.finish_flag);
        planning_data.time_clock+=1;
        if(task.finish_flag)
        {
            planning_data.time_clock = 0;
            task.finish_flag = 0;
            task.state += 1;
        }
    }
    else if(task.state == 2)
    {
        CubicPlanning(0,   100, 100, planning_data.time_clock,&task.finish_flag);
        arm_cmd_send.diff_init_flag = 1;
        planning_data.time_clock+=1;
        if(task.finish_flag)
        {
            planning_data.time_clock = 0;
            task.finish_flag = 0;
            task.state += 1;
        }        
    }
    else if(task.state == 3)
    {
        CubicPlanning(0,   100, 100, planning_data.time_clock,&task.finish_flag);
        arm_cmd_send.diff_init_flag = 0;
        planning_data.time_clock+=1;
        if(task.finish_flag)
        {
            planning_data.time_clock = 0;
            task.finish_flag = 0;
           task.state += 1;
        }
    }
    else if(task.state == 4)
    {
        arm_cmd_send.init_finish_flag = 1;
    }
}

static void CMDLimit(float *value ,float up_limit ,float dowm_limit)
{   
    if( *value <= dowm_limit) *value = dowm_limit;
    if( *value >= up_limit)   *value = up_limit;
}

static void SetArmAngle()
{
    if(task.into_flag[1]==0)
    {
        task.into_flag[0]=0;
        task.into_flag[1]=1;
        task.into_flag[2]=0;
        task.state=0;
    }
    arm_cmd_send.arm_mode = ARM_ANGLE_MODE;
    if(rc_data[TEMP].rc.rocker_left_y > 100)
    {
        arm_cmd_send.pitchb_8009_angle += 0.1;
    }       
    else if(rc_data[TEMP].rc.rocker_left_y < -100)
    {
        arm_cmd_send.pitchb_8009_angle -= 0.1;
    }
    else
    {
        arm_cmd_send.pitchb_8009_angle += 0.0;
    }                                      

    if(rc_data[TEMP].rc.rocker_left_x > 100)
    {
        arm_cmd_send.pitchf_8009_angle += 0.1;
    }
    else if(rc_data[TEMP].rc.rocker_left_x < -100) 
    {
        arm_cmd_send.pitchf_8009_angle -= 0.1;
    }
    else
    {
        arm_cmd_send.pitchf_8009_angle += 0.0;
    }  

    if(rc_data[TEMP].rc.rocker_right_x > 100)
    {
        arm_cmd_send.yaw_4310_angle += 0.1;
    }        
    else if(rc_data[TEMP].rc.rocker_right_x < -100)
    {
        arm_cmd_send.yaw_4310_angle -= 0.1;
    }  
    else
    {
        arm_cmd_send.yaw_4310_angle += 0.0;
    } 
}

// static void CC1Control()
// {
    
//     if(task.function_init_flag == 0)
//     {
//         /*重置阶段*/
//         task.step_mode = STEP_ONE;
//        task.step_init_flag[0] = 0;
//        task.step_init_flag[1] = 0;
//        task.step_init_flag[2] = 0;
//        task.step_init_flag[3] = 0;
//         task.function_init_flag = 1;

//     }
//     switch (task.step_mode)
//     {
//         case STEP_ONE:
//             if(task.step_init_flag[0] == 0)
//             {
//                 planning_data.last_angle[0] = arm_fetch_data.yaw_4310_angle;
//                 planning_data.last_angle[1] = arm_fetch_data.pitchb_8009_angle;
//                 planning_data.last_angle[2] = arm_fetch_data.pitchf_8009_angle;
//                 planning_data.last_angle[3] = arm_fetch_data.roll_6020_angle;
//                 planning_data.last_angle[4] = arm_fetch_data.differential_pitch_angle;
//                 planning_data.last_angle[5] = arm_fetch_data.differential_roll_angle;
//                 //清空计时器
//                  planning_data.time_clock = 0;
//                 //任务完成标志位置0
//                 task.finish_flag = 0;
//               task.state = 0;
//                 //标志位置一
//                task.step_init_flag[0] = 1;
//             }
//             if(task.state == 0)
//             {
//                 arm_cmd_send.yaw_4310_angle                  =   CubicPlanning(planning_data.last_angle[0], cc_data->ArmData.joint0_angle, 200, planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.pitchb_8009_angle               =   CubicPlanning(planning_data.last_angle[1], cc_data->ArmData.joint0_angle,200, planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.pitchf_8009_angle               =   CubicPlanning(planning_data.last_angle[2], cc_data->ArmData.joint0_angle,200, planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.roll_6020_angle                 =   CubicPlanning(planning_data.last_angle[3], cc_data->ArmData.joint0_angle, 200, planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.pitch_2006_angle                =   CubicPlanning(planning_data.last_angle[4], cc_data->ArmData.joint0_angle, 200, planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.roll_2006_angle                 =   CubicPlanning(planning_data.last_angle[5], 0, 200, planning_data.time_clock,&task.finish_flag);
//                  planning_data.time_clock+=1;
//                 if(task.finish_flag)
//                 {
//                      planning_data.time_clock = 0;
//                     task.finish_flag = 0;
//                    task.state += 1;
//                 }
//             }
//             else if(task.state == 1)
//             {
//                 arm_cmd_send.yaw_4310_angle = cc_data->ArmData.joint0_angle;
//                 arm_cmd_send.pitchb_8009_angle = cc_data->ArmData.joint0_angle;
//                 arm_cmd_send.pitchf_8009_angle = cc_data->ArmData.joint0_angle;
//                 arm_cmd_send.roll_6020_angle = cc_data->ArmData.joint0_angle;
//                 arm_cmd_send.pitch_2006_angle = cc_data->ArmData.joint0_angle;
                
//                 CMDLimit(&arm_cmd_send.yaw_4310_angle,90,-90);
//                 CMDLimit(&arm_cmd_send.pitchb_8009_angle,80,-80);
//                 CMDLimit(&arm_cmd_send.pitchf_8009_angle,70,-70);
//                 CMDLimit(&arm_cmd_send.pitch_2006_angle,88,-88);

//                 if(rc_data[TEMP].mouse.press_l)
//                 task.step_mode = STEP_TWO;
//             }
//            task.step_init_flag[0] =task.step_init_flag[0];
//            task.step_init_flag[1] = 0;
//            task.step_init_flag[2] = 0;
//            task.step_init_flag[3] = 0;
//         break;
//         case STEP_TWO:
//             if(task.step_init_flag[1] == 0)
//             {
//                 planning_data.last_angle[0] = arm_fetch_data.yaw_4310_angle;
//                 planning_data.last_angle[1] = arm_fetch_data.pitchb_8009_angle;
//                 planning_data.last_angle[2] = arm_fetch_data.pitchf_8009_angle;
//                 planning_data.last_angle[3] = arm_fetch_data.roll_6020_angle;
//                 planning_data.last_angle[4] = arm_fetch_data.differential_pitch_angle;
//                 planning_data.last_angle[5] = arm_fetch_data.differential_roll_angle;
//                 //清空计时器
//                  planning_data.time_clock = 0;
//                 //任务完成标志位置0
//                 task.finish_flag = 0;
//               task.state = 0;
//                 //标志位置一
//                task.step_init_flag[1] = 1;
//             }
//             if(task.state == 0)
//             {
//                 arm_cmd_send.yaw_4310_angle                  =   CubicPlanning(planning_data.last_angle[0], 0, 500, planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.pitchb_8009_angle                   =   CubicPlanning(planning_data.last_angle[1], 160,500, planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.pitchf_8009_angle                   =   CubicPlanning(planning_data.last_angle[2], 290,500, planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.roll_6020_angle                 =   CubicPlanning(planning_data.last_angle[3], 0, 500, planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.pitch_2006_angle                =   CubicPlanning(planning_data.last_angle[4], 0, 500, planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.roll_2006_angle                 =   CubicPlanning(planning_data.last_angle[5], 0, 500, planning_data.time_clock,&task.finish_flag);
//                  planning_data.time_clock+=1;
//                 if(task.finish_flag)
//                 {
//                     planning_data.time_clock = 0;
//                     task.finish_flag = 0;
//                     task.state += 1;
//                 }
//             }
//             else if (task.state == 1)
//             {
//                 if(rc_data[TEMP].mouse.press_r) task.step_mode = STEP_ONE;
//             }
//            task.step_init_flag[0] = 0;
//            task.step_init_flag[1] =task.step_init_flag[1];
//            task.step_init_flag[2] = 0;
//            task.step_init_flag[3] = 0;
//         break;
//     }
// }

// /**
//  * @brief 测试代码           使用遥控器完成开机时，机械臂变为初始化姿态，且可对角度进行设置。
//  *                          遥控器位于左侧开关状态[下] 且 右侧开关状态[中]时进行初始化。
//  *                                  左侧开关状态[中] 且 右侧开关状态[中]时调节角度
//  */
static void test0()
{
    if(switch_is_down(rc_data[TEMP].rc.switch_left) && switch_is_mid(rc_data[TEMP].rc.switch_right))
    {
        if(rc_data[TEMP].rc.dial < -100 && task.state == 4)
        {
            task.function_init_flag = 0;
        }
        PrepareControlArm();
    }
    else if(switch_is_mid(rc_data[TEMP].rc.switch_left) && switch_is_mid(rc_data[TEMP].rc.switch_right))
    {
        SetArmAngle();
    }
    else if (switch_is_down(rc_data[TEMP].rc.switch_right))
    {
        AnythingStop();
    }
}





// static void CC2Control()
// {
//     if(task.function_init_flag == 0)
//     {   
//         /*重置阶段*/
//         task.step_mode = STEP_ONE;
//        task.step_init_flag[0] = 0;
//        task.step_init_flag[1] = 0;
//        task.step_init_flag[2] = 0;
//        task.step_init_flag[3] = 0;
//         task.function_init_flag = 1;
//         //这个参数暂定
//         planning_data.last_angle[0]=0;
//         planning_data.last_angle[1]=160;
//         planning_data.last_angle[2]=290;
//         planning_data.last_angle[3]=0;
//         planning_data.last_angle[4]=0;
//         planning_data.last_angle[5]=0;
//     }
//         planning_data.arm_pos[0] = 300+cc_data->ArmData.joint0_angle;
//         planning_data.arm_pos[1] = 0+cc_data->ArmData.joint0_angle;
//         planning_data.arm_pos[2] =-320+cc_data->ArmData.joint0_angle;
//         planning_data.arm_pos[3] = cc_data->ArmData.joint0_angle;
//         planning_data.arm_pos[4] = cc_data->ArmData.joint0_angle;
//         planning_data.arm_pos[5] = cc_data->ArmData.joint0_angle ;
//         InverseK(&planning_data,1);
        
//         {
//             arm_cmd_send.yaw_4310_angle =   CubicPlanning(0, 0+planning_data.arm_angle[0],  100, planning_data.time_clock,&task.finish_flag);;
//             arm_cmd_send.pitchb_8009_angle =    CubicPlanning(300,0+planning_data.arm_angle[0],  100, planning_data.time_clock,&task.finish_flag);
//             arm_cmd_send.pitchf_8009_angle =    CubicPlanning(300, 0+planning_data.arm_angle[0],  100, planning_data.time_clock,&task.finish_flag);
//             arm_cmd_send.roll_6020_angle =  CubicPlanning(300,0+planning_data.arm_angle[0],  100, planning_data.time_clock,&task.finish_flag);
//             arm_cmd_send.pitch_2006_angle = CubicPlanning(300, 0+planning_data.arm_angle[0],  100, planning_data.time_clock,&task.finish_flag);
//             arm_cmd_send.roll_2006_angle  = CubicPlanning(300, 0+planning_data.arm_angle[0],  100, planning_data.time_clock,&task.finish_flag);
//         }
//          planning_data.time_clock+=1;
//         if(task.finish_flag)
//         {
//             planning_data.time_clock = 0;
//             task.finish_flag = 0;
//             task.state += 1;
//         }   
//     else if(task.state == 1)
//     {
//         arm_cmd_send.yaw_4310_angle =planning_data.arm_angle[0];
//         arm_cmd_send.pitchb_8009_angle = planning_data.arm_angle[0];
//         arm_cmd_send.pitchf_8009_angle = planning_data.arm_angle[0];
//         arm_cmd_send.roll_6020_angle = planning_data.arm_angle[0];
//         arm_cmd_send.pitch_2006_angle = planning_data.arm_angle[0];
        
//         CMDLimit(&arm_cmd_send.yaw_4310_angle,90,-90);
//         CMDLimit(&arm_cmd_send.pitchb_8009_angle,80,-80);
//         CMDLimit(&arm_cmd_send.pitchf_8009_angle,70,-70);
//         CMDLimit(&arm_cmd_send.pitch_2006_angle,88,-88);
//     }
// }


//自动完成
static void TakeSilverMines()
{
    if(switch_is_down(rc_data->rc.switch_right)&&task.step_mode==STEP_PREPARE)
    {
        task.step_mode=STEP_ONE;
    }
    switch (task.step_mode)
    {
        case STEP_ONE:
            if(task.step_init_flag[0] == 0)
            {
                planning_data.last_angle[0] = arm_fetch_data.yaw_4310_angle;
                planning_data.last_angle[1] = arm_fetch_data.pitchb_8009_angle;
                planning_data.last_angle[2] = arm_fetch_data.pitchf_8009_angle;
                planning_data.last_angle[3] = arm_fetch_data.roll_6020_angle;
                planning_data.last_angle[4] = arm_fetch_data.differential_pitch_angle;
                planning_data.last_angle[5] = arm_fetch_data.differential_roll_angle;
                //清空计时器
                planning_data.time_clock = 0;
                //任务完成标志位 置0
                task.finish_flag = 0;
                task.state = 0;
                //标志位 置一
                task.step_init_flag[0] = 1;
            }
            if(task.state == 0)
            {
                arm_cmd_send.yaw_4310_angle                 =   CubicPlanning(planning_data.last_angle[0], 0,     200,planning_data.time_clock,&task.finish_flag);
                //具体参数待测试
                arm_cmd_send.pitchb_8009_angle              =   CubicPlanning(planning_data.last_angle[1],-34.0661011,200,planning_data.time_clock,&task.finish_flag);
                arm_cmd_send.pitchf_8009_angle              =   CubicPlanning(planning_data.last_angle[2],34.4878006,  200,planning_data.time_clock,&task.finish_flag);
                arm_cmd_send.roll_6020_angle                 =   CubicPlanning(planning_data.last_angle[3],     0, 200,planning_data.time_clock,&task.finish_flag);
                arm_cmd_send.pitch_2006_angle                =   CubicPlanning(planning_data.last_angle[4], 21.4460888, 200,planning_data.time_clock,&task.finish_flag);
                arm_cmd_send.roll_2006_angle                 =   CubicPlanning(planning_data.last_angle[5],     0, 200,planning_data.time_clock,&task.finish_flag);
                //这个参数用matlab简单的测试了一下，需要根据实际调整
                planning_data.arm_pos[0] = 313;
                planning_data.arm_pos[1] = 0 ;
                planning_data.arm_pos[2] = -145;
                planning_data.arm_pos[3] = 0;
                planning_data.arm_pos[4] = 180;
                planning_data.arm_pos[5] = 0;
                planning_data.right_flag =InverseK(&planning_data,0);
                planning_data.time_clock+=1;
                if(task.finish_flag)                
                {
                    planning_data.time_clock = 0;
                    task.finish_flag = 0; 
                    task.state += 1;
                }
            }
            else if(task.state == 1)
            {
                if(rc_data[TEMP].rc.dial>100)
                {
                    task.step_mode = STEP_TWO;
                }
            }
            task.step_init_flag[0] = task.step_init_flag[0];
            task.step_init_flag[1] = 0;
            task.step_init_flag[2] = 0;
            task.step_init_flag[3] = 0;
        break;
        case STEP_TWO:
            if(task.step_init_flag[1] == 0)
            {
                //清空计时器
                planning_data.time_clock = 0;
                //任务完成标志位置0
                task.finish_flag = 0;
                task.state = 0;
                //标志位置一
                task.step_init_flag[1] = 1;
            }
            //进行计时
            if(task.state == 0)
            {
                planning_data.arm_pos[0] = CubicPlanning(313, 313,  100,planning_data.time_clock,&task.finish_flag);
                planning_data.arm_pos[1] = CubicPlanning(0,   0,    100,planning_data.time_clock,&task.finish_flag);
                planning_data.arm_pos[2] = CubicPlanning(-33.5,-99.5 , 100,planning_data.time_clock,&task.finish_flag);
                planning_data.arm_pos[3] = 0;
                planning_data.arm_pos[4] = 180;
                planning_data.arm_pos[5] = 0 ;
                planning_data.right_flag = InverseK(&planning_data,1);
                planning_data.time_clock+=1;
                if(planning_data.right_flag != 2)
                {
                    arm_cmd_send.yaw_4310_angle = planning_data.arm_angle[0];
                    arm_cmd_send.pitchb_8009_angle = -90-planning_data.arm_angle[1];
                    arm_cmd_send.pitchf_8009_angle = -90+planning_data.arm_angle[2];
                    arm_cmd_send.roll_6020_angle =  -planning_data.arm_angle[3];
                    arm_cmd_send.pitch_2006_angle = -planning_data.arm_angle[4];
                    arm_cmd_send.roll_2006_angle  = -planning_data.arm_angle[5];
                }
                if(task.finish_flag)
                {
                    planning_data.time_clock = 0;
                    task.finish_flag = 0;
                    task.state += 1;
                }
            }
            else if(task.state == 1)
            {
                planning_data.arm_pos[0] = CubicPlanning(313, 313,   300,planning_data.time_clock,&task.finish_flag);
                planning_data.arm_pos[1] = CubicPlanning(0,     0,   300,planning_data.time_clock,&task.finish_flag);
                planning_data.arm_pos[2] = CubicPlanning(-99.5,350,   300,planning_data.time_clock,&task.finish_flag);
                planning_data.arm_pos[3] = 0;
                planning_data.arm_pos[4] = 180;
                planning_data.arm_pos[5] = 0 ;
                planning_data.right_flag = InverseK(&planning_data,1);
                planning_data.time_clock+=1;

                if(planning_data.right_flag != 2)
                {
                    arm_cmd_send.yaw_4310_angle   = planning_data.arm_angle[0];
                    arm_cmd_send.pitchb_8009_angle    = -90-planning_data.arm_angle[1];
                    arm_cmd_send.pitchf_8009_angle    = -90+planning_data.arm_angle[2];
                    arm_cmd_send.roll_6020_angle  =  -planning_data.arm_angle[3];
                    arm_cmd_send.pitch_2006_angle = -planning_data.arm_angle[4];
                    arm_cmd_send.roll_2006_angle  = -planning_data.arm_angle[5];
                }
                if(task.finish_flag)
                {
                    planning_data.time_clock = 0;
                    task.finish_flag = 0;
                    task.state += 1;
                }
            }
            else if(task.state == 2)
            {
                if(rc_data[TEMP].rc.dial>100)
                {
                    task.step_mode = STEP_THREE;
                }      
                else if(rc_data[TEMP].rc.dial<-100)
                {
                    task.step_mode = STEP_ONE;
                } 
                else
                {
                    task.step_mode = STEP_TWO;
                } 
            }
           task.step_init_flag[0] = 0;
           task.step_init_flag[1] =task.step_init_flag[1];
           task.step_init_flag[2] = 0;
           task.step_init_flag[3] = 0;
        break;
        case STEP_THREE:
            if(task.step_init_flag[2] == 0)
            {
                planning_data.last_angle[0] = arm_fetch_data.yaw_4310_angle;
                planning_data.last_angle[1] = arm_fetch_data.pitchb_8009_angle;
                planning_data.last_angle[2] = arm_fetch_data.pitchf_8009_angle;
                planning_data.last_angle[3] = arm_fetch_data.roll_6020_angle;
                planning_data.last_angle[4] = arm_fetch_data.differential_pitch_angle;
                planning_data.last_angle[5] = arm_fetch_data.differential_roll_angle;
                //清空计时器
                planning_data.time_clock = 0;
                //任务完成标志位置0
                task.finish_flag = 0;
                task.state = 0;
                //标志位置一
                task.step_init_flag[2] = 1;
            }
            //先让机械臂自己去到取银矿时的初始位置，再去做逆运动学解算，防止多解情况发生            
            //进行计时
            if(task.state == 0)
            {
                arm_cmd_send.yaw_4310_angle                  =   CubicPlanning(planning_data.last_angle[0], 44.588466,     300,planning_data.time_clock,&task.finish_flag);
                arm_cmd_send.pitchb_8009_angle                   =   CubicPlanning(planning_data.last_angle[1], -20.0390854,300,planning_data.time_clock,&task.finish_flag);
                arm_cmd_send.pitchf_8009_angle                   =   CubicPlanning(planning_data.last_angle[2], -34.2668228,  300,planning_data.time_clock,&task.finish_flag);
                arm_cmd_send.roll_6020_angle                 =   CubicPlanning(planning_data.last_angle[3], 0,     300,planning_data.time_clock,&task.finish_flag);
                arm_cmd_send.pitch_2006_angle                =   CubicPlanning(planning_data.last_angle[4], 104.227737, 300,planning_data.time_clock,&task.finish_flag);
                arm_cmd_send.roll_2006_angle                 =   CubicPlanning(planning_data.last_angle[5], -44.5884666,     300,planning_data.time_clock,&task.finish_flag);
                planning_data.arm_pos[0] = 315.5;
                planning_data.arm_pos[1] = 311 ;
                planning_data.arm_pos[2] = 401;
                planning_data.arm_pos[3] = 0;
                planning_data.arm_pos[4] = 180;
                planning_data.arm_pos[5] = 0;
                planning_data.right_flag = InverseK(&planning_data,0);
                planning_data.time_clock+=1;
                if(task.finish_flag)
                {
                    planning_data.time_clock = 0;
                    task.finish_flag = 0;
                    task.state += 1;
                }
            }
            //后面就直接去到目标位置
                else if(task.state == 1)
                {
                   planning_data.arm_pos[0] = CubicPlanning(315.5,  315.5, 200,planning_data.time_clock,&task.finish_flag);
                   planning_data.arm_pos[1] = CubicPlanning(311,  311, 200,planning_data.time_clock,&task.finish_flag);
                   planning_data.arm_pos[2] = CubicPlanning(401,  333, 200,planning_data.time_clock,&task.finish_flag);
                   planning_data.arm_pos[3] = 0;
                   planning_data.arm_pos[4] = 180;
                   planning_data.arm_pos[5] = 0 ;
                    planning_data.right_flag = InverseK(&planning_data,1);
                    if(planning_data.right_flag != 2)
                    {
                        arm_cmd_send.yaw_4310_angle = planning_data.arm_angle[0];
                        arm_cmd_send.pitchb_8009_angle = -90-planning_data.arm_angle[1];
                        arm_cmd_send.pitchf_8009_angle = -90+planning_data.arm_angle[2];
                        arm_cmd_send.roll_6020_angle =  -planning_data.arm_angle[3];
                        arm_cmd_send.pitch_2006_angle = -planning_data.arm_angle[4];
                        arm_cmd_send.roll_2006_angle  = -planning_data.arm_angle[5];
                    }
                    planning_data.time_clock+=1;
                    if(task.finish_flag)
                    {
                        planning_data.time_clock = 0;
                        task.finish_flag = 0;
                        task.state += 1;
                    }
                }
                else if(task.state == 2)
                {
                   planning_data.arm_pos[0] = CubicPlanning(315.5, 315.5, 100,planning_data.time_clock,&task.finish_flag);
                   planning_data.arm_pos[1] = CubicPlanning(311,  311, 100,planning_data.time_clock,&task.finish_flag);
                   planning_data.arm_pos[2] = CubicPlanning(333,  401, 100,planning_data.time_clock,&task.finish_flag);
                   planning_data.arm_pos[3] = 0;
                   planning_data.arm_pos[4] = 180;
                   planning_data.arm_pos[5] = 0 ;
                    planning_data.right_flag = InverseK(&planning_data,1);
                    if(planning_data.right_flag != 2)
                    {
                        arm_cmd_send.yaw_4310_angle = planning_data.arm_angle[0];
                        arm_cmd_send.pitchb_8009_angle = -90-planning_data.arm_angle[1];
                        arm_cmd_send.pitchf_8009_angle = -90+planning_data.arm_angle[2];
                        arm_cmd_send.roll_6020_angle =  -planning_data.arm_angle[3];
                        arm_cmd_send.pitch_2006_angle = -planning_data.arm_angle[4];
                        arm_cmd_send.roll_2006_angle  = -planning_data.arm_angle[5];
                    }
                    planning_data.time_clock+=1;
                    if(task.finish_flag)
                    {
                        planning_data.time_clock = 0;
                        task.finish_flag = 0;
                        task.state += 1;
                    }

                }
                else if(task.state == 3)//转回来了
                {
                    planning_data.arm_pos[0] = CubicPlanning(315.5,  315.5, 200,planning_data.time_clock,&task.finish_flag);
                    planning_data.arm_pos[1] = CubicPlanning(311,  0,   200,planning_data.time_clock,&task.finish_flag);
                    planning_data.arm_pos[2] = CubicPlanning(401,  401, 200,planning_data.time_clock,&task.finish_flag);
                    planning_data.arm_pos[3] = 0;
                    planning_data.arm_pos[4] = 180;
                    planning_data.arm_pos[5] = 0 ;
                    planning_data.right_flag = InverseK(&planning_data,1);
                    if(planning_data.right_flag != 2)
                    {
                        arm_cmd_send.yaw_4310_angle = planning_data.arm_angle[0];
                        arm_cmd_send.pitchb_8009_angle = -90-planning_data.arm_angle[1];
                        arm_cmd_send.pitchf_8009_angle = -90+planning_data.arm_angle[2];
                        arm_cmd_send.roll_6020_angle =  -planning_data.arm_angle[3];
                        arm_cmd_send.pitch_2006_angle = -planning_data.arm_angle[4];
                        arm_cmd_send.roll_2006_angle  = -planning_data.arm_angle[5];
                    }
                    planning_data.time_clock+=1;
                    if(task.finish_flag)
                    {
                        planning_data.time_clock = 0;
                        task.finish_flag = 0;
                        task.state += 1;
                    }
                }
                else if(task.state == 4)
                {
                    task.step_mode = STEP_ONE;
                }
               task.step_init_flag[0] = 0;
               task.step_init_flag[1] = 0;
               task.step_init_flag[2] =task.step_init_flag[2];
               task.step_init_flag[3] = 0;
            break;
    }
}


// static void TakeGoldenMines()
// {
//     switch (task.step_mode)
//     {
//         case STEP_ONE:
//             if(task.step_init_flag[0] == 0) 
//             {
//                 planning_data.last_angle[0] = arm_fetch_data.yaw_4310_angle;
//                 planning_data.last_angle[1] = arm_fetch_data.pitchb_8009_angle;
//                 planning_data.last_angle[2] = arm_fetch_data.pitchf_8009_angle;
//                 planning_data.last_angle[3] = arm_fetch_data.roll_6020_angle;
//                 planning_data.last_angle[4] = arm_fetch_data.differential_pitch_angle;
//                 planning_data.last_angle[5] = arm_fetch_data.differential_roll_angle;
//                 //清空计时器
//                 planning_data.time_clock = 0;
//                 //任务完成标志位 置0
//                 task.finish_flag = 0;
//                 task.state = 0;
//                 //标志位 置一
//                 task.step_init_flag[0] = 1;
//             }
//             if(task.state == 0)
//             {
//                 arm_cmd_send.yaw_4310_angle                 =   CubicPlanning(planning_data.last_angle[0], 0,     200,planning_data.time_clock,&task.finish_flag);
//                 //具体参数待测试
//                 arm_cmd_send.pitchb_8009_angle              =   CubicPlanning(planning_data.last_angle[1],-34.0661011,200,planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.pitchf_8009_angle              =   CubicPlanning(planning_data.last_angle[2],34.4878006,  200,planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.roll_6020_angle                 =   CubicPlanning(planning_data.last_angle[3],     0, 200,planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.pitch_2006_angle                =   CubicPlanning(planning_data.last_angle[4], 21.4460888, 200,planning_data.time_clock,&task.finish_flag);
//                 arm_cmd_send.roll_2006_angle                 =   CubicPlanning(planning_data.last_angle[5],     0, 200,planning_data.time_clock,&task.finish_flag);
//                 //这个参数用matlab简单的测试了一下，需要根据实际调整
//                 //要向前伸，所以x较大
//                 planning_data.arm_pos[0] = 600;
//                 planning_data.arm_pos[1] = 0 ;
//                 planning_data.arm_pos[2] = 30;
//                 planning_data.arm_pos[3] = 0;
//                 //这里有别于取银矿，因为他是将手伸进去拿金矿
//                 planning_data.arm_pos[4] = 90;
//                 planning_data.arm_pos[5] = 0;
//                 InverseK(&planning_data,0);
//                 planning_data.time_clock+=1;
//                 if(task.finish_flag)                
//                 {
//                     planning_data.time_clock = 0;
//                     task.finish_flag = 0;
//                     task.state += 1;
//                 }
//             }
//             else if(task.state == 1)
//             {
//                 if(rc_data[TEMP].rc.dial>100)
//                 {
//                     task.step_mode = STEP_TWO;
//                 }
//             }
//             task.step_init_flag[0] = task.step_init_flag[0];
//             task.step_init_flag[1] = 0;
//             task.step_init_flag[2] = 0;
//             task.step_init_flag[3] = 0;
//         break;
//         // case STEP_TWO:
//         //     if(task.step_init_flag[1] == 0)
//         //     {
//         //         //清空计时器
//         //         planning_data.time_clock = 0;
//         //         //任务完成标志位置0
//         //         task.finish_flag = 0;
//         //         task.state = 0;
//         //         //标志位置一
//         //         task.step_init_flag[1] = 1;
//         //     }
//         //     //进行计时
//         //     if(task.state == 0)
//         //     {
//         //         planning_data.arm_pos[0] = CubicPlanning(313, 313,  100,planning_data.time_clock,&task.finish_flag);
//         //         planning_data.arm_pos[1] = CubicPlanning(0,   0,    100,planning_data.time_clock,&task.finish_flag);
//         //         planning_data.arm_pos[2] = CubicPlanning(-33.5,-99.5 , 100,planning_data.time_clock,&task.finish_flag);
//         //         planning_data.arm_pos[3] = 0;
//         //         planning_data.arm_pos[4] = 180;
//         //         planning_data.arm_pos[5] = 0 ;
//         //         planning_data.right_flag = InverseK(planning_data.arm_pos, planning_data.arm_angle,1);
//         //         planning_data.time_clock+=1;
//         //         if(planning_data.right_flag != 2)
//         //         {
//         //             arm_cmd_send.yaw_4310_angle = planning_data.arm_angle[0];
//         //             arm_cmd_send.pitchb_8009_angle = -90-planning_data.arm_angle[1];
//         //             arm_cmd_send.pitchf_8009_angle = -90+planning_data.arm_angle[2];
//         //             arm_cmd_send.roll_6020_angle =  -planning_data.arm_angle[3];
//         //             arm_cmd_send.pitch_2006_angle = -planning_data.arm_angle[4];
//         //             arm_cmd_send.roll_2006_angle  = -planning_data.arm_angle[5];
//         //         }
//         //         if(task.finish_flag)
//         //         {
//         //             planning_data.time_clock = 0;
//         //             task.finish_flag = 0;
//         //             task.state += 1;
//         //         }
//         //     }
//         //     else if(task.state == 1)
//         //     {
//         //         planning_data.arm_pos[0] = CubicPlanning(313, 313,   300,planning_data.time_clock,&task.finish_flag);
//         //         planning_data.arm_pos[1] = CubicPlanning(0,     0,   300,planning_data.time_clock,&task.finish_flag);
//         //         planning_data.arm_pos[2] = CubicPlanning(-99.5,350,   300,planning_data.time_clock,&task.finish_flag);
//         //         planning_data.arm_pos[3] = 0;
//         //         planning_data.arm_pos[4] = 180;
//         //         planning_data.arm_pos[5] = 0 ;
//         //         planning_data.right_flag = InverseK(planning_data.arm_pos, planning_data.arm_angle,1);
//         //         planning_data.time_clock+=1;

//         //         if(planning_data.right_flag != 2)
//         //         {
//         //             arm_cmd_send.yaw_4310_angle   = planning_data.arm_angle[0];
//         //             arm_cmd_send.pitchb_8009_angle    = -90-planning_data.arm_angle[1];
//         //             arm_cmd_send.pitchf_8009_angle    = -90+planning_data.arm_angle[2];
//         //             arm_cmd_send.roll_6020_angle  =  -planning_data.arm_angle[3];
//         //             arm_cmd_send.pitch_2006_angle = -planning_data.arm_angle[4];
//         //             arm_cmd_send.roll_2006_angle  = -planning_data.arm_angle[5];
//         //         }
//         //         if(task.finish_flag)
//         //         {
//         //             planning_data.time_clock = 0;
//         //             task.finish_flag = 0;
//         //             task.state += 1;
//         //         }
//         //     }
//         //     else if(task.state == 2)
//         //     {
//         //         if(rc_data[TEMP].rc.dial>100)
//         //         {
//         //             task.step_mode = STEP_THREE;
//         //         }      
//         //         else if(rc_data[TEMP].rc.dial<-100)
//         //         {
//         //             task.step_mode = STEP_ONE;
//         //         } 
//         //         else
//         //         {
//         //             task.step_mode = STEP_TWO;
//         //         } 
//         //     }
//         //     task.step_init_flag[0] = 0;
//         //     task.step_init_flag[1] = task.step_init_flag[1];
//         //     task.step_init_flag[2] = 0;
//         //     task.step_init_flag[3] = 0;
//         // break;
//         // case STEP_THREE:
//         //     if(task.step_init_flag[2] == 0)
//         //     {
//         //         planning_data.last_angle[0] = arm_fetch_data.yaw_4310_angle;
//         //         planning_data.last_angle[1] = arm_fetch_data.pitchb_8009_angle;
//         //         planning_data.last_angle[2] = arm_fetch_data.pitchf_8009_angle;
//         //         planning_data.last_angle[3] = arm_fetch_data.roll_6020_angle;
//         //         planning_data.last_angle[4] = arm_fetch_data.differential_pitch_angle;
//         //         planning_data.last_angle[5] = arm_fetch_data.differential_roll_angle;
//         //         //清空计时器
//         //         planning_data.time_clock = 0;
//         //         //任务完成标志位置0
//         //         task.finish_flag = 0;
//         //         task.state = 0;
//         //         //标志位置一
//         //         task.step_init_flag[2] = 1;
//         //     }
//         //     //先让机械臂自己去到取银矿时的初始位置，再去做逆运动学解算，防止多解情况发生            
//         //     //进行计时
//         //     if(task.state == 0)
//         //     {
//         //         arm_cmd_send.yaw_4310_angle                  =   CubicPlanning(planning_data.last_angle[0], 44.588466,     300,planning_data.time_clock,&task.finish_flag);
//         //         arm_cmd_send.pitchb_8009_angle                   =   CubicPlanning(planning_data.last_angle[1], -20.0390854,300,planning_data.time_clock,&task.finish_flag);
//         //         arm_cmd_send.pitchf_8009_angle                   =   CubicPlanning(planning_data.last_angle[2], -34.2668228,  300,planning_data.time_clock,&task.finish_flag);
//         //         arm_cmd_send.roll_6020_angle                 =   CubicPlanning(planning_data.last_angle[3], 0,     300,planning_data.time_clock,&task.finish_flag);
//         //         arm_cmd_send.pitch_2006_angle                =   CubicPlanning(planning_data.last_angle[4], 104.227737, 300,planning_data.time_clock,&task.finish_flag);
//         //         arm_cmd_send.roll_2006_angle                 =   CubicPlanning(planning_data.last_angle[5], -44.5884666,     300,planning_data.time_clock,&task.finish_flag);
//         //         planning_data.arm_pos[0] = 315.5;
//         //         planning_data.arm_pos[1] = 311 ;
//         //         planning_data.arm_pos[2] = 401;
//         //         planning_data.arm_pos[3] = 0;
//         //         planning_data.arm_pos[4] = 180;
//         //         planning_data.arm_pos[5] = 0;
//         //         planning_data.right_flag = InverseK(&planning_data,0);
//         //         planning_data.time_clock+=1;
//         //         if(task.finish_flag)
//         //         {
//         //             planning_data.time_clock = 0;
//         //             task.finish_flag = 0;
//         //             task.state += 1;
//         //         }
//         //     }
//         //     //后面就直接去到目标位置
//         //         else if(task.state == 1)
//         //         {
//         //            planning_data.arm_pos[0] = CubicPlanning(315.5,  315.5, 200,planning_data.time_clock,&task.finish_flag);
//         //            planning_data.arm_pos[1] = CubicPlanning(311,  311, 200,planning_data.time_clock,&task.finish_flag);
//         //            planning_data.arm_pos[2] = CubicPlanning(401,  333, 200,planning_data.time_clock,&task.finish_flag);
//         //            planning_data.arm_pos[3] = 0;
//         //            planning_data.arm_pos[4] = 180;
//         //            planning_data.arm_pos[5] = 0 ;
//         //             planning_data.right_flag = InverseK(planning_data.arm_pos, planning_data.arm_angle,1);
//         //             if(planning_data.right_flag != 2)
//         //             {
//         //                 arm_cmd_send.yaw_4310_angle = planning_data.arm_angle[0];
//         //                 arm_cmd_send.pitchb_8009_angle = -90-planning_data.arm_angle[1];
//         //                 arm_cmd_send.pitchf_8009_angle = -90+planning_data.arm_angle[2];
//         //                 arm_cmd_send.roll_6020_angle =  -planning_data.arm_angle[3];
//         //                 arm_cmd_send.pitch_2006_angle = -planning_data.arm_angle[4];
//         //                 arm_cmd_send.roll_2006_angle  = -planning_data.arm_angle[5];
//         //             }
//         //             planning_data.time_clock+=1;
//         //             if(task.finish_flag)
//         //             {
//         //                 planning_data.time_clock = 0;
//         //                 task.finish_flag = 0;
//         //                 task.state += 1;
//         //             }
//         //         }
//         //         else if(task.state == 2)
//         //         {
//         //            planning_data.arm_pos[0] = CubicPlanning(315.5, 315.5, 100,planning_data.time_clock,&task.finish_flag);
//         //            planning_data.arm_pos[1] = CubicPlanning(311,  311, 100,planning_data.time_clock,&task.finish_flag);
//         //            planning_data.arm_pos[2] = CubicPlanning(333,  401, 100,planning_data.time_clock,&task.finish_flag);
//         //            planning_data.arm_pos[3] = 0;
//         //            planning_data.arm_pos[4] = 180;
//         //            planning_data.arm_pos[5] = 0 ;
//         //             planning_data.right_flag = InverseK(planning_data.arm_pos, planning_data.arm_angle,1);
//         //             if(planning_data.right_flag != 2)
//         //             {
//         //                 arm_cmd_send.yaw_4310_angle = planning_data.arm_angle[0];
//         //                 arm_cmd_send.pitchb_8009_angle = -90-planning_data.arm_angle[1];
//         //                 arm_cmd_send.pitchf_8009_angle = -90+planning_data.arm_angle[2];
//         //                 arm_cmd_send.roll_6020_angle =  -planning_data.arm_angle[3];
//         //                 arm_cmd_send.pitch_2006_angle = -planning_data.arm_angle[4];
//         //                 arm_cmd_send.roll_2006_angle  = -planning_data.arm_angle[5];
//         //             }
//         //             planning_data.time_clock+=1;
//         //             if(task.finish_flag)
//         //             {
//         //                 planning_data.time_clock = 0;
//         //                 task.finish_flag = 0;
//         //                 task.state += 1;
//         //             }

//         //         }
//         //         else if(task.state == 3)//转回来了
//         //         {
//         //             planning_data.arm_pos[0] = CubicPlanning(315.5,  315.5, 200,planning_data.time_clock,&task.finish_flag);
//         //             planning_data.arm_pos[1] = CubicPlanning(311,  0,   200,planning_data.time_clock,&task.finish_flag);
//         //             planning_data.arm_pos[2] = CubicPlanning(401,  401, 200,planning_data.time_clock,&task.finish_flag);
//         //             planning_data.arm_pos[3] = 0;
//         //             planning_data.arm_pos[4] = 180;
//         //             planning_data.arm_pos[5] = 0 ;
//         //             planning_data.right_flag = InverseK(planning_data.arm_pos, planning_data.arm_angle,1);
//         //             if(planning_data.right_flag != 2)
//         //             {
//         //                 arm_cmd_send.yaw_4310_angle = planning_data.arm_angle[0];
//         //                 arm_cmd_send.pitchb_8009_angle = -90-planning_data.arm_angle[1];
//         //                 arm_cmd_send.pitchf_8009_angle = -90+planning_data.arm_angle[2];
//         //                 arm_cmd_send.roll_6020_angle =  -planning_data.arm_angle[3];
//         //                 arm_cmd_send.pitch_2006_angle = -planning_data.arm_angle[4];
//         //                 arm_cmd_send.roll_2006_angle  = -planning_data.arm_angle[5];
//         //             }
//         //             planning_data.time_clock+=1;
//         //             if(task.finish_flag)
//         //             {
//         //                 planning_data.time_clock = 0;
//         //                 task.finish_flag = 0;
//         //                 task.state += 1;
//         //             }
//         //         }
//         //         else if(task.state == 4)
//         //         {
//         //             task.step_mode = STEP_ONE;
//         //         }
//         //        task.step_init_flag[0] = 0;
//         //        task.step_init_flag[1] = 0;
//         //        task.step_init_flag[2] =task.step_init_flag[2];
//         //        task.step_init_flag[3] = 0;
//         //     break;
//     }
// }


static void ArmControl()
{

}

static void RobotControl()
 {

 }
 //  % 初始关节角度（单位：度）
// q_start = [0, 130, -40, 0, 0, 0];
// % 末位置关节角度（单位：度）
// q_end = [30, 60, -40, 0, -10, 0];

void RobotCMDTask()
{
    TakeSilverMines();
    PubPushMessage(arm_cmd_pub,  (void *)&arm_cmd_send);
    SubGetMessage(arm_feed_sub, (void *)&arm_fetch_data);
}