//app
#include "arm.h"
#include "robot_def.h"

//module
#include "dmmotor.h"
#include "dji_motor.h"
#include "message_center.h"
#include "ins_task.h"

static DMMotorInstance *yaw_4310,*pitchb_8009,*pitchf_8009;
static DJIMotorInstance *roll_6020,*diff1_2006,*diff2_2006;
static Arm_Upload_Data_s arm_feedback_data; // 回传给cmd的臂状态信息
static Arm_Ctrl_Cmd_s arm_cmd_recv;         // 来自cmd的控制信息

static Arm_Flag_s arm_flag;
static Arm_Joint_Data_s arm_joint_data;



static INS_t *gimbal_IMU_data; // 云台IMU数据
static Publisher_t *arm_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *arm_sub;                  // cmd控制消息订阅者

#define AXIS_REDUCTION_RATIO 36.0f*2.5f
#define AXIS_REDUCTION_RATIO_ROLL 36.0f*2.0f
#define GAOQING_INIT_ANGLE  -37.811f
#define ROLL_INIT_ANGLE  163.11f
//安装电机时的初始角度待测
#define DIFFERENTIAL_INIT_ANGLE  0

/**********初始化**********/
//机械臂的电机及其陀螺仪初始化
void ArmInit()
{
    //获取陀螺仪数据
    gimbal_IMU_data = INS_Init();
    // Motor_Init_Config_s yaw_config={
    //     .can_init_config=
    //     {
    //         .can_handle=&hfdcan1,
    //         .tx_id=1,
    //     },
    //     .controller_param_init_config=
    //     {
    //         .angle_PID=
    //         {
    //             .Kp=12,
    //             .Kd=0.48,
    //             .Kf=0.1,
    //             .Improve =PID_ChangingIntegrationRate |  PID_Derivative_On_Measurement,
    //             .CoefA=1,
    //             .CoefB=1,
    //             .IntegralLimit = 100,
    //             .MaxOut = 500,
    //         },
    //         .speed_PID = 
    //         {
    //             .Kp=0.07,
    //             .Kf=0.01,
    //             .Improve =PID_ChangingIntegrationRate | PID_Derivative_On_Measurement,
    //             .IntegralLimit = 2500,
    //             .MaxOut = 100,
    //         },
    //         .current_PID=
    //         {
    //             .Kp=1,
    //             .Kf=1,
    //             .MaxOut=3,
    //         },
    //         .other_angle_feedback_ptr = &gimbal_IMU_data->YawTotalAngle,
    //         //0为roll，1为pitch，2为yaw
    //         .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[2],
    //     },
    //     .motor_type=DM4310,
    //     .controller_setting_init_config = {
    //         .angle_feedback_source = MOTOR_FEED,
    //         .speed_feedback_source = MOTOR_FEED,
    //         .outer_loop_type = ANGLE_LOOP,
    //         .close_loop_type = ANGLE_LOOP|SPEED_LOOP|CURRENT_LOOP,
    //     },
    // };
    // yaw_4310 = DMMotorInit(&yaw_config);

    Motor_Init_Config_s pitch_8009_config={
        .can_init_config={
            .can_handle=&hfdcan1,
            .tx_id=1,
        },
        .controller_param_init_config={
            .angle_PID=
            {
                .Kp=100,
            },
            .speed_PID = 
            {
                .Kd=1.5,
            },
        },
        .mit_flag=1,
        .motor_type=DM8009,
    };
    pitchb_8009 = DMMotorInit(&pitch_8009_config);
    Motor_Init_Config_s yaw_config={
        .can_init_config={
            .can_handle=&hfdcan1,
            .tx_id=2,
        },
        .controller_param_init_config={
            .lqr={
                .K[0]=1,//kp
                .K[1]=0.05,//kd
                .Q_pos=1,
                .Q_vel=1,
                .R=1,
            },
            .control_algorithm
=LQR_MODE,
            .other_speed_feedback_ptr=&gimbal_IMU_data->Gyro[2],
            .other_angle_feedback_ptr=&gimbal_IMU_data->YawTotalAngle,
        },
        .mit_flag=0,
        .motor_type=GM6020,
    };
    roll_6020=DJIMotorInit(&yaw_config);
    // pitch_8009_config.can_init_config.tx_id = 3;
    // pitchf_8009 = DMMotorInit(&pitch_8009_config);

    // Motor_Init_Config_s roll_6020_config={
    //     .can_init_config=
    //     {
    //         .can_handle=&hfdcan2,
    //         .tx_id=1,
    //     },
    //     .controller_param_init_config = {
    //         .angle_PID = {
    //             .Kp = 1, // 6
    //             .Ki = 0,
    //             .Kd = 0,//0.0.6
    //             .DeadBand = 0.01,
    //             .Improve = PID_ChangingIntegrationRate | PID_Derivative_On_Measurement,
    //             .CoefA=3,
    //             .CoefB=3,
    //             .IntegralLimit = 100,
    //             .MaxOut = 500,
    //         },
    //         .speed_PID = {
    //             .Kp = 200,  // 260
    //             .Ki = 0, // 200
    //             .Kd = 0,
    //             .Improve = PID_ChangingIntegrationRate | PID_Derivative_On_Measurement,
    //             .IntegralLimit = 3000,
    //             .MaxOut = 20000,
    //         },
    //     },
    //     .controller_setting_init_config = {
    //         .angle_feedback_source = MOTOR_FEED, 
    //         .speed_feedback_source = MOTOR_FEED,
    //         .outer_loop_type = ANGLE_LOOP, 
    //         .close_loop_type = SPEED_LOOP|ANGLE_LOOP,
    //         .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
    //     },
    //     .motor_type = GM6020, 
    // };
    // roll_6020 = DJIMotorInit(&roll_6020_config);
    // Motor_Init_Config_s diff_2006_config={
    //     .can_init_config={
    //         .can_handle=&hfdcan2,
    //         .tx_id=2,
    //     },
    //     .controller_param_init_config = {
    //         .angle_PID = {
    //             .Kp = 0, // 10
    //             .Ki = 0,
    //             .Kd = 0,
    //             .MaxOut = 200,
    //         },
    //         .speed_PID = {
    //             .Kp = 4, // 10
    //             .Ki = 5, // 1
    //             .Kd = 0,
    //             .Improve = PID_Integral_Limit,
    //             .IntegralLimit = 3000,
    //             .MaxOut = 4500,
    //         },
    //     },
    //     .controller_setting_init_config = {
    //         .angle_feedback_source = MOTOR_FEED, 
    //         .speed_feedback_source = MOTOR_FEED,
    //         .outer_loop_type = SPEED_LOOP, 
    //         .close_loop_type = SPEED_LOOP,
    //         .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
    //     },
    //     .motor_type = M2006 ,
    // };
    // diff1_2006 = DJIMotorInit(&diff_2006_config);
    // loader_config.can_init_config.tx_id = 3;
    // diff2_2006 = DJIMotorInit(&diff_2006_config);//id need to be modified
    
    arm_sub = SubRegister("arm_cmd", sizeof(Arm_Ctrl_Cmd_s));
    arm_pub = PubRegister("arm_feed", sizeof(Arm_Upload_Data_s));
}


/********差速器部分********/
//差速器原理：电机1和电机2同时正转或反转 → 实现 pitch 运动，否则实现 roll 运动，即两者相加控制roll 运动，两者相减控制 pitch 运动
//我们在初始化时让电机一个正转，一个反转。让roll 运动到机械限位的地方，导致堵转，从而标记此时为0点。
//我们实际控制的是电机速度，因此，需要乘差速器的系数。待调。
//这里的原理和底盘跟随一致，就是如果到达了指定位置，那么pitch+roll-total_angle = 0，此时也不会转动了。
//这里留好输入的角度，方便测试
static void DifferentialSetRef(float pitch,float roll)
{
    arm_joint_data.ref[4]  =  ((arm_joint_data.first_angle[4] +
                        ((pitch+DIFFERENTIAL_INIT_ANGLE)  + roll) * AXIS_REDUCTION_RATIO) - diff1_2006->measure.total_angle)*4.5;     
    arm_joint_data.ref[5] = ((arm_joint_data.first_angle[5] + 
                        (-1*(pitch+DIFFERENTIAL_INIT_ANGLE)+  roll)* AXIS_REDUCTION_RATIO) - diff1_2006->measure.total_angle)*4.5;         
}


//初始化逻辑：臂上的电机较多，要先让大臂、小臂初始化完成后，再对差速器上电机进行初始化。
//初始化的时间由控制 cmd部分完成，初始化为1时，上一次初始化为0，这次初始化为1，则进入初始化逻辑。
//arm_init_flag分为0、1、2三种状态，0为未初始化，1为初始化中，2为初始化完成.默认初始化已完成。
//当收到需要初始的标志，进入未初始化状态。
//差速器初始化 主要是让roll到达机械限位的地方，导致堵转，从而标记此时为0点。标定后，让roll与pitch回到0度，
//待电机到达指定位置后，让2006停止转动
static void DifferentialInit()
{
    arm_flag.init_flag = 2;
    arm_flag.init_flag_last = arm_flag.init_flag_now;
    arm_flag.init_flag_now = arm_cmd_recv.diff_init_flag;
    if(arm_flag.init_flag_last == 0 && arm_flag.init_flag_now == 1)
    {
        arm_flag.init_flag = 0;
    }
    if(((abs(diff1_2006->measure.real_current) <= 4000)) && arm_flag.init_flag == 0)
    {
        DJIMotorEnable(diff1_2006);
        DJIMotorOuterLoop(diff1_2006, SPEED_LOOP);
        DJIMotorSetRef(diff1_2006, -5000);

        DJIMotorEnable(diff2_2006);
        DJIMotorOuterLoop(diff2_2006, SPEED_LOOP);
        DJIMotorSetRef(diff2_2006, 5000);

    }
    else if(((abs(diff1_2006->measure.real_current) > 4000)) && arm_flag.init_flag == 0)
    { 
        arm_joint_data.first_angle[4] = diff1_2006->measure.total_angle;
        arm_joint_data.first_angle[5] = diff2_2006->measure.total_angle;
        arm_flag.init_flag = 1;
        return;
    }
    if(arm_flag.init_flag == 1)
    {
        DifferentialSetRef(0,0);
        DJIMotorEnable(diff1_2006);
        DJIMotorOuterLoop(diff1_2006, SPEED_LOOP);
        DJIMotorSetRef(diff1_2006, arm_joint_data.ref[4]);

        DJIMotorEnable(diff2_2006);
        DJIMotorOuterLoop(diff2_2006, SPEED_LOOP);
        DJIMotorSetRef(diff2_2006, arm_joint_data.ref[5]);

        if((abs(arm_joint_data.ref[4])) <=100 && (abs(arm_joint_data.ref[5] )<= 100))
        {
            arm_flag.init_flag = 2;
            DJIMotorSetRef(diff1_2006, 0);
            DJIMotorSetRef(diff2_2006, 0);
        }
    }
}

/*********两大臂部分*********/
//后面的大臂会带动着前面的大臂一起动，所以要前面大臂要减去后面大臂
static void PitchAngleToPosition(float pitchb_angle,float pitchf_angle)
{
    arm_joint_data.ref[0] = (pitchb_angle- PITCHB_ADD_ANGLE)*PI/180;
    arm_joint_data.ref[1] = (pitchf_angle- PITCHF_ADD_ANGLE)*PI/180 -  arm_joint_data.ref[0];
}

/*********小臂部分*********/
static void RollSetRef(float roll_angle)
{
    arm_joint_data.ref[3] = roll_angle;
}

/*********力矩补偿*********/
static void TorqueCompensation()
{
    arm_joint_data.abs_angle[0] = 90 -pitchb_8009->measure.real_angle_single_round;
    arm_joint_data.abs_angle[1] = -pitchb_8009->measure.real_angle_single_round + pitchf_8009->measure.real_angle_single_round;
    
    /*重力补偿部分 */
    // 计算补偿力矩
    arm_joint_data.torque[1] = -0.9254*9.8*0.1674086*cos((arm_joint_data.abs_angle[1])*PI/180);
    arm_joint_data.torque[0] =  0.9254*9.8*(0.1674086*cos((arm_joint_data.abs_angle[1])*PI/180) + 0.3373433 * sin((arm_joint_data.abs_angle[0]-90)*PI/180)) + 0.742982*9.8*(0.1596806*sin((arm_joint_data.abs_angle[0]- 90 - 10.677)*PI/180));
    // 补偿矿石力矩 
    arm_joint_data.torque_add[1] = -0.6*9.8*(0.0900828+0.338588+0.100)*cos((arm_joint_data.abs_angle[1])*PI/180);
    arm_joint_data.torque_add[0] =  0.6*9.8*((0.0900828+0.338588+0.100)*cos((arm_joint_data.abs_angle[1])*PI/180) + 0.3373433 * sin((arm_joint_data.abs_angle[0]-90)*PI/180));
}

static void SendFeedbackData()
{
    arm_feedback_data.yaw_4310_angle = yaw_4310->measure.real_angle_single_round;
    arm_feedback_data.pitchb_8009_angle = pitchb_8009->measure.real_angle_single_round;
    arm_feedback_data.pitchf_8009_angle = pitchf_8009->measure.real_angle_single_round;
    arm_feedback_data.roll_6020_angle = roll_6020->measure.angle_single_round;
    //两者相加控制roll 运动，两者相减控制 pitch 运动
    arm_feedback_data.differential_pitch_angle =((diff1_2006->measure.total_angle - diff2_2006->measure.total_angle - arm_joint_data.first_angle[4] +  arm_joint_data.first_angle[5])/(AXIS_REDUCTION_RATIO))/2 - DIFFERENTIAL_INIT_ANGLE;;
    arm_feedback_data.differential_roll_angle  =((diff1_2006->measure.total_angle + diff2_2006->measure.total_angle - arm_joint_data.first_angle[4] -  arm_joint_data.first_angle[5])/(AXIS_REDUCTION_RATIO))/2;
    PubPushMessage(arm_pub, (void *)&arm_feedback_data);
}


static void ArmStateSet()
{
    if(arm_cmd_recv.arm_mode == ARM_ANGLE_MODE)
    {
        DMMotorEnable(pitchb_8009);
        DMMotorSetPosition(pitchb_8009, arm_cmd_recv.pitchb_8009_angle);
        DMMotorSetFFTorque(pitchb_8009,pitchb_8009->motor_controller.current_PID.Kf*(pitchb_8009->measure.torque -pitchb_8009->measure.last_torque));
    }
    else
    {
        DMMotorStop(pitchb_8009);
    }
}





static void KeepArmStatic()
{
    if(arm_flag.keep_flag == 0)
    {
        arm_joint_data.keep_angle[0]     = yaw_4310->measure.total_angle;
        arm_joint_data.keep_angle[1] = pitchb_8009->measure.position;
        arm_joint_data.keep_angle[2] = pitchf_8009->measure.position;
        
        arm_joint_data.keep_angle[4] = diff1_2006->measure.total_angle;
        arm_joint_data.keep_angle[5] = diff2_2006->measure.total_angle;
        arm_flag.keep_flag = 1;
    }
    //yaw
    DMMotorEnable(yaw_4310);
    DMMotorSetRef(yaw_4310, arm_joint_data.keep_angle[0]);

    //8009
    DMMotorEnable(pitchb_8009);
    DMMotorSetRef(pitchb_8009, arm_joint_data.keep_angle[1]);

    DMMotorEnable(pitchf_8009);
    DMMotorSetRef(pitchf_8009, arm_joint_data.keep_angle[2]);
    //6020
    DJIMotorEnable(roll_6020);
    DJIMotorOuterLoop(roll_6020, ANGLE_LOOP);
    DJIMotorSetRef(roll_6020, arm_joint_data.keep_angle[3]);
    //2006
    DJIMotorEnable(diff1_2006);
    DJIMotorOuterLoop(diff1_2006, SPEED_LOOP);
    DJIMotorSetRef(diff1_2006, (arm_joint_data.keep_angle[4]-diff1_2006->measure.total_angle)*4.5);

    DJIMotorEnable(diff2_2006);
    DJIMotorOuterLoop(diff2_2006, SPEED_LOOP);
    DJIMotorSetRef(diff2_2006, (arm_joint_data.keep_angle[5]-diff2_2006->measure.total_angle)*4.5);
}





















// /* -------------------------ARM任务-------------------------*/
void ArmTask()
{
    // 获取机械臂控制数据
    SubGetMessage(arm_sub, &arm_cmd_recv);
    ArmStateSet();

    
}