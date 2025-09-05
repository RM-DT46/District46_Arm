#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
#define ONE_BOARD // 单板控制整车

#define VISION_USE_UART // 使用串口发送视觉数据

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_ALIGN_ANGLE 0  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改

// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 350              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 300             // 横向轮距(左右平移方向)
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

//安装电机时的误差角度
#define PITCHB_INIT_ANGLE 0
#define PITCHF_INIT_ANGLE 0

#define PITCHF_ADD_ANGLE 0
#define PITCHB_ADD_ANGLE 0

#define CC1

























#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
typedef enum
{
    STEP_PREPARE = 0,
    STEP_ONE,
    STEP_TWO,
    STEP_THREE,
    STEP_FOUR,
} step_mode_e;

typedef enum
{
    FREE_MODE=0,
    CARRY_SILVER_MODE = 0,
    CARRY_GOLD_MODE,
    CC_MODE,

} task_mode_e;

// 底盘模式设置
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    ARM_STOP_MODE = 0, // 电流零输入
    ARM_KEEP_MODE,
    ARM_INIT_MODE,
    ARM_ANGLE_MODE,  
} arm_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;

typedef enum
{
    CC_OFF,
    CC_ONE, //直接角度控制
    CC_TWO, //给yaw pitch roll x y z控制
}custom_controllers_mode_e;

typedef enum
{
    FUNCTION_ONE=0,
    FUNCTION_TWO,
    FUNCTION_THREE,
    FUNCTION_FOUR,
    FUNCTION_FIVE,
    FUNCTION_SIX,
}Function_mode_e;

typedef struct
{
    task_mode_e task_mode;
    step_mode_e step_mode;
    uint8_t state;
    uint8_t finish_flag;
    Function_mode_e function_mode;
    uint8_t function_init_flag;
    uint8_t task_init_flag;
    uint8_t stop_flag;
    uint8_t translate_flag;
    uint8_t into_flag[6];
    uint8_t step_init_flag[8];
}Task_s;













/* ----------------用于记录时间或标志位的结构体---------------- */
typedef struct
{
    float T_Vision; 
    uint8_t aim_flag;
    uint8_t cmd_error_flag;
    uint8_t fire_flag;
    uint8_t reverse_flag;
}DataLebel_t;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 前进方向速度
    float vy;           // 横移方向速度
    float wz;           // 旋转速度
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;    
} Chassis_Ctrl_Cmd_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float yaw_4310_angle;
    float pitchb_8009_angle;
    float pitchf_8009_angle;
    float roll_6020_angle;
    float pitch_2006_angle;
    float roll_2006_angle;

    uint8_t diff_init_flag;
    uint8_t init_finish_flag;
    arm_mode_e arm_mode;

} Arm_Ctrl_Cmd_s;


/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */
typedef struct
{
    attitude_t arm_imu_data;
    float yaw_motor_single_round_angle;

    float yaw_4310_angle;
    float pitchb_8009_angle;
    float pitchf_8009_angle;
    float roll_6020_angle;
    float differential_pitch_angle;
    float differential_roll_angle;
} Arm_Upload_Data_s;
/* ----------------麦轮解算/电机中间量等数据----------------*/

typedef struct
{
    uint8_t init_flag;
    uint8_t init_flag_last;
    uint8_t init_flag_now;
    uint8_t keep_flag;
}Arm_Flag_s;

//0 yaw4310 1：pitchb 2：pitchf 3：roll_6020 4.：pitch_2006 5. roll_2006
typedef struct
{
    float first_angle[6];
    float ref[6];
    float abs_angle[6];
    float keep_angle[6];
    float torque[2];
    float torque_add[2];
}Arm_Joint_Data_s;

typedef struct
{
    int16_t time_clock;
    uint8_t right_flag;
    float arm_pos[6];
    float arm_angle[6];
    float last_angle[6];   
}Planning_Data_s;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H