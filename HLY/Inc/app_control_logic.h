//
// Created by 34285 on 2026/7/24.
//

#ifndef GIMBAL_ALG_CONTROL_LOGIC_H
#define GIMBAL_ALG_CONTROL_LOGIC_H

#include <stdint.h>
#include <stddef.h>

#ifndef PI
#define PI 3.14159265358979f
#endif

// 宏定义最大角速度，映射鼠标移动参数
#define W_MAX (4.0f * PI)
#define K_ANGLE 0.05f // 位控模式下的操作手键盘灵敏度系数
#define DT 0.001f     // 控制周期 1ms

/**
 * @brief 按键状态枚举
 */
typedef enum
{
    KEY_IDLE = 0,
    KEY_PRESSED,
    KEY_HOLD,
    KEY_RELEASED
} Enum_Key_State;

/**
 * @brief 遥控器左前拨码开关枚举 (控制端选择)
 */
typedef enum
{
    Switch_DOWN = 0, // 拨码开关下 (失能状态)
    Switch_MID,      // 拨码开关中 (操作手状态)
    Switch_UP        // 拨码开关上 (自瞄状态)
} Enum_Switch_State;

/**
 * @brief 整车主控制模式枚举
 */
typedef enum
{
    Main_Control_DISABLE = 0, // 失能
    Main_Control_OPERATOR,    // 操作手控制
    Main_Control_AUTOAIM      // 自瞄控制准备
} Enum_Main_Control_Mode;

/**
 * @brief 云台控制模式枚举 (速控与位控)
 */
typedef enum
{
    Gimbal_Mode_SPEED = 0,   // 云台速度控制
    Gimbal_Mode_ANGLE        // 云台角度控制
} Enum_Gimbal_Mode;

/**
 * @brief 功率模式枚举
 */
typedef enum
{
    Power_Mode_NORMAL = 0,
    Power_Mode_ACCELERATE,
    Power_Mode_BURST
} Enum_Power_Mode;

/**
 * @brief 自瞄识别目标模式枚举
 */
typedef enum
{
    Auto_Aim_ARMOR = 0,
    Auto_Aim_RUNE
} Enum_Auto_Aim_Mode;

/**
 * @brief 队伍颜色及优先级属性枚举
 */
typedef enum { Team_RED = 0, Team_BLUE } Enum_Team_Color;
typedef enum { Priority_HP = 0, Priority_POWER, Priority_COOLING, Priority_BURST } Enum_Priority;
typedef enum { Follow_Mode_NORMAL = 0, Follow_Mode_OFF } Enum_Follow_Mode;

/**
 * @brief 输入设备数据结构体
 */
typedef struct
{
    Enum_Key_State W;
    Enum_Key_State S;
    Enum_Key_State A;
    Enum_Key_State D;
    Enum_Key_State Q;
    Enum_Key_State E;
    Enum_Key_State G; // 新增：一键调头按键
    Enum_Key_State Shift;
    Enum_Key_State Ctrl;
    Enum_Key_State B;
    Enum_Key_State V;
    Enum_Key_State C;
    Enum_Key_State X;
    Enum_Key_State Z;
    Enum_Key_State R;
    Enum_Key_State F;
} Struct_Keyboard_Data;

typedef struct
{
    Enum_Key_State Right_Button; // 鼠标右键 (自瞄触发)
    float x;                     // 鼠标x轴移动量，已映射到 [-1, 1]
    float y;                     // 鼠标y轴移动量，已映射到 [-1, 1]
} Struct_Mouse_Data;

typedef struct
{
    Enum_Switch_State left_switch; // 左前拨码开关
    uint8_t is_offline;            // 遥控器是否离线 (1:离线, 0:在线)
} Struct_Remote_Data;

/**
 * @brief 视觉系统反馈数据结构体
 */
typedef struct
{
    uint8_t is_target_recognized; // 是否识别到敌方装甲板/能量机关
    float target_yaw_angle;       // 视觉解算的目标Yaw角度
    float target_pitch_angle;     // 视觉解算的目标Pitch角度
} Struct_Vision_Data;

/**
 * @brief 系统综合状态结构体 (维持全局状态机)
 */
typedef struct
{
    Enum_Main_Control_Mode main_control_mode;    // 整车控制方
    Enum_Power_Mode        power_mode;           // 功率模式
    Enum_Auto_Aim_Mode     auto_aim_mode;        // 自瞄目标
    uint32_t               rune_state_timer;     // 能量机关状态计时器 (ms)

    Enum_Gimbal_Mode       gimbal_mode;          // 云台当前控制模式 (速控/位控)
    uint8_t                gimbal_control_src;   // 云台控制源 (0:操作手, 1:视觉自瞄)
    uint32_t               gimbal_turn_timer;    // 一键调头角度控制计时器 (ms)

    uint8_t                vision_trusted;       // 视觉可信标志位 (1:可信, 0:不可信)
    uint8_t                super_cap_trusted;    // 超级电容可信标志位
    uint8_t                referee_trusted;      // 裁判系统可信标志位
    Enum_Team_Color        team_color;           // 队伍颜色
    Enum_Priority          chassis_priority;     // 底盘属性
    Enum_Priority          shooter_priority;     // 发射机构属性
    uint8_t                operator_level;       // 操作手手动设定等级
} Struct_System_State;

/**
 * @brief 底盘与发射机构目标指令结构体
 */
typedef struct
{
    float            vx;
    float            vy;
    float            omega;
    Enum_Follow_Mode follow_mode;
} Struct_Chassis_Target;

typedef struct
{
    uint8_t is_firing_exceed_threshold;
    float continuous_firing_threshold;
} Struct_Shooter_Target;

/**
 * @brief 云台运动目标指令结构体
 */
typedef struct
{
    float yaw_v_target;          // 速控模式下的Yaw速度目标值
    float pitch_v_target;        // 速控模式下的Pitch速度目标值
    float yaw_angle_increment;   // 位控模式下的Yaw角度增量 (用于操作手位控累加)
    float pitch_angle_increment; // 位控模式下的Pitch角度增量 (用于操作手位控累加)
    float yaw_angle_absolute;    // 位控模式下的绝对角度 (用于视觉/调头直接赋值)
    float pitch_angle_absolute;  // 位控模式下的Pitch绝对角度
    uint8_t trigger_turn_around; // 触发一键调头标志 (底层收到后云台相对底盘加 PI)
} Struct_Gimbal_Target;

void System_State_Init(Struct_System_State* sys_state);
void System_Strategy_Update(const Struct_Remote_Data* remote,
                            const Struct_Keyboard_Data* keyboard,
                            const Struct_Mouse_Data* mouse,
                            const Struct_Vision_Data* vision,
                            Struct_System_State* sys_state,
                            Struct_Chassis_Target* chassis_target,
                            Struct_Shooter_Target* shooter_target,
                            Struct_Gimbal_Target* gimbal_target);

#endif //GIMBAL_ALG_CONTROL_LOGIC_H
