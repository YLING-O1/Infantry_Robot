#ifndef GIMBAL_ALG_LAUNCHING_MECHANISM_H
#define GIMBAL_ALG_LAUNCHING_MECHANISM_H

#include <stdint.h>

#include "alg_clear_malfunction.h"
#include "alg_heat_control.h"
#include "alg_heat_control_no_referee_system.h"
#include "drv_math.h"
#include "dvc_DJI_M2006.h"
#include "dvc_DJI_M3508.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 发射机构控制模式。
 * @note SINGLE 是边沿触发；持续写入 SINGLE 不会在每个 1 ms 周期重复发射。
 */
typedef enum
{
    Launching_Control_DISABLE = 0,
    Launching_Control_CEASEFIRE,
    Launching_Control_SINGLE,
    Launching_Control_CONTINUOUS
} Enum_Launching_Control_Type;

/** 兼容原发射机构接口的卡弹状态别名。 */
typedef Enum_Clear_Malfunction_Status Enum_Launching_Jam_Status;
#define Launching_Jam_NORMAL Clear_Malfunction_NORMAL
#define Launching_Jam_SUSPECT Clear_Malfunction_SUSPECT
#define Launching_Jam_CONFIRMED Clear_Malfunction_CONFIRMED
#define Launching_Jam_PROCESSING Clear_Malfunction_PROCESSING

/** 兼容原发射机构接口的无裁判发弹检测状态别名。 */
typedef Enum_Heat_Control_No_Referee_Status Enum_Launching_Heat_Detect_Status;
#define Launching_Heat_Detect_FRICTION_STOPPED \
    Heat_Control_No_Referee_FRICTION_STOPPED
#define Launching_Heat_Detect_READY Heat_Control_No_Referee_READY
#define Launching_Heat_Detect_SHOOT_SUSPECT \
    Heat_Control_No_Referee_SHOOT_SUSPECT
#define Launching_Heat_Detect_WAIT_RELEASE \
    Heat_Control_No_Referee_WAIT_RELEASE

/** 当前用于热量控制的数据来源。 */
typedef enum
{
    Launching_Heat_Source_ESTIMATOR = 0,
    Launching_Heat_Source_REFEREE
} Enum_Launching_Heat_Source;

/**
 * @brief 发射机构可调参数。
 *
 * Driver/Friction_Current_* 阈值对应 DJI 电调反馈帧中的原始转矩电流值，
 * 即 dvc_DJI_M2006/M3508 中的 Now_Torque，而不是换算后的 N*m。
 */
typedef struct
{
    /* 机械和弹丸参数 */
    float Ammo_Num_Per_Round;
    float Ammo_Heat;

    /* 热量控制参数 */
    float Heat_Ceasefire_Margin;
    float Heat_Slowdown_Margin;
    float Single_Fire_Required_Margin;
    float Fallback_Heat_Limit;
    float Fallback_Heat_CD;
    uint32_t Referee_Timeout_ms;

    /* M2006/C610 拨弹盘卡弹参数 */
    float Driver_Jam_Current_High;
    float Driver_Jam_Current_Low;
    uint32_t Driver_Jam_Confirm_ms;
    uint32_t Driver_Jam_Reverse_ms;
    float Driver_Jam_Reverse_Angle;
    float Driver_Angle_Tolerance;

    /* M3508/C620 摩擦轮发弹检测参数 */
    float Friction_Ready_Omega;
    float Friction_Shot_Current_High;
    float Friction_Shot_Current_Low;
    uint32_t Friction_Shot_Confirm_ms;
    uint32_t Friction_Shot_Rearm_ms;

    /* 左右摩擦轮安装方向，通常一个为 +1、另一个为 -1。 */
    float Friction_Left_Direction;
    float Friction_Right_Direction;
} Struct_Launching_Config;

/** 兼容原发射机构接口的裁判系统热量数据别名。 */
typedef Struct_Heat_Control_Referee_Data Struct_Launching_Referee_Data;

/**
 * @brief 发射机构算法对象。
 * @attention 三个电机对象及其 PID 必须先通过各自的 DJI_Mxxxx_Init()、
 * PID_Init() 完成初始化；本模块不会替你写死实车 PID 参数。
 */
typedef struct
{
    Struct_RM_Motor_M2006 *Motor_Driver;
    Struct_RM_Motor_M3508 *Motor_Friction_Left;
    Struct_RM_Motor_M3508 *Motor_Friction_Right;

    Struct_Launching_Config Config;
    Struct_Launching_Referee_Data Referee;

    /* 三个视频对应的独立算法模块。 */
    Struct_Clear_Malfunction Clear_Malfunction;
    Struct_Heat_Control Referee_Heat_Control;
    Struct_Heat_Control_No_Referee No_Referee_Heat_Estimator;

    Enum_Launching_Control_Type Requested_Control_Type;
    Enum_Launching_Control_Type Last_Requested_Control_Type;
    Enum_Launching_Jam_Status Jam_Status;
    Enum_Launching_Heat_Detect_Status Heat_Detect_Status;
    Enum_Launching_Heat_Source Heat_Source;

    uint32_t Jam_Timer_ms;
    uint32_t Heat_Detect_Timer_ms;
    uint32_t Jam_Event_Count;
    uint32_t Estimated_Shot_Count;

    float Target_Ammo_Shoot_Frequency;
    float Now_Ammo_Shoot_Frequency;
    float Friction_Omega;

    float Estimated_Heat;
    float Now_Heat;
    float Heat_Limit_Max;
    float Heat_CD;
    float Heat_Margin;

    float Driver_Hold_Angle;
    float Driver_Jam_Reverse_Target_Angle;

    uint8_t Driver_Hold_Valid;
    uint8_t Single_Motion_Active;
    uint8_t Single_Fire_Accepted_Pulse;
    uint8_t Shot_Detected_Pulse;
    uint8_t Heat_Limited;
    uint8_t Initialized;
} Struct_Launching_Mechanism;

/**
 * @brief 写入参考视频对应的一组默认参数。
 * @param config 待填写的配置结构体，传入 NULL 时函数直接返回。
 * @note 默认阈值只用于提供安全的初始值，装车前仍需根据机构实测波形标定。
 */
void Launching_Mechanism_Default_Config(Struct_Launching_Config *config);

/**
 * @brief 绑定已经初始化好的 M2006 和两个 M3508 电机对象并初始化算法。
 * @param config 传 NULL 时使用 Launching_Mechanism_Default_Config()。
 * @return 1 成功，0 参数非法。
 */
uint8_t Launching_Mechanism_Init(Struct_Launching_Mechanism *launching,
                                 Struct_RM_Motor_M2006 *driver,
                                 Struct_RM_Motor_M3508 *friction_left,
                                 Struct_RM_Motor_M3508 *friction_right,
                                 const Struct_Launching_Config *config);

/**
 * @brief 清空状态机与本地热量估计，同时保留电机绑定和配置。
 * @param launching 已经初始化的发射机构对象。
 * @note 复位后处于 DISABLE 状态，必须重新设置摩擦轮转速和发射模式。
 */
void Launching_Mechanism_Reset(Struct_Launching_Mechanism *launching);

/**
 * @brief 设置发射控制模式。
 * @param launching 发射机构对象。
 * @param control_type 禁用、停火、单发或连发。
 * @note SINGLE 为边沿触发；下一次单发前需要先切换到其他模式。
 */
void Launching_Mechanism_Set_Control_Type(Struct_Launching_Mechanism *launching,
                                          Enum_Launching_Control_Type control_type);

/**
 * @brief 设置期望发射频率。
 * @param launching 发射机构对象。
 * @param frequency_hz 目标弹频，单位为发/s；负值或非法值会被置零。
 */
void Launching_Mechanism_Set_Target_Ammo_Shoot_Frequency(Struct_Launching_Mechanism *launching,
                                                         float frequency_hz);

/**
 * @brief 设置两个摩擦轮输出轴的目标角速度幅值。
 * @param launching 发射机构对象。
 * @param omega 角速度幅值，单位 rad/s；左右方向由配置项决定。
 */
void Launching_Mechanism_Set_Friction_Omega(Struct_Launching_Mechanism *launching,
                                            float omega);

/**
 * @brief 设置裁判系统数据链路是否可信。
 * @param launching 发射机构对象。
 * @param trusted 非零表示允许使用尚未超时的裁判系统热量数据。
 */
void Launching_Mechanism_Set_Referee_Trusted(Struct_Launching_Mechanism *launching,
                                             uint8_t trusted);

/**
 * @brief 更新裁判系统提供的枪口热量数据。
 * @param launching 发射机构对象。
 * @param now_heat 当前枪口热量。
 * @param heat_limit_max 枪口热量上限。
 * @param heat_cd 枪口每秒冷却值。
 * @note 每收到一帧有效数据时调用，本函数会把数据年龄 Age_ms 清零。
 */
void Launching_Mechanism_Update_Referee_Data(Struct_Launching_Mechanism *launching,
                                             float now_heat,
                                             float heat_limit_max,
                                             float heat_cd);

/**
 * @brief 手动设置无裁判系统模式下的本地热量估计值。
 * @param launching 发射机构对象。
 * @param estimated_heat 要写入的估计热量，函数会限制到合法范围。
 * @note 中途重启且没有裁判数据时，建议灌入已知值或偏保守的热量值。
 */
void Launching_Mechanism_Set_Estimated_Heat(Struct_Launching_Mechanism *launching,
                                            float estimated_heat);

/**
 * @brief 发射机构 1 ms 周期控制回调。
 * @param launching 发射机构对象。
 * @note 更新发弹检测、热量限制、单发、卡弹状态机，并计算三个电机 PID。
 */
void Launching_Mechanism_TIM_1ms_Calculate_PeriodElapsedCallback(
    Struct_Launching_Mechanism *launching);

/**
 * @brief 发射机构 100 ms 在线检测回调。
 * @param launching 发射机构对象。
 * @note 内部依次调用 M2006 和两个 M3508 的 Alive 回调。
 */
void Launching_Mechanism_TIM_100ms_Alive_PeriodElapsedCallback(
    Struct_Launching_Mechanism *launching);

/**
 * @brief 获取热量控制当前采用的枪口热量。
 * @param launching 发射机构对象。
 * @return 当前热量；对象无效时返回 0。
 */
float Launching_Mechanism_Get_Now_Heat(const Struct_Launching_Mechanism *launching);

/**
 * @brief 获取热量限制后的实际目标弹频。
 * @param launching 发射机构对象。
 * @return 当前允许弹频，单位为发/s；对象无效时返回 0。
 */
float Launching_Mechanism_Get_Now_Ammo_Shoot_Frequency(
    const Struct_Launching_Mechanism *launching);

/**
 * @brief 获取拨弹盘卡弹处理状态。
 * @param launching 发射机构对象。
 * @return 当前卡弹状态；对象无效时返回 Launching_Jam_NORMAL。
 */
Enum_Launching_Jam_Status Launching_Mechanism_Get_Jam_Status(
    const Struct_Launching_Mechanism *launching);

#ifdef __cplusplus
}
#endif

#endif //GIMBAL_ALG_LAUNCHING_MECHANISM_H
