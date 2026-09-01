#ifndef GIMBAL_ALG_HEAT_CONTROL_NO_REFEREE_SYSTEM_H
#define GIMBAL_ALG_HEAT_CONTROL_NO_REFEREE_SYSTEM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 利用摩擦轮电流检测发弹的状态。 */
typedef enum
{
    Heat_Control_No_Referee_FRICTION_STOPPED = 0,
    Heat_Control_No_Referee_READY,
    Heat_Control_No_Referee_SHOOT_SUSPECT,
    Heat_Control_No_Referee_WAIT_RELEASE
} Enum_Heat_Control_No_Referee_Status;

/**
 * @brief 无裁判系统热量检测参数。
 * @note Shot_Current_* 使用 C620 反馈帧中的原始转矩电流值，不是 N*m。
 */
typedef struct
{
    float Ammo_Heat;
    float Heat_Limit_Max;
    float Heat_CD;
    float Friction_Ready_Omega;
    float Shot_Current_High;
    float Shot_Current_Low;
    uint32_t Shot_Confirm_Time_ms;
    uint32_t Shot_Rearm_Time_ms;
} Struct_Heat_Control_No_Referee_Config;

/** 无裁判系统热量估算算法对象。 */
typedef struct
{
    Struct_Heat_Control_No_Referee_Config Config;
    Enum_Heat_Control_No_Referee_Status Status;
    uint32_t Timer_ms;
    uint32_t Estimated_Shot_Count;
    float Estimated_Heat;
    uint8_t Shot_Detected_Pulse;
    uint8_t Initialized;
} Struct_Heat_Control_No_Referee;

/**
 * @brief 写入视频“无裁判系统的热量检测算法”对应的默认参数。
 * @param config 待填写配置，传入 NULL 时直接返回。
 */
void Heat_Control_No_Referee_Default_Config(
    Struct_Heat_Control_No_Referee_Config *config);

/**
 * @brief 初始化无裁判系统热量估算器。
 * @param estimator 算法对象。
 * @param config 用户配置；传入 NULL 时使用默认配置。
 * @return 初始化成功返回 1，参数非法返回 0。
 */
uint8_t Heat_Control_No_Referee_Init(
    Struct_Heat_Control_No_Referee *estimator,
    const Struct_Heat_Control_No_Referee_Config *config);

/**
 * @brief 清空发弹检测状态和估算热量，保留配置。
 * @param estimator 已初始化算法对象。
 */
void Heat_Control_No_Referee_Reset(
    Struct_Heat_Control_No_Referee *estimator);

/**
 * @brief 手动校准本地估算热量。
 * @param estimator 算法对象。
 * @param estimated_heat 新的估算热量。
 */
void Heat_Control_No_Referee_Set_Estimated_Heat(
    Struct_Heat_Control_No_Referee *estimator,
    float estimated_heat);

/**
 * @brief 执行一次 1 ms 冷却计算和摩擦轮发弹检测。
 * @param estimator 算法对象。
 * @param left_omega 左摩擦轮当前输出轴角速度，单位 rad/s。
 * @param right_omega 右摩擦轮当前输出轴角速度，单位 rad/s。
 * @param left_current 左 M3508/C620 原始转矩电流反馈。
 * @param right_current 右 M3508/C620 原始转矩电流反馈。
 * @param friction_enabled 非零表示摩擦轮已使能。
 * @param cooling_rate 当前采用的每秒冷却值；非法时使用配置后备值。
 */
void Heat_Control_No_Referee_TIM_1ms_Update(
    Struct_Heat_Control_No_Referee *estimator,
    float left_omega,
    float right_omega,
    float left_current,
    float right_current,
    uint8_t friction_enabled,
    float cooling_rate);

/**
 * @brief 获取本地估算热量。
 * @param estimator 算法对象。
 * @return 估算热量；对象无效时返回 0。
 */
float Heat_Control_No_Referee_Get_Estimated_Heat(
    const Struct_Heat_Control_No_Referee *estimator);

#ifdef __cplusplus
}
#endif

#endif // GIMBAL_ALG_HEAT_CONTROL_NO_REFEREE_SYSTEM_H
