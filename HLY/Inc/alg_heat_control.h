#ifndef GIMBAL_ALG_HEAT_CONTROL_H
#define GIMBAL_ALG_HEAT_CONTROL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 热量控制当前采用的数据来源。 */
typedef enum
{
    Heat_Control_Source_FALLBACK = 0,
    Heat_Control_Source_REFEREE
} Enum_Heat_Control_Source;

/** 裁判系统热量控制参数。 */
typedef struct
{
    float Ammo_Heat;
    float Ceasefire_Margin;
    float Slowdown_Margin;
    uint32_t Referee_Timeout_ms;
} Struct_Heat_Control_Config;

/** 最近一次裁判系统枪口热量数据。 */
typedef struct
{
    uint8_t Trusted;
    uint32_t Age_ms;
    float Now_Heat;
    float Heat_Limit_Max;
    float Heat_CD;
} Struct_Heat_Control_Referee_Data;

/** 裁判系统热量控制算法对象。 */
typedef struct
{
    Struct_Heat_Control_Config Config;
    Struct_Heat_Control_Referee_Data Referee;
    Enum_Heat_Control_Source Source;
    float Now_Heat;
    float Heat_Limit_Max;
    float Heat_CD;
    float Heat_Margin;
    float Target_Frequency;
    float Allowed_Frequency;
    uint8_t Heat_Limited;
    uint8_t Initialized;
} Struct_Heat_Control;

/**
 * @brief 写入视频“热量控制算法”对应的默认参数。
 * @param config 待填写配置，传入 NULL 时直接返回。
 */
void Heat_Control_Default_Config(Struct_Heat_Control_Config *config);

/**
 * @brief 初始化热量控制算法。
 * @param heat_control 算法对象。
 * @param config 用户配置；传入 NULL 时使用默认配置。
 * @return 初始化成功返回 1，参数非法返回 0。
 */
uint8_t Heat_Control_Init(Struct_Heat_Control *heat_control,
                          const Struct_Heat_Control_Config *config);

/**
 * @brief 复位裁判数据和热量控制输出，保留配置。
 * @param heat_control 已初始化算法对象。
 */
void Heat_Control_Reset(Struct_Heat_Control *heat_control);

/**
 * @brief 设置裁判系统链路可信标志。
 * @param heat_control 算法对象。
 * @param trusted 非零表示链路可信，0 表示使用后备热量数据。
 */
void Heat_Control_Set_Referee_Trusted(Struct_Heat_Control *heat_control,
                                      uint8_t trusted);

/**
 * @brief 更新一帧裁判系统枪口热量数据。
 * @param heat_control 算法对象。
 * @param now_heat 当前枪口热量。
 * @param heat_limit_max 枪口热量上限。
 * @param heat_cd 每秒冷却值。
 */
void Heat_Control_Update_Referee_Data(Struct_Heat_Control *heat_control,
                                      float now_heat,
                                      float heat_limit_max,
                                      float heat_cd);

/**
 * @brief 判断裁判系统热量数据当前是否可用。
 * @param heat_control 算法对象。
 * @return 链路可信、数据有效且未超时返回 1，否则返回 0。
 */
uint8_t Heat_Control_Referee_Is_Valid(
    const Struct_Heat_Control *heat_control);

/**
 * @brief 执行一次 1 ms 热量控制计算。
 * @param heat_control 算法对象。
 * @param target_frequency 外部请求弹频，单位发/s。
 * @param fallback_heat 无裁判系统估算的当前热量。
 * @param fallback_heat_limit 无裁判系统使用的热量上限。
 * @param fallback_heat_cd 无裁判系统使用的每秒冷却值。
 * @note 有有效裁判数据时优先使用裁判数据，并取其与估算热量的较大值。
 */
void Heat_Control_TIM_1ms_Update(Struct_Heat_Control *heat_control,
                                float target_frequency,
                                float fallback_heat,
                                float fallback_heat_limit,
                                float fallback_heat_cd);

/**
 * @brief 获取热量限制后的允许弹频。
 * @param heat_control 算法对象。
 * @return 允许弹频，单位发/s；对象无效时返回 0。
 */
float Heat_Control_Get_Allowed_Frequency(
    const Struct_Heat_Control *heat_control);

#ifdef __cplusplus
}
#endif

#endif // GIMBAL_ALG_HEAT_CONTROL_H
