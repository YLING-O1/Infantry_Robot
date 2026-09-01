#include "alg_heat_control.h"

#include <float.h>
#include <stddef.h>

#define HEAT_CONTROL_FLOAT_EPSILON (1.0e-6f)

/**
 * @brief 返回两个浮点数中的较大值。
 * @param a 第一个输入值。
 * @param b 第二个输入值。
 * @return 较大值。
 */
static float Heat_Control_Max(float a, float b)
{
    return (a > b) ? a : b;
}

/**
 * @brief 将浮点数限制到指定闭区间。
 * @param value 待限制数值。
 * @param minimum 最小值。
 * @param maximum 最大值。
 * @return 限幅结果。
 */
static float Heat_Control_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

/**
 * @brief 判断浮点数是否为有限的非负数。
 * @param value 待检查数值。
 * @return 合法返回 1，否则返回 0。
 */
static uint8_t Heat_Control_Is_Finite_Nonnegative(float value)
{
    return (uint8_t)((value == value) && (value >= 0.0f) &&
                     (value <= FLT_MAX));
}

/**
 * @brief 判断浮点数是否为有限的正数。
 * @param value 待检查数值。
 * @return 合法返回 1，否则返回 0。
 */
static uint8_t Heat_Control_Is_Finite_Positive(float value)
{
    return (uint8_t)(Heat_Control_Is_Finite_Nonnegative(value) &&
                     value > 0.0f);
}

/**
 * @brief 对毫秒数据年龄执行饱和加一。
 * @param value 当前年龄。
 * @return 加一结果；到达上限后保持 UINT32_MAX。
 */
static uint32_t Heat_Control_Saturating_Increment(uint32_t value)
{
    return (value < UINT32_MAX) ? value + 1U : UINT32_MAX;
}

/**
 * @brief 检查热量控制配置是否合法。
 * @param config 待检查配置。
 * @return 合法返回 1，否则返回 0。
 */
static uint8_t Heat_Control_Config_Is_Valid(
    const Struct_Heat_Control_Config *config)
{
    if (config == NULL ||
        !Heat_Control_Is_Finite_Positive(config->Ammo_Heat) ||
        !Heat_Control_Is_Finite_Nonnegative(config->Ceasefire_Margin) ||
        !Heat_Control_Is_Finite_Positive(config->Slowdown_Margin) ||
        config->Slowdown_Margin <= config->Ceasefire_Margin)
    {
        return 0U;
    }
    return 1U;
}

/**
 * @brief 根据热量余量计算允许弹频。
 * @param heat_control 算法对象。
 * @return 热量限制后的弹频，单位发/s。
 */
static float Heat_Control_Calculate_Allowed_Frequency(
    const Struct_Heat_Control *heat_control)
{
    float balanced_frequency;
    float interpolation_ratio;

    if (heat_control->Target_Frequency <= HEAT_CONTROL_FLOAT_EPSILON ||
        heat_control->Heat_Margin < heat_control->Config.Ceasefire_Margin)
    {
        return 0.0f;
    }
    if (heat_control->Heat_Margin >= heat_control->Config.Slowdown_Margin)
    {
        return heat_control->Target_Frequency;
    }

    /* 冷却速度 / 单发热量 = 不再继续积热的平衡弹频。 */
    balanced_frequency = heat_control->Heat_CD /
                         heat_control->Config.Ammo_Heat;
    balanced_frequency = Heat_Control_Clamp(
        balanced_frequency, 0.0f, heat_control->Target_Frequency);
    interpolation_ratio =
        (heat_control->Heat_Margin -
         heat_control->Config.Ceasefire_Margin) /
        (heat_control->Config.Slowdown_Margin -
         heat_control->Config.Ceasefire_Margin);
    interpolation_ratio = Heat_Control_Clamp(interpolation_ratio, 0.0f, 1.0f);

    return balanced_frequency +
           (heat_control->Target_Frequency - balanced_frequency) *
               interpolation_ratio;
}

/**
 * @brief 写入热量控制默认参数。
 * @param config 待填写配置。
 */
void Heat_Control_Default_Config(Struct_Heat_Control_Config *config)
{
    if (config == NULL)
    {
        return;
    }

    config->Ammo_Heat = 10.0f;
    config->Ceasefire_Margin = 20.0f;
    config->Slowdown_Margin = 50.0f;
    config->Referee_Timeout_ms = 200U;
}

/**
 * @brief 初始化裁判系统热量控制算法。
 * @param heat_control 算法对象。
 * @param config 用户配置或 NULL。
 * @return 成功返回 1，失败返回 0。
 */
uint8_t Heat_Control_Init(Struct_Heat_Control *heat_control,
                          const Struct_Heat_Control_Config *config)
{
    Struct_Heat_Control_Config default_config;
    const Struct_Heat_Control_Config *selected_config = config;

    if (heat_control == NULL)
    {
        return 0U;
    }
    if (selected_config == NULL)
    {
        Heat_Control_Default_Config(&default_config);
        selected_config = &default_config;
    }
    if (!Heat_Control_Config_Is_Valid(selected_config))
    {
        return 0U;
    }

    heat_control->Config = *selected_config;
    heat_control->Initialized = 1U;
    Heat_Control_Reset(heat_control);
    return 1U;
}

/**
 * @brief 复位热量控制状态。
 * @param heat_control 已初始化算法对象。
 */
void Heat_Control_Reset(Struct_Heat_Control *heat_control)
{
    if (heat_control == NULL || !heat_control->Initialized)
    {
        return;
    }

    heat_control->Referee.Trusted = 0U;
    heat_control->Referee.Age_ms = UINT32_MAX;
    heat_control->Referee.Now_Heat = 0.0f;
    heat_control->Referee.Heat_Limit_Max = 0.0f;
    heat_control->Referee.Heat_CD = 0.0f;
    heat_control->Source = Heat_Control_Source_FALLBACK;
    heat_control->Now_Heat = 0.0f;
    heat_control->Heat_Limit_Max = 0.0f;
    heat_control->Heat_CD = 0.0f;
    heat_control->Heat_Margin = 0.0f;
    heat_control->Target_Frequency = 0.0f;
    heat_control->Allowed_Frequency = 0.0f;
    heat_control->Heat_Limited = 0U;
}

/**
 * @brief 设置裁判系统链路可信标志。
 * @param heat_control 算法对象。
 * @param trusted 非零表示可信。
 */
void Heat_Control_Set_Referee_Trusted(Struct_Heat_Control *heat_control,
                                      uint8_t trusted)
{
    if (heat_control == NULL || !heat_control->Initialized)
    {
        return;
    }
    heat_control->Referee.Trusted = (trusted != 0U) ? 1U : 0U;
}

/**
 * @brief 保存最新裁判系统热量数据并清零数据年龄。
 * @param heat_control 算法对象。
 * @param now_heat 当前枪口热量。
 * @param heat_limit_max 热量上限。
 * @param heat_cd 每秒冷却值。
 */
void Heat_Control_Update_Referee_Data(Struct_Heat_Control *heat_control,
                                      float now_heat,
                                      float heat_limit_max,
                                      float heat_cd)
{
    if (heat_control == NULL || !heat_control->Initialized ||
        !Heat_Control_Is_Finite_Nonnegative(now_heat) ||
        !Heat_Control_Is_Finite_Positive(heat_limit_max) ||
        !Heat_Control_Is_Finite_Nonnegative(heat_cd))
    {
        return;
    }

    heat_control->Referee.Now_Heat = now_heat;
    heat_control->Referee.Heat_Limit_Max = heat_limit_max;
    heat_control->Referee.Heat_CD = heat_cd;
    heat_control->Referee.Age_ms = 0U;
}

/**
 * @brief 判断当前裁判系统热量数据是否有效。
 * @param heat_control 算法对象。
 * @return 有效返回 1，否则返回 0。
 */
uint8_t Heat_Control_Referee_Is_Valid(
    const Struct_Heat_Control *heat_control)
{
    if (heat_control == NULL || !heat_control->Initialized)
    {
        return 0U;
    }
    return (uint8_t)(
        heat_control->Referee.Trusted &&
        heat_control->Referee.Age_ms <=
            heat_control->Config.Referee_Timeout_ms &&
        Heat_Control_Is_Finite_Nonnegative(
            heat_control->Referee.Now_Heat) &&
        Heat_Control_Is_Finite_Positive(
            heat_control->Referee.Heat_Limit_Max) &&
        Heat_Control_Is_Finite_Nonnegative(
            heat_control->Referee.Heat_CD));
}

/**
 * @brief 更新数据源选择并计算热量限制后的允许弹频。
 * @param heat_control 算法对象。
 * @param target_frequency 请求弹频，单位发/s。
 * @param fallback_heat 本地估算热量。
 * @param fallback_heat_limit 后备热量上限。
 * @param fallback_heat_cd 后备每秒冷却值。
 */
void Heat_Control_TIM_1ms_Update(Struct_Heat_Control *heat_control,
                                float target_frequency,
                                float fallback_heat,
                                float fallback_heat_limit,
                                float fallback_heat_cd)
{
    uint8_t referee_valid;

    if (heat_control == NULL || !heat_control->Initialized)
    {
        return;
    }

    if (heat_control->Referee.Age_ms != UINT32_MAX)
    {
        heat_control->Referee.Age_ms = Heat_Control_Saturating_Increment(
            heat_control->Referee.Age_ms);
    }

    heat_control->Target_Frequency =
        Heat_Control_Is_Finite_Nonnegative(target_frequency)
            ? target_frequency
            : 0.0f;

    if (!Heat_Control_Is_Finite_Nonnegative(fallback_heat) ||
        !Heat_Control_Is_Finite_Positive(fallback_heat_limit) ||
        !Heat_Control_Is_Finite_Nonnegative(fallback_heat_cd))
    {
        /* 后备数据损坏时令热量余量为零，安全停火。 */
        fallback_heat = 1.0f;
        fallback_heat_limit = 1.0f;
        fallback_heat_cd = 0.0f;
    }

    referee_valid = Heat_Control_Referee_Is_Valid(heat_control);
    if (referee_valid)
    {
        heat_control->Source = Heat_Control_Source_REFEREE;
        heat_control->Now_Heat = Heat_Control_Max(
            heat_control->Referee.Now_Heat, fallback_heat);
        heat_control->Heat_Limit_Max =
            heat_control->Referee.Heat_Limit_Max;
        heat_control->Heat_CD = heat_control->Referee.Heat_CD;
    }
    else
    {
        heat_control->Source = Heat_Control_Source_FALLBACK;
        heat_control->Now_Heat = fallback_heat;
        heat_control->Heat_Limit_Max = fallback_heat_limit;
        heat_control->Heat_CD = fallback_heat_cd;
    }

    heat_control->Heat_Margin =
        heat_control->Heat_Limit_Max - heat_control->Now_Heat;
    heat_control->Allowed_Frequency =
        Heat_Control_Calculate_Allowed_Frequency(heat_control);
    heat_control->Heat_Limited = (uint8_t)(
        heat_control->Allowed_Frequency + HEAT_CONTROL_FLOAT_EPSILON <
        heat_control->Target_Frequency);
}

/**
 * @brief 获取热量限制后的允许弹频。
 * @param heat_control 算法对象。
 * @return 允许弹频，单位发/s。
 */
float Heat_Control_Get_Allowed_Frequency(
    const Struct_Heat_Control *heat_control)
{
    return (heat_control != NULL && heat_control->Initialized)
               ? heat_control->Allowed_Frequency
               : 0.0f;
}
