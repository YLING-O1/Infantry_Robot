#include "alg_heat_control_no_referee_system.h"

#include <float.h>
#include <stddef.h>

/**
 * @brief 计算浮点数绝对值。
 * @param value 输入值。
 * @return 输入值的非负绝对值。
 */
static float Heat_Control_No_Referee_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

/**
 * @brief 返回两个浮点数中的较大值。
 * @param a 第一个输入值。
 * @param b 第二个输入值。
 * @return 较大值。
 */
static float Heat_Control_No_Referee_Max(float a, float b)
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
static float Heat_Control_No_Referee_Clamp(float value,
                                           float minimum,
                                           float maximum)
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
static uint8_t Heat_Control_No_Referee_Is_Finite_Nonnegative(float value)
{
    return (uint8_t)((value == value) && (value >= 0.0f) &&
                     (value <= FLT_MAX));
}

/**
 * @brief 判断浮点数是否为有限的正数。
 * @param value 待检查数值。
 * @return 合法返回 1，否则返回 0。
 */
static uint8_t Heat_Control_No_Referee_Is_Finite_Positive(float value)
{
    return (uint8_t)(
        Heat_Control_No_Referee_Is_Finite_Nonnegative(value) &&
        value > 0.0f);
}

/**
 * @brief 对 32 位无符号计数器执行饱和加一。
 * @param value 当前计数值。
 * @return 加一结果；达到上限后保持 UINT32_MAX。
 */
static uint32_t Heat_Control_No_Referee_Saturating_Increment(uint32_t value)
{
    return (value < UINT32_MAX) ? value + 1U : UINT32_MAX;
}

/**
 * @brief 检查无裁判热量估算配置是否合法。
 * @param config 待检查配置。
 * @return 合法返回 1，否则返回 0。
 */
static uint8_t Heat_Control_No_Referee_Config_Is_Valid(
    const Struct_Heat_Control_No_Referee_Config *config)
{
    if (config == NULL ||
        !Heat_Control_No_Referee_Is_Finite_Positive(config->Ammo_Heat) ||
        !Heat_Control_No_Referee_Is_Finite_Positive(
            config->Heat_Limit_Max) ||
        !Heat_Control_No_Referee_Is_Finite_Nonnegative(config->Heat_CD) ||
        !Heat_Control_No_Referee_Is_Finite_Nonnegative(
            config->Friction_Ready_Omega) ||
        !Heat_Control_No_Referee_Is_Finite_Positive(
            config->Shot_Current_High) ||
        !Heat_Control_No_Referee_Is_Finite_Nonnegative(
            config->Shot_Current_Low) ||
        config->Shot_Current_Low >= config->Shot_Current_High ||
        config->Shot_Confirm_Time_ms == 0U)
    {
        return 0U;
    }
    return 1U;
}

/**
 * @brief 判断两个摩擦轮是否都达到发弹检测速度。
 * @param estimator 算法对象。
 * @param left_omega 左摩擦轮角速度。
 * @param right_omega 右摩擦轮角速度。
 * @param friction_enabled 摩擦轮使能标志。
 * @return 满足检测条件返回 1，否则返回 0。
 */
static uint8_t Heat_Control_No_Referee_Friction_Is_Ready(
    const Struct_Heat_Control_No_Referee *estimator,
    float left_omega,
    float right_omega,
    uint8_t friction_enabled)
{
    return (uint8_t)(
        friction_enabled &&
        Heat_Control_No_Referee_Abs(left_omega) >=
            estimator->Config.Friction_Ready_Omega &&
        Heat_Control_No_Referee_Abs(right_omega) >=
            estimator->Config.Friction_Ready_Omega);
}

/**
 * @brief 写入无裁判系统热量估算默认参数。
 * @param config 待填写配置。
 */
void Heat_Control_No_Referee_Default_Config(
    Struct_Heat_Control_No_Referee_Config *config)
{
    if (config == NULL)
    {
        return;
    }

    config->Ammo_Heat = 10.0f;
    config->Heat_Limit_Max = 200.0f;
    config->Heat_CD = 40.0f;
    config->Friction_Ready_Omega = 695.0f;
    config->Shot_Current_High = 2200.0f;
    config->Shot_Current_Low = 1800.0f;
    config->Shot_Confirm_Time_ms = 20U;
    config->Shot_Rearm_Time_ms = 10U;
}

/**
 * @brief 初始化无裁判系统热量估算器。
 * @param estimator 算法对象。
 * @param config 用户配置或 NULL。
 * @return 成功返回 1，失败返回 0。
 */
uint8_t Heat_Control_No_Referee_Init(
    Struct_Heat_Control_No_Referee *estimator,
    const Struct_Heat_Control_No_Referee_Config *config)
{
    Struct_Heat_Control_No_Referee_Config default_config;
    const Struct_Heat_Control_No_Referee_Config *selected_config = config;

    if (estimator == NULL)
    {
        return 0U;
    }
    if (selected_config == NULL)
    {
        Heat_Control_No_Referee_Default_Config(&default_config);
        selected_config = &default_config;
    }
    if (!Heat_Control_No_Referee_Config_Is_Valid(selected_config))
    {
        return 0U;
    }

    estimator->Config = *selected_config;
    estimator->Initialized = 1U;
    Heat_Control_No_Referee_Reset(estimator);
    return 1U;
}

/**
 * @brief 复位无裁判系统发弹检测状态与估算热量。
 * @param estimator 已初始化算法对象。
 */
void Heat_Control_No_Referee_Reset(
    Struct_Heat_Control_No_Referee *estimator)
{
    if (estimator == NULL || !estimator->Initialized)
    {
        return;
    }

    estimator->Status = Heat_Control_No_Referee_FRICTION_STOPPED;
    estimator->Timer_ms = 0U;
    estimator->Estimated_Shot_Count = 0U;
    estimator->Estimated_Heat = 0.0f;
    estimator->Shot_Detected_Pulse = 0U;
}

/**
 * @brief 手动写入本地估算热量。
 * @param estimator 算法对象。
 * @param estimated_heat 新估算热量。
 */
void Heat_Control_No_Referee_Set_Estimated_Heat(
    Struct_Heat_Control_No_Referee *estimator,
    float estimated_heat)
{
    if (estimator == NULL || !estimator->Initialized ||
        !Heat_Control_No_Referee_Is_Finite_Nonnegative(estimated_heat))
    {
        return;
    }

    estimator->Estimated_Heat = Heat_Control_No_Referee_Clamp(
        estimated_heat, 0.0f, estimator->Config.Heat_Limit_Max);
}

/**
 * @brief 更新冷却计算和摩擦轮电流发弹检测状态机。
 * @param estimator 算法对象。
 * @param left_omega 左摩擦轮角速度。
 * @param right_omega 右摩擦轮角速度。
 * @param left_current 左摩擦轮原始转矩电流。
 * @param right_current 右摩擦轮原始转矩电流。
 * @param friction_enabled 摩擦轮使能标志。
 * @param cooling_rate 当前每秒冷却值。
 */
void Heat_Control_No_Referee_TIM_1ms_Update(
    Struct_Heat_Control_No_Referee *estimator,
    float left_omega,
    float right_omega,
    float left_current,
    float right_current,
    uint8_t friction_enabled,
    float cooling_rate)
{
    float friction_load;

    if (estimator == NULL || !estimator->Initialized)
    {
        return;
    }

    if (!Heat_Control_No_Referee_Is_Finite_Nonnegative(cooling_rate))
    {
        cooling_rate = estimator->Config.Heat_CD;
    }
    estimator->Estimated_Heat = Heat_Control_No_Referee_Max(
        estimator->Estimated_Heat - cooling_rate / 1000.0f, 0.0f);
    estimator->Shot_Detected_Pulse = 0U;

    if (!Heat_Control_No_Referee_Friction_Is_Ready(
            estimator, left_omega, right_omega, friction_enabled))
    {
        estimator->Status = Heat_Control_No_Referee_FRICTION_STOPPED;
        estimator->Timer_ms = 0U;
        return;
    }

    friction_load = Heat_Control_No_Referee_Max(
        Heat_Control_No_Referee_Abs(left_current),
        Heat_Control_No_Referee_Abs(right_current));

    switch (estimator->Status)
    {
        case Heat_Control_No_Referee_FRICTION_STOPPED:
            estimator->Status = Heat_Control_No_Referee_READY;
            estimator->Timer_ms = 0U;
            break;

        case Heat_Control_No_Referee_READY:
            if (friction_load >= estimator->Config.Shot_Current_High)
            {
                estimator->Status = Heat_Control_No_Referee_SHOOT_SUSPECT;
                estimator->Timer_ms = 0U;
            }
            break;

        case Heat_Control_No_Referee_SHOOT_SUSPECT:
            if (friction_load <= estimator->Config.Shot_Current_Low)
            {
                estimator->Status = Heat_Control_No_Referee_READY;
                estimator->Timer_ms = 0U;
            }
            else
            {
                estimator->Timer_ms =
                    Heat_Control_No_Referee_Saturating_Increment(
                        estimator->Timer_ms);
                if (estimator->Timer_ms >=
                    estimator->Config.Shot_Confirm_Time_ms)
                {
                    estimator->Estimated_Heat += estimator->Config.Ammo_Heat;
                    estimator->Estimated_Shot_Count =
                        Heat_Control_No_Referee_Saturating_Increment(
                            estimator->Estimated_Shot_Count);
                    estimator->Shot_Detected_Pulse = 1U;
                    estimator->Status =
                        Heat_Control_No_Referee_WAIT_RELEASE;
                    estimator->Timer_ms = 0U;
                }
            }
            break;

        case Heat_Control_No_Referee_WAIT_RELEASE:
            estimator->Timer_ms =
                Heat_Control_No_Referee_Saturating_Increment(
                    estimator->Timer_ms);
            if (friction_load <= estimator->Config.Shot_Current_Low &&
                estimator->Timer_ms >=
                    estimator->Config.Shot_Rearm_Time_ms)
            {
                estimator->Status = Heat_Control_No_Referee_READY;
                estimator->Timer_ms = 0U;
            }
            break;

        default:
            estimator->Status = Heat_Control_No_Referee_FRICTION_STOPPED;
            estimator->Timer_ms = 0U;
            break;
    }
}

/**
 * @brief 获取当前本地估算热量。
 * @param estimator 算法对象。
 * @return 当前估算热量。
 */
float Heat_Control_No_Referee_Get_Estimated_Heat(
    const Struct_Heat_Control_No_Referee *estimator)
{
    return (estimator != NULL && estimator->Initialized)
               ? estimator->Estimated_Heat
               : 0.0f;
}
