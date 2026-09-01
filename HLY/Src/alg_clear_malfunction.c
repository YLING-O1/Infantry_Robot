#include "alg_clear_malfunction.h"

#include <float.h>
#include <stddef.h>

/**
 * @brief 计算浮点数绝对值。
 * @param value 输入值。
 * @return 输入值的非负绝对值。
 */
static float Clear_Malfunction_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

/**
 * @brief 判断浮点数是否为有限的非负数。
 * @param value 待检查数值。
 * @return 合法返回 1，否则返回 0。
 */
static uint8_t Clear_Malfunction_Is_Finite_Nonnegative(float value)
{
    return (uint8_t)((value == value) && (value >= 0.0f) &&
                     (value <= FLT_MAX));
}

/**
 * @brief 对 32 位无符号计数器执行饱和加一。
 * @param value 当前计数值。
 * @return 加一后的值；达到上限后保持 UINT32_MAX。
 */
static uint32_t Clear_Malfunction_Saturating_Increment(uint32_t value)
{
    return (value < UINT32_MAX) ? value + 1U : UINT32_MAX;
}

/**
 * @brief 检查卡弹处理配置是否合法。
 * @param config 待检查配置。
 * @return 合法返回 1，否则返回 0。
 */
static uint8_t Clear_Malfunction_Config_Is_Valid(
    const Struct_Clear_Malfunction_Config *config)
{
    if (config == NULL ||
        !Clear_Malfunction_Is_Finite_Nonnegative(config->Current_Low) ||
        !Clear_Malfunction_Is_Finite_Nonnegative(config->Current_High) ||
        config->Current_High <= config->Current_Low ||
        config->Confirm_Time_ms == 0U || config->Reverse_Time_ms == 0U ||
        !Clear_Malfunction_Is_Finite_Nonnegative(config->Reverse_Angle) ||
        config->Reverse_Angle <= 0.0f)
    {
        return 0U;
    }
    return 1U;
}

/**
 * @brief 写入卡弹处理算法默认参数。
 * @param config 待填写配置。
 */
void Clear_Malfunction_Default_Config(Struct_Clear_Malfunction_Config *config)
{
    if (config == NULL)
    {
        return;
    }

    config->Current_High = 9000.0f;
    config->Current_Low = 8000.0f;
    config->Confirm_Time_ms = 500U;
    config->Reverse_Time_ms = 300U;
    config->Reverse_Angle = 3.14159265358979323846f / 12.0f;
}

/**
 * @brief 初始化卡弹处理算法。
 * @param clear_malfunction 算法对象。
 * @param config 用户配置或 NULL。
 * @return 成功返回 1，失败返回 0。
 */
uint8_t Clear_Malfunction_Init(
    Struct_Clear_Malfunction *clear_malfunction,
    const Struct_Clear_Malfunction_Config *config)
{
    Struct_Clear_Malfunction_Config default_config;
    const Struct_Clear_Malfunction_Config *selected_config = config;

    if (clear_malfunction == NULL)
    {
        return 0U;
    }
    if (selected_config == NULL)
    {
        Clear_Malfunction_Default_Config(&default_config);
        selected_config = &default_config;
    }
    if (!Clear_Malfunction_Config_Is_Valid(selected_config))
    {
        return 0U;
    }

    clear_malfunction->Config = *selected_config;
    clear_malfunction->Initialized = 1U;
    Clear_Malfunction_Reset(clear_malfunction);
    return 1U;
}

/**
 * @brief 复位卡弹处理状态机。
 * @param clear_malfunction 已初始化算法对象。
 */
void Clear_Malfunction_Reset(Struct_Clear_Malfunction *clear_malfunction)
{
    if (clear_malfunction == NULL || !clear_malfunction->Initialized)
    {
        return;
    }

    clear_malfunction->Status = Clear_Malfunction_NORMAL;
    clear_malfunction->Timer_ms = 0U;
    clear_malfunction->Event_Count = 0U;
    clear_malfunction->Reverse_Target_Angle = 0.0f;
}

/**
 * @brief 更新卡弹检测与反转解卡状态机。
 * @param clear_malfunction 算法对象。
 * @param driver_current 当前原始转矩电流。
 * @param driver_angle 当前拨弹盘累计角度，单位 rad。
 * @param driver_advancing 是否正在正向供弹。
 * @param enabled 是否启用算法。
 */
void Clear_Malfunction_TIM_1ms_Update(
    Struct_Clear_Malfunction *clear_malfunction,
    float driver_current,
    float driver_angle,
    uint8_t driver_advancing,
    uint8_t enabled)
{
    const float driver_load = Clear_Malfunction_Abs(driver_current);

    if (clear_malfunction == NULL || !clear_malfunction->Initialized)
    {
        return;
    }
    if (!enabled)
    {
        clear_malfunction->Status = Clear_Malfunction_NORMAL;
        clear_malfunction->Timer_ms = 0U;
        return;
    }

    switch (clear_malfunction->Status)
    {
        case Clear_Malfunction_NORMAL:
            if (driver_advancing &&
                driver_load >= clear_malfunction->Config.Current_High)
            {
                clear_malfunction->Status = Clear_Malfunction_SUSPECT;
                clear_malfunction->Timer_ms = 0U;
            }
            break;

        case Clear_Malfunction_SUSPECT:
            if (!driver_advancing ||
                driver_load <= clear_malfunction->Config.Current_Low)
            {
                clear_malfunction->Status = Clear_Malfunction_NORMAL;
                clear_malfunction->Timer_ms = 0U;
            }
            else
            {
                clear_malfunction->Timer_ms =
                    Clear_Malfunction_Saturating_Increment(
                        clear_malfunction->Timer_ms);
                if (clear_malfunction->Timer_ms >=
                    clear_malfunction->Config.Confirm_Time_ms)
                {
                    clear_malfunction->Reverse_Target_Angle =
                        driver_angle - clear_malfunction->Config.Reverse_Angle;
                    clear_malfunction->Event_Count =
                        Clear_Malfunction_Saturating_Increment(
                            clear_malfunction->Event_Count);
                    clear_malfunction->Status = Clear_Malfunction_CONFIRMED;
                    clear_malfunction->Timer_ms = 0U;
                }
            }
            break;

        case Clear_Malfunction_CONFIRMED:
            clear_malfunction->Status = Clear_Malfunction_PROCESSING;
            clear_malfunction->Timer_ms = 0U;
            break;

        case Clear_Malfunction_PROCESSING:
            clear_malfunction->Timer_ms =
                Clear_Malfunction_Saturating_Increment(
                    clear_malfunction->Timer_ms);
            if (clear_malfunction->Timer_ms >=
                clear_malfunction->Config.Reverse_Time_ms)
            {
                clear_malfunction->Status = Clear_Malfunction_NORMAL;
                clear_malfunction->Timer_ms = 0U;
            }
            break;

        default:
            clear_malfunction->Status = Clear_Malfunction_NORMAL;
            clear_malfunction->Timer_ms = 0U;
            break;
    }
}

/**
 * @brief 判断当前是否处于反转解卡阶段。
 * @param clear_malfunction 算法对象。
 * @return 需要反转返回 1，否则返回 0。
 */
uint8_t Clear_Malfunction_Should_Reverse(
    const Struct_Clear_Malfunction *clear_malfunction)
{
    if (clear_malfunction == NULL || !clear_malfunction->Initialized)
    {
        return 0U;
    }
    return (uint8_t)(
        clear_malfunction->Status == Clear_Malfunction_CONFIRMED ||
        clear_malfunction->Status == Clear_Malfunction_PROCESSING);
}

/**
 * @brief 获取反转解卡目标角度。
 * @param clear_malfunction 算法对象。
 * @return 目标角度，单位 rad。
 */
float Clear_Malfunction_Get_Reverse_Target_Angle(
    const Struct_Clear_Malfunction *clear_malfunction)
{
    return (clear_malfunction != NULL && clear_malfunction->Initialized)
               ? clear_malfunction->Reverse_Target_Angle
               : 0.0f;
}
