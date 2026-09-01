#ifndef GIMBAL_ALG_CLEAR_MALFUNCTION_H
#define GIMBAL_ALG_CLEAR_MALFUNCTION_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 拨弹盘卡弹处理状态。 */
typedef enum
{
    Clear_Malfunction_NORMAL = 0,
    Clear_Malfunction_SUSPECT,
    Clear_Malfunction_CONFIRMED,
    Clear_Malfunction_PROCESSING
} Enum_Clear_Malfunction_Status;

/**
 * @brief 卡弹检测与反转解卡参数。
 * @note Current_* 使用 C610 反馈帧中的原始转矩电流值，不是 N*m。
 */
typedef struct
{
    float Current_High;
    float Current_Low;
    uint32_t Confirm_Time_ms;
    uint32_t Reverse_Time_ms;
    float Reverse_Angle;
} Struct_Clear_Malfunction_Config;

/** 卡弹处理算法对象。 */
typedef struct
{
    Struct_Clear_Malfunction_Config Config;
    Enum_Clear_Malfunction_Status Status;
    uint32_t Timer_ms;
    uint32_t Event_Count;
    float Reverse_Target_Angle;
    uint8_t Initialized;
} Struct_Clear_Malfunction;

/**
 * @brief 写入视频“卡弹处理算法”对应的默认参数。
 * @param config 待填写的配置，传入 NULL 时直接返回。
 */
void Clear_Malfunction_Default_Config(Struct_Clear_Malfunction_Config *config);

/**
 * @brief 初始化卡弹处理算法。
 * @param clear_malfunction 算法对象。
 * @param config 用户配置；传入 NULL 时使用默认配置。
 * @return 初始化成功返回 1，参数非法返回 0。
 */
uint8_t Clear_Malfunction_Init(
    Struct_Clear_Malfunction *clear_malfunction,
    const Struct_Clear_Malfunction_Config *config);

/**
 * @brief 清空卡弹状态与计时器，保留配置。
 * @param clear_malfunction 已初始化的算法对象。
 */
void Clear_Malfunction_Reset(Struct_Clear_Malfunction *clear_malfunction);

/**
 * @brief 执行一次 1 ms 卡弹检测与解卡状态机。
 * @param clear_malfunction 算法对象。
 * @param driver_current M2006/C610 当前原始转矩电流反馈。
 * @param driver_angle M2006 拨弹盘当前累计角度，单位 rad。
 * @param driver_advancing 非零表示拨弹盘当前正在正向供弹。
 * @param enabled 非零表示允许进行卡弹检测；为零时复位状态机。
 */
void Clear_Malfunction_TIM_1ms_Update(
    Struct_Clear_Malfunction *clear_malfunction,
    float driver_current,
    float driver_angle,
    uint8_t driver_advancing,
    uint8_t enabled);

/**
 * @brief 判断当前是否需要执行反转解卡。
 * @param clear_malfunction 算法对象。
 * @return CONFIRMED 或 PROCESSING 状态返回 1，否则返回 0。
 */
uint8_t Clear_Malfunction_Should_Reverse(
    const Struct_Clear_Malfunction *clear_malfunction);

/**
 * @brief 获取卡弹时捕获的反转目标角度。
 * @param clear_malfunction 算法对象。
 * @return 反转目标角度，单位 rad；对象无效时返回 0。
 */
float Clear_Malfunction_Get_Reverse_Target_Angle(
    const Struct_Clear_Malfunction *clear_malfunction);

#ifdef __cplusplus
}
#endif

#endif // GIMBAL_ALG_CLEAR_MALFUNCTION_H
