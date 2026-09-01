#include "alg_launching_mechanism.h"

#include <float.h>
#include <stddef.h>

#define LAUNCHING_TWO_PI (2.0f * PI)
#define LAUNCHING_FLOAT_EPSILON (1.0e-6f)

/**
 * @brief 计算浮点数绝对值。
 * @param value 输入值。
 * @return 输入值的非负绝对值。
 */
static float Launching_Abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

/**
 * @brief 判断浮点数是否为有限的非负数。
 * @param value 待检查数值。
 * @return 合法返回 1，否则返回 0。
 */
static uint8_t Launching_Is_Finite_Nonnegative(float value)
{
    return (uint8_t)((value == value) && (value >= 0.0f) &&
                     (value <= FLT_MAX));
}

/**
 * @brief 判断浮点数是否为有限的正数。
 * @param value 待检查数值。
 * @return 合法返回 1，否则返回 0。
 */
static uint8_t Launching_Is_Finite_Positive(float value)
{
    return (uint8_t)(Launching_Is_Finite_Nonnegative(value) &&
                     value > 0.0f);
}

/**
 * @brief 检查只由发射机构调度层使用的配置字段。
 * @param config 待检查配置。
 * @return 合法返回 1，否则返回 0。
 */
static uint8_t Launching_Wrapper_Config_Is_Valid(
    const Struct_Launching_Config *config)
{
    if (config == NULL ||
        !Launching_Is_Finite_Positive(config->Ammo_Num_Per_Round) ||
        !Launching_Is_Finite_Nonnegative(
            config->Single_Fire_Required_Margin) ||
        !Launching_Is_Finite_Nonnegative(config->Driver_Angle_Tolerance) ||
        !Launching_Is_Finite_Positive(
            Launching_Abs(config->Friction_Left_Direction)) ||
        !Launching_Is_Finite_Positive(
            Launching_Abs(config->Friction_Right_Direction)))
    {
        return 0U;
    }
    return 1U;
}

/**
 * @brief 把统一配置转换成卡弹处理模块配置。
 * @param source 发射机构统一配置。
 * @param target 输出的卡弹模块配置。
 */
static void Launching_Build_Clear_Malfunction_Config(
    const Struct_Launching_Config *source,
    Struct_Clear_Malfunction_Config *target)
{
    target->Current_High = source->Driver_Jam_Current_High;
    target->Current_Low = source->Driver_Jam_Current_Low;
    target->Confirm_Time_ms = source->Driver_Jam_Confirm_ms;
    target->Reverse_Time_ms = source->Driver_Jam_Reverse_ms;
    target->Reverse_Angle = source->Driver_Jam_Reverse_Angle;
}

/**
 * @brief 把统一配置转换成裁判系统热量控制模块配置。
 * @param source 发射机构统一配置。
 * @param target 输出的热量控制模块配置。
 */
static void Launching_Build_Heat_Control_Config(
    const Struct_Launching_Config *source,
    Struct_Heat_Control_Config *target)
{
    target->Ammo_Heat = source->Ammo_Heat;
    target->Ceasefire_Margin = source->Heat_Ceasefire_Margin;
    target->Slowdown_Margin = source->Heat_Slowdown_Margin;
    target->Referee_Timeout_ms = source->Referee_Timeout_ms;
}

/**
 * @brief 把统一配置转换成无裁判热量估算模块配置。
 * @param source 发射机构统一配置。
 * @param target 输出的无裁判估算模块配置。
 */
static void Launching_Build_No_Referee_Config(
    const Struct_Launching_Config *source,
    Struct_Heat_Control_No_Referee_Config *target)
{
    target->Ammo_Heat = source->Ammo_Heat;
    target->Heat_Limit_Max = source->Fallback_Heat_Limit;
    target->Heat_CD = source->Fallback_Heat_CD;
    target->Friction_Ready_Omega = source->Friction_Ready_Omega;
    target->Shot_Current_High = source->Friction_Shot_Current_High;
    target->Shot_Current_Low = source->Friction_Shot_Current_Low;
    target->Shot_Confirm_Time_ms = source->Friction_Shot_Confirm_ms;
    target->Shot_Rearm_Time_ms = source->Friction_Shot_Rearm_ms;
}

/**
 * @brief 将三个独立算法模块的状态同步到兼容字段。
 * @param launching 发射机构对象。
 * @note 兼容字段便于原有调试代码继续直接观察状态。
 */
static void Launching_Sync_Module_State(
    Struct_Launching_Mechanism *launching)
{
    launching->Referee = launching->Referee_Heat_Control.Referee;
    launching->Jam_Status = launching->Clear_Malfunction.Status;
    launching->Heat_Detect_Status =
        launching->No_Referee_Heat_Estimator.Status;
    launching->Heat_Source =
        (launching->Referee_Heat_Control.Source ==
         Heat_Control_Source_REFEREE)
            ? Launching_Heat_Source_REFEREE
            : Launching_Heat_Source_ESTIMATOR;

    launching->Jam_Timer_ms = launching->Clear_Malfunction.Timer_ms;
    launching->Heat_Detect_Timer_ms =
        launching->No_Referee_Heat_Estimator.Timer_ms;
    launching->Jam_Event_Count =
        launching->Clear_Malfunction.Event_Count;
    launching->Estimated_Shot_Count =
        launching->No_Referee_Heat_Estimator.Estimated_Shot_Count;
    launching->Estimated_Heat =
        launching->No_Referee_Heat_Estimator.Estimated_Heat;
    launching->Shot_Detected_Pulse =
        launching->No_Referee_Heat_Estimator.Shot_Detected_Pulse;

    launching->Now_Heat = launching->Referee_Heat_Control.Now_Heat;
    launching->Heat_Limit_Max =
        launching->Referee_Heat_Control.Heat_Limit_Max;
    launching->Heat_CD = launching->Referee_Heat_Control.Heat_CD;
    launching->Heat_Margin = launching->Referee_Heat_Control.Heat_Margin;
    launching->Now_Ammo_Shoot_Frequency =
        launching->Referee_Heat_Control.Allowed_Frequency;
    launching->Heat_Limited = launching->Referee_Heat_Control.Heat_Limited;
    launching->Driver_Jam_Reverse_Target_Angle =
        launching->Clear_Malfunction.Reverse_Target_Angle;
}

/**
 * @brief 写入三个视频算法组合后的默认参数。
 * @param config 待填写配置。
 */
void Launching_Mechanism_Default_Config(Struct_Launching_Config *config)
{
    Struct_Clear_Malfunction_Config clear_config;
    Struct_Heat_Control_Config heat_config;
    Struct_Heat_Control_No_Referee_Config no_referee_config;

    if (config == NULL)
    {
        return;
    }

    Clear_Malfunction_Default_Config(&clear_config);
    Heat_Control_Default_Config(&heat_config);
    Heat_Control_No_Referee_Default_Config(&no_referee_config);

    config->Ammo_Num_Per_Round = 7.0f;
    config->Ammo_Heat = heat_config.Ammo_Heat;
    config->Heat_Ceasefire_Margin = heat_config.Ceasefire_Margin;
    config->Heat_Slowdown_Margin = heat_config.Slowdown_Margin;
    config->Single_Fire_Required_Margin = 30.0f;
    config->Fallback_Heat_Limit = no_referee_config.Heat_Limit_Max;
    config->Fallback_Heat_CD = no_referee_config.Heat_CD;
    config->Referee_Timeout_ms = heat_config.Referee_Timeout_ms;
    config->Driver_Jam_Current_High = clear_config.Current_High;
    config->Driver_Jam_Current_Low = clear_config.Current_Low;
    config->Driver_Jam_Confirm_ms = clear_config.Confirm_Time_ms;
    config->Driver_Jam_Reverse_ms = clear_config.Reverse_Time_ms;
    config->Driver_Jam_Reverse_Angle = clear_config.Reverse_Angle;
    config->Driver_Angle_Tolerance = PI / 180.0f;
    config->Friction_Ready_Omega = no_referee_config.Friction_Ready_Omega;
    config->Friction_Shot_Current_High =
        no_referee_config.Shot_Current_High;
    config->Friction_Shot_Current_Low =
        no_referee_config.Shot_Current_Low;
    config->Friction_Shot_Confirm_ms =
        no_referee_config.Shot_Confirm_Time_ms;
    config->Friction_Shot_Rearm_ms =
        no_referee_config.Shot_Rearm_Time_ms;
    config->Friction_Left_Direction = -1.0f;
    config->Friction_Right_Direction = 1.0f;
}

/**
 * @brief 绑定电机并初始化三个独立算法模块。
 * @param launching 发射机构对象。
 * @param driver M2006/C610 拨弹盘电机。
 * @param friction_left 左侧 M3508/C620 摩擦轮电机。
 * @param friction_right 右侧 M3508/C620 摩擦轮电机。
 * @param config 用户配置或 NULL。
 * @return 成功返回 1，失败返回 0。
 */
uint8_t Launching_Mechanism_Init(Struct_Launching_Mechanism *launching,
                                 Struct_RM_Motor_M2006 *driver,
                                 Struct_RM_Motor_M3508 *friction_left,
                                 Struct_RM_Motor_M3508 *friction_right,
                                 const Struct_Launching_Config *config)
{
    Struct_Launching_Config default_config;
    Struct_Clear_Malfunction_Config clear_config;
    Struct_Heat_Control_Config heat_config;
    Struct_Heat_Control_No_Referee_Config no_referee_config;
    const Struct_Launching_Config *selected_config = config;

    if (launching == NULL || driver == NULL || friction_left == NULL ||
        friction_right == NULL)
    {
        return 0U;
    }
    if (selected_config == NULL)
    {
        Launching_Mechanism_Default_Config(&default_config);
        selected_config = &default_config;
    }
    if (!Launching_Wrapper_Config_Is_Valid(selected_config))
    {
        return 0U;
    }

    Launching_Build_Clear_Malfunction_Config(selected_config, &clear_config);
    Launching_Build_Heat_Control_Config(selected_config, &heat_config);
    Launching_Build_No_Referee_Config(selected_config, &no_referee_config);

    if (!Clear_Malfunction_Init(&launching->Clear_Malfunction,
                                &clear_config) ||
        !Heat_Control_Init(&launching->Referee_Heat_Control, &heat_config) ||
        !Heat_Control_No_Referee_Init(
            &launching->No_Referee_Heat_Estimator, &no_referee_config))
    {
        launching->Initialized = 0U;
        return 0U;
    }

    launching->Motor_Driver = driver;
    launching->Motor_Friction_Left = friction_left;
    launching->Motor_Friction_Right = friction_right;
    launching->Config = *selected_config;
    launching->Initialized = 1U;
    Launching_Mechanism_Reset(launching);
    return 1U;
}

/**
 * @brief 复位调度层和三个独立算法模块。
 * @param launching 已初始化发射机构对象。
 */
void Launching_Mechanism_Reset(Struct_Launching_Mechanism *launching)
{
    if (launching == NULL || !launching->Initialized)
    {
        return;
    }

    Clear_Malfunction_Reset(&launching->Clear_Malfunction);
    Heat_Control_Reset(&launching->Referee_Heat_Control);
    Heat_Control_No_Referee_Reset(
        &launching->No_Referee_Heat_Estimator);

    launching->Referee_Heat_Control.Referee.Heat_Limit_Max =
        launching->Config.Fallback_Heat_Limit;
    launching->Referee_Heat_Control.Referee.Heat_CD =
        launching->Config.Fallback_Heat_CD;
    Heat_Control_TIM_1ms_Update(
        &launching->Referee_Heat_Control, 0.0f, 0.0f,
        launching->Config.Fallback_Heat_Limit,
        launching->Config.Fallback_Heat_CD);

    launching->Requested_Control_Type = Launching_Control_DISABLE;
    launching->Last_Requested_Control_Type = Launching_Control_DISABLE;
    launching->Target_Ammo_Shoot_Frequency = 15.0f;
    launching->Friction_Omega = 700.0f;
    launching->Driver_Hold_Angle = 0.0f;
    launching->Driver_Hold_Valid = 0U;
    launching->Single_Motion_Active = 0U;
    launching->Single_Fire_Accepted_Pulse = 0U;
    Launching_Sync_Module_State(launching);
}

/**
 * @brief 设置发射控制模式。
 * @param launching 发射机构对象。
 * @param control_type 禁用、停火、单发或连发。
 */
void Launching_Mechanism_Set_Control_Type(
    Struct_Launching_Mechanism *launching,
    Enum_Launching_Control_Type control_type)
{
    if (launching == NULL || !launching->Initialized)
    {
        return;
    }
    launching->Requested_Control_Type =
        (control_type <= Launching_Control_CONTINUOUS)
            ? control_type
            : Launching_Control_DISABLE;
}

/**
 * @brief 设置期望弹频。
 * @param launching 发射机构对象。
 * @param frequency_hz 目标弹频，单位发/s。
 */
void Launching_Mechanism_Set_Target_Ammo_Shoot_Frequency(
    Struct_Launching_Mechanism *launching,
    float frequency_hz)
{
    if (launching == NULL || !launching->Initialized)
    {
        return;
    }
    launching->Target_Ammo_Shoot_Frequency =
        Launching_Is_Finite_Nonnegative(frequency_hz) ? frequency_hz : 0.0f;
}

/**
 * @brief 设置摩擦轮目标角速度幅值。
 * @param launching 发射机构对象。
 * @param omega 目标角速度幅值，单位 rad/s。
 */
void Launching_Mechanism_Set_Friction_Omega(
    Struct_Launching_Mechanism *launching,
    float omega)
{
    if (launching == NULL || !launching->Initialized)
    {
        return;
    }
    launching->Friction_Omega =
        Launching_Is_Finite_Nonnegative(omega) ? omega : 0.0f;
}

/**
 * @brief 设置裁判系统可信标志并转交热量控制模块。
 * @param launching 发射机构对象。
 * @param trusted 非零表示可信。
 */
void Launching_Mechanism_Set_Referee_Trusted(
    Struct_Launching_Mechanism *launching,
    uint8_t trusted)
{
    if (launching == NULL || !launching->Initialized)
    {
        return;
    }
    Heat_Control_Set_Referee_Trusted(
        &launching->Referee_Heat_Control, trusted);
    launching->Referee = launching->Referee_Heat_Control.Referee;
}

/**
 * @brief 把裁判系统热量数据转交热量控制模块。
 * @param launching 发射机构对象。
 * @param now_heat 当前枪口热量。
 * @param heat_limit_max 热量上限。
 * @param heat_cd 每秒冷却值。
 */
void Launching_Mechanism_Update_Referee_Data(
    Struct_Launching_Mechanism *launching,
    float now_heat,
    float heat_limit_max,
    float heat_cd)
{
    if (launching == NULL || !launching->Initialized)
    {
        return;
    }
    Heat_Control_Update_Referee_Data(
        &launching->Referee_Heat_Control, now_heat, heat_limit_max, heat_cd);
    launching->Referee = launching->Referee_Heat_Control.Referee;
}

/**
 * @brief 手动校准无裁判系统热量估算值。
 * @param launching 发射机构对象。
 * @param estimated_heat 新估算热量。
 */
void Launching_Mechanism_Set_Estimated_Heat(
    Struct_Launching_Mechanism *launching,
    float estimated_heat)
{
    if (launching == NULL || !launching->Initialized)
    {
        return;
    }
    Heat_Control_No_Referee_Set_Estimated_Heat(
        &launching->No_Referee_Heat_Estimator, estimated_heat);
    launching->Estimated_Heat =
        launching->No_Referee_Heat_Estimator.Estimated_Heat;
}

/**
 * @brief 处理 SINGLE 模式边沿并生成拨弹盘单发目标角度。
 * @param launching 发射机构对象。
 */
static void Launching_Process_Single_Request(
    Struct_Launching_Mechanism *launching)
{
    const uint8_t single_edge = (uint8_t)(
        launching->Requested_Control_Type == Launching_Control_SINGLE &&
        launching->Last_Requested_Control_Type != Launching_Control_SINGLE);

    launching->Single_Fire_Accepted_Pulse = 0U;
    if (launching->Single_Motion_Active &&
        Launching_Abs(launching->Driver_Hold_Angle -
                      DJI_M2006_Get_Now_Angle(
                          launching->Motor_Driver)) <=
            launching->Config.Driver_Angle_Tolerance)
    {
        launching->Single_Motion_Active = 0U;
    }

    if (single_edge &&
        launching->Heat_Margin >=
            launching->Config.Single_Fire_Required_Margin &&
        launching->Jam_Status == Launching_Jam_NORMAL)
    {
        launching->Driver_Hold_Angle =
            DJI_M2006_Get_Now_Angle(launching->Motor_Driver) +
            LAUNCHING_TWO_PI / launching->Config.Ammo_Num_Per_Round;
        launching->Driver_Hold_Valid = 1U;
        launching->Single_Motion_Active = 1U;
        launching->Single_Fire_Accepted_Pulse = 1U;
    }
}

/**
 * @brief 设置左右摩擦轮速度目标。
 * @param launching 发射机构对象。
 * @param enable 非零时按目标速度运转，为零时停止。
 */
static void Launching_Set_Friction_Targets(
    Struct_Launching_Mechanism *launching,
    uint8_t enable)
{
    DJI_M3508_Set_Control_Method(launching->Motor_Friction_Left,
                                 Control_Method_OMEGA);
    DJI_M3508_Set_Control_Method(launching->Motor_Friction_Right,
                                 Control_Method_OMEGA);

    DJI_M3508_Set_Target_Omega(
        launching->Motor_Friction_Left,
        enable ? launching->Config.Friction_Left_Direction *
                     launching->Friction_Omega
               : 0.0f);
    DJI_M3508_Set_Target_Omega(
        launching->Motor_Friction_Right,
        enable ? launching->Config.Friction_Right_Direction *
                     launching->Friction_Omega
               : 0.0f);
}

/**
 * @brief 将三个模块的结果转换为 M2006 和 M3508 电机目标值。
 * @param launching 发射机构对象。
 */
static void Launching_Apply_Motor_Targets(
    Struct_Launching_Mechanism *launching)
{
    if (launching->Requested_Control_Type == Launching_Control_DISABLE)
    {
        DJI_M2006_Set_Control_Method(launching->Motor_Driver,
                                     Control_Method_TORQUE);
        DJI_M2006_Set_Target_Torque(launching->Motor_Driver, 0.0f);
        launching->Driver_Hold_Valid = 0U;
        launching->Single_Motion_Active = 0U;
        Launching_Set_Friction_Targets(launching, 0U);
        return;
    }

    Launching_Set_Friction_Targets(launching, 1U);
    if (Clear_Malfunction_Should_Reverse(
            &launching->Clear_Malfunction))
    {
        DJI_M2006_Set_Control_Method(launching->Motor_Driver,
                                     Control_Method_ANGLE);
        DJI_M2006_Set_Target_Angle(
            launching->Motor_Driver,
            Clear_Malfunction_Get_Reverse_Target_Angle(
                &launching->Clear_Malfunction));
        return;
    }

    if (launching->Requested_Control_Type == Launching_Control_CONTINUOUS)
    {
        DJI_M2006_Set_Control_Method(launching->Motor_Driver,
                                     Control_Method_OMEGA);
        DJI_M2006_Set_Target_Omega(
            launching->Motor_Driver,
            launching->Now_Ammo_Shoot_Frequency * LAUNCHING_TWO_PI /
                launching->Config.Ammo_Num_Per_Round);
        launching->Driver_Hold_Valid = 0U;
        launching->Single_Motion_Active = 0U;
    }
    else if (launching->Driver_Hold_Valid)
    {
        DJI_M2006_Set_Control_Method(launching->Motor_Driver,
                                     Control_Method_ANGLE);
        DJI_M2006_Set_Target_Angle(launching->Motor_Driver,
                                   launching->Driver_Hold_Angle);
    }
    else
    {
        DJI_M2006_Set_Control_Method(launching->Motor_Driver,
                                     Control_Method_OMEGA);
        DJI_M2006_Set_Target_Omega(launching->Motor_Driver, 0.0f);
    }
}

/**
 * @brief 依次调度三个视频算法并执行三个电机的 PID 计算。
 * @param launching 发射机构对象。
 */
void Launching_Mechanism_TIM_1ms_Calculate_PeriodElapsedCallback(
    Struct_Launching_Mechanism *launching)
{
    uint8_t driver_advancing;
    float estimator_cooling_rate;

    if (launching == NULL || !launching->Initialized)
    {
        return;
    }

    estimator_cooling_rate =
        Launching_Is_Finite_Nonnegative(launching->Heat_CD)
            ? launching->Heat_CD
            : launching->Config.Fallback_Heat_CD;
    Heat_Control_No_Referee_TIM_1ms_Update(
        &launching->No_Referee_Heat_Estimator,
        DJI_M3508_Get_Now_Omega(launching->Motor_Friction_Left),
        DJI_M3508_Get_Now_Omega(launching->Motor_Friction_Right),
        DJI_M3508_Get_Now_Torque(launching->Motor_Friction_Left),
        DJI_M3508_Get_Now_Torque(launching->Motor_Friction_Right),
        (uint8_t)(launching->Requested_Control_Type !=
                  Launching_Control_DISABLE),
        estimator_cooling_rate);

    Heat_Control_TIM_1ms_Update(
        &launching->Referee_Heat_Control,
        launching->Target_Ammo_Shoot_Frequency,
        Heat_Control_No_Referee_Get_Estimated_Heat(
            &launching->No_Referee_Heat_Estimator),
        launching->Config.Fallback_Heat_Limit,
        launching->Config.Fallback_Heat_CD);
    Launching_Sync_Module_State(launching);

    Launching_Process_Single_Request(launching);
    driver_advancing = (uint8_t)(
        (launching->Requested_Control_Type ==
             Launching_Control_CONTINUOUS &&
         launching->Now_Ammo_Shoot_Frequency > LAUNCHING_FLOAT_EPSILON) ||
        launching->Single_Motion_Active);
    Clear_Malfunction_TIM_1ms_Update(
        &launching->Clear_Malfunction,
        DJI_M2006_Get_Now_Torque(launching->Motor_Driver),
        DJI_M2006_Get_Now_Angle(launching->Motor_Driver),
        driver_advancing,
        (uint8_t)(launching->Requested_Control_Type !=
                  Launching_Control_DISABLE));
    Launching_Sync_Module_State(launching);

    if (Clear_Malfunction_Should_Reverse(
            &launching->Clear_Malfunction))
    {
        launching->Driver_Hold_Angle =
            launching->Clear_Malfunction.Reverse_Target_Angle;
        launching->Driver_Hold_Valid = 1U;
        launching->Single_Motion_Active = 0U;
    }

    Launching_Apply_Motor_Targets(launching);
    if (launching->Requested_Control_Type == Launching_Control_DISABLE)
    {
        /* 失能时直接清零，避免 Torque_Max 配置错误导致 0/0。 */
        DJI_M2006_Set_Out(launching->Motor_Driver, 0.0f);
        DJI_M2006_Output(launching->Motor_Driver);
    }
    else
    {
        DJI_M2006_TIM_PID_PeriodElapsedCallback(launching->Motor_Driver);
    }
    DJI_M3508_TIM_PID_PeriodElapsedCallback(
        launching->Motor_Friction_Left);
    DJI_M3508_TIM_PID_PeriodElapsedCallback(
        launching->Motor_Friction_Right);

    launching->Last_Requested_Control_Type =
        launching->Requested_Control_Type;
}

/**
 * @brief 更新三个发射电机的在线状态。
 * @param launching 发射机构对象。
 */
void Launching_Mechanism_TIM_100ms_Alive_PeriodElapsedCallback(
    Struct_Launching_Mechanism *launching)
{
    if (launching == NULL || !launching->Initialized)
    {
        return;
    }
    DJI_M2006_TIM_Alive_PeriodElapsedCallback(launching->Motor_Driver);
    DJI_M3508_TIM_Alive_PeriodElapsedCallback(
        launching->Motor_Friction_Left);
    DJI_M3508_TIM_Alive_PeriodElapsedCallback(
        launching->Motor_Friction_Right);
}

/**
 * @brief 获取当前热量。
 * @param launching 发射机构对象。
 * @return 当前热量；对象无效时返回 0。
 */
float Launching_Mechanism_Get_Now_Heat(
    const Struct_Launching_Mechanism *launching)
{
    return (launching != NULL) ? launching->Now_Heat : 0.0f;
}

/**
 * @brief 获取热量限制后的弹频。
 * @param launching 发射机构对象。
 * @return 允许弹频，单位发/s；对象无效时返回 0。
 */
float Launching_Mechanism_Get_Now_Ammo_Shoot_Frequency(
    const Struct_Launching_Mechanism *launching)
{
    return (launching != NULL) ? launching->Now_Ammo_Shoot_Frequency : 0.0f;
}

/**
 * @brief 获取独立卡弹处理模块的当前状态。
 * @param launching 发射机构对象。
 * @return 当前卡弹状态；对象无效时返回 NORMAL。
 */
Enum_Launching_Jam_Status Launching_Mechanism_Get_Jam_Status(
    const Struct_Launching_Mechanism *launching)
{
    return (launching != NULL) ? launching->Jam_Status
                               : Launching_Jam_NORMAL;
}
