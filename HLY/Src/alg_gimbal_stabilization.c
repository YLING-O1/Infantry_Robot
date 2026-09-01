//
// Created by 34285 on 2026/7/24.
//

/**
 * @file alg_gimbal_stabilization.c
 * @brief 二自由度 Yaw-Pitch 云台的视线自稳与目标指令生成
 *
 * 单周期控制链路为：操作输入换算 -> 底盘运动补偿 -> 速度/机械限位 -> 目标角积分
 * 本模块生成角度与角速度参考值，不包含电机角度环、速度环或电流环
 */
#include "alg_gimbal_stabilization.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

// 操作手最大角速度 W_MAX 为 4*pi rad/s，这里使用相同值作为默认安全限幅
#define GIMBAL_DEFAULT_OMEGA_LIMIT 12.5663706144f
// 调用者未提供合法控制周期时使用 1 ms，避免目标角积分失效
#define GIMBAL_DEFAULT_DT          0.001f

// cos(beta) 太小时二维 Yaw-Pitch 机构接近运动学奇异点
// 这里将分母限制到 cos(80 deg)，防止数值发散；最终结果还会经过角速度限幅
#define GIMBAL_MIN_ABS_COS_BETA 0.1736481777f

/**
 * @brief 不依赖特定 C 库 isfinite() 实现的有限数检查
 * @return value 既不是 NaN 也不是正负无穷时返回 1，否则返回 0
 */
static uint8_t Gimbal_Is_Finite(float value)
{
    return (uint8_t)((value == value) && (value <= FLT_MAX) && (value >= -FLT_MAX));
}

/**
 * @brief 计算浮点数绝对值
 */
static float Gimbal_Abs(float value)
{
    return (value >= 0.0f) ? value : -value;
}

/**
 * @brief 对原始操作输入应用中心死区
 * @details 输入绝对值不超过 deadband 时返回 0；本函数不对死区外的量做重映射
 */
static float Gimbal_Apply_Deadband(float value, float deadband)
{
    if ((deadband > 0.0f) && (Gimbal_Abs(value) <= deadband))
    {
        return 0.0f;
    }
    return value;
}

/**
 * @brief 将数值钳位到 [min_value, max_value] 闭区间
 */
static float Gimbal_Clamp(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

/**
 * @brief 对数值做关于零点对称的限幅
 * @note abs_limit 不大于 0 时表示关闭限幅
 */
static float Gimbal_Clamp_Symmetric(float value, float abs_limit)
{
    if (abs_limit <= 0.0f)
    {
        return value;
    }
    return Gimbal_Clamp(value, -abs_limit, abs_limit);
}

/**
 * @brief 限制单周期角度积分，避免目标角越过机械限位
 *
 * 如果调用本函数前目标角已经在限位外，只禁止继续向外运动，允许以已限幅的速度向安全区返回，避免把目标角瞬间钳到边界而造成突跳
 * @param target_angle 当前保存的目标机械角，单位 rad
 * @param target_rate 本周期准备积分的目标角速度，单位 rad/s
 * @param dt 本周期时长，单位 s
 * @param min_angle 允许的最小机械角，单位 rad
 * @param max_angle 允许的最大机械角，单位 rad
 * @param enable 非 0 时启用机械限位
 * @return 不会在本周期把目标角继续推向限位外的角速度
 */
static float Gimbal_Limit_Rate_By_Angle(float target_angle, float target_rate, float dt,
                                        float min_angle, float max_angle, uint8_t enable)
{
    if ((enable == 0U) || (min_angle >= max_angle) || (dt <= 0.0f))
    {
        return target_rate;
    }

    if (target_angle < min_angle)
    {
        return (target_rate < 0.0f) ? 0.0f : target_rate;
    }
    if (target_angle > max_angle)
    {
        return (target_rate > 0.0f) ? 0.0f : target_rate;
    }

    const float next_angle = target_angle + target_rate * dt;
    if (next_angle < min_angle)
    {
        return (min_angle - target_angle) / dt;
    }
    if (next_angle > max_angle)
    {
        return (max_angle - target_angle) / dt;
    }
    return target_rate;
}

/**
 * @brief 检查电机状态指针以及 Yaw/Pitch 机械角是否有效
 */
static uint8_t Gimbal_Motor_State_Is_Valid(const Struct_Gimbal_Motor_State *motor_state)
{
    return (uint8_t)((motor_state != NULL) &&
                     Gimbal_Is_Finite(motor_state->yaw_angle) &&
                     Gimbal_Is_Finite(motor_state->pitch_angle));
}

/**
 * @brief 清零只在当前周期有效的角速度输出，保留已积分的目标角
 * @note 用于初始化、重新同步和反馈失效处理，避免沿用上一周期的瞬时指令
 */
static void Gimbal_Clear_Instant_Output(Struct_Gimbal_Control_Output *out)
{
    out->yaw_target_omega = 0.0f;
    out->pitch_target_omega = 0.0f;
    out->yaw_comp_omega = 0.0f;
    out->pitch_comp_omega = 0.0f;
    out->yaw_ff_omega = 0.0f;
    out->pitch_ff_omega = 0.0f;
}

/**
 * @brief 初始化云台控制句柄
 * @param controller 待初始化的自稳控制器
 * @param kx1 遥控器 Yaw 通道到角速度的比例系数
 * @param kx2 鼠标 Yaw 通道到角速度的比例系数
 * @param ky1 遥控器 Pitch 通道到角速度的比例系数
 * @param ky2 鼠标 Pitch 通道到角速度的比例系数
 * @param dt 控制周期，单位 s；非法或非正值会回退到 1 ms
 */
void Gimbal_Stabilization_Init(Struct_Gimbal_Stabilization *controller,
                               float kx1, float kx2, float ky1, float ky2, float dt)
{
    if (controller == NULL)
    {
        return;
    }

    // 无效灵敏度按零处理，避免初始化阶段引入 NaN/Inf
    controller->config.kx1 = Gimbal_Is_Finite(kx1) ? kx1 : 0.0f;
    controller->config.kx2 = Gimbal_Is_Finite(kx2) ? kx2 : 0.0f;
    controller->config.ky1 = Gimbal_Is_Finite(ky1) ? ky1 : 0.0f;
    controller->config.ky2 = Gimbal_Is_Finite(ky2) ? ky2 : 0.0f;
    controller->config.dt = (Gimbal_Is_Finite(dt) && (dt > 0.0f)) ? dt : GIMBAL_DEFAULT_DT;

    // 死区默认关闭；角速度先使用保守的统一安全上限
    controller->config.rc_deadband = 0.0f;
    controller->config.mouse_deadband = 0.0f;
    controller->config.yaw_omega_limit = GIMBAL_DEFAULT_OMEGA_LIMIT;
    controller->config.pitch_omega_limit = GIMBAL_DEFAULT_OMEGA_LIMIT;

    // 机械限位与具体云台结构相关，无法安全猜测，所以默认关闭；实车使用前必须显式配置 Pitch 限位
    controller->config.yaw_angle_min = 0.0f;
    controller->config.yaw_angle_max = 0.0f;
    controller->config.pitch_angle_min = 0.0f;
    controller->config.pitch_angle_max = 0.0f;
    controller->config.yaw_angle_limit_enable = 0U;
    controller->config.pitch_angle_limit_enable = 0U;

    // 完成实车轴向验证后，可显式切换到 LINE_OF_SIGHT
    controller->config.stabilization_mode = Gimbal_Stabilization_Mode_BASIC;

    Gimbal_Clear_Instant_Output(&controller->output);
    controller->output.yaw_target_angle = 0.0f;
    controller->output.pitch_target_angle = 0.0f;

    // 不直接把目标角设为零点；第一次获得有效电机角度后再同步，避免上电回零
    controller->target_synced = 0U;
}

/**
 * @brief 设置遥控器和鼠标输入死区
 * @note 合法参数取绝对值；NaN/Inf 按 0 处理，即关闭对应死区
 */
void Gimbal_Stabilization_Set_Input_Deadband(Struct_Gimbal_Stabilization *controller,
                                             float rc_deadband, float mouse_deadband)
{
    if (controller == NULL)
    {
        return;
    }

    controller->config.rc_deadband = Gimbal_Is_Finite(rc_deadband) ? Gimbal_Abs(rc_deadband) : 0.0f;
    controller->config.mouse_deadband = Gimbal_Is_Finite(mouse_deadband) ? Gimbal_Abs(mouse_deadband) : 0.0f;
}

/**
 * @brief 设置最终参考角速度的对称限幅
 * @note 参数非法或不大于 0 时关闭对应轴的角速度限幅
 */
void Gimbal_Stabilization_Set_Rate_Limits(Struct_Gimbal_Stabilization *controller,
                                          float yaw_omega_limit, float pitch_omega_limit)
{
    if (controller == NULL)
    {
        return;
    }

    controller->config.yaw_omega_limit =
        (Gimbal_Is_Finite(yaw_omega_limit) && (yaw_omega_limit > 0.0f)) ? yaw_omega_limit : 0.0f;
    controller->config.pitch_omega_limit =
        (Gimbal_Is_Finite(pitch_omega_limit) && (pitch_omega_limit > 0.0f)) ? pitch_omega_limit : 0.0f;
}

/**
 * @brief 设置 Yaw 目标机械角范围
 * @note 仅当 enable 非 0 且 min_angle < max_angle 时启用，否则关闭 Yaw 限位
 */
void Gimbal_Stabilization_Set_Yaw_Angle_Limit(Struct_Gimbal_Stabilization *controller,
                                              float min_angle, float max_angle, uint8_t enable)
{
    if (controller == NULL)
    {
        return;
    }

    if ((enable != 0U) && Gimbal_Is_Finite(min_angle) && Gimbal_Is_Finite(max_angle) &&
        (min_angle < max_angle))
    {
        controller->config.yaw_angle_min = min_angle;
        controller->config.yaw_angle_max = max_angle;
        controller->config.yaw_angle_limit_enable = 1U;
    }
    else
    {
        controller->config.yaw_angle_limit_enable = 0U;
    }
}

/**
 * @brief 设置 Pitch 目标机械角范围
 * @note 仅当 enable 非 0 且 min_angle < max_angle 时启用，否则关闭 Pitch 限位
 */
void Gimbal_Stabilization_Set_Pitch_Angle_Limit(Struct_Gimbal_Stabilization *controller,
                                                float min_angle, float max_angle, uint8_t enable)
{
    if (controller == NULL)
    {
        return;
    }

    if ((enable != 0U) && Gimbal_Is_Finite(min_angle) && Gimbal_Is_Finite(max_angle) &&
        (min_angle < max_angle))
    {
        controller->config.pitch_angle_min = min_angle;
        controller->config.pitch_angle_max = max_angle;
        controller->config.pitch_angle_limit_enable = 1U;
    }
    else
    {
        controller->config.pitch_angle_limit_enable = 0U;
    }
}

/**
 * @brief 选择基础 Yaw 补偿或二维视线稳定模式
 * @note BASIC 之外的枚举值统一按 LINE_OF_SIGHT 处理
 */
void Gimbal_Stabilization_Set_Mode(Struct_Gimbal_Stabilization *controller,
                                   Enum_Gimbal_Stabilization_Mode mode)
{
    if (controller == NULL)
    {
        return;
    }

    controller->config.stabilization_mode =
        (mode == Gimbal_Stabilization_Mode_BASIC)
            ? Gimbal_Stabilization_Mode_BASIC
            : Gimbal_Stabilization_Mode_LINE_OF_SIGHT;
}

/**
 * @brief 将目标角同步到当前机械角，并清除所有瞬时角速度输出
 * @details 这样可在首次使能、反馈恢复或模式切换后避免角度环指令突跳
 */
void Gimbal_Stabilization_Sync_Target(Struct_Gimbal_Stabilization *controller,
                                      const Struct_Gimbal_Motor_State *motor_state)
{
    if ((controller == NULL) || !Gimbal_Motor_State_Is_Valid(motor_state))
    {
        return;
    }

    Gimbal_Clear_Instant_Output(&controller->output);
    controller->output.yaw_target_angle = motor_state->yaw_angle;
    controller->output.pitch_target_angle = motor_state->pitch_angle;
    controller->target_synced = 1U;
}

/**
 * @brief 标记目标角失效，并清除当前周期的所有角速度输出
 * @note 下次收到有效电机状态时，更新函数会重新同步目标角
 */
void Gimbal_Stabilization_Invalidate_Target(Struct_Gimbal_Stabilization *controller)
{
    if (controller == NULL)
    {
        return;
    }

    Gimbal_Clear_Instant_Output(&controller->output);
    controller->target_synced = 0U;
}

/**
 * @brief 根据遥控器和鼠标输入计算操作手给出的电机目标角速度
 * @param controller 自稳控制器及输出缓存
 * @param rc_input 未换算的遥控器、鼠标通道输入
 * @note 输入缺失或含 NaN/Inf 时，将两个操作目标角速度清零
 */
void Calculate_Gimbal_Target_Omega(Struct_Gimbal_Stabilization *controller,
                                   const Struct_Gimbal_RC_Input *rc_input)
{
    if (controller == NULL)
    {
        return;
    }

    Struct_Gimbal_Control_Output *out = &controller->output;
    const Struct_Gimbal_Config *cfg = &controller->config;

    if ((rc_input == NULL) || !Gimbal_Is_Finite(rc_input->rc_rx) ||
        !Gimbal_Is_Finite(rc_input->rc_ry) || !Gimbal_Is_Finite(rc_input->mouse_x) ||
        !Gimbal_Is_Finite(rc_input->mouse_y))
    {
        out->yaw_target_omega = 0.0f;
        out->pitch_target_omega = 0.0f;
        return;
    }

    // 各输入源分别过死区，再通过灵敏度系数换算成 rad/s 并叠加
    const float rc_x = Gimbal_Apply_Deadband(rc_input->rc_rx, cfg->rc_deadband);
    const float rc_y = Gimbal_Apply_Deadband(rc_input->rc_ry, cfg->rc_deadband);
    const float mouse_x = Gimbal_Apply_Deadband(rc_input->mouse_x, cfg->mouse_deadband);
    const float mouse_y = Gimbal_Apply_Deadband(rc_input->mouse_y, cfg->mouse_deadband);

    // Yaw 左转为正。Pitch 低头为正，但常见遥控器/鼠标 Y 正方向为向下，因此沿用原工程负号
    out->yaw_target_omega = rc_x * cfg->kx1 + mouse_x * cfg->kx2;
    out->pitch_target_omega = -(rc_y * cfg->ky1 + mouse_y * cfg->ky2);
}

/**
 * @brief 根据底盘陀螺仪计算云台关节自稳补偿角速度
 *
 * 坐标约定：C 为底盘系，Yaw 绕 +Z，Pitch 绕旋转后的 +Y，枪管方向为 Pitch 系 +X
 * 底盘 IMU 数据必须已经转换到 C 系，且单位必须是 rad/s
 * @param controller 自稳控制器及输出缓存
 * @param chassis_imu 底盘系角速度测量值
 * @param motor_state 当前 Yaw/Pitch 机械角
 * @note 每次进入函数都会先清零补偿量，因此输入失效时不会残留上一周期补偿
 */
void Calculate_Gimbal_Compensation_Omega(Struct_Gimbal_Stabilization *controller,
                                         const Struct_IMU_Data *chassis_imu,
                                         const Struct_Gimbal_Motor_State *motor_state)
{
    if (controller == NULL)
    {
        return;
    }

    Struct_Gimbal_Control_Output *out = &controller->output;
    out->yaw_comp_omega = 0.0f;
    out->pitch_comp_omega = 0.0f;

    if (!Gimbal_Motor_State_Is_Valid(motor_state))
    {
        return;
    }

    // 第一次使能或失效恢复后，以当前机械角为目标，防止角度环突然拉回零点
    if (controller->target_synced == 0U)
    {
        Gimbal_Stabilization_Sync_Target(controller, motor_state);
    }

    if ((chassis_imu == NULL) || !Gimbal_Is_Finite(chassis_imu->Gyro_X) ||
        !Gimbal_Is_Finite(chassis_imu->Gyro_Y) || !Gimbal_Is_Finite(chassis_imu->Gyro_Z))
    {
        return;
    }

    // 使用 alpha、beta 表示两关节机械角，omega 表示底盘系 C 中的角速度分量
    const float alpha = motor_state->yaw_angle;
    const float beta = motor_state->pitch_angle;
    const float omega_x = chassis_imu->Gyro_X;
    const float omega_y = chassis_imu->Gyro_Y;
    const float omega_z = chassis_imu->Gyro_Z;

    const float sin_alpha = sinf(alpha);
    const float cos_alpha = cosf(alpha);

    // Pitch 补偿是底盘角速度在 Pitch 转轴上的反向投影
    // beta 不出现在该式中，是因为绕 Y 轴旋转不会改变 Y 轴自身的方向
    out->pitch_comp_omega = sin_alpha * omega_x - cos_alpha * omega_y;

    if (controller->config.stabilization_mode == Gimbal_Stabilization_Mode_BASIC)
    {
        // 只抵消底盘绕 Z 轴产生的 Yaw 角速度
        out->yaw_comp_omega = -omega_z;
    }
    else
    {
        /*
         * 完整二维视线稳定公式：
         * alpha_dot = -omega_z - tan(beta) * (cos(alpha)*omega_x + sin(alpha)*omega_y)
         *
         * 第二项用于补偿枪管存在俯仰角时，底盘 Roll/Pitch 对视线方位造成的耦合
         * 当 beta=0 时该项自然为 0，公式退化为视频中的 Yaw 补偿
         */
        const float sin_beta = sinf(beta);
        const float cos_beta = cosf(beta);
        float safe_cos_beta = cos_beta;

        if (Gimbal_Abs(safe_cos_beta) < GIMBAL_MIN_ABS_COS_BETA)
        {
            // 保留 cos(beta) 原符号，仅限制分母绝对值，避免奇异点附近角速度爆炸
            safe_cos_beta = (safe_cos_beta >= 0.0f)
                                ? GIMBAL_MIN_ABS_COS_BETA
                                : -GIMBAL_MIN_ABS_COS_BETA;
        }

        const float horizontal_coupling = cos_alpha * omega_x + sin_alpha * omega_y;
        out->yaw_comp_omega = -omega_z - (sin_beta / safe_cos_beta) * horizontal_coupling;
    }
}

/**
 * @brief 合成最终参考角速度，并积分得到电机目标角度
 * @param controller 自稳控制器及输出缓存
 * @details 操作角速度与补偿角速度相加后，依次经过有限数保护、电机能力限幅和机械角限位
 */
void Calculate_Gimbal_Final_Control_Command(Struct_Gimbal_Stabilization *controller)
{
    if (controller == NULL)
    {
        return;
    }

    Struct_Gimbal_Control_Output *out = &controller->output;
    const Struct_Gimbal_Config *cfg = &controller->config;
    const float dt = cfg->dt;

    if ((controller->target_synced == 0U) || !Gimbal_Is_Finite(dt) || (dt <= 0.0f))
    {
        out->yaw_ff_omega = 0.0f;
        out->pitch_ff_omega = 0.0f;
        return;
    }

    // 操作手指令决定主动运动，自稳分量抵消底盘运动；两者共同构成关节参考速度
    float yaw_rate = out->yaw_target_omega + out->yaw_comp_omega;
    float pitch_rate = out->pitch_target_omega + out->pitch_comp_omega;

    if (!Gimbal_Is_Finite(yaw_rate))
    {
        yaw_rate = 0.0f;
    }
    if (!Gimbal_Is_Finite(pitch_rate))
    {
        pitch_rate = 0.0f;
    }

    // 先做电机能力限速，再确保本周期积分不会越过机械限位
    yaw_rate = Gimbal_Clamp_Symmetric(yaw_rate, cfg->yaw_omega_limit);
    pitch_rate = Gimbal_Clamp_Symmetric(pitch_rate, cfg->pitch_omega_limit);

    yaw_rate = Gimbal_Limit_Rate_By_Angle(out->yaw_target_angle, yaw_rate, dt,
                                          cfg->yaw_angle_min, cfg->yaw_angle_max,
                                          cfg->yaw_angle_limit_enable);
    pitch_rate = Gimbal_Limit_Rate_By_Angle(out->pitch_target_angle, pitch_rate, dt,
                                            cfg->pitch_angle_min, cfg->pitch_angle_max,
                                            cfg->pitch_angle_limit_enable);

    // 前馈必须与目标角的实际导数保持一致，不能使用限幅前的角速度
    out->yaw_ff_omega = yaw_rate;
    out->pitch_ff_omega = pitch_rate;

    // 欧拉积分更新角度环目标；前馈速度与本次积分斜率严格一致
    out->yaw_target_angle += yaw_rate * dt;
    out->pitch_target_angle += pitch_rate * dt;
}

/**
 * @brief 执行一次完整的云台自稳控制更新
 * @param controller 自稳控制器
 * @param rc_input 本周期操作输入
 * @param chassis_imu 本周期底盘姿态角速度
 * @param motor_state 本周期云台机械角反馈
 * @param dt_this_cycle 本周期实际时长，单位 s；非法值不会覆盖原控制周期
 * @return 目标已同步且输出有效时返回 1；控制器或电机状态无效时返回 0
 */
uint8_t Gimbal_Stabilization_Update(Struct_Gimbal_Stabilization *controller,
                                    const Struct_Gimbal_RC_Input *rc_input,
                                    const Struct_IMU_Data *chassis_imu,
                                    const Struct_Gimbal_Motor_State *motor_state,
                                    float dt_this_cycle)
{
    if (controller == NULL)
    {
        return 0U;
    }

    // 电机角度无效时不允许继续积分；恢复后必须重新同步当前角度
    if (!Gimbal_Motor_State_Is_Valid(motor_state))
    {
        Gimbal_Stabilization_Invalidate_Target(controller);
        return 0U;
    }

    // 先同步再读取操作输入，避免首次同步函数清零本周期刚计算出的操作手角速度
    if (controller->target_synced == 0U)
    {
        Gimbal_Stabilization_Sync_Target(controller, motor_state);
    }

    if (Gimbal_Is_Finite(dt_this_cycle) && (dt_this_cycle > 0.0f))
    {
        controller->config.dt = dt_this_cycle;
    }

    // 严格按“输入换算 -> 自稳补偿 -> 合成、限幅与积分”的顺序生成本周期输出
    Calculate_Gimbal_Target_Omega(controller, rc_input);
    Calculate_Gimbal_Compensation_Omega(controller, chassis_imu, motor_state);
    Calculate_Gimbal_Final_Control_Command(controller);

    return controller->target_synced;
}
