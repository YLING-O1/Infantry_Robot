//
// Created by 34285 on 2026/7/24.
//

/**
 * @file alg_gimbal_compensation.c
 * @brief 云台重力矩与转动阻力前馈补偿算法
 *
 * 本文件只在模型坐标系中计算补偿扭矩，不处理电机安装方向、减速比和力矩—电流换算
 * 角度、角速度、长度、质量和扭矩分别使用 rad、rad/s、m、kg 和 N*m
 */
#include "alg_gimbal_compensation.h"
#include <math.h>
#include <stddef.h>

/**
 * @brief 返回浮点数的符号，零输入对应零输出
 * @param val 待判断的数值
 * @return 正数返回 1，负数返回 -1，零返回 0
 */
static float Gimbal_Math_Sign(float val)
{
    if (val > 0.0f) return 1.0f;
    if (val < 0.0f) return -1.0f;
    return 0.0f;
}

/**
 * @brief 将数值限制在 [min_value, max_value] 闭区间内
 * @note 调用者应保证 min_value 不大于 max_value
 */
static float Gimbal_Math_Clamp(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

/**
 * @brief 判断三个浮点参数是否均为有限数，避免 NaN/Inf 进入电机前馈
 * @return 三个参数均为有限数时返回非零值，否则返回 0
 */
static int Gimbal_Math_Is_Finite_3(float x, float y, float z)
{
    return isfinite(x) && isfinite(y) && isfinite(z);
}

/**
 * @brief 计算阻力幅值二次拟合曲线 T=a0+a1*w+a2*w^2
 * @param abs_omega 角速度绝对值，单位 rad/s
 * @param config 二次拟合系数配置
 * @return 尚未进行安全限幅的阻力扭矩幅值，单位 N*m
 */
static float Gimbal_Evaluate_Resistance_Polynomial(float abs_omega,
                                                   const Struct_Gimbal_Resist_High_Config* config)
{
    return config->coeff_a0
         + config->coeff_a1 * abs_omega
         + config->coeff_a2 * abs_omega * abs_omega;
}

/**
 * @brief 云台简易重力补偿
 * @details 假设底盘水平，仅考虑 Pitch 轴的重力矩补偿
 * @param pitch_angle Pitch 机械角 beta，单位 rad
 * @param config 简易重力补偿参数
 * @return Pitch 轴模型补偿扭矩，单位 N*m；输入非法时返回 0
 */
float Calculate_Gimbal_Simple_Gravity_Comp(float pitch_angle,
                                           const Struct_Gimbal_Gravity_Simple_Config* config)
{
    // 非法物理参数不参与控制，直接输出零扭矩，防止异常值向下游传播
    if (config == NULL
        || !isfinite(pitch_angle)
        || !isfinite(config->gravity_k)
        || !isfinite(config->offset_gamma)
        || config->gravity_k < 0.0f)
    {
        return 0.0f;
    }

    /*
     * 静力平衡关系为：q + k*cos(beta+gamma) = 0，
     * 因此模型坐标系中的补偿扭矩 q 必须取负号
     * 若电机实际正方向相反，应在最终电机映射层乘安装方向符号
     */
    return -config->gravity_k * cosf(pitch_angle + config->offset_gamma);
}

/**
 * @brief 云台一般（全局）重力补偿
 * @details 考虑底盘倾角以及整车在三维空间中的姿态，分别计算Yaw和Pitch的重力矩前馈
 * @param chassis_imu 底盘 IMU 姿态；本算法使用其中的 Roll 和 Pitch，单位 rad
 * @param encoder 云台相对底盘的 Yaw/Pitch 机械角，单位 rad
 * @param config 负载质量、重心位置及转轴相对位置配置
 * @param output_torque 输出的 Yaw/Pitch 模型补偿扭矩，单位 N*m
 */
void Calculate_Gimbal_General_Gravity_Comp(const Struct_IMU_Data* chassis_imu,
                                           const Struct_Gimbal_Encoder_Data* encoder,
                                           const Struct_Gimbal_Gravity_General_Config* config,
                                           Struct_Gimbal_Comp_Torque* output_torque)
{
    // 无论配置是否有效，只要输出指针有效，就保证不会残留上一次的补偿值
    if (output_torque == NULL) return;
    output_torque->yaw_torque = 0.0f;
    output_torque->pitch_torque = 0.0f;

    // 任一输入缺失、包含非有限数或使用负质量时，都保持安全的零输出
    if (chassis_imu == NULL || encoder == NULL || config == NULL
        || !isfinite(chassis_imu->Roll)
        || !isfinite(chassis_imu->Pitch)
        || !Gimbal_Math_Is_Finite_3(encoder->Yaw, encoder->Pitch, config->mass)
        || !Gimbal_Math_Is_Finite_3(config->r_P_Y_x,
                                    config->r_P_Y_y,
                                    config->r_P_Y_z)
        || !Gimbal_Math_Is_Finite_3(config->r_Y_C_x,
                                    config->r_Y_C_y,
                                    config->r_Y_C_z)
        || config->mass < 0.0f)
    {
        return;
    }

    // 零质量是合法配置，其重力矩恒为零，可直接结束计算
    if (config->mass == 0.0f) return;

    /*
     * 所有运算均使用栈上标量，避免原实现每周期进行多次calloc/free
     * 这里沿用alg_rotation_matrix.c中的内旋约定：R_OC=Rz(yaw)*Ry(pitch)*Rx(roll)
     * 世界重力g_O=[0,0,-g]投影到底盘后与底盘Yaw角无关，因此只需Roll/Pitch
     */
    const float sin_chassis_pitch = sinf(chassis_imu->Pitch);
    const float cos_chassis_pitch = cosf(chassis_imu->Pitch);
    const float sin_chassis_roll = sinf(chassis_imu->Roll);
    const float cos_chassis_roll = cosf(chassis_imu->Roll);

    // 第一步：将世界系 O 中的重力加速度投影到底盘系 C：g_C = (^O_C)^T * g_O
    const float g_C_x = GIMBAL_GRAVITY_CONSTANT * sin_chassis_pitch;
    const float g_C_y = -GIMBAL_GRAVITY_CONSTANT
                      * cos_chassis_pitch * sin_chassis_roll;
    const float g_C_z = -GIMBAL_GRAVITY_CONSTANT
                      * cos_chassis_pitch * cos_chassis_roll;

    // 第二步：将 g_C 投影到 Yaw 系 Y，即绕 Yaw 轴反向旋转 encoder->Yaw
    // g_Y = (^C_Y)^T * g_C
    const float sin_yaw = sinf(encoder->Yaw);
    const float cos_yaw = cosf(encoder->Yaw);
    const float g_Y_x = cos_yaw * g_C_x + sin_yaw * g_C_y;
    const float g_Y_y = -sin_yaw * g_C_x + cos_yaw * g_C_y;
    const float g_Y_z = g_C_z;

    // 第三步：将 g_Y 投影到 Pitch 负载系 P，即绕 Pitch 轴反向旋转 encoder->Pitch
    // g_P = (^Y_P)^T * g_Y
    const float sin_pitch = sinf(encoder->Pitch);
    const float cos_pitch = cosf(encoder->Pitch);
    const float g_P_x = cos_pitch * g_Y_x - sin_pitch * g_Y_z;
    const float g_P_y = g_Y_y;
    const float g_P_z = sin_pitch * g_Y_x + cos_pitch * g_Y_z;
    (void)g_P_y; // 当前只取 Pitch 转轴的 Y 分量；保留该量以便与完整向量推导对应

    /*
     * Pitch补偿：n_P = -m*(g_P x r_P_Y)，只取Pitch转轴Y分量
     * r_P_Y采用“重心 -> 转轴参考点”方向，因此公式中的负号不能删除
     */
    const float g_P_cross_r_P_Y_y = g_P_z * config->r_P_Y_x
                                  - g_P_x * config->r_P_Y_z;
    output_torque->pitch_torque = -config->mass * g_P_cross_r_P_Y_y;

    /*
     * r_Y_P_C = ^Y_P*r_P_Y + r_Y_C
     * Yaw补偿只需要(g_Y x r_Y_P_C)的Z分量，因此无需计算r_Y_P_C_z
     */
    const float r_Y_P_C_x = cos_pitch * config->r_P_Y_x
                          + sin_pitch * config->r_P_Y_z
                          + config->r_Y_C_x;
    const float r_Y_P_C_y = config->r_P_Y_y + config->r_Y_C_y;
    const float g_Y_cross_r_Y_P_C_z = g_Y_x * r_Y_P_C_y
                                    - g_Y_y * r_Y_P_C_x;
    output_torque->yaw_torque = -config->mass * g_Y_cross_r_Y_P_C_z;
}

/**
 * @brief 云台单轴低配版阻力补偿
 * @details 采用 t * sgn(w) 配合零点一阶连续化。常用于云台自由转动的 Yaw 轴
 * @param target_omega 用于判断摩擦方向的角速度，单位 rad/s
 * @param config 恒定阻力幅值和过零连续化阈值
 * @return 与 target_omega 同向的模型补偿扭矩，单位 N*m；配置非法时返回 0
 */
float Calculate_Gimbal_Axis_Resist_Low(float target_omega,
                                       const Struct_Gimbal_Resist_Low_Config* config)
{
    if (config == NULL
        || !isfinite(target_omega)
        || !isfinite(config->constant_torque)
        || !isfinite(config->cont_threshold)
        || config->constant_torque < 0.0f
        || config->cont_threshold <= 0.0f)
    {
        return 0.0f;
    }

    // 阻力模型默认正、反转对称，先按速度绝对值计算幅值，最后再恢复方向
    float abs_omega = fabsf(target_omega);
    float torque = 0.0f;

    // 在零点到阈值之间做线性插值，使扭矩在w=0处连续并避免换向抽搐
    if (abs_omega <= config->cont_threshold)
    {
        torque = (config->constant_torque / config->cont_threshold) * abs_omega;
    }
    else
    {
        torque = config->constant_torque;
    }

    // 补偿方向与传入角速度同向，用于抵消与运动方向相反的阻力
    return torque * Gimbal_Math_Sign(target_omega);
}

/**
 * @brief 云台单轴高配版阻力补偿
 * @details 基于二次曲线 T = a0 + a1*w + a2*w^2 的阻力补偿，附带零点平滑与高速限幅
 * @param target_omega 用于查询拟合曲线并判断摩擦方向的角速度，单位 rad/s
 * @param config 二次曲线、有效速度区间和最大补偿扭矩配置
 * @return 与 target_omega 同向的模型补偿扭矩，单位 N*m；配置非法时返回 0
 */
float Calculate_Gimbal_Axis_Resist_High(float target_omega,
                                        const Struct_Gimbal_Resist_High_Config* config)
{
    if (config == NULL
        || !isfinite(target_omega)
        || !Gimbal_Math_Is_Finite_3(config->coeff_a0,
                                    config->coeff_a1,
                                    config->coeff_a2)
        || !Gimbal_Math_Is_Finite_3(config->cont_threshold,
                                    config->limit_threshold,
                                    config->max_torque)
        || config->cont_threshold <= 0.0f
        || config->limit_threshold <= config->cont_threshold
        || config->max_torque <= 0.0f)
    {
        return 0.0f;
    }

    // 拟合的是阻力幅值，因此分段曲线统一使用非负角速度
    float abs_omega = fabsf(target_omega);
    float torque = 0.0f;

    // 1. 过零区：连接 (0,0) 和多项式在 cont_threshold 处的值，保证换向连续
    if (abs_omega <= config->cont_threshold)
    {
        float t_boundary = Gimbal_Evaluate_Resistance_Polynomial(config->cont_threshold, config);
        t_boundary = Gimbal_Math_Clamp(t_boundary, 0.0f, config->max_torque);
        torque = (t_boundary / config->cont_threshold) * abs_omega;
    }
    // 2. 超出标定速度范围后固定使用边界值，禁止对二次曲线继续外推
    else if (abs_omega >= config->limit_threshold)
    {
        torque = Gimbal_Evaluate_Resistance_Polynomial(config->limit_threshold, config);
    }
    // 3. 正常二次多项式拟合区间
    else
    {
        torque = Gimbal_Evaluate_Resistance_Polynomial(abs_omega, config);
    }

    /*
     * 多项式系数异常或拟合区间内不单调时，速度钳位并不能保证扭矩安全；
     * 因此输出前再次限制为非负幅值且不超过电机允许的补偿上限
     */
    torque = Gimbal_Math_Clamp(torque, 0.0f, config->max_torque);

    // 恢复方向；硬件安装方向由最终电机映射层处理
    return torque * Gimbal_Math_Sign(target_omega);
}
