//
// Created by 34285 on 2026/7/24.
//

#ifndef GIMBAL_ALG_RESISTANCE_AND_GRAVITY_COMPENSATION_H
#define GIMBAL_ALG_RESISTANCE_AND_GRAVITY_COMPENSATION_H

#include "alg_rotation_matrix.h"

// 标准重力加速度，单位 m/s^2
#define GIMBAL_GRAVITY_CONSTANT 9.80665f

/**
 * @note 本模块中的角度统一使用 rad，角速度统一使用 rad/s，长度统一使用 m，质量统一使用 kg，函数输出统一为模型坐标系下的 N*m。
 * @note 电机安装方向、减速比、力矩常数等硬件符号应在“模型扭矩 -> 电机指令”的映射层统一处理，
 *       不要通过把质量、gravity_k 等物理参数设为负数来修正。
 */

/**
 * @brief 云台简易重力补偿配置参数
 */
typedef struct
{
    float gravity_k;      // 非负重力矩系数 k = m * g * r，单位 N*m（需标定）
    float offset_gamma;   // 重心相对枪线的偏移角 gamma，单位 rad
} Struct_Gimbal_Gravity_Simple_Config;

/**
 * @brief 云台一般（全局）重力补偿配置参数
 */
typedef struct
{
    float mass;           // Pitch轴固连负载总质量，必须 >= 0，单位 kg

    /*
     * r_P_Y：在P系下，从Pitch负载重心(P原点)指向Y原点/转轴参考点的向量。
     * 该向量必须在“Pitch编码器零位对应的固连坐标系”中标定，因此重心相对
     * 枪线的偏角 gamma 已包含在 xyz 三个分量中；一般重力算法只旋转 beta，
     * 不应再额外把 gamma 加到 Pitch 角上。
     */
    float r_P_Y_x;
    float r_P_Y_y;
    float r_P_Y_z;

    /*
     * r_Y_C：在Y系下，从Y原点指向C原点的向量。
     * 为使 Z 分量投影等价于 Yaw 电机轴扭矩，C原点必须位于Yaw转轴线上；
     * 常规同轴云台应满足 r_Y_C_x = r_Y_C_y = 0。
     */
    float r_Y_C_x;
    float r_Y_C_y;
    float r_Y_C_z;
} Struct_Gimbal_Gravity_General_Config;

/**
 * @brief 云台低配版阻力补偿参数（用于Yaw轴等自由转动轴）
 */
typedef struct
{
    float constant_torque;      // 非负恒定阻力补偿幅值，单位 N*m
    float cont_threshold;       // 过零连续化阈值，必须 > 0，单位 rad/s
} Struct_Gimbal_Resist_Low_Config;

/**
 * @brief 云台高配版阻力补偿参数（二次拟合曲线）
 */
typedef struct
{
    // 阻力幅值拟合：T = a0 + a1*|w| + a2*|w|^2。本模型默认正反转对称。
    float coeff_a0;
    float coeff_a1;
    float coeff_a2;
    float cont_threshold;       // 过零连续化阈值，必须 > 0，单位 rad/s
    float limit_threshold;      // 拟合角速度上限，必须 > cont_threshold，单位 rad/s
    float max_torque;           // 最终安全限幅，必须 > 0，单位 N*m
} Struct_Gimbal_Resist_High_Config;

/**
 * @brief 云台输出补偿扭矩结构体
 */
typedef struct
{
    float yaw_torque;           // Yaw轴模型补偿扭矩，单位 N*m
    float pitch_torque;         // Pitch轴模型补偿扭矩，单位 N*m
} Struct_Gimbal_Comp_Torque;

/**
 * @brief 水平底盘下的简易Pitch重力补偿
 * @return 模型坐标系补偿扭矩；输入或配置非法时返回0
 */
float Calculate_Gimbal_Simple_Gravity_Comp(float pitch_angle,
                                           const Struct_Gimbal_Gravity_Simple_Config* config);

/**
 * @brief 根据底盘姿态计算Yaw/Pitch重力补偿
 * @note 该函数仅补偿重力，不是完整的加速度/惯性补偿。完整加速度补偿还需要
 *       加速度计比力、IMU安装位置、角速度、角加速度和负载惯量等参数。
 * @note 输入或配置非法时输出清零。
 */
void Calculate_Gimbal_General_Gravity_Comp(const Struct_IMU_Data* chassis_imu,
                                           const Struct_Gimbal_Encoder_Data* encoder,
                                           const Struct_Gimbal_Gravity_General_Config* config,
                                           Struct_Gimbal_Comp_Torque* output_torque);

/**
 * @brief 恒定幅值的对称阻力前馈
 * @note target_omega可传目标角速度；若希望按真实摩擦状态补偿，也可由调用者传入低通滤波后的实际角速度。
 */
float Calculate_Gimbal_Axis_Resist_Low(float target_omega,
                                       const Struct_Gimbal_Resist_Low_Config* config);

/**
 * @brief 二次拟合的对称阻力前馈，包含过零连续化、速度钳位和扭矩安全限幅
 */
float Calculate_Gimbal_Axis_Resist_High(float target_omega,
                                        const Struct_Gimbal_Resist_High_Config* config);

#endif // GIMBAL_ALG_RESISTANCE_AND_GRAVITY_COMPENSATION_H
