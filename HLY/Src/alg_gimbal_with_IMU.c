//
// Created by 34285 on 2026/7/22.
//
#include "alg_gimbal_with_IMU.h"

/**
 * @brief 初始化云台控制器参数及变量
 *
 * @param gimbal 云台控制器结构体指针
 */
void Gimbal_Controller_Init(Struct_Gimbal_Controller *gimbal)
{
    // 实际使用中请调用 PID_Init 函数为4个PID分配具体的 k_p, k_i, k_d 等参数
    // 此处仅做内部变量归零初始化

    gimbal->Yaw_Feedforward_Omega = 0.0f;
    gimbal->Yaw_Feedforward_Current = 0.0f;
    gimbal->Pitch_Feedforward_Omega = 0.0f;
    gimbal->Pitch_Feedforward_Current = 0.0f;

    gimbal->Yaw_Now_Omega = 0.0f;
    gimbal->Pitch_Now_Omega = 0.0f;

    gimbal->Yaw_Output_Current = 0.0f;
    gimbal->Pitch_Output_Current = 0.0f;
}

/**
 * @brief 结合底盘与云台陀螺仪，计算云台 Yaw 和 Pitch 电机的实际真实角速度
 *
 * 消除由于底盘运动带来的耦合角速度，提取电机真实旋转速度
 *
 * @param chassis_imu 底盘IMU数据指针
 * @param gimbal_imu 云台IMU(Pitch端)数据指针
 * @param encoder_data 云台电机编码器数据指针 (提供alpha, beta角度)
 * @param yaw_omega 结算出的 Yaw 轴真实角速度指针 (对应 alpha_dot)
 * @param pitch_omega 结算出的 Pitch 轴真实角速度指针 (对应 beta_dot)
 */
void Calculate_Gimbal_Motor_Omega(Struct_IMU_Data *chassis_imu, Struct_IMU_Data *gimbal_imu,
                                  Struct_Gimbal_Encoder_Data *encoder_data, float *yaw_omega, float *pitch_omega)
{
    // 1. 获取电机当前角度 (alpha为Yaw角, beta为Pitch角)
    float alpha = encoder_data->Yaw;
    float beta = encoder_data->Pitch;

    // 2. 获取底盘陀螺仪角速度 (^C_omega)
    float c_omega_x = chassis_imu->Gyro_X;
    float c_omega_y = chassis_imu->Gyro_Y;
    float c_omega_z = chassis_imu->Gyro_Z;

    // 3. 获取云台陀螺仪角速度 (^P_omega)
    float p_omega_x = gimbal_imu->Gyro_X;
    float p_omega_y = gimbal_imu->Gyro_Y;
    float p_omega_z = gimbal_imu->Gyro_Z;

    // 4. 计算 Yaw 轴电机真实角速度
    *yaw_omega = -c_omega_z - p_omega_x * sinf(beta) + p_omega_z * cosf(beta);

    // 5. 计算 Pitch 轴电机真实角速度
    *pitch_omega = sinf(alpha) * c_omega_x - cosf(alpha) * c_omega_y + p_omega_y;
}

/**
 * @brief 云台串级PID控制循环
 *
 * Target_Angle -> [角度环PID] -> Target_Omega (+ 前馈) -> [速度环PID] -> Target_Current (+ 前馈) -> Output_Current
 *
 * @param gimbal 云台控制器结构体指针
 * @param target_yaw_angle Yaw轴目标绝对角度
 * @param target_pitch_angle Pitch轴目标绝对角度
 * @param now_yaw_angle Yaw轴当前绝对角度
 * @param now_pitch_angle Pitch轴当前绝对角度
 */
void Gimbal_Control_Loop(Struct_Gimbal_Controller *gimbal, float target_yaw_angle, float target_pitch_angle,
                         float now_yaw_angle, float now_pitch_angle)
{
    // ================== Yaw 轴控制 ==================
    // 1. 闭环角度控制
    PID_Set_Target(&(gimbal->PID_Yaw_Angle), target_yaw_angle);
    PID_Set_Now(&(gimbal->PID_Yaw_Angle), now_yaw_angle);
    PID_TIM_Adjust_PeriodElapsedCallback(&(gimbal->PID_Yaw_Angle));

    // 2. 闭环速度控制
    // 速度环目标值 = 角度环PID输出量 + 速度前馈控制量
    float yaw_target_omega = PID_Get_Out(&(gimbal->PID_Yaw_Angle)) + gimbal->Yaw_Feedforward_Omega;
    PID_Set_Target(&(gimbal->PID_Yaw_Speed), yaw_target_omega);
    // 此处的 Now_Omega 需要在此函数被调用前，通过 Calculate_Gimbal_Motor_Omega 更新到结构体中
    PID_Set_Now(&(gimbal->PID_Yaw_Speed), gimbal->Yaw_Now_Omega);
    PID_TIM_Adjust_PeriodElapsedCallback(&(gimbal->PID_Yaw_Speed));

    // 3. 开环电流控制
    // 最终输出电流 = 速度环PID输出量 + 电流前馈控制量
    gimbal->Yaw_Output_Current = PID_Get_Out(&(gimbal->PID_Yaw_Speed)) + gimbal->Yaw_Feedforward_Current;


    // ================== Pitch 轴控制 ==================
    // 1. 闭环角度控制
    PID_Set_Target(&(gimbal->PID_Pitch_Angle), target_pitch_angle);
    PID_Set_Now(&(gimbal->PID_Pitch_Angle), now_pitch_angle);
    PID_TIM_Adjust_PeriodElapsedCallback(&(gimbal->PID_Pitch_Angle));

    // 2. 闭环速度控制
    float pitch_target_omega = PID_Get_Out(&(gimbal->PID_Pitch_Angle)) + gimbal->Pitch_Feedforward_Omega;
    PID_Set_Target(&(gimbal->PID_Pitch_Speed), pitch_target_omega);
    PID_Set_Now(&(gimbal->PID_Pitch_Speed), gimbal->Pitch_Now_Omega);
    PID_TIM_Adjust_PeriodElapsedCallback(&(gimbal->PID_Pitch_Speed));

    // 3. 开环电流控制
    gimbal->Pitch_Output_Current = PID_Get_Out(&(gimbal->PID_Pitch_Speed)) + gimbal->Pitch_Feedforward_Current;
}
