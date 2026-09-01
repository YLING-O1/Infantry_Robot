//
// Created by 34285 on 2026/7/22.
//

#ifndef GIMBAL_ALG_GIMBAL_WITH_IMU_H
#define GIMBAL_ALG_GIMBAL_WITH_IMU_H

#include "alg_PID.h"
#include "alg_rotation_matrix.h"
#include <math.h>

/**
 * @brief 云台串级控制器结构体
 */
typedef struct
{
    // Yaw轴控制器
    Struct_PID PID_Yaw_Angle;
    Struct_PID PID_Yaw_Speed;

    // Pitch轴控制器
    Struct_PID PID_Pitch_Angle;
    Struct_PID PID_Pitch_Speed;

    // 前馈控制量
    float Yaw_Feedforward_Omega;
    float Yaw_Feedforward_Current;
    float Pitch_Feedforward_Omega;
    float Pitch_Feedforward_Current;

    // 计算出的实际角速度 (Now_Omega)
    float Yaw_Now_Omega;
    float Pitch_Now_Omega;

    // 最终输出电流 (Output_Current)
    float Yaw_Output_Current;
    float Pitch_Output_Current;

} Struct_Gimbal_Controller;

void Gimbal_Controller_Init(Struct_Gimbal_Controller *gimbal);
void Calculate_Gimbal_Motor_Omega(Struct_IMU_Data *chassis_imu, Struct_IMU_Data *gimbal_imu,
                                  Struct_Gimbal_Encoder_Data *encoder_data, float *yaw_omega, float *pitch_omega);
void Gimbal_Control_Loop(Struct_Gimbal_Controller *gimbal, float target_yaw_angle, float target_pitch_angle,
                         float now_yaw_angle, float now_pitch_angle);

#endif //GIMBAL_ALG_GIMBAL_WITH_IMU_H
