//
// Created by 34285 on 2026/7/24.
//

#ifndef GIMBAL_ALG_GIMBAL_STABILIZATION_H
#define GIMBAL_ALG_GIMBAL_STABILIZATION_H

#include <stdint.h>
#include "alg_rotation_matrix.h"

/**
 * @brief 自稳补偿模式
 *
 * BASIC 模式只补偿底盘 Z 轴对 Yaw 的影响。
 * LINE_OF_SIGHT 模式增加 Pitch 角引起的 Yaw/Roll 耦合，用于尽量保持枪管视线相对大地不动。
 * 二维云台没有 Roll 自由度，因此无论使用哪种模式，都不能保持完整的三维姿态不变。
 */
typedef enum
{
    Gimbal_Stabilization_Mode_BASIC = 0,
    Gimbal_Stabilization_Mode_LINE_OF_SIGHT = 1,
} Enum_Gimbal_Stabilization_Mode;

/**
 * @brief 云台控制灵敏度及安全参数
 *
 * 单位约定：角度全部使用 rad，角速度全部使用 rad/s，时间全部使用 s。
 */
typedef struct
{
    float kx1; // 遥控器 Yaw 轴灵敏度：(rad/s) / 遥控器原始单位
    float kx2; // 鼠标 Yaw 轴灵敏度：(rad/s) / 鼠标原始单位
    float ky1; // 遥控器 Pitch 轴灵敏度：(rad/s) / 遥控器原始单位
    float ky2; // 鼠标 Pitch 轴灵敏度：(rad/s) / 鼠标原始单位
    float dt;  // 控制周期，单位 s，例如 0.001f

    float rc_deadband;    // 遥控器原始输入死区，<= 0 表示关闭
    float mouse_deadband; // 鼠标原始输入死区，<= 0 表示关闭

    float yaw_omega_limit;   // Yaw 最终参考角速度绝对值上限，rad/s；<= 0 表示不限幅
    float pitch_omega_limit; // Pitch 最终参考角速度绝对值上限，rad/s；<= 0 表示不限幅

    float yaw_angle_min;   // Yaw 目标角度下限，rad
    float yaw_angle_max;   // Yaw 目标角度上限，rad
    float pitch_angle_min; // Pitch 目标角度下限，rad
    float pitch_angle_max; // Pitch 目标角度上限，rad

    uint8_t yaw_angle_limit_enable;   // 非 0 时启用 Yaw 机械角度限位
    uint8_t pitch_angle_limit_enable; // 非 0 时启用 Pitch 机械角度限位

    Enum_Gimbal_Stabilization_Mode stabilization_mode;
} Struct_Gimbal_Config;

/**
 * @brief 遥控器与鼠标输入
 *
 * 这里保存的是原始输入量。若鼠标数据是“每个遥控数据包的位移增量”，上层必须保证不会在多个控制周期内重复消费同一个增量；
 * 更推荐在上层先换算为连续的角速度指令。
 */
typedef struct
{
    float rc_rx;   // 遥控器右摇杆 X 通道值
    float rc_ry;   // 遥控器右摇杆 Y 通道值
    float mouse_x; // 鼠标 X 通道值
    float mouse_y; // 鼠标 Y 通道值
} Struct_Gimbal_RC_Input;

/**
 * @brief 云台电机当前状态
 *
 * yaw_angle 必须是 Yaw 相对底盘的机械角 alpha；pitch_angle 是 Pitch 机械角 beta。
 * 两者都必须已经处理好编码器零偏、电机方向和减速比，并使用 rad。
 */
typedef struct
{
    float yaw_angle;   // Yaw 轴当前机械角 alpha，rad
    float pitch_angle; // Pitch 轴当前机械角 beta，rad
} Struct_Gimbal_Motor_State;

/**
 * @brief 云台控制输出
 */
typedef struct
{
    float yaw_target_omega;   // 操作手给出的 Yaw 电机角速度，rad/s
    float pitch_target_omega; // 操作手给出的 Pitch 电机角速度，rad/s

    float yaw_comp_omega;   // 底盘运动产生的 Yaw 自稳补偿角速度，rad/s
    float pitch_comp_omega; // 底盘运动产生的 Pitch 自稳补偿角速度，rad/s

    // 这两个量既是目标角度的导数，也应送入串级控制器的速度前馈端。
    float yaw_ff_omega;   // 限幅后的 Yaw 最终参考角速度，rad/s
    float pitch_ff_omega; // 限幅后的 Pitch 最终参考角速度，rad/s

    float yaw_target_angle;   // 积分得到的 Yaw 电机目标角度，rad
    float pitch_target_angle; // 积分得到的 Pitch 电机目标角度，rad
} Struct_Gimbal_Control_Output;

/**
 * @brief 云台自稳控制句柄
 */
typedef struct
{
    Struct_Gimbal_Config config;
    Struct_Gimbal_Control_Output output;

    // 上电或模式切换后，必须先把目标角同步到当前机械角，避免云台突然回零。
    uint8_t target_synced;
} Struct_Gimbal_Stabilization;

/**
 * @brief 初始化云台自稳控制器
 *
 * 初始化后 target_synced 为 0，第一次收到有效电机角度时会自动同步；
 * 模式切换时仍建议显式调用 Gimbal_Stabilization_Sync_Target()。
 */
void Gimbal_Stabilization_Init(Struct_Gimbal_Stabilization *controller,
                               float kx1, float kx2, float ky1, float ky2, float dt);

/**
 * @brief 设置输入死区
 */
void Gimbal_Stabilization_Set_Input_Deadband(Struct_Gimbal_Stabilization *controller,
                                             float rc_deadband, float mouse_deadband);

/**
 * @brief 设置最终参考角速度限幅
 */
void Gimbal_Stabilization_Set_Rate_Limits(Struct_Gimbal_Stabilization *controller,
                                          float yaw_omega_limit, float pitch_omega_limit);

/**
 * @brief 设置 Yaw 机械角度限位
 * @note 启用前必须确认当前目标角位于 [min_angle, max_angle] 内。
 */
void Gimbal_Stabilization_Set_Yaw_Angle_Limit(Struct_Gimbal_Stabilization *controller,
                                              float min_angle, float max_angle, uint8_t enable);

/**
 * @brief 设置 Pitch 机械角度限位
 * @note 建议实车必须配置；启用前必须确认当前目标角位于 [min_angle, max_angle] 内。
 */
void Gimbal_Stabilization_Set_Pitch_Angle_Limit(Struct_Gimbal_Stabilization *controller,
                                                float min_angle, float max_angle, uint8_t enable);

/**
 * @brief 选择基础补偿或完整视线补偿模式
 */
void Gimbal_Stabilization_Set_Mode(Struct_Gimbal_Stabilization *controller,
                                   Enum_Gimbal_Stabilization_Mode mode);

/**
 * @brief 将目标角同步为电机当前角度，并清零瞬时角速度
 *
 * 应在首次使能、失能恢复、控制模式切换以及编码器重新标零后调用。
 */
void Gimbal_Stabilization_Sync_Target(Struct_Gimbal_Stabilization *controller,
                                      const Struct_Gimbal_Motor_State *motor_state);

/**
 * @brief 使目标角同步状态失效；下次获得有效电机角度时会重新同步
 */
void Gimbal_Stabilization_Invalidate_Target(Struct_Gimbal_Stabilization *controller);

void Calculate_Gimbal_Target_Omega(Struct_Gimbal_Stabilization *controller,
                                   const Struct_Gimbal_RC_Input *rc_input);

void Calculate_Gimbal_Compensation_Omega(Struct_Gimbal_Stabilization *controller,
                                         const Struct_IMU_Data *chassis_imu,
                                         const Struct_Gimbal_Motor_State *motor_state);

void Calculate_Gimbal_Final_Control_Command(Struct_Gimbal_Stabilization *controller);

/**
 * @brief 单周期更新接口，按正确顺序完成输入、补偿、限幅和积分
 *
 * @param dt_this_cycle 本周期实际时长，单位 s；传入有效正数时会更新 controller->config.dt
 * @return 1 表示成功得到有效输出，0 表示参数/电机反馈无效，输出已安全清零
 */
uint8_t Gimbal_Stabilization_Update(Struct_Gimbal_Stabilization *controller,
                                    const Struct_Gimbal_RC_Input *rc_input,
                                    const Struct_IMU_Data *chassis_imu,
                                    const Struct_Gimbal_Motor_State *motor_state,
                                    float dt_this_cycle);

#endif // GIMBAL_ALG_GIMBAL_STABILIZATION_H
