//
// Created by 34285 on 2026/7/24.
//
#include "app_control_logic.h"

/**
 * @brief 系统状态初始化
 */
void System_State_Init(Struct_System_State* sys_state)
{
    if (sys_state == NULL) return;

    sys_state->main_control_mode = Main_Control_DISABLE;
    sys_state->power_mode = Power_Mode_NORMAL;
    sys_state->auto_aim_mode = Auto_Aim_ARMOR;
    sys_state->rune_state_timer = 0;

    // 云台相关初始化
    sys_state->gimbal_mode = Gimbal_Mode_SPEED;
    sys_state->gimbal_control_src = 0;
    sys_state->gimbal_turn_timer = 0;

    // 各系统可信度及默认状态初始化
    sys_state->vision_trusted = 1;       // 视觉可信：默认状态
    sys_state->super_cap_trusted = 1;    // 超级电容可信：默认状态
    sys_state->referee_trusted = 1;      // 裁判系统可信：默认状态
    sys_state->team_color = Team_RED;    // 默认红方
    sys_state->chassis_priority = Priority_HP;
    sys_state->shooter_priority = Priority_COOLING;
    sys_state->operator_level = 1;
}

/**
 * @brief 控制策略核心状态机与逻辑更新
 * 包含遥控器选择、键鼠宏设定、底盘运动及云台自瞄逻辑
 */
void System_Strategy_Update(const Struct_Remote_Data* remote,
                            const Struct_Keyboard_Data* keyboard,
                            const Struct_Mouse_Data* mouse,
                            const Struct_Vision_Data* vision,
                            Struct_System_State* sys_state,
                            Struct_Chassis_Target* chassis_target,
                            Struct_Shooter_Target* shooter_target,
                            Struct_Gimbal_Target* gimbal_target)
{
    if (!remote || !keyboard || !mouse || !vision || !sys_state || !chassis_target || !shooter_target || !gimbal_target)
    {
        return;
    }

    // ==============================================================
    // 1. 遥控器逻辑 —— 控制端选择
    // ==============================================================
    if (remote->is_offline || remote->left_switch == Switch_DOWN)
    {
        // 失能状态：遥控器离线或拨码开关在最下
        sys_state->main_control_mode = Main_Control_DISABLE;
        // 各个电机输出值需在底层设为0或下电
        chassis_target->vx = 0; chassis_target->vy = 0; chassis_target->omega = 0;
        gimbal_target->yaw_v_target = 0; gimbal_target->pitch_v_target = 0;
        return; // 失能时直接返回，不再响应其余逻辑，用于防疯车快速切断
    }
    else if (remote->left_switch == Switch_MID)
    {
        sys_state->main_control_mode = Main_Control_OPERATOR;
    }
    else if (remote->left_switch == Switch_UP)
    {
        sys_state->main_control_mode = Main_Control_AUTOAIM;
    }

    // 维持一键调头计时器更新 (假设1kHz调用, dt=1ms)
    if (sys_state->gimbal_turn_timer > 0)
    {
        sys_state->gimbal_turn_timer--;
    }
    gimbal_target->trigger_turn_around = 0; // 单次触发标志位清零

    // ==============================================================
    // 2. 模块与整车控制宏逻辑 (组合键 Ctrl + Shift + 任意键)
    // ==============================================================
    uint8_t is_ctrl_shift_held = (keyboard->Ctrl == KEY_HOLD && keyboard->Shift == KEY_HOLD);

    if (is_ctrl_shift_held)
    {
        // 视觉可信情况切换, Ctrl+Shift+V【按下】
        if (keyboard->V == KEY_PRESSED)
        {
            sys_state->vision_trusted = !sys_state->vision_trusted;
        }

        // 裁判系统不可信触发系 (Q/W/E/R/F 触发后统一导致裁判系统不可信)
        if (keyboard->Q == KEY_PRESSED) {
            sys_state->team_color = (sys_state->team_color == Team_RED) ? Team_BLUE : Team_RED;
            sys_state->referee_trusted = 0;
        }
        if (keyboard->W == KEY_PRESSED) {
            sys_state->chassis_priority = (sys_state->chassis_priority == Priority_HP) ? Priority_POWER : Priority_HP;
            sys_state->referee_trusted = 0;
        }
        if (keyboard->E == KEY_PRESSED) {
            sys_state->shooter_priority = (sys_state->shooter_priority == Priority_COOLING) ? Priority_BURST : Priority_COOLING;
            sys_state->referee_trusted = 0;
        }
        if (keyboard->R == KEY_PRESSED && sys_state->operator_level < 3) {
            sys_state->operator_level++;
            sys_state->referee_trusted = 0;
        }
        if (keyboard->F == KEY_PRESSED && sys_state->operator_level > 1) {
            sys_state->operator_level--;
            sys_state->referee_trusted = 0;
        }

        // 超级电容/复位/裁判可信恢复
        if (keyboard->C == KEY_PRESSED) sys_state->super_cap_trusted = !sys_state->super_cap_trusted;
        if (keyboard->X == KEY_PRESSED) sys_state->referee_trusted = 1;
        if (keyboard->Z == KEY_PRESSED) { /* HAL_NVIC_SystemReset(); */ }
    }

    // ==============================================================
    // 3. 云台自瞄判断与控制逻辑 (鼠标与G键)
    // ==============================================================
    // 一键调头, G【按下】(非组合键时)
    if (!is_ctrl_shift_held && keyboard->G == KEY_PRESSED)
    {
        gimbal_target->trigger_turn_around = 1;
        sys_state->gimbal_turn_timer = 1500; // 未来 1.5s 内强制为角度控制
    }

    // 判断当前是否开启自瞄逻辑 (右键按住 或 拨码开关在上)
    uint8_t is_auto_aim_active = (mouse->Right_Button == KEY_HOLD) || (sys_state->main_control_mode == Main_Control_AUTOAIM);

    if (is_auto_aim_active)
    {
        // 只要触发自瞄逻辑（无论视觉是否可信），云台均切为角度控制
        sys_state->gimbal_mode = Gimbal_Mode_ANGLE;

        // 视觉可信且识别到目标 -> 视觉控制云台；否则 -> 操作手控制云台
        if (sys_state->vision_trusted && vision->is_target_recognized)
        {
            sys_state->gimbal_control_src = 1; // 视觉自瞄控制
        }
        else
        {
            sys_state->gimbal_control_src = 0; // 视觉不可信或丢失目标，保留云台角度环但由操作手控制
        }
    }
    else
    {
        // 常规模式，默认状态
        sys_state->gimbal_mode = Gimbal_Mode_SPEED;
        sys_state->gimbal_control_src = 0; // 云台由操作手控制
    }

    // 一键调头后的 1.5s 内，强制云台为位控（角度控制）
    if (sys_state->gimbal_turn_timer > 0)
    {
        sys_state->gimbal_mode = Gimbal_Mode_ANGLE;
        sys_state->gimbal_control_src = 0; // 此时不可触发自瞄（通常调头是为了跑路）
    }

    // --- 云台目标值结算 ---
    if (sys_state->gimbal_control_src == 0)
    {
        // 操作手控制
        if (sys_state->gimbal_mode == Gimbal_Mode_SPEED)
        {
            // 速控：直接对应键鼠通道值乘上一个系数
            gimbal_target->yaw_v_target = mouse->x * W_MAX;
            gimbal_target->pitch_v_target = mouse->y * W_MAX;

            gimbal_target->yaw_angle_increment = 0;
            gimbal_target->pitch_angle_increment = 0;
        }
        else
        {
            // 位控：通道值 * 系数 * 控制周期，底层需加到上一时刻目标值上
            gimbal_target->yaw_angle_increment = mouse->x * K_ANGLE * DT;
            gimbal_target->pitch_angle_increment = mouse->y * K_ANGLE * DT;

            gimbal_target->yaw_v_target = 0;
            gimbal_target->pitch_v_target = 0;
        }
    }
    else
    {
        // 视觉控制 (一定是位控)
        // 底层逻辑: 接收到视觉数据时刻的当前角度值 + 视觉传来的角度差值
        gimbal_target->yaw_angle_absolute = vision->target_yaw_angle;
        gimbal_target->pitch_angle_absolute = vision->target_pitch_angle;
    }

    // ==============================================================
    // 4. 底盘及其他逻辑保留 (功率、能量机关、WSAD运动等)
    // ==============================================================
    // ... [底盘功率限制及 WSAD、QE 运动解算逻辑与原代码保持一致] ...

    if (!is_ctrl_shift_held && keyboard->V == KEY_PRESSED)
    {
        if (sys_state->auto_aim_mode == Auto_Aim_ARMOR) {
            sys_state->auto_aim_mode = Auto_Aim_RUNE;
            sys_state->rune_state_timer = 0;
        } else {
            sys_state->auto_aim_mode = Auto_Aim_ARMOR;
        }
    }

    // [其余原有的能量机关退出逻辑、跟随逻辑在此处继续执行...]
}