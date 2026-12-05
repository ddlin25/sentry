/**
 * @file shoot_control.h
 * @brief 发射机构控制接口 (DR16 遥控器)
 */
#pragma once

#include "comp_cmd.h"
#include "pid_device.h"

/**
 * @brief 初始化发射机构总线与电机（须在 CAN Start 之前调用）
 * @return OK 成功；其他为错误码
 */
err_t shoot_control_init(void);

/** 获取已初始化的共享电机总线，供 CAN1 云台注册电机。 */
dj_motor_bus_t* shoot_get_motor_bus(void);

/**
 * @brief 初始化发射电机 PID 参数
 * @details 摩擦轮 M3508 单速度环；拨弹 M2006 速度位置双环
 */
void shoot_speed_pid_init(void);

/**
 * @brief 发射模式控制主函数
 * @details 根据遥控器状态执行对应的发射控制逻辑
 */
void Shoot_Mode(void);
