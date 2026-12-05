/**
 * @file gimbal_control.h
 * @brief 云台控制接口 (DR16 遥控器)
 */
#pragma once

#include "bsp_can.h"
#include "dj_motor_ctrl.h"
#include "pid_device.h"

/** 在 CAN 启动前注册小 yaw GM6020、CAN1 pitch DM4310 与 CAN2 大 yaw DM4310。 */
err_t gimbal_control_init(dj_motor_bus_t* can1_motor_bus,
                          STM32CAN_t* can1,
                          STM32CAN_t* can2);

/** 初始化小 yaw 原有 PID 与 pitch 独立位置 PID。 */
void gimbal_speed_pid_init(void);

/** 获取小 yaw 的 PID 设备：索引 0 返回设备，其他索引返回 NULL。
 *  调用前须完成 gimbal_control_init() 和 gimbal_speed_pid_init()。 */
pid_device_t* gimbal_get_pid_device(uint8_t motor_index);

/** 执行一轮 DR16 云台控制。 */
void Gimbal_Mode(void);
