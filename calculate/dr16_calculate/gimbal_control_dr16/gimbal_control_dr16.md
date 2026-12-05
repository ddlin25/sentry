# gimbal_control_dr16

云台控制模块(DR16 遥控器).当前只管理 CAN1 上的小 yaw 1 号 GM6020,使用现有增量式 PID 做速度/位置双环,遥控数据来自全局 `dr16` 对象.

## 电机配置

| 机构 | 电机 | 设备 ID | CAN 总线 | 控制组 |
| --- | --- | --- | --- | --- |
| 小 yaw | GM6020 | 1 | CAN1 共享电机总线 | 0x1FF |

`reversed` 参数当前为 `false`.CAN1 电机总线由发射机构初始化,云台加入同一总线.

## API

| 函数 | 说明 |
| --- | --- |
| `err_t gimbal_control_init(dj_motor_bus_t*)` | 把小 yaw 1 号 GM6020 注册到共享 CAN1 总线,在 CAN 启动前调用 |
| `void gimbal_speed_pid_init(void)` | 按现有参数初始化增量式 PID 实例 |
| `pid_device_t* gimbal_get_pid_device(index)` | 索引 0 返回小 yaw PID 设备,其他索引返回 NULL |
| `void Gimbal_Mode(void)` | 2ms 周期处理遥控器和小 yaw 电机控制 |

## PID 参数

左拨杆中档使能小 yaw,右摇杆 X 轴按每秒最多 90 度调整目标角度;死区为 0.05.位置环和速度环的输出滤波时间常数设为 0.02 秒.其他左拨杆档位、遥控器离线或电机反馈超时会发送零命令.目标限制暂用编码器 3800 至 4800 对应的角度,须按实际机械限位确认.位置环与速度环沿用本模块现有 PID 类型和增益,详见 [pid_device](../../../app/pid_device/pid_device.md)。

速度环与位置环均启用 `PID_INC_INTEGRAL_LIMIT | PID_INC_DERIVATIVE_ON_MEASUREMENT | PID_INC_OUTPUT_FILTER | PID_INC_DERIVATIVE_FILTER`:

| 电机 | 环 | Kp | MaxOut |
| --- | --- | --- | --- |
| 小 yaw(1 号) | 速度环 | 480.0 | 12000(积分限幅 3000) |
| 小 yaw(1 号) | 位置环 | 120.0 | 12000(积分限幅 3000) |

## 注意事项

- 依赖 `dr16_task` 提供的全局 `DR16_t* dr16`.
- 电机方向、软限位和 PID 效果仍需在确认机械安全后实测.
- 增量式 PID 的用法见 [`arithmetic/pid/pid_incremental/pid_incremental.md`](../../../arithmetic/pid/pid_incremental/pid_incremental.md).
