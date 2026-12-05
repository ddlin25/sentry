# gimbal_task

云台控制任务.使用 `main.c`/`can_device` 已注册并启动的 CAN 设备,初始化速度环 PID 后以 2ms 周期执行云台控制.

## 任务流程

```c
void gimbal_task(void* argument) {
  gimbal_status = OK;
  gimbal_speed_pid_init();           /* 初始化云台电机 PID */

  while (1) {
    Gimbal_Mode();                   /* 根据遥控器状态执行云台控制 */
    vTaskDelay(pdMS_TO_TICKS(2U));   /* 2ms 控制周期 */
  }
}
```

## 对外接口

| 接口 | 说明 |
| --- | --- |
| `void gimbal_task(void* argument)` | 任务入口,CubeMX 在 `freertos.c` 中创建同名线程 |
| `volatile err_t gimbal_status` | 任务状态:初始 `PENDING`,进入主循环前置为 `OK` |

## 依赖模块

- `calculate/dr16_calculate/gimbal_control_dr16`:`gimbal_speed_pid_init()` / `Gimbal_Mode()`
- `app/can_device`:CAN 设备注册与启动(调度器启动前)

## 注意事项

- `Gimbal_Mode()` 控制 CAN1 上的小 yaw 1 号 GM6020;电机在 `can_device` 的注册流程中加入共享总线.
- 当前 PID 类型和参数沿用云台模块已有配置,尚未进行实车整定.
