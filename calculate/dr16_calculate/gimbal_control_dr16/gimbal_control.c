/**
 * @file gimbal_control.c
 * @brief 云台电机注册与使能测试模块（仅保留注册、使能/失能与反馈读取，不含运动控制）。
 */
#include "gimbal_control.h"
#include "bsp_log.h"

#include <math.h>
#include <stdbool.h>

#include "dj_motor_ctrl.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "dr16.h"

extern DR16_t* dr16;

/* 云台电机对象：小 yaw(CAN1 GM6020)、pitch(CAN1 DM4310)、大 yaw(CAN2 DM4310)。 */
static dj_motor_bus_t* gimbal_bus;
static dj_motor_t gimbal_motor;
static STM32CAN_t* gimbal_can1;
static STM32CAN_t* gimbal_can2;
static motor_t* gimbal_pitch_motor;
static motor_t* gimbal_big_yaw_motor;

typedef struct {
  bool enabled;
  bool warning_reported;
  uint16_t retry_divider;
} dm_motor_enable_state_t;

static dm_motor_enable_state_t pitch_state;
static dm_motor_enable_state_t big_yaw_state;

#define GIMBAL_SMALL_YAW_MOTOR_ID (1U)
#define GIMBAL_FEEDBACK_TIMEOUT_MS (100U)
#define GIMBAL_DM_RETRY_DIVIDER (50U)     // 2 ms 周期下每 100 ms 重发一次使能或失能轮询。

err_t gimbal_control_init(dj_motor_bus_t* can1_motor_bus,
                          STM32CAN_t* can1,
                          STM32CAN_t* can2) {
  LOG_DEBUG("云台计算", "开始注册云台电机");
  if ((can1_motor_bus == NULL) || !can1_motor_bus->initialized ||
      (can1_motor_bus->can == NULL) || can1_motor_bus->can->started_ ||
      (can1 == NULL) || can1->started_ ||
      (can2 == NULL) || can2->started_) {
    LOG_ERROR("云台计算", "共享 CAN1/CAN2 电机总线未初始化或已经启动");
    return STATE_ERR;
  }

  gimbal_bus = can1_motor_bus;
  const err_t result = dj_motor_init(
      &gimbal_motor, gimbal_bus, DJ_MOTOR_GM6020,
      (uint8_t)GIMBAL_SMALL_YAW_MOTOR_ID, false);
  if (result != OK) {
    LOG_ERROR("云台计算", "小 yaw GM6020 注册失败，错误码=%d", (int)result);
    return result;
  }

  gimbal_can1 = can1;
  gimbal_pitch_motor = &motor[Motor1];
  gimbal_pitch_motor->ctrl.mode = mit_mode;
  pitch_state = (dm_motor_enable_state_t){0};

  gimbal_can2 = can2;
  gimbal_big_yaw_motor = &motor[Motor3];
  gimbal_big_yaw_motor->ctrl.mode = mit_mode;
  big_yaw_state = (dm_motor_enable_state_t){0};

  LOG_INFO("云台计算", "小 yaw GM6020 CAN1 ID=%u 注册完成",
           (unsigned)GIMBAL_SMALL_YAW_MOTOR_ID);
  LOG_INFO("云台计算", "pitch DM Motor1 CAN1 命令ID=0x%03X 反馈ID=0x%03X",
           (unsigned)gimbal_pitch_motor->id,
           (unsigned)gimbal_pitch_motor->mst_id);
  LOG_INFO("云台计算", "大 yaw DM Motor3 CAN2 命令ID=0x%03X 反馈ID=0x%03X",
           (unsigned)gimbal_big_yaw_motor->id,
           (unsigned)gimbal_big_yaw_motor->mst_id);
  return OK;
}

void gimbal_speed_pid_init(void) {
  /* 当前分支仅保留电机注册与使能，不启用 PID 闭环控制。 */
  LOG_DEBUG("云台计算", "当前分支仅保留云台电机注册与使能，跳过 PID 初始化");
}

pid_device_t* gimbal_get_pid_device(uint8_t motor_index) {
  (void)motor_index;
  return NULL;
}

static void gimbal_small_yaw_command_zero(void) {
  if ((gimbal_bus == NULL) || !gimbal_bus->initialized ||
      !gimbal_motor.initialized) {
    return;
  }
  (void)dj_motor_set_command(&gimbal_motor, 0);
  (void)dj_motor_force_flush_group(gimbal_bus, DJ_MOTOR_GROUP_1FF);
}

static bool gimbal_dm_feedback_is_fresh(const motor_t* m) {
  if ((m == NULL) || !m->feedback_valid) {
    return false;
  }
  return ((uint32_t)(HAL_GetTick() - m->last_feedback_tick) <=
          GIMBAL_FEEDBACK_TIMEOUT_MS) &&
         isfinite(m->para.pos);
}

static void gimbal_dm_send_zero_mit(STM32CAN_t* can, motor_t* m) {
  dm_motor_clear_para(m);
  dm_motor_ctrl_send(can, m);
}

static void gimbal_dm_update_enable(STM32CAN_t* can,
                                    motor_t* m,
                                    dm_motor_enable_state_t* state,
                                    const char* name,
                                    bool allow_enable) {
  if ((can == NULL) || (m == NULL) || (state == NULL)) {
    return;
  }

  if (!allow_enable) {
    if (state->enabled) {
      dm_motor_disable(can, m);
      state->enabled = false;
      state->retry_divider = 0U;
      LOG_INFO("云台计算", "%s 已失能", name);
    } else if (++state->retry_divider >= GIMBAL_DM_RETRY_DIVIDER) {
      /* 失能期间低频发送失能帧以维持反馈刷新，不上力。 */
      state->retry_divider = 0U;
      dm_motor_disable(can, m);
    }
    state->warning_reported = false;
    return;
  }

  const bool fresh = gimbal_dm_feedback_is_fresh(m);
  if (!state->enabled) {
    dm_motor_enable(can, m);
    state->enabled = true;
    state->retry_divider = 0U;
    LOG_INFO("云台计算", "%s 已请求使能 (命令ID=0x%03X 反馈ID=0x%03X)",
             name, (unsigned)m->id, (unsigned)m->mst_id);
    return;
  }

  if (!fresh || (m->para.state != 1)) {
    if (!fresh && !state->warning_reported) {
      LOG_WARN("云台计算", "等待 %s DM反馈，期望反馈ID=0x%03X",
               name, (unsigned)m->mst_id);
      state->warning_reported = true;
    }
    if (++state->retry_divider >= GIMBAL_DM_RETRY_DIVIDER) {
      state->retry_divider = 0U;
      dm_motor_enable(can, m);
    }
    return;
  }

  state->warning_reported = false;
  state->retry_divider = 0U;
  /* 使能状态下发送全零 MIT 帧（零力矩、零刚度），保持使能并刷新反馈。 */
  gimbal_dm_send_zero_mit(can, m);
}

void Gimbal_Mode(void) {
  static uint8_t last_mode = 0xFFU;
  static bool status_logged;
  static bool last_yaw_ok;
  static bool last_pitch_ok;
  static bool last_big_yaw_ok;
  static int last_pitch_st;
  static int last_big_yaw_st;
  static bool last_motors_enable;

  const bool remote_online = (dr16 != NULL) && dr16->online_;
  const bool motors_enable =
      remote_online && (dr16->dr16_cmd.sw_l == CMD_SW_MID);

  if (motors_enable) {
    if (last_mode != 1U) {
      LOG_INFO("云台计算", "左拨杆中档，云台 4310 电机使能（零力矩保持）");
      last_mode = 1U;
    }
  } else {
    const uint8_t mode = !remote_online ? 0U : 2U;
    if (last_mode != mode) {
      LOG_INFO("云台计算", "%s，云台 4310 电机失能",
               !remote_online ? "遥控器离线" : "左拨杆不在中档");
      last_mode = mode;
    }
  }

  /* 小 yaw 6020 仅注册与读反馈，始终发送零命令。 */
  gimbal_small_yaw_command_zero();

  /* CAN1 pitch 4310 与 CAN2 大 yaw 4310 统一按左拨杆中档使能/失能。 */
  gimbal_dm_update_enable(gimbal_can1, gimbal_pitch_motor, &pitch_state,
                          "pitch(CAN1)", motors_enable);
  gimbal_dm_update_enable(gimbal_can2, gimbal_big_yaw_motor, &big_yaw_state,
                          "大yaw(CAN2)", motors_enable);

  dj_motor_feedback_t yaw_fb = {0};
  const bool yaw_ok =
      gimbal_motor.initialized &&
      (dj_motor_get_feedback(&gimbal_motor, &yaw_fb) == OK) &&
      yaw_fb.valid &&
      dj_motor_is_online(&gimbal_motor, HAL_GetTick(),
                         GIMBAL_FEEDBACK_TIMEOUT_MS);
  const bool pitch_ok = gimbal_dm_feedback_is_fresh(gimbal_pitch_motor);
  const bool big_yaw_ok = gimbal_dm_feedback_is_fresh(gimbal_big_yaw_motor);
  const int pitch_st = pitch_ok ? gimbal_pitch_motor->para.state : -1;
  const int big_yaw_st = big_yaw_ok ? gimbal_big_yaw_motor->para.state : -1;

  if (!status_logged || (yaw_ok != last_yaw_ok) ||
      (pitch_ok != last_pitch_ok) || (big_yaw_ok != last_big_yaw_ok) ||
      (pitch_st != last_pitch_st) || (big_yaw_st != last_big_yaw_st) ||
      (motors_enable != last_motors_enable)) {
    status_logged = true;
    last_yaw_ok = yaw_ok;
    last_pitch_ok = pitch_ok;
    last_big_yaw_ok = big_yaw_ok;
    last_pitch_st = pitch_st;
    last_big_yaw_st = big_yaw_st;
    last_motors_enable = motors_enable;

    LOG_INFO("云台注册",
             "yaw[ok=%u enc=%u rpm=%d] "
             "pitch[ok=%u st=%d pos=%d vel=%d tor=%d] "
             "big_yaw[ok=%u st=%d pos=%d vel=%d tor=%d]",
             (unsigned)yaw_ok, (unsigned)yaw_fb.encoder_raw,
             (int)yaw_fb.speed_rpm,
             (unsigned)pitch_ok, pitch_st,
             pitch_ok ? (int)(gimbal_pitch_motor->para.pos * 1000.0f) : 0,
             pitch_ok ? (int)(gimbal_pitch_motor->para.vel * 1000.0f) : 0,
             pitch_ok ? (int)(gimbal_pitch_motor->para.tor * 1000.0f) : 0,
             (unsigned)big_yaw_ok, big_yaw_st,
             big_yaw_ok ? (int)(gimbal_big_yaw_motor->para.pos * 1000.0f) : 0,
             big_yaw_ok ? (int)(gimbal_big_yaw_motor->para.vel * 1000.0f) : 0,
             big_yaw_ok ? (int)(gimbal_big_yaw_motor->para.tor * 1000.0f) : 0);
  }
}
