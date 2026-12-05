#include "vision_task.h"

#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "can_device.h"
#include "comp_utils.h"
#include "task.h"
#include "usart.h"
#include "vision_link.h"

#define VISION_TEST_TX_PERIOD_MS (100u)
#define VISION_IMU_TIMEOUT_MS (200u)
#define VISION_DEG_TO_RAD (0.0174532925f)
#define VISION_RAD_TO_DEG (57.2957795f)

static void vision_euler_rad_to_quat(float roll_rad, float pitch_rad,
                                     float yaw_rad, float q_out[4])
{
  const float cr = cosf(roll_rad * 0.5f);
  const float sr = sinf(roll_rad * 0.5f);
  const float cp = cosf(pitch_rad * 0.5f);
  const float sp = sinf(pitch_rad * 0.5f);
  const float cy = cosf(yaw_rad * 0.5f);
  const float sy = sinf(yaw_rad * 0.5f);

  q_out[0] = (cr * cp * cy) + (sr * sp * sy);
  q_out[1] = (sr * cp * cy) - (cr * sp * sy);
  q_out[2] = (cr * sp * cy) + (sr * cp * sy);
  q_out[3] = (cr * cp * sy) - (sr * sp * cy);
}

static void vision_build_tx_from_can_imu(vision_tx_frame_t *tx_out,
                                         const char **q_source_out)
{
  *tx_out = (vision_tx_frame_t){
      .mode = 1u,
      .q = {1.0f, 0.0f, 0.0f, 0.0f},
      .yaw = 0.0f,
      .yaw_vel = 0.0f,
      .pitch = 0.0f,
      .pitch_vel = 0.0f,
      .bullet_speed = 0.0f,
      .bullet_count = 0u,
  };
  *q_source_out = "DEFAULT";

  const IMUCAN_t *can_imu = can_device_get_imu();
  if ((can_imu == NULL) || (can_imu->init_error_ != OK)) {
    return;
  }

  imu_t imu_snapshot;
  bool euler_valid = false;
  uint32_t last_euler_tick_ms = 0u;
  taskENTER_CRITICAL();
  imu_snapshot = can_imu->data;
  euler_valid = can_imu->euler_valid_;
  last_euler_tick_ms = can_imu->last_euler_tick_ms;
  taskEXIT_CRITICAL();

  const uint32_t now_ms = HAL_GetTick();
  const bool euler_fresh =
      euler_valid && ((uint32_t)(now_ms - last_euler_tick_ms) <= VISION_IMU_TIMEOUT_MS) &&
      isfinite(imu_snapshot.roll) && isfinite(imu_snapshot.pitch) &&
      isfinite(imu_snapshot.yaw);

  const bool quat_finite = isfinite(imu_snapshot.q[0]) && isfinite(imu_snapshot.q[1]) &&
                           isfinite(imu_snapshot.q[2]) && isfinite(imu_snapshot.q[3]);
  const float quat_norm_sq =
      quat_finite
          ? ((imu_snapshot.q[0] * imu_snapshot.q[0]) +
             (imu_snapshot.q[1] * imu_snapshot.q[1]) +
             (imu_snapshot.q[2] * imu_snapshot.q[2]) +
             (imu_snapshot.q[3] * imu_snapshot.q[3]))
          : 0.0f;
  const bool quat_valid =
      quat_finite && (quat_norm_sq >= 0.25f) && (quat_norm_sq <= 4.0f);

  if (quat_valid) {
    const float inv_norm = 1.0f / sqrtf(quat_norm_sq);
    tx_out->q[0] = imu_snapshot.q[0] * inv_norm;
    tx_out->q[1] = imu_snapshot.q[1] * inv_norm;
    tx_out->q[2] = imu_snapshot.q[2] * inv_norm;
    tx_out->q[3] = imu_snapshot.q[3] * inv_norm;
    *q_source_out = "QUAT";
  } else if (euler_fresh) {
    vision_euler_rad_to_quat(imu_snapshot.roll * VISION_DEG_TO_RAD,
                             imu_snapshot.pitch * VISION_DEG_TO_RAD,
                             imu_snapshot.yaw * VISION_DEG_TO_RAD, tx_out->q);
    *q_source_out = "EULER";
  }

  if (euler_fresh) {
    tx_out->yaw = imu_snapshot.yaw * VISION_DEG_TO_RAD;
    tx_out->pitch = imu_snapshot.pitch * VISION_DEG_TO_RAD;
  } else if (quat_valid) {
    const float w = tx_out->q[0];
    const float x = tx_out->q[1];
    const float y = tx_out->q[2];
    const float z = tx_out->q[3];
    float sinp = 2.0f * ((w * y) - (z * x));
    if (sinp > 1.0f) {
      sinp = 1.0f;
    } else if (sinp < -1.0f) {
      sinp = -1.0f;
    }
    tx_out->pitch = asinf(sinp);
    tx_out->yaw = atan2f(2.0f * ((w * z) + (x * y)),
                         1.0f - (2.0f * ((y * y) + (z * z))));
  }

  if (isfinite(imu_snapshot.gyro[2])) {
    tx_out->yaw_vel = imu_snapshot.gyro[2];
  }
  if (isfinite(imu_snapshot.gyro[1])) {
    tx_out->pitch_vel = imu_snapshot.gyro[1];
  }
}

void vision_task(void *argument)
{
  RM_UNUSED(argument);

  static vision_link_t link;
  err_t status = vision_link_init(&link, &huart6);
  if (status == OK) {
    status = vision_link_start(&link);
  }
  if (status != OK) {
    LOG_ERROR("视觉任务", "USART6视觉发送初始化失败，错误码=%d", (int)status);
    vTaskDelete(NULL);
    return;
  }

  LOG_INFO("视觉任务", "USART6 DMA发送/接收已启动，发送周期=%ums，已接入CAN陀螺仪姿态",
           (unsigned)VISION_TEST_TX_PERIOD_MS);

  uint32_t last_error_log_ms = 0u;
  uint32_t last_imu_log_ms = 0u;
  bool imu_logged = false;
  err_t last_error = OK;
  for (;;) {
    vision_tx_frame_t tx_frame;
    const char *q_source = "DEFAULT";
    vision_build_tx_from_can_imu(&tx_frame, &q_source);

    status = vision_link_send_frame(&link, &tx_frame);
    if ((status != OK) &&
        ((status != last_error) ||
         ((HAL_GetTick() - last_error_log_ms) >= 1000u))) {
      LOG_WARN("视觉任务", "USART6视觉帧提交失败，错误码=%d", (int)status);
      last_error = status;
      last_error_log_ms = HAL_GetTick();
    } else if (status == OK) {
      last_error = OK;
      const uint32_t now_ms = HAL_GetTick();
      // if (!imu_logged || ((now_ms - last_imu_log_ms) >= 1000u)) {
      //   LOG_INFO("视觉IMU",
      //            "src=%s q_x1000=[%d,%d,%d,%d] yaw_deg_x100=%d pitch_deg_x100=%d "
      //            "yaw_vel_mrad=%d pitch_vel_mrad=%d",
      //            q_source,
      //            (int)(tx_frame.q[0] * 1000.0f), (int)(tx_frame.q[1] * 1000.0f),
      //            (int)(tx_frame.q[2] * 1000.0f), (int)(tx_frame.q[3] * 1000.0f),
      //            (int)(tx_frame.yaw * VISION_RAD_TO_DEG * 100.0f),
      //            (int)(tx_frame.pitch * VISION_RAD_TO_DEG * 100.0f),
      //            (int)(tx_frame.yaw_vel * 1000.0f),
      //            (int)(tx_frame.pitch_vel * 1000.0f));
      //   last_imu_log_ms = now_ms;
      //   imu_logged = true;
      // }
    }
    vision_link_log_received(&link);
    vTaskDelay(pdMS_TO_TICKS(VISION_TEST_TX_PERIOD_MS));
  }
}
