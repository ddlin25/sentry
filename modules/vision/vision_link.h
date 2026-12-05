#pragma once

#include <stdint.h>

#include "bsp_uart.h"
#include "comp_def.h"

#define VISION_GIMBAL_TX_FRAME_LEN (43u)
#define VISION_RX_FIFO_SIZE (512u)

typedef struct {
  uint8_t mode;
  float q[4];
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;
} vision_tx_frame_t;

typedef struct {
  STM32UARTFrameTx_t uart_tx_;
  STM32UART_t uart_rx_;
  uint8_t rx_fifo_[VISION_RX_FIFO_SIZE];
  volatile uint16_t rx_fifo_head_;
  volatile uint16_t rx_fifo_tail_;
  volatile uint32_t rx_overflow_count_;
  uint32_t rx_overflow_reported_;
  uint32_t last_log_ms_;
  uint8_t started_;
  uint8_t has_logged_;
} vision_link_t;

err_t vision_link_init(vision_link_t *self, UART_HandleTypeDef *uart_handle);
err_t vision_link_start(vision_link_t *self);
err_t vision_link_send_frame(vision_link_t *self,
                             const vision_tx_frame_t *tx_data);
err_t vision_link_send_idle_test_frame(vision_link_t *self);
void vision_link_log_received(vision_link_t *self);
