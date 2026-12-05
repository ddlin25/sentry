#include "vision_link.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "bsp_log.h"
#include "crc_ref.h"

_Static_assert(sizeof(float) == sizeof(uint32_t), "Vision protocol requires 32-bit float");

#define VISION_RX_DMA_BUFFER_LEN (128u)
#define VISION_RX_FIFO_MASK (VISION_RX_FIFO_SIZE - 1u)
#define VISION_RX_LOG_BATCH_MAX (256u)

static BSP_UART_DMA_BUFFER(vision_tx_dma_buffer_0_, VISION_GIMBAL_TX_FRAME_LEN);
static BSP_UART_DMA_BUFFER(vision_tx_dma_buffer_1_, VISION_GIMBAL_TX_FRAME_LEN);
static BSP_UART_DMA_BUFFER(vision_rx_dma_buffer_, VISION_RX_DMA_BUFFER_LEN);
static vision_link_t *vision_rx_instance_ = NULL;

_Static_assert((VISION_RX_FIFO_SIZE & VISION_RX_FIFO_MASK) == 0u,
               "Vision RX FIFO size must be a power of two");

static void vision_rx_callback(uint8_t *data, size_t size)
{
  vision_link_t *self = vision_rx_instance_;
  if ((self == NULL) || (data == NULL) || (size == 0u)) {
    return;
  }

  uint16_t head = self->rx_fifo_head_;
  const uint16_t tail = self->rx_fifo_tail_;
  for (size_t i = 0u; i < size; ++i) {
    const uint16_t next = (uint16_t)((head + 1u) & VISION_RX_FIFO_MASK);
    if (next == tail) {
      self->rx_overflow_count_ += (uint32_t)(size - i);
      break;
    }
    self->rx_fifo_[head] = data[i];
    head = next;
  }
  __DMB();
  self->rx_fifo_head_ = head;
}

static void vision_store_float_le(uint8_t *out, float value)
{
  uint32_t bits = 0u;
  memcpy(&bits, &value, sizeof(bits));
  out[0] = (uint8_t)(bits & 0xFFu);
  out[1] = (uint8_t)((bits >> 8u) & 0xFFu);
  out[2] = (uint8_t)((bits >> 16u) & 0xFFu);
  out[3] = (uint8_t)((bits >> 24u) & 0xFFu);
}

#if 0
static void vision_format_frame_hex(const uint8_t *frame, char *out)
{
  static const char hex_digits[] = "0123456789ABCDEF";

  for (size_t i = 0u; i < VISION_GIMBAL_TX_FRAME_LEN; ++i) {
    const size_t pos = i * 3u;
    out[pos] = hex_digits[frame[i] >> 4u];
    out[pos + 1u] = hex_digits[frame[i] & 0x0Fu];
    if (i + 1u < VISION_GIMBAL_TX_FRAME_LEN) {
      out[pos + 2u] = ' ';
    }
  }
  out[(VISION_GIMBAL_TX_FRAME_LEN * 3u) - 1u] = '\0';
}
#endif

err_t vision_link_init(vision_link_t *self, UART_HandleTypeDef *uart_handle)
{
  if ((self == NULL) || (uart_handle == NULL)) {
    return PTR_NULL;
  }

  memset(self, 0, sizeof(*self));
  err_t status = STM32UARTFrameTx_Init(
      &self->uart_tx_, uart_handle,
      (BSP_UART_RawData_t){vision_tx_dma_buffer_0_, sizeof(vision_tx_dma_buffer_0_)},
      (BSP_UART_RawData_t){vision_tx_dma_buffer_1_, sizeof(vision_tx_dma_buffer_1_)},
      NULL);
  if (status != OK) {
    return status;
  }

  status = STM32UART_Init(
      &self->uart_rx_, uart_handle,
      (BSP_UART_RawData_t){vision_rx_dma_buffer_, sizeof(vision_rx_dma_buffer_)},
      vision_rx_callback);
  if (status == OK) {
    vision_rx_instance_ = self;
  }
  return status;
}

err_t vision_link_start(vision_link_t *self)
{
  if (self == NULL) {
    return PTR_NULL;
  }

  err_t status = STM32UART_SetRxDMA(&self->uart_rx_);
  if (status != OK) {
    return status;
  }

  status = STM32UARTFrameTx_SetTxDMA(&self->uart_tx_);
  if (status == OK) {
    self->started_ = 1u;
  }
  return status;
}

static float vision_sanitize_float(float value)
{
  return isfinite(value) ? value : 0.0f;
}

static void vision_store_u16_le(uint8_t *out, uint16_t value)
{
  out[0] = (uint8_t)(value & 0xFFu);
  out[1] = (uint8_t)((value >> 8u) & 0xFFu);
}

err_t vision_link_send_frame(vision_link_t *self,
                             const vision_tx_frame_t *tx_data)
{
  if ((self == NULL) || (tx_data == NULL)) {
    return PTR_NULL;
  }
  if (self->started_ == 0u) {
    return STATE_ERR;
  }

  float q[4] = {
      vision_sanitize_float(tx_data->q[0]),
      vision_sanitize_float(tx_data->q[1]),
      vision_sanitize_float(tx_data->q[2]),
      vision_sanitize_float(tx_data->q[3]),
  };
  const float norm_sq =
      (q[0] * q[0]) + (q[1] * q[1]) + (q[2] * q[2]) + (q[3] * q[3]);
  if (isfinite(norm_sq) && (norm_sq > 1e-6f)) {
    const float inv_norm = 1.0f / sqrtf(norm_sq);
    q[0] *= inv_norm;
    q[1] *= inv_norm;
    q[2] *= inv_norm;
    q[3] *= inv_norm;
  } else {
    q[0] = 1.0f;
    q[1] = 0.0f;
    q[2] = 0.0f;
    q[3] = 0.0f;
  }

  uint8_t frame[VISION_GIMBAL_TX_FRAME_LEN] = {0u};

  frame[0] = (uint8_t)'S';
  frame[1] = (uint8_t)'P';
  frame[2] = tx_data->mode;
  vision_store_float_le(&frame[3], q[0]);
  vision_store_float_le(&frame[7], q[1]);
  vision_store_float_le(&frame[11], q[2]);
  vision_store_float_le(&frame[15], q[3]);
  vision_store_float_le(&frame[19], vision_sanitize_float(tx_data->yaw));
  vision_store_float_le(&frame[23], vision_sanitize_float(tx_data->yaw_vel));
  vision_store_float_le(&frame[27], vision_sanitize_float(tx_data->pitch));
  vision_store_float_le(&frame[31], vision_sanitize_float(tx_data->pitch_vel));
  vision_store_float_le(&frame[35], vision_sanitize_float(tx_data->bullet_speed));
  vision_store_u16_le(&frame[39], tx_data->bullet_count);
  Append_CRC16_Check_Sum(frame, VISION_GIMBAL_TX_FRAME_LEN);

  const err_t status = STM32UARTFrameTx_Write(
      &self->uart_tx_, frame, VISION_GIMBAL_TX_FRAME_LEN);
  if (status != OK) {
    return status;
  }

#if 0
  const uint32_t now_ms = HAL_GetTick();
  if ((self->has_logged_ == 0u) || ((now_ms - self->last_log_ms_) >= 1000u)) {
    char frame_hex[VISION_GIMBAL_TX_FRAME_LEN * 3u];
    vision_format_frame_hex(frame, frame_hex);
    LOG_INFO("视觉通信", "USART6 DMA已提交 %u字节帧(mode=%u): %s",
             (unsigned)VISION_GIMBAL_TX_FRAME_LEN, (unsigned)frame[2], frame_hex);
    self->last_log_ms_ = now_ms;
    self->has_logged_ = 1u;
  }
#endif

  return OK;
}

err_t vision_link_send_idle_test_frame(vision_link_t *self)
{
  const vision_tx_frame_t idle_frame = {
      .mode = 1u,
      .q = {1.0f, 0.0f, 0.0f, 0.0f},
      .yaw = 0.0f,
      .yaw_vel = 0.0f,
      .pitch = 0.0f,
      .pitch_vel = 0.0f,
      .bullet_speed = 0.0f,
      .bullet_count = 0u,
  };
  return vision_link_send_frame(self, &idle_frame);
}

void vision_link_log_received(vision_link_t *self)
{
  if (self == NULL) {
    return;
  }

  uint8_t bytes[VISION_RX_LOG_BATCH_MAX];
  char bytes_hex[VISION_RX_LOG_BATCH_MAX * 3u];
  uint16_t tail = self->rx_fifo_tail_;
  const uint16_t head = self->rx_fifo_head_;
  __DMB();

  size_t count = 0u;
  while ((tail != head) && (count < VISION_RX_LOG_BATCH_MAX)) {
    bytes[count++] = self->rx_fifo_[tail];
    tail = (uint16_t)((tail + 1u) & VISION_RX_FIFO_MASK);
  }
  __DMB();
  self->rx_fifo_tail_ = tail;

  if (count > 0u) {
    static const char hex_digits[] = "0123456789ABCDEF";
    for (size_t i = 0u; i < count; ++i) {
      const size_t pos = i * 3u;
      bytes_hex[pos] = hex_digits[bytes[i] >> 4u];
      bytes_hex[pos + 1u] = hex_digits[bytes[i] & 0x0Fu];
      if (i + 1u < count) {
        bytes_hex[pos + 2u] = ' ';
      }
    }
    bytes_hex[(count * 3u) - 1u] = '\0';
    // LOG_INFO("视觉通信", "USART6 RX收到%u字节原始数据: %s",
    //          (unsigned)count, bytes_hex);
  }

  const uint32_t overflow = self->rx_overflow_count_;
  if (overflow != self->rx_overflow_reported_) {
    // LOG_WARN("视觉通信", "USART6 RX RTT缓存溢出，累计丢弃%u字节",
    //          (unsigned)overflow);
    self->rx_overflow_reported_ = overflow;
  }
}
