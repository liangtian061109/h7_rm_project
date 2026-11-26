#include "gamepad_task.h"

#include <stddef.h>
#include <stdint.h>

#include "Gamepad.h"
#include "app_init.h"
#include "bsp_uart.h"
#include "robot_msg_bus.h"

#define GAMEPAD_TIMEOUT_MS 50
#define GAMEPAD_CHUNK_SIZE 64
#define GAMEPAD_FLAG_RX (1 << 0)

TaskHandle_t g_gamepad_task_handle = NULL;

static Gamepad_Parser_s s_parser;
static TickType_t s_last_rx_tick = 0;

static void Gamepad_Frame(const Gamepad_Frame_s *frame, void *user) {
  (void)user;
  s_last_rx_tick = xTaskGetTickCount();

  const Bus_Gamepad_Data pad_data = {
      .lx = frame->lx,
      .ly = frame->ly,
      .rx = frame->rx,
      .ry = frame->ry,
      .lt = frame->lt,
      .rt = frame->rt,
      .buttons = frame->buttons,
      .online = (frame->valid != 0),
  };
  BUS_Publish(g_robot_bus.gamepad_data, &pad_data);
}

static void Gamepad_MarkLost(void) {
  const Bus_Gamepad_Data pad_zero = {0};
  BUS_Publish(g_robot_bus.gamepad_data, &pad_zero);
}

void Gamepad_Rx_Notify_FromIsr(void) {
  if (g_gamepad_task_handle == NULL) {
    return;
  }

  BaseType_t woken = pdFALSE;
  (void)xTaskNotifyFromISR(g_gamepad_task_handle, GAMEPAD_FLAG_RX, eSetBits,
                           &woken);
  portYIELD_FROM_ISR(woken);
}

void Gamepad_Task(void *argument) {
  (void)argument;

  UART_Instance *uart = App_Get_Gamepad_Uart();
  if (uart == NULL) {
    vTaskDelete(NULL);
    return;
  }

  uint8_t buf[GAMEPAD_CHUNK_SIZE];
  uint32_t last_overflow = 0;

  Gamepad_Init(&s_parser);

  for (;;) {
    uint32_t flags = 0;
    (void)xTaskNotifyWait(0, UINT32_MAX, &flags,
                          pdMS_TO_TICKS(GAMEPAD_TIMEOUT_MS));

    /* FIFO 溢出过则丢弃旧积压数据 */
    if (uart->overflow_count != last_overflow) {
      last_overflow = uart->overflow_count;
      uart->fifo_tail = uart->fifo_head;
    }

    for (;;) {
      const uint32_t n = UART_Rx_Read(uart, buf, GAMEPAD_CHUNK_SIZE);
      if (n == 0) {
        break;
      }
      (void)Gamepad_Feed(&s_parser, buf, n, Gamepad_Frame, NULL);
    }

    /* 超时未解出有效 CRC 帧则判定失联 */
    if ((xTaskGetTickCount() - s_last_rx_tick) >
        pdMS_TO_TICKS(GAMEPAD_TIMEOUT_MS)) {
      Gamepad_MarkLost();
    }
  }
}
