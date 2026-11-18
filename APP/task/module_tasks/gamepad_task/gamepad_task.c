#include "gamepad_task.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "Gamepad.h"
#include "app_init.h"
#include "bsp_uart.h"


/* 栈大小和优先级在 app_task.c 的任务表里，这里只管任务怎么跑。
 * 优先级 45：低于 c620(50)，解析 36 字节不该抢控制环。 */

/* 对端 4 ms 一帧，50 ms ≈ 12 帧没解出有效帧就判失联。
 * 不要用 100 ms：刹车场景下 25 帧的迟钝已经能出事。 */
#define GAMEPAD_TIMEOUT_MS 50
#define GAMEPAD_CHUNK_SIZE 64
#define GAMEPAD_FLAG_RX (1 << 0)

TaskHandle_t g_gamepad_task_handle = NULL;

/* 全局而非 static：调试器直接 watch */
Gamepad_Data_s g_gamepad_data;

/* 文件级 static：只有一个任务实例，调试器里能看到 frames / crc_errors，
 * 又不会污染全局符号表。放函数内 static 的话有些 IDE 展不开。 */
static Gamepad_Parser_s s_parser;

/* 整帧回调，在 gamepad 任务上下文执行。关中断只为防止
 * 别的任务在拷贝中途读到半新半旧的数据（约 20 条指令，不影响控制环）。 */
static void Gamepad_Frame(const Gamepad_Frame_s *frame, void *user) {
  (void)user;

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();

  g_gamepad_data.lx = frame->lx;
  g_gamepad_data.ly = frame->ly;
  g_gamepad_data.rx = frame->rx;
  g_gamepad_data.ry = frame->ry;
  g_gamepad_data.lt = frame->lt;
  g_gamepad_data.rt = frame->rt;
  g_gamepad_data.buttons = frame->buttons;
  g_gamepad_data.valid = frame->valid;
  g_gamepad_data.rx_count++;
  g_gamepad_data.last_rx_tick = xTaskGetTickCount();

  __set_PRIMASK(primask);
}

/* 失联：全部清零，别让上层继续用断线前的最后一个手柄值 */
static void Gamepad_MarkLost(void) {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  memset(&g_gamepad_data, 0, sizeof(Gamepad_Data_s));
  __set_PRIMASK(primask);
}

void Gamepad_Rx_Notify_FromIsr(void) {
  if (g_gamepad_task_handle == NULL) {
    return; /* 任务还没建好。数据已在 FIFO 里，任务起来第一次排空就拿到 */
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
    vTaskDelete(NULL); /* 设备初始化阶段已注册，走到这里说明配置不一致 */
    return;
  }

  uint8_t buf[GAMEPAD_CHUNK_SIZE];
  uint32_t last_overflow = 0;

  Gamepad_Init(&s_parser);

  for (;;) {
    uint32_t flags = 0;

    /* 限时等通知。注意不能用 portMAX_DELAY —— 那样下面的判活永远不会执行，
     * 链路半死时 valid 会一直保持为 1，上层就会一直按旧指令跑。 */
    (void)xTaskNotifyWait(0, UINT32_MAX, &flags,
                          pdMS_TO_TICKS(GAMEPAD_TIMEOUT_MS));

    /* ① 溢出过就丢掉积压：那批数据是 100 ms 前的，追它没有意义。
     *    fifo_tail 只由本任务写，这里改是安全的；ISR 里改会撕裂正在进行的读。
     */
    if (uart->overflow_count != last_overflow) {
      last_overflow = uart->overflow_count;
      uart->fifo_tail = uart->fifo_head;
    }

    /* ② 一次排空全部积压，高帧率下不会越积越多 */
    for (;;) {
      const uint32_t n = UART_Rx_Read(uart, buf, GAMEPAD_CHUNK_SIZE);
      if (n == 0) {
        break;
      }

      (void)Gamepad_Feed(&s_parser, buf, n, Gamepad_Frame, NULL);
    }

    /* ③ 判活看"多久没解出有效帧"，不看"多久没字节"。
     *    串口线接触不良时噪声字节源源不断，通知一直有、FIFO 一直满，
     *    但 CRC 全错、last_rx_tick 不更新 —— 这时候必须判失联。 */
    if ((xTaskGetTickCount() - g_gamepad_data.last_rx_tick) >
        pdMS_TO_TICKS(GAMEPAD_TIMEOUT_MS)) {
      Gamepad_MarkLost();
    }
  }
}

bool Gamepad_Get_Data(Gamepad_Data_s *out) {
  if (out == NULL) {
    return false;
  }

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  *out = g_gamepad_data;
  const bool valid = (g_gamepad_data.valid != 0);
  __set_PRIMASK(primask);

  return valid;
}
