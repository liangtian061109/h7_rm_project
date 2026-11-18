#include "bsp_uart.h"

#include <stddef.h>
#include <string.h>

/* DMA 环形缓冲必须放 RAM_D1：DMA1/DMA2 访问不到 DTCMRAM。
 * 32 字节对齐是为了将来开 D-Cache 时能按 cache line 做维护。
 * 段是 NOLOAD 的，启动代码不清零，所以注册时自己 memset。 */
static uint8_t uart_rx_dma_buf[UART_MAX_INSTANCES][UART_RX_DMA_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

/* 实例池 + 1 KB 的 rx_fifo 都在 DTCM*/
static UART_Instance UART_Instances[UART_MAX_INSTANCES];
static uint8_t uart_instance_count = 0;

/* 实例只在初始化阶段增加，运行期 uart_instance_count 不变，
 * 所以 ISR 里无锁遍历是安全的。 */
static UART_Instance *UART_Find_Instance(UART_HandleTypeDef *huart)
{
  for (uint8_t i = 0; i < uart_instance_count; i++)
  {
    if (UART_Instances[i].handle == huart)
    {
      return &UART_Instances[i];
    }
  }

  return NULL;
}

/* 压进软件 FIFO。满了丢剩余字节并计数，绝不覆盖未读数据 ——
 * 覆盖会让解析器收到半新半旧的帧，比丢数据更难查。 */
static void UART_Fifo_Push(UART_Instance *uart, const uint8_t *data, uint16_t len)
{
  for (uint16_t i = 0; i < len; i++)
  {
    const uint16_t next =
        (uint16_t)((uart->fifo_head + 1) & (UART_RX_FIFO_SIZE - 1));

    if (next == uart->fifo_tail)
    {
      uart->overflow_count += (uint32_t)(len - i);
      return;
    }

    uart->rx_fifo[uart->fifo_head] = data[i];
    uart->fifo_head = next;
  }
}

UART_Instance *UART_Register(const UART_Init_Config *conf)
{
  if (conf == NULL || conf->handle == NULL || conf->handle->Instance == NULL ||
      conf->handle->hdmarx == NULL ||
      uart_instance_count >= UART_MAX_INSTANCES)
  {
    return NULL;
  }

  /* 同一句柄重复注册会把同一块 DMA 缓冲分给两个实例，两个 FIFO 都乱 */
  if (UART_Find_Instance(conf->handle) != NULL)
  {
    return NULL;
  }

  UART_Instance *uart = &UART_Instances[uart_instance_count];
  memset(uart, 0, sizeof(UART_Instance));
  uart->handle = conf->handle;
  uart->id = conf->id;
  uart->dma_buf = uart_rx_dma_buf[uart_instance_count];

  /* .dma_buffer 是 NOLOAD，上电内容是随机的。不清零的话第一次 IDLE
   * 会把一堆垃圾搬进 FIFO，CRC 能挡住但 error 统计从几百开始涨。 */
  memset(uart->dma_buf, 0, UART_RX_DMA_SIZE);

  uart_instance_count++;
  return uart;
}

bool UART_Rx_Start(UART_Instance *uart)
{
  if (uart == NULL || uart->handle == NULL || uart->handle->hdmarx == NULL)
  {
    return false;
  }

  uart->dma_last_pos = 0;
  uart->fifo_head = 0;
  uart->fifo_tail = 0;
  uart->rx_bytes = 0;
  uart->idle_count = 0;
  uart->overflow_count = 0;
  uart->error_count = 0;

  /* 先清残留标志：如果上电时 IDLE 已经是置位状态，开中断会当场进一次空搬运 */
  __HAL_UART_CLEAR_IDLEFLAG(uart->handle);

  /* 关掉半满中断：IDLE 一个打点就够，少一半 ISR 次数。
   * HAL 内部只会重开 TC 和 TE，不会把 HT 改回来。 */
  __HAL_DMA_DISABLE_IT(uart->handle->hdmarx, DMA_IT_HT);

  if (HAL_UART_Receive_DMA(uart->handle, uart->dma_buf, UART_RX_DMA_SIZE) !=
      HAL_OK)
  {
    return false;
  }

  /* DMA 跑起来之后再开 IDLE，避免 IDLE 先进来时读到 NDTR 的复位值 */
  __HAL_UART_ENABLE_IT(uart->handle, UART_IT_IDLE);

  uart->running = 1;
  return true;
}

void UART_Rx_Idle_Isr(UART_HandleTypeDef *handle)
{
  UART_Instance *uart = UART_Find_Instance(handle);

  if (uart == NULL || uart->running == 0)
  {
    return;
  }

  /* IDLE 说明线已经静默一个字符时间，DMA 不会再前进，
   * 所以这里读一次 NDTR 就够了，不需要连读两次防撕裂。 */
  const uint16_t counter = (uint16_t)__HAL_DMA_GET_COUNTER(handle->hdmarx);
  uint16_t pos = (uint16_t)(UART_RX_DMA_SIZE - counter);

  if (pos >= UART_RX_DMA_SIZE)
  {
    pos = 0; /* NDTR 恰好为 0 时等价于回绕到起点 */
  }

  const uint16_t last = uart->dma_last_pos;

  if (pos != last)
  {
    if (pos > last)
    {
      UART_Fifo_Push(uart, &uart->dma_buf[last], (uint16_t)(pos - last));
    }
    else
    {
      /* 跨过环形边界：先搬尾段，再搬头段。
       * 顺序反了会让同一帧的前后半颠倒，解析器永远对不上帧头。 */
      UART_Fifo_Push(uart, &uart->dma_buf[last],
                     (uint16_t)(UART_RX_DMA_SIZE - last));
      UART_Fifo_Push(uart, uart->dma_buf, pos);
    }

    uart->rx_bytes +=
        (uint32_t)((pos >= last) ? (pos - last)
                                 : (UART_RX_DMA_SIZE - last + pos));
    uart->dma_last_pos = pos;
  }

  uart->idle_count++;
}

void UART_Rx_Error_Isr(UART_HandleTypeDef *handle)
{
  UART_Instance *uart = UART_Find_Instance(handle);

  if (uart != NULL)
  {
    uart->error_count++;
  }
}

uint32_t UART_Rx_Read(UART_Instance *uart, uint8_t *dst, uint32_t max)
{
  if (uart == NULL || dst == NULL)
  {
    return 0;
  }

  uint32_t n = 0;

  while (n < max && uart->fifo_tail != uart->fifo_head)
  {
    dst[n] = uart->rx_fifo[uart->fifo_tail];
    n++;
    uart->fifo_tail =
        (uint16_t)((uart->fifo_tail + 1) & (UART_RX_FIFO_SIZE - 1));
  }

  return n;
}

uint32_t UART_Rx_Available(const UART_Instance *uart)
{
  if (uart == NULL)
  {
    return 0;
  }

  return (uint32_t)((uart->fifo_head - uart->fifo_tail) &
                    (UART_RX_FIFO_SIZE - 1));
}
