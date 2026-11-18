#ifndef BSP_UART_H
#define BSP_UART_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/* 串口接收封装：循环 DMA + IDLE 中断 + 软件 FIFO。
 *
 * 用法：UART_Register → UART_Rx_Start（调度器启动前）
 *       → IDLE 中断里调 UART_Rx_Idle_Isr → 任务里 UART_Rx_Read 取字节。
 *
 * 本文件不依赖 FreeRTOS。BSP 只把字节搬进 FIFO，"该唤醒哪个任务"
 * 由任务层自己的 xxx_Rx_Notify_FromISR() 决定（同 bmi088_irq.c 的做法）。 */

#define UART_MAX_INSTANCES 2

/* DMA 环形缓冲。硬件自动回绕、永不重启，所以 IDLE 只是"看一眼进度"。
 * 容量决定"ISR 能拖多久"：256 / 36 ≈ 7 帧。必须是 2 的幂。 */
#define UART_RX_DMA_SIZE 256

/* 软件 FIFO。多这一层是为了把"DMA 里被回绕点切成两段"的字节还原成
 * 连续字节流，解析器不用自己处理物理边界。
 * 容量决定"任务能拖多久"：1023 / 9000 B/s ≈ 114 ms。
 * 必须是 2 的幂，且至少是 UART_RX_DMA_SIZE 的 2 倍
 * （ISR 一次最多搬一整圈，FIFO 半满时必须还塞得下）。 */
#define UART_RX_FIFO_SIZE 1024

typedef struct UART_S
{
  UART_HandleTypeDef *handle; /* CubeMX 生成的 &huart7 */
  void *id;                   /* 上层私有数据，BSP 不解释 */

  /* 指向 uart_rx_dma_buf 里自己那一格，落在 .dma_buffer 段 (RAM_D1) */
  /* ISR 与任务共享的字段必须 volatile：否则 -O2 下 UART_Rx_Read 里的
   * while (tail != head) 会把 head 缓存进寄存器，变成死循环。 */
  uint8_t *dma_buf;
  uint16_t dma_last_pos;        /* 只有 ISR 读写 */
  volatile uint16_t fifo_head;  /* ISR 写，任务读 */
  volatile uint16_t fifo_tail;  /* 任务写，ISR 读 */
  volatile uint8_t running;

  /* 运行统计，查通信问题先看这几个。只有 ISR 写、上层读。 */
  volatile uint32_t rx_bytes;       /* 搬进 FIFO 的总字节数 */
  volatile uint32_t idle_count;     /* IDLE 中断次数，约等于收到的批次数 */
  volatile uint32_t overflow_count; /* FIFO 满时丢弃的字节数，正常恒为 0 */
  volatile uint32_t error_count;    /* PE/FE/NE/ORE 累计次数，正常恒为 0 */

  /* 1 KB 常驻，跟着实例池留在 DTCM：只有 CPU 访问，零等待。
   * DMA 不碰这里，所以不需要放 RAM_D1。 */
  uint8_t rx_fifo[UART_RX_FIFO_SIZE];
} UART_Instance;

typedef struct
{
  UART_HandleTypeDef *handle;
  void *id; /* 可填 NULL */
} UART_Init_Config;

/* 注册一个串口。同一句柄重复注册、参数非法、池已满都返回 NULL。
 * 在调度器启动前调用（App_Init_Devices 里）。 */
UART_Instance *UART_Register(const UART_Init_Config *conf);

/* 启动循环 DMA 并打开 IDLE 中断。必须在 MX_UARTx_Init 和 MX_DMA_Init
 * 之后调。返回 false 多半是 DMA 没配成 Circular。 */
bool UART_Rx_Start(UART_Instance *uart);

/* 由 UARTx_IRQHandler 在清掉 IDLE 标志后调用。
 * 只做"读 NDTR → 拷进 FIFO"，不解析、不通知、不打印。 */
void UART_Rx_Idle_Isr(UART_HandleTypeDef *handle);

/* 由 UARTx_IRQHandler 在清掉 PE/FE/NE/ORE 标志后调用，只累加计数。 */
void UART_Rx_Error_Isr(UART_HandleTypeDef *handle);

/* 从 FIFO 取数据，返回实际取到的字节数。消费者唯一（一个任务），不必加锁。
 * 取到 0 表示当前没有新数据。 */
uint32_t UART_Rx_Read(UART_Instance *uart, uint8_t *dst, uint32_t max);

/* FIFO 里现有多少字节。调试用。 */
uint32_t UART_Rx_Available(const UART_Instance *uart);

#endif
