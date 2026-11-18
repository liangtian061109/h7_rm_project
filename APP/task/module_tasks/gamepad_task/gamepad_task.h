#ifndef GAMEPAD_TASK_H
#define GAMEPAD_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

/* 手柄数据。字段顺序和 F407 发送端的 8 个通道一致。
 * valid == 0 时其余字段全零（发送端断线也是全零，语义一致）。 */
typedef struct {
  float lx;
  float ly;
  float rx;
  float ry;
  float lt;
  float rt;
  uint16_t buttons;
  uint8_t valid;         /* 1 = 对端在线且最近收到过有效帧 */
  uint32_t rx_count;     /* 累计有效帧 */
  uint32_t last_rx_tick; /* 最后一帧有效帧的 tick，判活用 */
} Gamepad_Data_s;

/* 任务句柄。app_task.c 建任务时写入。 */
extern TaskHandle_t g_gamepad_task_handle;

/** @brief 手柄接收任务入口。由 app_task.c 的任务表统一创建，不要在别处直接调。 */
void Gamepad_Task(void *argument);

/** @brief IDLE 中断里调，只发通知。任务还没建好时直接丢弃（数据已在 FIFO 里）。 */
void Gamepad_Rx_Notify_FromIsr(void);

/** @brief 取一份数据快照。返回 valid，false 表示对端不在线或已失联。 */
bool Gamepad_Get_Data(Gamepad_Data_s *out);

#endif /* GAMEPAD_TASK_H */
