#ifndef GAMEPAD_TASK_H
#define GAMEPAD_TASK_H

#include "FreeRTOS.h"
#include "task.h"

extern TaskHandle_t g_gamepad_task_handle;

void Gamepad_Task(void *argument);
void Gamepad_Rx_Notify_FromIsr(void);

#endif /* GAMEPAD_TASK_H */
