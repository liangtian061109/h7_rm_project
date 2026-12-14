#ifndef GIMBAL_LINK_TASK_H
#define GIMBAL_LINK_TASK_H

#include "FreeRTOS.h"
#include "task.h"

extern TaskHandle_t g_gimbal_link_task_handle;

void Gimbal_Link_Task(void *argument);

#endif