#ifndef LED_TASK_H
#define LED_TASK_H

#include "FreeRTOS.h"
#include "task.h"

extern TaskHandle_t g_led_task_handle;

void Led_Task(void *argument);

#endif
