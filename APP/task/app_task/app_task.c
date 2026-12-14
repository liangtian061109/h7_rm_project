#include "app_task.h"

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app_init.h"
#include "bmi088_task.h"
#include "c620_task.h"
#include "gamepad_control.h"
#include "gamepad_task.h"
#include "gimbal_link_task.h"
#include "led_task.h"

typedef struct {
  TaskFunction_t entry;
  const char *name;
  uint16_t stack_words; /* 单位 word（4 字节） */
  UBaseType_t priority;
  TaskHandle_t *handle;
} Task_Config_s;

static const Task_Config_s task_table[] = {
    {BMI088_Task, "bmi088", 512, 54, &g_bmi088_task_handle},
#if APP_CAN_ENABLE
    {C620_Task, "c620", 384, 50, &g_c620_task_handle},
#endif
#if APP_PAD_ENABLE
    {Gamepad_Task, "gamepad", 384, 45, &g_gamepad_task_handle},
#endif
#if APP_PAD_ENABLE
    {Gamepad_Control_Task, "gamepad_ctl", 256, 48,
     &g_gamepad_control_task_handle},
#endif
    {Gimbal_Link_Task, "gimbal_link", 256, 49, &g_gimbal_link_task_handle},
    {Led_Task, "led", 128, 20, &g_led_task_handle},
};

bool App_Init_Tasks(void) {
  if (g_app_status != APP_DEVICES_READY || App_Get_BMI088() == NULL) {
    return false;
  }

  const uint32_t task_count =
      (uint32_t)(sizeof(task_table) / sizeof(task_table[0]));

  for (uint32_t i = 0; i < task_count; i++) {
    const Task_Config_s *task = &task_table[i];

    if (xTaskCreate(task->entry, task->name, task->stack_words, NULL,
                    task->priority, task->handle) != pdPASS) {
      g_app_status = APP_TASK_CREATE_FAILED;
      return false;
    }
  }

  g_app_status = APP_READY;
  return true;
}
