#include "bmi088_task.h"

#include <limits.h>
#include <stdint.h>

#include "app_debug.h"
#include "app_init.h"
#include "att_output.h"
#include "bmi088.h"

#define BMI088_WAIT_TIMEOUT_MS 5
#define ATT_RAD_TO_DEG 57.29578f

TaskHandle_t g_bmi088_task_handle = NULL;
Attitude_VQF g_attitude;

static Att_Runtime s_rt;

static void BMI088_Step(BMI088_Instance *bmi088) {
  const float dt = Attitude_Dt_Get();

  if (bmi088->gyro_calibrated == 0) {
    return;
  }

  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;

  Attitude_Update(&g_attitude, bmi088->data.gyro, bmi088->data.accel, dt);
  Attitude_Get_Euler(&g_attitude, &roll, &pitch, &yaw);

  const uint8_t rest = Attitude_Get_Rest_Detected(&g_attitude);

  g_att_roll = roll;
  g_att_pitch = pitch;
  g_att_yaw = yaw;
  g_att_rest = rest;

  Att_Output_Update(&s_rt, roll * ATT_RAD_TO_DEG, pitch * ATT_RAD_TO_DEG,
                    yaw * ATT_RAD_TO_DEG, rest, dt);
  Att_Output_Publish(&g_attitude, bmi088->data.gyro);
}

void BMI088_Task(void *argument) {
  (void)argument;

  BMI088_Instance *bmi088 = App_Get_BMI088();
  if (bmi088 == NULL) {
    vTaskDelete(NULL);
    return;
  }

  Att_Output_Init(&s_rt);
  Attitude_Init(&g_attitude);
  (void)Attitude_Dt_Get();

  for (;;) {
    uint32_t flags = 0;

    if (xTaskNotifyWait(0, ULONG_MAX, &flags,
                        pdMS_TO_TICKS(BMI088_WAIT_TIMEOUT_MS)) == pdFALSE) {
      bmi088->timeout_count++;
    }

    (void)BMI088_Read(bmi088);
    BMI088_Step(bmi088);
  }
}
