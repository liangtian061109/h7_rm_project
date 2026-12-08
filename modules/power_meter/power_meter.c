#include "power_meter.h"

#include <string.h>

static uint16_t Read_U16_LE(const uint8_t *d) {
  return (uint16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
}

static int32_t Read_I32_LE(const uint8_t *d) {
  const uint32_t raw = (uint32_t)d[0] | ((uint32_t)d[1] << 8) |
                       ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
  return (int32_t)raw;
}

static void PowerMeter_RxHandler(CAN_Instance *can) {
  if (can == NULL || can->id == NULL || can->rx_len < 8) {
    return;
  }

  Power_Meter_Instance *pm = (Power_Meter_Instance *)can->id;
  const uint8_t *data = can->rx_data;

  if (can->rx_id == POWER_METER_ID_VI) {
    const uint16_t mv = Read_U16_LE(&data[0]);
    const int32_t ma = Read_I32_LE(&data[2]);
    const uint16_t status = Read_U16_LE(&data[6]);

    pm->measure.voltage = (float)mv * 0.001f;
    pm->measure.current = (float)ma * 0.001f;
    pm->measure.status = status;
  } else if (can->rx_id == POWER_METER_ID_PE) {
    const int32_t mw = Read_I32_LE(&data[0]);
    const int32_t mwh = Read_I32_LE(&data[4]);

    pm->measure.power = (float)mw * 0.001f;
    pm->measure.energy = (float)mwh * 0.001f;
  } else {
    return;
  }

  pm->rx_count++;
  pm->last_rx_tick = HAL_GetTick();
}

Power_Meter_Instance *POWER_Init(FDCAN_HandleTypeDef *handle) {
  if (handle == NULL || handle->Instance == NULL) {
    return NULL;
  }

  static Power_Meter_Instance pm_instance;
  memset(&pm_instance, 0, sizeof(Power_Meter_Instance));
  pm_instance.handle = handle;

  CAN_Init_Config_s conf_vi = {
      .handle = handle,
      .rx_id = POWER_METER_ID_VI,
      .rx_ide = CAN_ID_STD,
      .rx_callback = PowerMeter_RxHandler,
      .id = &pm_instance,
  };
  pm_instance.can_vi = CAN_Register(&conf_vi);

  CAN_Init_Config_s conf_pe = {
      .handle = handle,
      .rx_id = POWER_METER_ID_PE,
      .rx_ide = CAN_ID_STD,
      .rx_callback = PowerMeter_RxHandler,
      .id = &pm_instance,
  };
  pm_instance.can_pe = CAN_Register(&conf_pe);

  if (pm_instance.can_vi == NULL || pm_instance.can_pe == NULL) {
    return NULL;
  }

  return &pm_instance;
}

bool POWER_IsOnline(const Power_Meter_Instance *pm) {
  if (pm == NULL || pm->rx_count == 0) {
    return false;
  }
  return (HAL_GetTick() - pm->last_rx_tick) <= POWER_METER_TIMEOUT_MS;
}

bool POWER_DataValid(const Power_Meter_Instance *pm) {
  if (!POWER_IsOnline(pm)) {
    return false;
  }
  return (pm->measure.status & POWER_METER_STATUS_VALID_BIT) != 0;
}
