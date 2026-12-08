#include "ws2812.h"
#include "main.h"

#define WS2812_BIT_0 0xC0 /* 1100 0000b */
#define WS2812_BIT_1 0xF8 /* 1111 1000b */
#define WS2812_LEAD_RESET_BYTES 64
#define WS2812_TAIL_LOW_BYTES 8
static SPI_HandleTypeDef *s_hspi = NULL;

void WS2812_SendColor(uint8_t r, uint8_t g, uint8_t b) {
  if (s_hspi == NULL) {
    return;
  }

  /* 前导低电平复位 + 24 字节 GRB 波形 + 尾部确保末位锁在低电平（配合 MasterKeepIOState 帧间持续低电平 >99ms） */
  uint8_t tx_buf[WS2812_LEAD_RESET_BYTES + 24 + WS2812_TAIL_LOW_BYTES] = {0};
  /* 拼成 24 位 G-R-B：bit23..16 是 G，bit15..8 是 R，bit7..0 是 B */
  const uint32_t color = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;

  for (uint8_t i = 0; i < 24; i++) {
    const uint32_t mask = (uint32_t)1 << (23 - i);
    tx_buf[WS2812_LEAD_RESET_BYTES + i] =
        (color & mask) ? WS2812_BIT_1 : WS2812_BIT_0;
  }

  HAL_SPI_Transmit(s_hspi, tx_buf, (uint16_t)sizeof(tx_buf), 5);
}

bool WS2812_Init(SPI_HandleTypeDef *hspi) {
  if (hspi == NULL || hspi->Instance == NULL) {
    return false;
  }
  s_hspi = hspi;
  WS2812_SendColor(0, 0, 0); // Send initial color (e.g., all off)
  return true;
}
