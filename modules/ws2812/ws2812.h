#ifndef WS2812_H
#define WS2812_H

#include "main.h"
#include <stdbool.h>

void WS2812_SendColor(uint8_t r, uint8_t g, uint8_t b);
bool WS2812_Init(SPI_HandleTypeDef *hspi);
#endif