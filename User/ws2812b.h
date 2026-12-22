/*
 * ws2812b.h
 *
 * WS2812B driver for CH32V002 (PA1 = TIM1_CH2, PWM + circular DMA)
 */
#ifndef __WS2812B_H
#define __WS2812B_H

#include "ch32v00X.h"

/* ---- User configuration ------------------------------------------------ */

/* Number of LEDs in the chain */
#ifndef WS2812B_LED_NUM
#define WS2812B_LED_NUM        50
#endif

/* ------------------------------------------------------------------------ */

void ws2812b_init(void);
void ws2812b_set_rgb(uint16_t index, uint8_t r, uint8_t g, uint8_t b);
void ws2812b_clear(void);
void ws2812b_show(void);          /* Sends the frame; blocks until finished (incl. reset time) */
uint8_t ws2812b_busy(void);

#endif /* __WS2812B_H */
