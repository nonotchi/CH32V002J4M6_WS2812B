/********************************** (C) COPYRIGHT *******************************
 * File Name          : main.c
 * Description        : WS2812B rainbow flow (gaming keyboard style) on CH32V002J4M6
 *********************************************************************************/

/*
 *@Note
 * WS2812B DIN <- PA1 (TIM1_CH2)
 *
 * The number of LEDs is set by WS2812B_LED_NUM (ws2812b.h, or pass
 * -DWS2812B_LED_NUM=xx to the compiler).
 *
 * On the SOP8 package PA1 shares a pin with PA2. Leave PA2 as an input
 * (its reset state).
 */

#include "debug.h"
#include "ws2812b.h"

/* ---- Effect settings --------------------------------------------------- */
#define RAINBOW_BRIGHTNESS   255   /* 0-255, max brightness (lower = less current) */
#define RAINBOW_SPREAD       2     /* how many full rainbows fit along the strip   */
#define RAINBOW_SPEED        24    /* hue step per frame (0-1535 = one full turn)  */
#define RAINBOW_FRAME_MS     20    /* frame time [ms]                              */

#define HUE_MAX              1536  /* 6 segments x 256 steps */

/*********************************************************************
 * @fn      hue_to_rgb
 *
 * @brief   Full-saturation HSV -> RGB.
 *          hue: 0..1535, val: 0..255
 *********************************************************************/
static void hue_to_rgb(uint16_t hue, uint8_t val, uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint8_t  seg  = hue >> 8;          /* 0..5 */
    uint8_t  frac = hue & 0xFF;        /* 0..255 */
    uint8_t  up   = (uint16_t)frac * val / 255;
    uint8_t  down = val - up;

    switch(seg)
    {
        case 0:  *r = val;  *g = up;   *b = 0;    break;   /* red     -> yellow  */
        case 1:  *r = down; *g = val;  *b = 0;    break;   /* yellow  -> green   */
        case 2:  *r = 0;    *g = val;  *b = up;   break;   /* green   -> cyan    */
        case 3:  *r = 0;    *g = down; *b = val;  break;   /* cyan    -> blue    */
        case 4:  *r = up;   *g = 0;    *b = val;  break;   /* blue    -> magenta */
        default: *r = val;  *g = 0;    *b = down; break;   /* magenta -> red     */
    }
}

/*********************************************************************
 * @fn      main
 *********************************************************************/
int main(void)
{
    uint16_t base_hue = 0;
    uint16_t i;
    uint8_t  r, g, b;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
    SystemCoreClockUpdate();
    Delay_Init();

    ws2812b_init();
    ws2812b_show();                    /* all off */

    while(1)
    {
        for(i = 0; i < WS2812B_LED_NUM; i++)
        {
            /* Hue shifts along the strip, so the rainbow appears to flow */
            uint16_t hue = (uint16_t)((base_hue +
                           (uint32_t)i * HUE_MAX * RAINBOW_SPREAD / WS2812B_LED_NUM) % HUE_MAX);
            hue_to_rgb(hue, RAINBOW_BRIGHTNESS, &r, &g, &b);
            ws2812b_set_rgb(i, r, g, b);
        }

        ws2812b_show();

        /* Subtracting makes the colours move from LED 0 toward the end of the strip */
        base_hue = (base_hue + HUE_MAX - RAINBOW_SPEED) % HUE_MAX;

        Delay_Ms(RAINBOW_FRAME_MS);
    }
}
