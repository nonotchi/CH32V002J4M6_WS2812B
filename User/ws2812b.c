/*
 * ws2812b.c
 *
 * WS2812B driver for CH32V002
 *
 *  - Output pin : PA1 (TIM1_CH2, default mapping)
 *  - TIM1 makes an 800 kHz PWM. The duty of each period encodes one bit.
 *  - DMA1 Channel5 (TIM1_UP request) writes the next duty value into
 *    TIM1->CH2CVR at every update event.
 *  - The DMA runs in circular mode on a small double buffer
 *    (WS_LEDS_PER_HALF LEDs per half). The half-transfer and transfer-complete
 *    interrupts refill the half that was just sent, so RAM use does not grow
 *    with the LED count (only 3 bytes per LED for the colour buffer).
 *
 *  Timing at HCLK = 48 MHz (1 tick = 20.8 ns):
 *    period : 60 ticks = 1.25 us
 *    T0H    : 16 ticks = 0.33 us
 *    T1H    : 36 ticks = 0.75 us
 *    reset  : WS_RESET_HALVES * WS_LEDS_PER_HALF * 30 us (>= 280 us)
 */
#include "ws2812b.h"

/* ---- Timing ------------------------------------------------------------ */
#define WS_TIM_CLK          48000000UL
#define WS_PERIOD_TICKS     (WS_TIM_CLK / 800000UL)          /* 60  */
#define WS_T0H_TICKS        ((WS_TIM_CLK / 1000000UL) * 333UL / 1000UL)  /* 16 */
#define WS_T1H_TICKS        ((WS_TIM_CLK / 1000000UL) * 750UL / 1000UL)  /* 36 */

/* ---- Double buffer ----------------------------------------------------- */
#define WS_LEDS_PER_HALF    2
#define WS_BITS_PER_LED     24
#define WS_HALF_LEN         (WS_LEDS_PER_HALF * WS_BITS_PER_LED)
#define WS_BUF_LEN          (WS_HALF_LEN * 2)

/* Number of halves that carry LED data */
#define WS_DATA_HALVES      ((WS2812B_LED_NUM + WS_LEDS_PER_HALF - 1) / WS_LEDS_PER_HALF)
/* Number of all-low halves sent after the data (reset / latch) : 6 * 60us = 360us */
#define WS_RESET_HALVES     6
#define WS_TOTAL_HALVES     (WS_DATA_HALVES + WS_RESET_HALVES)

/* Colour buffer, stored in WS2812B wire order: G, R, B */
static uint8_t  ws_grb[WS2812B_LED_NUM][3];

/* DMA buffer: one compare value per bit (all values < 256, so bytes suffice) */
static uint8_t  ws_dma_buf[WS_BUF_LEN];

static volatile uint16_t ws_half_done;   /* halves fully handed to the timer */
static volatile uint8_t  ws_busy_flag;

void DMA1_Channel5_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

/*********************************************************************
 * Fill one half of the DMA buffer with the data of half number `half`
 *********************************************************************/
static void ws_fill_half(uint8_t *dst, uint16_t half)
{
    uint16_t led = half * WS_LEDS_PER_HALF;
    uint8_t  n, c, mask;

    for(n = 0; n < WS_LEDS_PER_HALF; n++, led++)
    {
        if(led < WS2812B_LED_NUM)
        {
            for(c = 0; c < 3; c++)
            {
                uint8_t v = ws_grb[led][c];
                for(mask = 0x80; mask; mask >>= 1)
                {
                    *dst++ = (v & mask) ? WS_T1H_TICKS : WS_T0H_TICKS;
                }
            }
        }
        else
        {
            /* Past the last LED: keep the line low */
            for(c = 0; c < WS_BITS_PER_LED; c++)
            {
                *dst++ = 0;
            }
        }
    }
}

/*********************************************************************
 * @fn      ws2812b_init
 *
 * @brief   PA1 / TIM1_CH2 / DMA1_CH5 initialisation
 *********************************************************************/
void ws2812b_init(void)
{
    GPIO_InitTypeDef        GPIO_InitStructure = {0};
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure = {0};
    TIM_OCInitTypeDef       TIM_OCInitStructure = {0};
    DMA_InitTypeDef         DMA_InitStructure = {0};
    NVIC_InitTypeDef        NVIC_InitStructure = {0};

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_GPIOA | RCC_PB2Periph_TIM1 | RCC_PB2Periph_AFIO, ENABLE);
    RCC_HBPeriphClockCmd(RCC_HBPeriph_DMA1, ENABLE);

    /* PA1 : TIM1_CH2, alternate function push-pull */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_30MHz;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* TIM1 : 800 kHz, no prescaler */
    TIM_TimeBaseInitStructure.TIM_Period        = WS_PERIOD_TICKS - 1;
    TIM_TimeBaseInitStructure.TIM_Prescaler     = 0;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

    /* CH2 : PWM1, active high, start with 0 % duty (line low) */
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
    TIM_OC2Init(TIM1, &TIM_OCInitStructure);

    TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);       /* MOE (TIM1 is an advanced timer) */

    /* DMA1 Channel5 (TIM1_UP) : memory(byte) -> TIM1->CH2CVR(half word), circular */
    DMA_DeInit(DMA1_Channel5);
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&TIM1->CH2CVR;
    DMA_InitStructure.DMA_MemoryBaseAddr     = (uint32_t)ws_dma_buf;
    DMA_InitStructure.DMA_DIR                = DMA_DIR_PeripheralDST;
    DMA_InitStructure.DMA_BufferSize         = WS_BUF_LEN;
    DMA_InitStructure.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    DMA_InitStructure.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode               = DMA_Mode_Circular;
    DMA_InitStructure.DMA_Priority           = DMA_Priority_VeryHigh;
    DMA_InitStructure.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel5, &DMA_InitStructure);
    DMA_ITConfig(DMA1_Channel5, DMA_IT_HT | DMA_IT_TC, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = DMA1_Channel5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    ws_busy_flag = 0;
    ws2812b_clear();

    TIM_Cmd(TIM1, ENABLE);                  /* runs forever, output low while idle */
}

/*********************************************************************
 * @fn      ws2812b_set_rgb
 *********************************************************************/
void ws2812b_set_rgb(uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if(index >= WS2812B_LED_NUM)
    {
        return;
    }
    ws_grb[index][0] = g;
    ws_grb[index][1] = r;
    ws_grb[index][2] = b;
}

/*********************************************************************
 * @fn      ws2812b_clear
 *********************************************************************/
void ws2812b_clear(void)
{
    uint16_t i;
    for(i = 0; i < WS2812B_LED_NUM; i++)
    {
        ws_grb[i][0] = 0;
        ws_grb[i][1] = 0;
        ws_grb[i][2] = 0;
    }
}

uint8_t ws2812b_busy(void)
{
    return ws_busy_flag;
}

/*********************************************************************
 * @fn      ws2812b_show
 *
 * @brief   Send the colour buffer to the LED chain. Returns after the
 *          data and the reset (latch) time have been sent.
 *********************************************************************/
void ws2812b_show(void)
{
    while(ws_busy_flag)
    {
    }

    ws_fill_half(&ws_dma_buf[0],           0);
    ws_fill_half(&ws_dma_buf[WS_HALF_LEN], 1);
    ws_half_done = 0;
    ws_busy_flag = 1;

    DMA_Cmd(DMA1_Channel5, DISABLE);
    DMA1_Channel5->MADDR = (uint32_t)ws_dma_buf;
    DMA_SetCurrDataCounter(DMA1_Channel5, WS_BUF_LEN);
    DMA_ClearFlag(DMA1_FLAG_GL5 | DMA1_FLAG_HT5 | DMA1_FLAG_TC5);
    DMA_Cmd(DMA1_Channel5, ENABLE);

    /* From the next update event, every update loads the next bit */
    TIM_DMACmd(TIM1, TIM_DMA_Update, ENABLE);

    while(ws_busy_flag)
    {
    }
}

/*********************************************************************
 * @fn      DMA1_Channel5_IRQHandler
 *
 * @brief   Half transfer / transfer complete: refill the half just sent.
 *********************************************************************/
void DMA1_Channel5_IRQHandler(void)
{
    uint8_t *half_buf;

    if(DMA_GetITStatus(DMA1_IT_HT5) != RESET)
    {
        DMA_ClearITPendingBit(DMA1_IT_HT5);
        half_buf = &ws_dma_buf[0];
    }
    else if(DMA_GetITStatus(DMA1_IT_TC5) != RESET)
    {
        DMA_ClearITPendingBit(DMA1_IT_TC5);
        half_buf = &ws_dma_buf[WS_HALF_LEN];
    }
    else
    {
        DMA_ClearITPendingBit(DMA1_IT_GL5);
        return;
    }

    ws_half_done++;

    if(ws_half_done >= WS_TOTAL_HALVES)
    {
        /* All data + reset period sent: stop and hold the line low */
        TIM_DMACmd(TIM1, TIM_DMA_Update, DISABLE);
        DMA_Cmd(DMA1_Channel5, DISABLE);
        TIM1->CH2CVR = 0;
        ws_busy_flag = 0;
        return;
    }

    /* The other half is being sent now; prepare the one after it here */
    ws_fill_half(half_buf, ws_half_done + 1);
}
