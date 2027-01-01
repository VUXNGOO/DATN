/*
 * App_Telemetry.c
 *
 * - Bo dem RAM vong tron g_ram_log (25 Hz x 1000 mau = 40 s): doc qua ST-Link V2
 *   de xuat CSV ve MATLAB ma khong can USB-TTL hay STM32CubeMonitor.
 * - Phat dong CSV 10 Hz qua USART1_TX (PA9, 115200 8N1) khi can dung USB-TTL / Proteus.
 */

#include "App_Telemetry.h"
#include "stm32f4xx_hal.h"

_Static_assert(sizeof(App_LogRec_t) == 44u, "App_LogRec_t must be 44 bytes");

App_RamLog_t g_ram_log;
static uint32_t s_fault_hold_cnt = 0u;

void App_RamLogInit(void)
{
    g_ram_log.magic         = RAM_LOG_MAGIC;
    g_ram_log.write_idx     = 0u;
    g_ram_log.total_samples = 0u;
    g_ram_log.capacity      = RAM_LOG_CAPACITY;
    g_ram_log.rec_size      = (uint32_t)sizeof(App_LogRec_t);
    g_ram_log.frozen        = 0u;
    s_fault_hold_cnt        = 0u;
}

void App_RamLogPush(const App_Telemetry_t *t)
{
    App_LogRec_t *dst;
    uint32_t      idx;

    /* Khi vao FAULT, ghi them 1 s roi dong bang buffer de giu nguyen dang song truoc su co */
    if (t->sys_state == SYS_STATE_FAULT)
    {
        if (s_fault_hold_cnt >= RAM_LOG_FAULT_HOLD_SAMPLES)
        {
            g_ram_log.frozen = 1u;
            return;
        }
        s_fault_hold_cnt++;
    }
    else
    {
        s_fault_hold_cnt = 0u;
        g_ram_log.frozen = 0u;
    }

    idx = g_ram_log.write_idx;
    dst = &g_ram_log.samples[idx];

    dst->time_ms          = t->time_ms;
    dst->sys_mode         = (uint8_t)t->sys_mode;
    dst->sys_state        = (uint8_t)t->sys_state;
    dst->fault_flags      = (uint16_t)t->fault_flags;
    dst->speed_rpm        = t->speed_rpm;
    dst->speed_mps        = t->speed_mps;
    dst->ia_A             = t->ia_A;
    dst->hbridge_duty_pct = t->hbridge_duty_pct;
    dst->vrec_V           = t->vrec_V;
    dst->iL_A             = t->iL_A;
    dst->vout_V           = t->vout_V;
    dst->iout_A           = t->iout_A;
    dst->boost_duty_pct   = t->boost_duty_pct;

    idx++;
    if (idx >= RAM_LOG_CAPACITY)
    {
        idx = 0u;
    }
    g_ram_log.write_idx = idx;
    g_ram_log.total_samples++;
}

static void Uart1_SendChar(char c)
{
    uint32_t guard = UART_TX_TIMEOUT_LOOP;
    while (((USART1->SR & USART_SR_TXE) == 0u) && (guard > 0u))
    {
        guard--;
    }
    if (guard > 0u)
    {
        USART1->DR = (uint8_t)c;
    }
}

static void Uart1_SendStr(const char *s)
{
    while (*s != '\0')
    {
        Uart1_SendChar(*s++);
    }
}

static void Uart1_SendUInt(uint32_t v)
{
    char buf[10];
    uint32_t n = 0u;

    if (v == 0u)
    {
        Uart1_SendChar('0');
        return;
    }
    while (v > 0u)
    {
        buf[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0u)
    {
        Uart1_SendChar(buf[--n]);
    }
}

static void Uart1_SendFixed(float v, uint8_t decimals)
{
    static const uint32_t kScale[4] = {1u, 10u, 100u, 1000u};
    uint32_t scale;
    int32_t  scaled;
    uint32_t mag;
    uint32_t frac;

    if (!((v >= -100000.0f) && (v <= 100000.0f)))
    {
        Uart1_SendStr("NaN");
        return;
    }
    if (decimals > 3u) decimals = 3u;
    scale  = kScale[decimals];
    scaled = (int32_t)((v * (float)scale) + ((v >= 0.0f) ? 0.5f : -0.5f));
    if (scaled < 0)
    {
        Uart1_SendChar('-');
        mag = (uint32_t)(-scaled);
    }
    else
    {
        mag = (uint32_t)scaled;
    }

    Uart1_SendUInt(mag / scale);
    if (decimals > 0u)
    {
        Uart1_SendChar('.');
        frac = mag % scale;
        if ((decimals >= 3u) && (frac < 100u)) Uart1_SendChar('0');
        if ((decimals >= 2u) && (frac < 10u))  Uart1_SendChar('0');
        Uart1_SendUInt(frac);
    }
}

void App_Uart1Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    g.Pin       = GPIO_PIN_9;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &g);

    USART1->CR1 = 0u;
    USART1->CR2 = 0u;
    USART1->CR3 = 0u;
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + (UART_BAUDRATE / 2u)) / UART_BAUDRATE;
    USART1->CR1 = USART_CR1_TE | USART_CR1_UE;

    Uart1_SendStr("t_ms,state,fault,rpm,v_mps,ia_A,d1_pct,vrec_V,iL_A,vout_V,iout_A,d2_pct\r\n");
}

void App_Uart1SendTelemetry(const App_Telemetry_t *t)
{
    Uart1_SendUInt(t->time_ms);              Uart1_SendChar(',');
    Uart1_SendUInt(t->sys_state);            Uart1_SendChar(',');
    Uart1_SendUInt(t->fault_flags);          Uart1_SendChar(',');
    Uart1_SendFixed(t->speed_rpm, 1u);       Uart1_SendChar(',');
    Uart1_SendFixed(t->speed_mps, 2u);       Uart1_SendChar(',');
    Uart1_SendFixed(t->ia_A, 2u);            Uart1_SendChar(',');
    Uart1_SendFixed(t->hbridge_duty_pct, 1u);Uart1_SendChar(',');
    Uart1_SendFixed(t->vrec_V, 2u);          Uart1_SendChar(',');
    Uart1_SendFixed(t->iL_A, 2u);            Uart1_SendChar(',');
    Uart1_SendFixed(t->vout_V, 2u);          Uart1_SendChar(',');
    Uart1_SendFixed(t->iout_A, 2u);          Uart1_SendChar(',');
    Uart1_SendFixed(t->boost_duty_pct, 1u);  Uart1_SendStr("\r\n");
}
