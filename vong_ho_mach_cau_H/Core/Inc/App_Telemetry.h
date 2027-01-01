/*
 * App_Telemetry.h
 *
 * 1) Bo dem RAM vong tron (g_ram_log, 25 Hz x 1000 mau = 40 s gan nhat):
 *    doc truc tiep qua ST-Link V2 (SWD Hot-Plug / Shared ST-LINK) xuat CSV ve MATLAB.
 * 2) Tuy chon xuat CSV 10 Hz qua USART1_TX (PA9, 115200 8N1) cho USB-TTL / Proteus.
 */

#ifndef INC_APP_TELEMETRY_H_
#define INC_APP_TELEMETRY_H_

#include <stdint.h>
#include "Config_setting.h"

#define RAM_LOG_MAGIC 0x4C4F4731u /* "LOG1" */

typedef struct
{
    uint32_t time_ms;
    uint32_t sys_mode;
    uint32_t sys_state;
    uint32_t fault_flags;
    float    speed_rpm;
    float    speed_mps;
    float    ia_A;
    float    hbridge_duty_pct;
    float    vrec_V;
    float    iL_A;
    float    vout_V;
    float    iout_A;
    float    boost_duty_pct;
} App_Telemetry_t;

/* 1 mau log trong RAM = dung 44 byte (can chinh 4 byte, khong padding) */
typedef struct
{
    uint32_t time_ms;
    uint8_t  sys_mode;
    uint8_t  sys_state;
    uint16_t fault_flags;
    float    speed_rpm;
    float    speed_mps;
    float    ia_A;
    float    hbridge_duty_pct;
    float    vrec_V;
    float    iL_A;
    float    vout_V;
    float    iout_A;
    float    boost_duty_pct;
} App_LogRec_t;

typedef struct
{
    uint32_t     magic;
    uint32_t     write_idx;
    uint32_t     total_samples;
    uint32_t     capacity;
    uint32_t     rec_size;
    uint32_t     frozen;
    App_LogRec_t samples[RAM_LOG_CAPACITY];
} App_RamLog_t;

extern App_RamLog_t g_ram_log;

void App_RamLogInit(void);
void App_RamLogPush(const App_Telemetry_t *t);

void App_Uart1Init(void);
void App_Uart1SendTelemetry(const App_Telemetry_t *t);

#endif /* INC_APP_TELEMETRY_H_ */
