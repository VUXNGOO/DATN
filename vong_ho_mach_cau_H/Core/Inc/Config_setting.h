/*
 * Config_setting.h
 *
 * Cau hinh tap trung cho he thong vong kin hop nhat tren 1 MCU STM32F401RCT6:
 *   - Nhanh 1: Cau H (TIM1 10 kHz, PA8/PB13) - Dong co DC 775 12,000 rpm (gia lap Savonius)
 *   - Nhanh 2: Boost (TIM5 40 kHz, PA2)     - May phat DC II noi tai / pin 48 V
 *   - 5 kenh ADC1 + DMA2_Stream0: PA4 (i_a), PA3 (iL), PA5 (Vrec), PA6 (Vout), PB0 (i_out)
 *   - Encoder 32-bit: TIM2 (PA0, PA1)
 */

#ifndef INC_CONFIG_SETTING_H_
#define INC_CONFIG_SETTING_H_

#include <stdint.h>

#if defined(__GNUC__)
  #define CTRL_HOT_FN                   __attribute__((optimize("O2")))
#else
  #define CTRL_HOT_FN
#endif

/* ---------------- Che do hoat dong & may trang thai ---------------- */
#define SYS_STATE_SOFT_START            1u
#define SYS_STATE_RUN                   2u
#define SYS_STATE_FAULT                 3u

/* g_sys_mode tren Live Expressions:
 *   0 = Vong ho ca Cau H va Boost (sua g_duty_hbridge_set, g_duty_boost_set)
 *   1 = Vong kin FULL (Savonius Turbine + Boost MPPT/CV) */
#define SYS_MODE_OPEN_LOOP              0u
#define SYS_MODE_CLOSE_LOOP             1u
#define SYS_MODE_DEFAULT                SYS_MODE_OPEN_LOOP

/* ---------------- Chu ky lay mau & tan so PWM (SYSCLK = 64 MHz) ---------------- */
#define BOOST_PWM_PERIOD_COUNTS         1600u       /* 64 MHz / 40 kHz (ARR = 1599)      */
#define BOOST_CURR_TS                   (1.0f / 40000.0f) /* 25 us (TIM5, prio 0)        */
#define BOOST_VOLT_DIVIDER              10u               /* 40 kHz / 10 = 4 kHz         */
#define BOOST_VOLT_TS                   (1.0f / 4000.0f)  /* 250 us                      */

#define HBRIDGE_PWM_PERIOD_COUNTS       6400u       /* 64 MHz / 10 kHz (ARR = 6399)      */
#define HBRIDGE_DEADTIME                51u         /* 51 * 15.625 ns = 0.8 us           */
#define HBRIDGE_CURR_TS                 (1.0f / 10000.0f) /* 100 us (TIM4, prio 1)       */

#define SPEED_TS                        (1.0f / 1000.0f)  /* 1 ms (TIM3, prio 2)         */
#define MPPT_DIVIDER_1KHZ               50u               /* 1 kHz / 50 = 20 Hz (50 ms)  */
#define SOFT_START_TICKS_1KHZ           700u              /* Khoi dong mem 0.7 s         */

/* ---------------- Gioi han Duty: Cau H bu 10%-30% (50% = dung 0 V), Boost 0%-85% ---------------- */
#define HBRIDGE_DUTY_MIN_F              0.10f       /* 10% = toc do toi da (+0.80*Vbus)  */
#define HBRIDGE_DUTY_RUN_MAX_F          0.30f       /* 30% = muc chay cham nhat (+0.40*Vbus) */
#define HBRIDGE_DUTY_MAX_F              0.50f       /* 50% = dung 0 V (khoa 1 chieu)     */
#define HBRIDGE_DUTY_IDLE_F             0.50f       /* 0 V tren dong co                  */
#define HBRIDGE_DUTY_INIT_F             0.50f       /* 50% = 0 V dung yen an toan khi boot */

#define BOOST_DUTY_MIN_F                0.00f
#define BOOST_DUTY_MAX_F                0.85f       /* Duty Boost toi da = 85%           */
#define BOOST_DUTY_INIT_F               0.00f       /* 0% = tat Boost an toan khi boot   */

/* ---------------- ADC1 + DMA 5 kenh (47.06 kHz) ---------------- */
#define ADC_NUM_CHANNELS                5u
#define ADC_IDX_IA                      0u          /* Rank 1: PA4 (IN4) - i_a Cau H     */
#define ADC_IDX_IL                      1u          /* Rank 2: PA3 (IN3) - iL Boost      */
#define ADC_IDX_VREC                    2u          /* Rank 3: PA5 (IN5) - Vrec Boost    */
#define ADC_IDX_VOUT                    3u          /* Rank 4: PA6 (IN6) - Vout Boost    */
#define ADC_IDX_IOUT                    4u          /* Rank 5: PB0 (IN8) - i_out Boost   */

#define ADC_VREF                        3.3f
#define ADC_FULLSCALE                   4095.0f

#define IA_ZERO_V_INIT                  1.650f      /* Tu hieu chuan luc boot khi PWM tat*/
#define IA_GAIN_V_PER_A_INIT            0.0164f     /* AMC1301 (8.2) * R_shunt (2 mOhm)  */
#define IA_DIR_INIT                     (-1)        /* -1 cho dai 10%-50%                */

#define GAIN_CURR_IL                    0.004416667f
#define OFFSET_CURR_IL                  (-0.98f)
#define GAIN_VOLT_RECT                  0.0087678f
#define GAIN_VOLT_LOAD                  0.03504f
#define OFFSET_VOLT_LOAD                0.372f
#define GAIN_CURR_IOUT                  0.0021631f

/* ---------------- Dong co DC 775 (12,000 rpm) & Turbine Savonius ---------------- */
#define HBRIDGE_VBUS_INIT_V             24.0f
#define MOTOR_J_KGM2                    7.1e-5f
#define MOTOR_B_NMS                     1.5e-5f
#define MOTOR_KT_NM_PER_A               0.019099f   /* 24 V / 1256.6 rad/s (12,000 rpm)  */
#define MOTOR_IA_MAX_A                  16.0f
#define MOTOR_W_MAX_RAD_S               1250.0f     /* ~11,937 rpm (< 12,000 rpm)        */

#define TURBINE_GEAR_VIRTUAL            20.87f
#define TURBINE_RHO_AIR                 1.225f
#define TURBINE_RADIUS_M                0.24f
#define TURBINE_AREA_M2                 1.0f
#define TURBINE_C1                      0.16f
#define TURBINE_C2                      38.0f
#define TURBINE_C4                      21.0f
#define TURBINE_C5                      (-3.0f)
#define TURBINE_C6                      0.011f
#define TURBINE_VW_INIT_MPS             8.0f        /* Toc do gio danh dinh [m/s]        */
#define TURBINE_VW_MIN_MPS              2.5f        /* Cut-in wind speed [m/s]           */
#define TURBINE_VW_MAX_MPS              25.0f       /* Shut-down wind speed [m/s]        */

/* ---------------- Encoder (TIM2: PA0, PA1) ---------------- */
#define ENC_PIN_A                       GPIO_PIN_0
#define ENC_PIN_B                       GPIO_PIN_1
#define ENC_PPR_DEFAULT                 400.0f      /* 400 PPR (x4 = 1600 xung/vong)     */
#define ENC_DIR                         1           /* Doi thanh -1 neu nguoc chieu A/B  */
#define SPEED_LPF_FC_HZ                 30.0f

/* ---------------- Tham so PI Cau H (don vi SI, DC 775 12,000 rpm thuc te) ---------------- */
/* Vong dong: DC 775 tran La ~ 0.5-1 mH (w_cc ~ 1000-1500 rad/s, giam nhay nhieu ADC PA4)
 * Vong toc do: w_cs ~ 35-45 rad/s < LPF 30 Hz (188.5 rad/s) -> du tru pha > 58 deg         */
#define PI_HBRIDGE_CURR_KP              1.0f
#define PI_HBRIDGE_CURR_KI              500.0f
#define PI_HBRIDGE_SPD_KP               0.16f
#define PI_HBRIDGE_SPD_KI               1.6f
#define HBRIDGE_OPENLOOP_RAMP_STEP      0.001f      /* 50%->20% trong 30 ms @ 10 kHz     */

/* ---------------- Tham so PI & MPPT Boost (mac dinh tran CV 48 V) ---------------- */
#define BOOST_VOUT_SET_INIT_V           48.0f       /* Tran ap CV mac dinh 48 V (sua duoc live) */
#define BOOST_VOUT_MAX_SET_V            56.0f
#define BOOST_IL_MAX_A                  10.0f
#define BOOST_IL_RAMP_INC_40KHZ         0.002f      /* Tang mem 80 A/s @ 40 kHz          */
#define BOOST_IL_RAMP_DEC_40KHZ         0.020f      /* Giam nhanh 800 A/s chong vot ap   */
#define BOOST_OPENLOOP_RAMP_STEP        0.0002f     /* 0->0.8 trong 100 ms @ 40 kHz      */

#define PI_BOOST_CURR_KP                0.04f       /* Duty / A @ 40 kHz                 */
#define PI_BOOST_CURR_KI                80.0f       /* Duty / (A*s)                      */
#define PI_BOOST_VOLT_KP                0.45f       /* A / V @ 4 kHz                     */
#define PI_BOOST_VOLT_KI                25.0f       /* A / (V*s)                         */

#define BOOST_MPPT_STEP_A               0.08f       /* Buoc nhay iL* moi 50 ms           */
#define BOOST_MPPT_DEADBAND_W           0.05f       /* Vung chet dao chieu cong suat [W] */
#define BOOST_MPPT_VREC_MIN_V           4.0f        /* Khoa MPPT khi may phat chua len ap [V] */

/* ---------------- Bao ve lien dong (ngat ca PWM1 va PWM2) ---------------- */
#define OCP_ENABLE_INIT                 1u          /* 1: bat san OCP/OVP; 0: tat tam khi test board roi */
#define FAULT_BIT_HBRIDGE_OC            (1u << 0)   /* |i_a| > FAULT_IA_MAX_A            */
#define FAULT_BIT_BOOST_IL_OC           (1u << 1)   /* iL > FAULT_IL_MAX_A               */
#define FAULT_BIT_BOOST_OVP             (1u << 2)   /* Vout > FAULT_VOUT_MAX_V           */
#define FAULT_BIT_BOOST_IOUT_OC         (1u << 3)   /* i_out > FAULT_IOUT_MAX_A          */
#define FAULT_BIT_OVERSPEED             (1u << 4)   /* |w| > FAULT_W_MAX_RAD_S           */

#define FAULT_IA_MAX_A                  18.0f
#define FAULT_IL_MAX_A                  15.0f
#define FAULT_VOUT_MAX_V                60.0f
#define FAULT_IOUT_MAX_A                8.0f        /* < 8.86 A toan thang ADC PB0       */
#define FAULT_W_MAX_RAD_S               1500.0f     /* ~14,324 rpm (120% cua 12,000 rpm) */
#define FAULT_TRIP_COUNT                4u          /* 4 mau lien tiep moi chot loi      */

/* ---------------- Bo dem RAM (25 Hz x 1000 mau = 40 s) doc qua ST-Link V2 ---------------- */
#define RAM_LOG_PERIOD_MS               40u         /* 25 Hz (40 ms/mau)                 */
#define RAM_LOG_CAPACITY                1000u       /* 44 KB RAM (STM32F401 co 64 KB)    */
#define RAM_LOG_FAULT_HOLD_SAMPLES      25u         /* Giu 1 s sau FAULT roi dung ghi de */

/* ---------------- UART1 CSV Telemetry cho MATLAB (PA9, 115200 8N1) ---------------- */
#define UART_TELEMETRY_ENABLE           1u
#define UART_BAUDRATE                   115200u
#define UART_TELEMETRY_PERIOD_MS        100u
#define UART_TX_TIMEOUT_LOOP            20000u

#endif /* INC_CONFIG_SETTING_H_ */
