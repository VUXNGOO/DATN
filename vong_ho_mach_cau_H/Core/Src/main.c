/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : He thong vong kin hop nhat Cau H + Boost tren 1 MCU STM32F401RCT6
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/*
 * =============================================================================
 *        LUU DO VONG KIN HOP NHAT 1 MCU (STM32F401RCT6 @ 64 MHz)
 *        NHANH 1: CAU H (TIM1 10 kHz)  <== TRUC CUNG ==>  NHANH 2: BOOST (TIM5 40 kHz)
 * =============================================================================
 *  ADC1 + DMA2_Stream0 (Circular, 5 kenh @ 47.06 kHz, KHONG ngat DMA):
 *    Rank 1: PA4 (i_a), Rank 2: PA3 (iL), Rank 3: PA5 (Vrec), Rank 4: PA6 (Vout), Rank 5: PB0 (i_out)
 *
 *  PHAN TANG UU TIEN NGAT NVIC:
 *    [Prio 0] TIM5 ISR (40 kHz / 25 us)  : Doc iL + OCP nhanh -> PI dong Boost -> TIM5->CCR3 (<= 85%)
 *                                          Chia 10 (4 kHz): doc Vrec, Vout, i_out -> tran CV -> iL*
 *    [Prio 1] TIM4 ISR (10 kHz / 100 us) : Doc i_a + OCP nhanh -> PI dong Cau H -> TIM1->CCR1 (10%-50%)
 *    [Prio 2] TIM3 ISR (1 kHz / 1 ms)    : Doc Encoder TIM2 -> w; State/Fault; Savonius + LUT 2D -> Ia*
 *                                          Chia 50 (20 Hz): MPPT P&O -> iL_mppt
 *    [Nen]    while (1)                  : Tu khoi phuc ADC OVR + gui CSV 10 Hz qua UART1 (PA9) cho MATLAB
 * =============================================================================
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Config_setting.h"
#include "Controller.h"
#include "Lowpass_filter.h"
#include "App_Telemetry.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RPM_TO_RAD_S    (2.0f * 3.14159265358979323846f / 60.0f)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

/* USER CODE BEGIN PV */
static volatile uint16_t s_adc_dma[ADC_NUM_CHANNELS] = {0};
static HBridge_Ctrl_t    s_hbridge;
static Boost_Ctrl_t      s_boost;
static Sys_Coord_t       s_sys;
static LOWPASSFILTER     s_lpf_speed;
static LOWPASSFILTER     s_lpf_vout;
static LOWPASSFILTER     s_lpf_vrec;
static LOWPASSFILTER     s_lpf_iout;
static LOWPASSFILTER     s_lpf_ia;

static uint32_t          s_boost_div_cnt    = 0u;
static uint32_t          s_mppt_div_cnt     = 0u;
static uint32_t          s_prev_enc_count   = 0u;
static uint32_t          s_prev_hb_close_1k = 0u;
static uint32_t          s_prev_hb_close_10k = 0u;
static uint32_t          s_prev_bst_close   = 0u;
static uint16_t          s_fast_iL_cnt      = 0u;
static uint16_t          s_fast_ia_cnt      = 0u;
static volatile uint8_t  s_fast_oc_iL       = 0u; /* Chi ghi boi TIM5 */
static volatile uint8_t  s_fast_oc_ia       = 0u; /* Chi ghi boi TIM4 */
static volatile uint32_t s_adc_ovr_req      = 0u;

/* ================== 19 BIEN LIVE EXPRESSIONS (4-BYTE ALIGNED) ===============
 *   - g_sys_mode = 0 : Vong ho ca Cau H & Boost (sua g_duty_hbridge_set, g_duty_boost_set)
 *   - g_sys_mode = 1 : Vong kin FULL (Savonius 12,000 rpm + Boost MPPT/CV 48 V)
 * ============================================================================ */

/* ---- 1. Che do, trang thai & bao ve lien dong ---- */
volatile uint32_t g_sys_mode         = SYS_MODE_DEFAULT;      /* 0=Vong ho, 1=Vong kin FULL */
volatile uint32_t g_sys_state        = SYS_STATE_SOFT_START;  /* 1:SOFT 2:RUN 3:FAULT       */
volatile uint32_t g_fault_flags      = 0u;                    /* Ghi 0 de xoa loi           */
volatile uint32_t g_ocp_enable       = OCP_ENABLE_INIT;       /* 0:tat OCP bench, 1:bat OCP */

/* ---- 2. Duty vong ho (khi g_sys_mode=0) & duty thuc te ---- */
volatile float    g_duty_hbridge_set = HBRIDGE_DUTY_INIT_F;   /* Duty Cau H 0.10..0.30 (0.50=dung) */
volatile float    g_duty_boost_set   = BOOST_DUTY_INIT_F;     /* Duty Boost 0.00..0.85      */
volatile float    g_hbridge_duty_pct = 0.0f;                  /* Duty thuc PA8/PB13 [%]     */
volatile float    g_boost_duty_pct   = 0.0f;                  /* Duty thuc PA2 [%]          */

/* ---- 3. Tham so dat vong kin (khi g_sys_mode=1) ---- */
volatile float    g_vw_mps           = TURBINE_VW_INIT_MPS;   /* Toc do gio gia lap [m/s]   */
volatile float    g_vout_set_V       = BOOST_VOUT_SET_INIT_V; /* Tran ap CV [V] (mac 48 V)  */

/* ---- 4. Encoder & toc do (PA0/PA1) ---- */
volatile uint32_t g_enc_count        = 0u;                    /* Bo dem Encoder TIM2 32-bit */
volatile float    g_speed_rpm        = 0.0f;                  /* Toc do truc dong co [rpm]  */
volatile float    g_speed_mps        = 0.0f;                  /* Toc do dai (w/G)*R [m/s]   */

/* ---- 5. Cam bien ADC (5 kenh: PA4, PA3, PA5, PA6, PB0) ---- */
volatile float    g_ia_A             = 0.0f;                  /* Dong phan ung i_a [A]      */
volatile float    g_ia_zero_V        = IA_ZERO_V_INIT;        /* Moc 0 A PA4 (tu hieu chuan)*/
volatile float    g_boost_vout_V     = 0.0f;                  /* Vout tren tai/pin [V] (PA6)*/
volatile float    g_boost_iout_A     = 0.0f;                  /* i_out qua tai/pin [A] (PB0)*/
volatile float    g_boost_vrec_V     = 0.0f;                  /* Vrec vao Boost [V] (PA5)   */
volatile float    g_boost_iL_A       = 0.0f;                  /* iL cuon cam [A] (PA3)      */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
/* USER CODE BEGIN PFP */
static void  App_AdcStartClean(void);
static void  App_CalibrateIaZero(void);
static float App_SanitizeLiveFloat(volatile float *var, float lo, float hi, float fallback);
static float App_LpfSafe(LOWPASSFILTER *lpf, float x);
void         App_Tim5_Isr40kHz(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();

  /* USER CODE BEGIN Init */
  HBridge_Init(&s_hbridge);
  Boost_Init(&s_boost);
  SysCoord_Init(&s_sys);
  App_RamLogInit();

  LOWPASSFILTER_Init(&s_lpf_speed);
  LOWPASSFILTER_SetCutoffFreq(&s_lpf_speed, SPEED_TS, SPEED_LPF_FC_HZ);

  LOWPASSFILTER_Init(&s_lpf_vout);
  LOWPASSFILTER_SetCutoffFreq(&s_lpf_vout, BOOST_VOLT_TS, 200.0f);

  LOWPASSFILTER_Init(&s_lpf_vrec);
  LOWPASSFILTER_SetCutoffFreq(&s_lpf_vrec, BOOST_VOLT_TS, 200.0f);

  LOWPASSFILTER_Init(&s_lpf_iout);
  LOWPASSFILTER_SetCutoffFreq(&s_lpf_iout, BOOST_VOLT_TS, 200.0f);

  LOWPASSFILTER_Init(&s_lpf_ia);
  LOWPASSFILTER_SetCutoffFreq(&s_lpf_ia, HBRIDGE_CURR_TS, 1000.0f);
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */
  /* Chot cung dead-time 0.8 us + OSSI/OSSR (keo muc thap khi MOE = 0) */
  TIM1->BDTR = (TIM1->BDTR & ~TIM_BDTR_DTG) | (HBRIDGE_DEADTIME & TIM_BDTR_DTG)
               | TIM_BDTR_OSSI | TIM_BDTR_OSSR;

  /* Dong bang TIM1/3/4 khi Pause debug (khong dong bang TIM5 vi GP timer khong co OSSI) */
  __HAL_DBGMCU_FREEZE_TIM1();
  __HAL_DBGMCU_FREEZE_TIM3();
  __HAL_DBGMCU_FREEZE_TIM4();

#if (UART_TELEMETRY_ENABLE != 0u)
  App_Uart1Init();
#endif

  /* Dat CCR an toan (50% = 0 V cau H, 0% Boost) TRUOC khi bat xung */
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,
                        Ctrl_DutyToCCR(HBRIDGE_DUTY_IDLE_F, HBRIDGE_PWM_PERIOD_COUNTS));
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0u);

  /* Bat ADC1 + DMA circular 5 kenh va tu do moc 0 A PA4 khi PWM dang tat */
  App_AdcStartClean();
  App_CalibrateIaZero();

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  __HAL_TIM_SET_COUNTER(&htim2, 0u);
  s_prev_enc_count = 0u;
  g_enc_count      = 0u;

  /* Bat ngat theo thu tu uu tien: TIM3(2) -> TIM4(1) -> TIM5(0) */
  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim3);

  __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim4);

  __HAL_TIM_CLEAR_FLAG(&htim5, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim5);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t last_log_ms  = HAL_GetTick();
#if (UART_TELEMETRY_ENABLE != 0u)
  uint32_t last_uart_ms = last_log_ms;
#endif
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if ((s_adc_ovr_req != 0u) || ((ADC1->SR & ADC_SR_OVR) != 0u))
    {
      s_adc_ovr_req = 0u;
      (void)HAL_ADC_Stop_DMA(&hadc1);
      App_AdcStartClean();
    }

    {
      uint32_t now_ms    = HAL_GetTick();
      uint32_t do_ramlog = ((uint32_t)(now_ms - last_log_ms) >= RAM_LOG_PERIOD_MS) ? 1u : 0u;
#if (UART_TELEMETRY_ENABLE != 0u)
      uint32_t do_uart   = ((uint32_t)(now_ms - last_uart_ms) >= UART_TELEMETRY_PERIOD_MS) ? 1u : 0u;
#else
      uint32_t do_uart   = 0u;
#endif
      if ((do_ramlog != 0u) || (do_uart != 0u))
      {
        App_Telemetry_t snap;
        uint32_t primask = __get_PRIMASK();

        __disable_irq();
        snap.time_ms          = now_ms;
        snap.sys_mode         = g_sys_mode;
        snap.sys_state        = g_sys_state;
        snap.fault_flags      = g_fault_flags;
        snap.speed_rpm        = g_speed_rpm;
        snap.speed_mps        = g_speed_mps;
        snap.ia_A             = g_ia_A;
        snap.hbridge_duty_pct = g_hbridge_duty_pct;
        snap.vrec_V           = g_boost_vrec_V;
        snap.iL_A             = g_boost_iL_A;
        snap.vout_V           = g_boost_vout_V;
        snap.iout_A           = g_boost_iout_A;
        snap.boost_duty_pct   = g_boost_duty_pct;
        __set_PRIMASK(primask);

        if (do_ramlog != 0u)
        {
          last_log_ms = now_ms;
          App_RamLogPush(&snap);
        }
#if (UART_TELEMETRY_ENABLE != 0u)
        if (do_uart != 0u)
        {
          last_uart_ms = now_ms;
          App_Uart1SendTelemetry(&snap);
        }
#endif
      }
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration (HSI 16 MHz -> PLL VCO 256 MHz / 4 = 64 MHz)
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 128;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

/**
  * @brief ADC1 Initialization Function (5 kenh scan circular @ 16 MHz, 56 cycles -> 47.06 kHz)
  */
static void MX_ADC1_Init(void)
{
  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = ADC_NUM_CHANNELS;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

  sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;

  /* Rank 1: PA4 (i_a), Rank 2: PA3 (iL), Rank 3: PA5 (Vrec), Rank 4: PA6 (Vout), Rank 5: PB0 (i_out) */
  sConfig.Channel = ADC_CHANNEL_4; sConfig.Rank = 1;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();

  sConfig.Channel = ADC_CHANNEL_3; sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();

  sConfig.Channel = ADC_CHANNEL_5; sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();

  sConfig.Channel = ADC_CHANNEL_6; sConfig.Rank = 4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();

  sConfig.Channel = ADC_CHANNEL_8; sConfig.Rank = 5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */
}

/**
  * @brief TIM1 Initialization Function (PWM Cau H 10 kHz: PA8=CH1, PB13=CH1N)
  */
static void MX_TIM1_Init(void)
{
  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = HBRIDGE_PWM_PERIOD_COUNTS - 1u;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK) Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) Error_Handler();

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = Ctrl_DutyToCCR(HBRIDGE_DUTY_IDLE_F, HBRIDGE_PWM_PERIOD_COUNTS);
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();

  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_ENABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_ENABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = HBRIDGE_DEADTIME;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);
}

/**
  * @brief TIM2 Initialization Function (Encoder 32-bit TI12: PA0, PA1)
  */
static void MX_TIM2_Init(void)
{
  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295u;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 7; /* 0.5 us @ 64 MHz: loc gai nhieu nhung qua tot > 15,000 rpm */
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 7;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
}

/**
  * @brief TIM3 Initialization Function (1 kHz / 1 ms: Encoder + Turbine + PI + MPPT)
  */
static void MX_TIM3_Init(void)
{
  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 6399;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 9; /* 64 MHz / 6400 / 10 = 1 kHz */
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK) Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
}

/**
  * @brief TIM4 Initialization Function (10 kHz / 100 us: Vong dong Cau H)
  */
static void MX_TIM4_Init(void)
{
  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 63;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 99; /* 64 MHz / 64 / 100 = 10 kHz */
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK) Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
}

/**
  * @brief TIM5 Initialization Function (PWM Boost 40 kHz PA2 + ngat 40 kHz prio 0)
  */
static void MX_TIM5_Init(void)
{
  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = BOOST_PWM_PERIOD_COUNTS - 1u; /* 64 MHz / 1600 = 40 kHz */
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK) Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK) Error_Handler();

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0u;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) Error_Handler();

  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);
}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA2_CLK_ENABLE();
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
}

/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
}

/* USER CODE BEGIN 4 */
/* Cat cung tuc thi ca TIM1 (PA8/PB13) va TIM5 (PA2 -> Force Inactive 0V) khi loi nghiem trong */
void App_ForcePwmSafeOff(void)
{
  if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0u)
  {
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->CCR1  = HBRIDGE_PWM_PERIOD_COUNTS / 2u; /* 50% = 0 V, thuan so nguyen khong dung FPU trong Fault */
  }
  if ((RCC->APB1ENR & RCC_APB1ENR_TIM5EN) != 0u)
  {
    /* Ep OC3M = 100 (Force Inactive) de keo PA2 xuong 0 V ngay lap tuc bat chap OC3PE */
    TIM5->CCMR2 = (TIM5->CCMR2 & ~TIM_CCMR2_OC3M) | TIM_CCMR2_OC3M_2;
    TIM5->CCR3  = 0u;
    TIM5->CR1  &= ~TIM_CR1_CEN;
  }
}

static void App_AdcStartClean(void)
{
  __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_OVR | ADC_FLAG_EOC);
  (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(uintptr_t)s_adc_dma, ADC_NUM_CHANNELS);
  /* DMA circular tu cap nhat 5 kenh o 47.06 kHz, tat ngat HT/TC de tiet kiem CPU */
  __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT | DMA_IT_TC);
}

/* Kep bien float sua tay tren Live Watch va ghi nguoc neu ngoai bien / NaN */
static CTRL_HOT_FN float App_SanitizeLiveFloat(volatile float *var, float lo, float hi, float fallback)
{
  float raw = *var;
  float v   = Ctrl_ClampFinite(raw, lo, hi, fallback);
  if (v != raw)
  {
    *var = v;
  }
  return v;
}

/* Chay LPF bac 1 kem xoa trang thai Vout_k1 neu gap NaN/Inf */
static CTRL_HOT_FN float App_LpfSafe(LOWPASSFILTER *lpf, float x)
{
  float y = LOWPASSFILTER_Run(lpf, x);
  if (!((y >= -1.0e6f) && (y <= 1.0e6f)))
  {
    lpf->Vout    = 0.0f;
    lpf->Vout_k1 = 0.0f;
    return 0.0f;
  }
  return y;
}

static void App_CalibrateIaZero(void)
{
  uint32_t t0    = HAL_GetTick();
  uint32_t count = 0u;
  uint32_t sum   = 0u;

  /* Cho 2 ms cho DMA on dinh, sau do lay 16 mau doc lap cach nhau 1 ms luc PWM tat */
  while ((uint32_t)(HAL_GetTick() - t0) < 2u) { }
  t0 = HAL_GetTick();
  while ((count < 16u) && ((uint32_t)(HAL_GetTick() - t0) < 25u))
  {
    uint32_t tick = HAL_GetTick();
    sum += (uint32_t)s_adc_dma[ADC_IDX_IA];
    count++;
    while ((HAL_GetTick() == tick) && ((uint32_t)(HAL_GetTick() - t0) < 25u)) { }
  }

  if (count >= 8u)
  {
    float avg_v = ((float)sum / (float)count) * (ADC_VREF / ADC_FULLSCALE);
    if ((avg_v >= 0.30f) && (avg_v <= 3.00f))
    {
      g_ia_zero_V = avg_v;
    }
  }
}

/* ========== [PRIO 0] TIM5 (40 kHz / 25 us): Goi truc tiep tu TIM5_IRQHandler ========== */
CTRL_HOT_FN void App_Tim5_Isr40kHz(void)
{
  uint32_t st    = g_sys_state;
  uint32_t close = (g_sys_mode == SYS_MODE_CLOSE_LOOP) ? 1u : 0u;
  float    iL    = ((float)s_adc_dma[ADC_IDX_IL] * GAIN_CURR_IL) + OFFSET_CURR_IL;
  uint32_t eff_st;

  g_boost_iL_A = iL;

  /* Bao ve qua dong cuon cam nhanh (~100 us) khi bat OCP */
  if (g_ocp_enable != 0u)
  {
    if (iL > FAULT_IL_MAX_A)
    {
      if (++s_fast_iL_cnt >= FAULT_TRIP_COUNT)
      {
        s_fast_iL_cnt = FAULT_TRIP_COUNT;
        s_fast_oc_iL  = 1u;
      }
    }
    else
    {
      s_fast_iL_cnt = 0u;
      if (st == SYS_STATE_FAULT) s_fast_oc_iL = 0u;
    }
  }
  else
  {
    s_fast_iL_cnt = 0u;
    s_fast_oc_iL  = 0u;
  }

  eff_st = (s_fast_oc_iL != 0u) ? SYS_STATE_FAULT : st;

  if (close != s_prev_bst_close)
  {
    s_boost.pi_curr.I            = s_boost.duty_cmd;
    s_boost.ramp_duty.output_val = s_boost.duty_cmd;
    s_boost.pi_volt.I            = Ctrl_ClampFinite(iL, 0.0f, BOOST_IL_MAX_A, 0.0f);
    s_prev_bst_close             = close;
  }

  /* Chia tan 10 -> 4 kHz (250 us): doc Vrec, Vout, i_out va chay tran CV */
  if (++s_boost_div_cnt >= BOOST_VOLT_DIVIDER)
  {
    float vrec    = App_LpfSafe(&s_lpf_vrec, (float)s_adc_dma[ADC_IDX_VREC] * GAIN_VOLT_RECT);
    float vout    = App_LpfSafe(&s_lpf_vout, ((float)s_adc_dma[ADC_IDX_VOUT] * GAIN_VOLT_LOAD) + OFFSET_VOLT_LOAD);
    float iout    = App_LpfSafe(&s_lpf_iout, (float)s_adc_dma[ADC_IDX_IOUT] * GAIN_CURR_IOUT);
    float vout_sp = App_SanitizeLiveFloat(&g_vout_set_V, 0.0f, BOOST_VOUT_MAX_SET_V, BOOST_VOUT_SET_INIT_V);

    s_boost_div_cnt = 0u;
    g_boost_vrec_V  = vrec;
    g_boost_vout_V  = vout;
    g_boost_iout_A  = iout;

    Boost_RunVoltage4kHz(&s_boost, close, eff_st, vout_sp, vout, iL);
  }

  {
    float duty_sp = App_SanitizeLiveFloat(&g_duty_boost_set, BOOST_DUTY_MIN_F, BOOST_DUTY_MAX_F, BOOST_DUTY_INIT_F);
    float duty    = Boost_RunCurrent40kHz(&s_boost, close, eff_st, duty_sp, iL);

    TIM5->CCR3       = (eff_st == SYS_STATE_FAULT) ? 0u : Ctrl_DutyToCCR(duty, BOOST_PWM_PERIOD_COUNTS);
    g_boost_duty_pct = duty * 100.0f;
  }
}

CTRL_HOT_FN void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* ========== [PRIO 1] TIM4 (10 kHz / 100 us): VONG DONG CAU H ============== */
  if (htim->Instance == TIM4)
  {
    uint32_t st    = g_sys_state;
    uint32_t close = (g_sys_mode == SYS_MODE_CLOSE_LOOP) ? 1u : 0u;
    float    ia_v  = (float)s_adc_dma[ADC_IDX_IA] * (ADC_VREF / ADC_FULLSCALE);
    float    zero  = App_SanitizeLiveFloat(&g_ia_zero_V, 0.30f, 3.00f, IA_ZERO_V_INIT);
    float    ia    = App_LpfSafe(&s_lpf_ia, (float)IA_DIR_INIT * ((ia_v - zero) / IA_GAIN_V_PER_A_INIT));
    float    ia_abs = (ia >= 0.0f) ? ia : -ia;
    uint32_t eff_st;

    g_ia_A = ia;

    /* Bao ve qua dong phan ung nhanh (~400 us) khi bat OCP */
    if (g_ocp_enable != 0u)
    {
      if (ia_abs > FAULT_IA_MAX_A)
      {
        if (++s_fast_ia_cnt >= FAULT_TRIP_COUNT)
        {
          s_fast_ia_cnt = FAULT_TRIP_COUNT;
          s_fast_oc_ia  = 1u;
        }
      }
      else
      {
        s_fast_ia_cnt = 0u;
        if (st == SYS_STATE_FAULT) s_fast_oc_ia = 0u;
      }
    }
    else
    {
      s_fast_ia_cnt = 0u;
      s_fast_oc_ia  = 0u;
    }

    eff_st = (s_fast_oc_ia != 0u) ? SYS_STATE_FAULT : st;

    if (close != s_prev_hb_close_10k)
    {
      s_hbridge.pi_curr.I            = s_hbridge.v_cmd_V;
      s_hbridge.ramp_duty.output_val = s_hbridge.duty_cmd;
      s_prev_hb_close_10k            = close;
    }

    {
      float duty_sp = App_SanitizeLiveFloat(&g_duty_hbridge_set, HBRIDGE_DUTY_MIN_F, HBRIDGE_DUTY_MAX_F, HBRIDGE_DUTY_INIT_F);
      /* Giu 0.50 de dung 0 V; moi muc chay chu dong (< 0.495) kep trong [0.10, 0.30] */
      if ((duty_sp > HBRIDGE_DUTY_RUN_MAX_F) && (duty_sp < (HBRIDGE_DUTY_IDLE_F - 0.005f)))
      {
        duty_sp            = HBRIDGE_DUTY_RUN_MAX_F;
        g_duty_hbridge_set = duty_sp;
      }
      else if (duty_sp >= (HBRIDGE_DUTY_IDLE_F - 0.005f))
      {
        duty_sp = HBRIDGE_DUTY_IDLE_F;
        if (g_duty_hbridge_set != duty_sp) g_duty_hbridge_set = duty_sp;
      }
      float duty    = HBridge_RunCurrent10kHz(&s_hbridge, close, eff_st, duty_sp, ia, HBRIDGE_VBUS_INIT_V);

      if (eff_st == SYS_STATE_FAULT)
      {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        /* Giu CCR1 = 50% (0 V) tranh xung +24V 1 chu ky khi bat lai MOE */
        TIM1->CCR1  = Ctrl_DutyToCCR(HBRIDGE_DUTY_IDLE_F, HBRIDGE_PWM_PERIOD_COUNTS);
        g_hbridge_duty_pct = 0.0f;
      }
      else
      {
        TIM1->CCR1 = Ctrl_DutyToCCR(duty, HBRIDGE_PWM_PERIOD_COUNTS);
        if ((TIM1->BDTR & TIM_BDTR_MOE) == 0u)
        {
          __HAL_TIM_MOE_ENABLE(&htim1);
        }
        g_hbridge_duty_pct = duty * 100.0f;
      }
    }
    return;
  }

  /* ======= [PRIO 2] TIM3 (1 kHz / 1 ms): ENCODER + TURBINE + PI + MPPT ====== */
  if (htim->Instance == TIM3)
  {
    uint32_t now   = __HAL_TIM_GET_COUNTER(&htim2);
    int32_t  delta = (int32_t)(now - s_prev_enc_count) * ENC_DIR;
    float    rpm   = (float)delta * (60.0f / (SPEED_TS * 4.0f * ENC_PPR_DEFAULT));
    float    rpm_f = App_LpfSafe(&s_lpf_speed, rpm);
    float    w_f   = rpm_f * RPM_TO_RAD_S;
    uint32_t smode = g_sys_mode;
    uint32_t close;
    uint32_t fast_faults;
    float    vw_sp;

    if (smode > SYS_MODE_CLOSE_LOOP)
    {
      smode      = SYS_MODE_OPEN_LOOP;
      g_sys_mode = SYS_MODE_OPEN_LOOP;
    }
    close = (smode == SYS_MODE_CLOSE_LOOP) ? 1u : 0u;

    s_prev_enc_count = now;
    g_enc_count      = now;
    g_speed_rpm      = rpm_f;
    g_speed_mps      = (w_f / TURBINE_GEAR_VIRTUAL) * TURBINE_RADIUS_M;

    /* 1. Cap nhat may trang thai & bao ve lien dong */
    fast_faults = ((s_fast_oc_ia != 0u) ? FAULT_BIT_HBRIDGE_OC : 0u)
                | ((s_fast_oc_iL != 0u) ? FAULT_BIT_BOOST_IL_OC : 0u);
    SysCoord_Step1kHz(&s_sys, close, g_fault_flags, fast_faults, g_ocp_enable,
                      w_f, g_ia_A, g_boost_iL_A, g_boost_vout_V, g_boost_iout_A);
    g_sys_state   = s_sys.state;
    g_fault_flags = s_sys.fault_flags;

    if (close != s_prev_hb_close_1k)
    {
      float ia_track = Ctrl_ClampFinite(g_ia_A, 0.0f, MOTOR_IA_MAX_A, 0.0f);
      s_hbridge.pi_speed.I    = ia_track;
      s_hbridge.turbine_w_ref = Ctrl_ClampFinite(w_f, 0.0f, MOTOR_W_MAX_RAD_S, 0.0f);
      s_prev_hb_close_1k      = close;
    }

    /* 2. Nhanh Cau H: Savonius + LUT 2D + PI toc do -> Ia_ref */
    vw_sp = App_SanitizeLiveFloat(&g_vw_mps, 0.0f, TURBINE_VW_MAX_MPS, TURBINE_VW_INIT_MPS);
    HBridge_RunSpeed1kHz(&s_hbridge, close, s_sys.state, vw_sp, w_f, g_ia_A);

    /* 3. Nhanh Boost: bam em iL_mppt o 1 kHz khi chua RUN vong kin; chay MPPT 20 Hz khi RUN */
    if ((s_sys.state != SYS_STATE_RUN) || (close == 0u))
    {
      Boost_RunMppt20Hz(&s_boost, close, s_sys.state,
                        g_boost_vrec_V, g_boost_iL_A, g_boost_vout_V, g_boost_iout_A,
                        BOOST_VOUT_SET_INIT_V);
      s_mppt_div_cnt = MPPT_DIVIDER_1KHZ - 1u;
    }
    else if (++s_mppt_div_cnt >= MPPT_DIVIDER_1KHZ)
    {
      float vout_ceil = Ctrl_ClampFinite(g_vout_set_V, 0.0f, BOOST_VOUT_MAX_SET_V, BOOST_VOUT_SET_INIT_V);
      s_mppt_div_cnt = 0u;
      Boost_RunMppt20Hz(&s_boost, close, s_sys.state,
                        g_boost_vrec_V, g_boost_iL_A, g_boost_vout_V, g_boost_iout_A,
                        vout_ceil);
    }
  }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
  if ((hadc != 0) && (hadc->Instance == ADC1))
  {
    if ((hadc->ErrorCode & (HAL_ADC_ERROR_OVR | HAL_ADC_ERROR_DMA)) != 0u)
    {
      /* Tat ngay ADC_IT_OVR de tranh bao ngat 235 kHz bo doi while(1) truoc khi khoi phuc */
      __HAL_ADC_DISABLE_IT(hadc, ADC_IT_OVR);
      s_adc_ovr_req = 1u;
    }
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  App_ForcePwmSafeOff();
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
