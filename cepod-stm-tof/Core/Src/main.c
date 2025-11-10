/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "../app/Inc/sensor_min.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

#include "usbd_cdc_if.h"
#include "usbd_core.h"
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t cdc_send_blocking_chunked(const uint8_t *buf, uint16_t len)
{
  const uint16_t mtu = 64; // CDC_DATA_FS_MAX_PACKET_SIZE
  while (len) {
    uint16_t chunk = (len > mtu) ? mtu : len;

    while (CDC_Transmit_FS((uint8_t*)buf, chunk) == USBD_BUSY) {
      // kurz atmen, während USB sendet
      // optional: sensor_min_process();  // falls du zwischenzeitlich weiterarbeiten willst
      HAL_Delay(1);
    }


    buf += chunk;
    len -= chunk;
  }
  return 0;
}


/* ---- Mini-Debug-Helfer (einfügen vor Nutzung, z.B. oben in USER CODE 2) --- */
static inline void dbg(const char *s)
{
  extern USBD_HandleTypeDef hUsbDeviceFS;
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;

  // kurze Busy-Entzerrung (max ~50ms)
  for (int i = 0; i < 50; ++i) {
    if (CDC_Transmit_FS((uint8_t*)s, (uint16_t)strlen(s)) == (uint8_t)USBD_OK) return;
    HAL_Delay(1);
  }
}

int _write(int file, char *ptr, int len) {
  CDC_Transmit_FS((uint8_t*) ptr, len); return len;
}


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

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* nötig, weil das Macro SYSCFG->CFGR1 schreibt */
  // Sicherstellen das das aktiviert wurde: __HAL_RCC_SYSCFG_CLK_ENABLE();
  // stm32g4xx_hal_msp.c: void HAL_MspInit(void)

  /* Fast Mode Plus aktivieren – wähle passend zu deinem Pin-Mapping */
  // HAL_I2CEx_EnableFastModePlus(I2C_FASTMODEPLUS_I2C1);

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_USB_Device_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */



  HAL_Delay(4000);
  dbg("[INFO] Start-STM-Sensor\r\n");
  HAL_Delay(1000);

  // --- nach MX_Init() und TIM2-Init ---

  __HAL_TIM_SET_COUNTER(&htim2, 0);
  HAL_Delay(2000);

  printf("__HAL_TIM_SET_COUNTER erfolgreich: %d, %s", __LINE__, __FUNCTION__);
  HAL_StatusTypeDef tim_status = HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);   // X4-Decoder läuft jetzt. :contentReference[oaicite:0]{index=0}
  if (tim_status == HAL_ERROR) {
    printf("HAL_TIM_Encoder_Start HAL_ERROR: %d, %s\n\r", __LINE__, __FUNCTION__);
    while (1) {
      printf("HAL_TIM_Encoder_Start HAL_ERROR: %d, %s\n\r", __LINE__, __FUNCTION__);
      HAL_Delay(1000);
    }
  }

  printf("HAL_TIM_Encoder_Start erfolgreich: %d, %s", __LINE__, __FUNCTION__);

  // einfache Poll-Schleife zum Testen
  uint32_t last_cnt = __HAL_TIM_GET_COUNTER(&htim2);
  uint32_t last_ms  = HAL_GetTick();


  // Beispiel: lies alle 100 ms den TIM2-Encoder im X4-Mode aus
  // Voraussetzungen: TIM2 im Encoder Mode TI1&TI2 (X4), IC1/IC2 Filter gesetzt (z. B. 10)

  while (1) {
    HAL_Delay(100);                          // Abtastintervall ≈ 100 ms
    uint32_t now_ms  = HAL_GetTick();
    uint32_t now_cnt = __HAL_TIM_GET_COUNTER(&htim2);

    // Wrap-sichere 32-bit Delta-Berechnung:
    int32_t dcnt = (int32_t)(now_cnt - last_cnt);   // wrap-sicher solange |Δ| < 2^31

    // Intervall-Richtung aus Δ bestimmen (robust gegen Richtungswechsel innerhalb des Intervalls)
    const char* dir_interval = (dcnt < 0) ? "DOWN" : (dcnt > 0) ? "UP" : "-";

    // Kantenrate (edges/s). Im X4-Mode entspricht das 4× der Linien-Rate.
    float dt_s = (now_ms - last_ms) / 1000.0f;
    if (dt_s <= 0.0f) dt_s = 1e-6f;         // Guard gegen 0
    float edges_per_sec = (float)dcnt / dt_s;



    float edges_abs     = edges_per_sec >= 0 ? edges_per_sec : -edges_per_sec;



    // OPTIONAL: mechanische Größe (falls Counts-per-Rev (CPR) bekannt)
    // const float CPR = /* z.B. 1024.0f */; // Linien pro Umdrehung (vor X4!)
    // float rev_per_sec = edges_per_sec / (CPR * 4.0f);
    // float deg_abs     = fmodf(360.0f * ((double)now_cnt / (CPR * 4.0)), 360.0);

    printf("[ENC] cnt=%lu  d=%ld  dir=%s  edges/s=%+.1f (|e|=%.1f)\r\n",
           (unsigned long)now_cnt, (long)dcnt, dir_interval, edges_per_sec, edges_abs);

    last_cnt = now_cnt;
    last_ms  = now_ms;
  }




  /* ========================= Stelle 1: Bring-up/Init ========================= */

  /* kurz: Power OFF (reset sequence) */
  dbg("[RST] OFF\r\n");
  HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_RESET);
  HAL_Delay(100);
  HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_RESET);
  HAL_Delay(100);
  HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_SET);
  HAL_Delay(200);


  /* Power ON + wake LPN */
  dbg("[RST] ON\r\n");
  HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_SET);
  HAL_Delay(200);

  /* USB warten */
  dbg("[USB] wait cfg\r\n");
  HAL_Delay(4000);
  extern USBD_HandleTypeDef hUsbDeviceFS;
  /* Warten, bis die CDC-Schnittstelle konfiguriert ist (max. ~3 s) */
  uint32_t t0 = HAL_GetTick();
  while (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
    if ((HAL_GetTick() - t0) > 3000u) break;
  }
  if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
    dbg("[USB] OK\r\n");
  } else {
    dbg("[USB] TIMEOUT\r\n");
  }

  /* Einmaliger Probe-Text → verifiziert, dass Minicom am richtigen Port hängt */
  (void)CDC_Transmit_FS((uint8_t*)"CDC OK\r\n", 8);
  HAL_Delay(100);





  /* USB/CDC & CRC sind bereits per MX_* initialisiert */

  dbg("[SMI] init\r\n");
  sensor_min_init();

  sensor_min_set_output_mask(
        SENSOR_MIN_F_DISTANCE_MM
      | SENSOR_MIN_F_TARGET_STATUS
      | SENSOR_MIN_F_RANGE_SIGMA_MM
      | SENSOR_MIN_F_SIGNAL_PER_SPAD
      | SENSOR_MIN_F_AMBIENT_PER_SPAD
      | SENSOR_MIN_F_NB_SPADS_ENABLED
      | SENSOR_MIN_F_REFLECTANCE
  );

  /* ToF/ULD initialisieren – Retry/Recover bei Fehler */
  int retry = 0;
  for (; retry < 3; ++retry) {
    dbg("[TOF] try\r\n");
    if (sensor_min_tof_init()) {
      dbg("[TOF] ok\r\n");
      break;  /* Erfolg */
    }
    dbg("[TOF] err,recover\r\n");
    (void)sensor_min_try_recover();
    HAL_Delay(10);
  }

  char m[32];
  snprintf(m, sizeof(m), "[POST] st=%d\r\n", (int)sensor_min_state());
  dbg(m);   // sollte 2 (CONFIG) sein
  if (retry == 3) {
    dbg("[TOF] FATAL\r\n");
    Error_Handler();
  }


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ========================= Stelle 2: Main-Loop/Tx ========================== */
    {
      static sensor_min_frame_t pkt;

      /* Debug-Zähler/Herzschlag */
      static uint32_t last_pkt_ms = 0;
      static uint32_t last_hb_ms  = 0;
      static uint32_t tx_cnt      = 0;

      /* 1) ALLE INT-Events verarbeiten (nicht nur eins!) */
      /*int proc_count = 0;
      while (proc_count < 10) { /* max 10 Iterationen pro Loop #1#
        sensor_min_process();
        proc_count++;
        /* Wenn keine Events mehr da sind, bricht process intern ab #1#
      }*/
      sensor_min_process();

      /* 2) alle fertigen Frames holen und per USB senden (ohne CRC) */
      while (sensor_min_pop_packet(&pkt)) {
        /* direkt die Payload senden, chunked in 64-Byte */
        cdc_send_blocking_chunked((const uint8_t *)&pkt, (uint16_t)sizeof(pkt));

        last_pkt_ms = HAL_GetTick();
      }

      /* nur recovern, wenn der State wirklich ERROR ist */
      const sensor_min_error_t err = sensor_min_last_error();
      const sensor_min_state_t st  = sensor_min_state();
      if (st == SENSOR_MIN_STATE_ERROR && err != SENSOR_MIN_ERR_NONE) {
        /*dbg("[ERR] recover\r\n");*/
        (void)sensor_min_try_recover();
      }

      /*/* 4) Heartbeat, wenn >1s keine Pakete #1#
      const uint32_t now = HAL_GetTick();
      if ((now - last_pkt_ms) > 1000u && (now - last_hb_ms) > 1000u) {
        dbg("[HB] nopkt\r\n");
        last_hb_ms = now;
      }*/
    }

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_CRSInitTypeDef pInit = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV4;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the SYSCFG APB clock
  */
  __HAL_RCC_CRS_CLK_ENABLE();

  /** Configures CRS
  */
  pInit.Prescaler = RCC_CRS_SYNC_DIV1;
  pInit.Source = RCC_CRS_SYNC_SOURCE_USB;
  pInit.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  pInit.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000,1000);
  pInit.ErrorLimitValue = 34;
  pInit.HSI48CalibrationValue = 32;

  HAL_RCCEx_CRSConfig(&pInit);
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x4052060F;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }

  /** I2C Fast mode Plus enable
  */
  HAL_I2CEx_EnableFastModePlus(I2C_FASTMODEPLUS_I2C1);
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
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
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, S1_LPN_Pin|S1_I2C_RST_Pin|S1_PWREN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : S1_INT_Pin */
  GPIO_InitStruct.Pin = S1_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(S1_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : S1_LPN_Pin S1_I2C_RST_Pin S1_PWREN_Pin */
  GPIO_InitStruct.Pin = S1_LPN_Pin|S1_I2C_RST_Pin|S1_PWREN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
