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
#include "usb_device.h"
#include "Vl53lcx_driver/vl53l5cx_api.h"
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
CRC_HandleTypeDef hcrc;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
VL53L5CX_Configuration  Dev;
VL53L5CX_ResultsData    Results;

int          status;
volatile int IntCount;
uint8_t      p_data_ready;

uint8_t      resolution;
uint8_t      isAlive;
uint16_t     idx;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
static void MX_CRC_Init(void);
/* USER CODE BEGIN PFP */

#include "usbd_cdc_if.h"
#include "usbd_core.h"
extern USBD_HandleTypeDef hUsbDeviceFS;  // wird im HAL-USB-Stack definiert

int _write(int file, char *ptr, int len) {
  (void)file;
  uint32_t t0 = HAL_GetTick();
  const uint32_t timeout = 200; // ms, passe an

  // Warte bis USB konfiguriert (Enumeration abgeschlossen)
  while (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
    if ((HAL_GetTick() - t0) > timeout) return len; // Timeout: trotzdem return
    HAL_Delay(1);
  }

  // Sende chunked (CDC max packet size 64 für FS)
  uint16_t sent = 0;
  while (sent < len) {
    uint16_t chunk = (len - sent) > CDC_DATA_FS_MAX_PACKET_SIZE ? CDC_DATA_FS_MAX_PACKET_SIZE : (len - sent);
    uint32_t tstart = HAL_GetTick();
    // Wiederhole bis erfolgreich oder Timeout
    while (CDC_Transmit_FS((uint8_t*)&ptr[sent], chunk) != USBD_OK) {
      if ((HAL_GetTick() - tstart) > 50) { // 50ms retry per chunk
        // give up this chunk to avoid total hang
        break;
      }
      HAL_Delay(1);
    }
    sent += chunk;
  }
  return len;
}




/* Refreshing display: show measured distances in a single table that updates in place.
   Keine Debug-Ausgaben, nur Messdaten. */
void get_data_by_polling(VL53L5CX_Configuration *dev) {
  uint32_t t, last_display = 0;
  const uint32_t min_interval_ms = 100; // Minimum 100 ms zwischen Displays (schonend für Sensor)
  const uint8_t grid_cols = 8;
  const uint8_t grid_rows = 8;
  const uint8_t max_zones = grid_cols * grid_rows; // 64

  while (1) {
    t = HAL_GetTick();

    // throttle: warte bis Mindest-Intervall verstrichen ist
    if ((t - last_display) < min_interval_ms) {
      HAL_Delay(2);
      continue;
    }

    // 1) check ready
    uint8_t ready = 0;
    int status = vl53l5cx_check_data_ready(dev, &ready);
    HAL_Delay(2);

    if (!ready || status != 0) {
      // nicht ready: kurz warten und erneut prüfen
      HAL_Delay(5);
      continue;
    }

    // 2) get resolution (how many zones are actually used)
    uint8_t res = 0;
    status = vl53l5cx_get_resolution(dev, &res);
    HAL_Delay(2);
    if (status != 0 || res == 0) {
      HAL_Delay(5);
      continue;
    }

    // We will display up to max_zones, but do not read out-of-range
    uint8_t zones_to_show = (res > max_zones) ? max_zones : res;

    // 3) read ranging data
    status = vl53l5cx_get_ranging_data(dev, &Results);
    HAL_Delay(2);
    if (status != 0) {
      HAL_Delay(10);
      continue;
    }

    // 4) print 8x8 grid (in-place update)
    t = HAL_GetTick();
    printf("\x1B[2J\x1B[H"); // clear screen + cursor home

    // Header
    printf("VL53L5CX Live (8x8 grid)    Time: %10lu ms\r\n", (unsigned long)t);
    printf("Addr: 0x%02X    Resolution: %2u zones (showing up to 64)\r\n", (unsigned)dev->platform.address, (unsigned)res);
    printf("---------------------------------------------------------------\r\n");

    // Column headers
    printf("     ");
    for (uint8_t c = 0; c < grid_cols; ++c) {
      printf("  C%02d  ", c);
    }
    printf("\r\n");

    // Separator
    printf("-----");
    for (uint8_t c = 0; c < grid_cols; ++c) printf("-------");
    printf("\r\n");

    // Grid rows: each cell shows distance in mm or '  --- ' if no target
    for (uint8_t r = 0; r < grid_rows; ++r) {
      printf("R%02d |", r);
      for (uint8_t c = 0; c < grid_cols; ++c) {
        uint8_t idx = r * grid_cols + c;
        if (idx < zones_to_show) {
          int nb = Results.nb_target_detected[idx];
          int dist = (nb > 0) ? Results.distance_mm[VL53L5CX_NB_TARGET_PER_ZONE * idx] : 0;
          if (nb > 0) {
            // print 5-digit aligned distance
            printf(" %5d |", dist);
          } else {
            printf("  ---  |");
          }
        } else {
          // zone not present in this resolution -> empty cell
          printf("       |");
        }
      }
      printf("\r\n");
    }

    // Optional: show target counts row
    printf("NB   |");
    for (uint8_t r = 0; r < grid_rows; ++r) {
      for (uint8_t c = 0; c < grid_cols; ++c) {
        uint8_t idx = r * grid_cols + c;
        if (idx < zones_to_show) {
          int nb = Results.nb_target_detected[idx];
          if (nb > 9) nb = 9; // cap for display
          printf("  %1d    |", nb);
        } else {
          printf("       |");
        }
      }
      // print only once (we already printed all columns)
      break;
    }
    printf("\r\n");

    printf("---------------------------------------------------------------\r\n");
    // give CDC time to flush the larger output
    HAL_Delay(120);

    // mark display time (throttling)
    last_display = HAL_GetTick();
  }
}







/*
int _write(int file, char *ptr, int len) {
  CDC_Transmit_FS((uint8_t*) ptr, len); return len;
}

static inline uint16_t crc16_hw_ccitt(const void *buf, uint32_t len_bytes)
{
  uint32_t crc = HAL_CRC_Calculate(&hcrc, (uint32_t*)buf, len_bytes);
  return (uint16_t)crc;
}

void crc_selftest(void) {
  const uint8_t tv[] = "123456789";
  uint16_t crc = crc16_hw_ccitt(tv, sizeof(tv) - 1);  // Erwartet: 0x29B1
  printf("CRC16-CCITT-FALSE(\"123456789\") = 0x%04X (erwartet 0x29B1)\r\n", (unsigned)crc);
  if (crc == 0x29B1) {
    printf("CRC OK ✅\n\r");
  } else {
    printf("CRC MISMATCH ❌\n\r");
  }
}*/


// I2C Bus scanner - run once after MX_I2C1_Init()
void i2c_scan(void) {
  printf("[I2C_SCAN] starting\n");
  HAL_Delay(50);
  for (uint16_t addr = 1; addr < 128; addr++) {
    uint16_t devAddr = addr << 1; // try shifted 7-bit (common HAL convention)
    HAL_StatusTypeDef r = HAL_I2C_IsDeviceReady(&hi2c1, devAddr, 3, 50);
    if (r == HAL_OK) {
      printf("[I2C_SCAN] device ACK at 7bit=0x%02X (devAddr=0x%02X)\r\n", (unsigned)addr, (unsigned)devAddr);
      HAL_Delay(500);
    } else {
      // optional: print busy/timeouts
      HAL_Delay(500);
      printf("[I2C_SCAN] addr 0x%02X -> status=%d\r\n", addr, (int)r);
      HAL_Delay(500);
    }
  }
  printf("[I2C_SCAN] done\n");
  HAL_Delay(50);
}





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

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */


  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_USB_Device_Init();
  MX_I2C1_Init();
  MX_CRC_Init();
  /* USER CODE BEGIN 2 */
  printf("Test 119\n");

  HAL_Delay(2000);





  /* Power-cycle + Start sequence (gekürzt, ohne unnötige Doppelungen) */

  /* kurz: Power OFF (reset sequence) */
  HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_RESET);
  HAL_Delay(50);
  HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_RESET);
  HAL_Delay(50);

  /* Power ON + wake LPN */
  HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_SET);
  HAL_Delay(50);
  HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_SET);
  HAL_Delay(100);

  /* Setze Adresse (nur einmal) */
  Dev.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;

  /* Prüfe, ob Sensor antwortet (mit ein paar Retries) */
  isAlive = 0;
  for (int i = 0; i < 3; ++i) {
    status = vl53l5cx_is_alive(&Dev, &isAlive);
    if (isAlive) break;
    HAL_Delay(100);
  }
  if (!isAlive) {
    printf("VL53L5CX not detected at address 0x%02X (status=%d)\r\n", Dev.platform.address, (int)status);
    while (1) { HAL_Delay(500); } /* Fehlerhaltung */
  }

  /* Initialisieren und konfigurieren */
  status = vl53l5cx_init(&Dev);
  HAL_Delay(20);
  if (status != 0) {
    printf("init failed: %d\r\n", (int)status);
    while (1) { HAL_Delay(500); }
  }

  /* Konfiguration: 8x8, 15Hz, continuous (prüfe Rückgabewerte) */
  status  = vl53l5cx_set_resolution(&Dev, VL53L5CX_RESOLUTION_8X8);
  status |= vl53l5cx_set_ranging_frequency_hz(&Dev, 15);
  status |= vl53l5cx_set_ranging_mode(&Dev, VL53L5CX_RANGING_MODE_CONTINUOUS);
  if (status != 0) {
    printf("config failed (res/freq/mode): %d\r\n", (int)status);
    while (1) { HAL_Delay(500); }
  }

  /* Start */
  status = vl53l5cx_start_ranging(&Dev);
  if (status != 0) {
    printf("start_ranging failed: %d\r\n", (int)status);
    while (1) { HAL_Delay(500); }
  }

  /* kurz warten, Sensor stabilisieren */
  HAL_Delay(50);








  /*
  // disable sensor 1
  HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_RESET);
  HAL_Delay(100);
  HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_RESET);
  HAL_Delay(200);
  HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_SET);
  HAL_Delay(100);

  // enable sensor 1
  HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_SET);
  HAL_Delay(100);
  Dev.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
  HAL_Delay(100);
  HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_RESET);
  HAL_Delay(100);



  HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_SET);
  HAL_Delay(200);
  Dev.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;

  status = vl53l5cx_is_alive(&Dev, &isAlive);
  if(!isAlive)
  {
    printf("VL53L5CXV0 not detected at requested address (0x%x)\r\n", Dev.platform.address);
    HAL_Delay(100);
    while (1){HAL_Delay(50);}
  }

  printf("Sensor initializing, please wait few seconds\r\n");
  HAL_Delay(100);
  status = vl53l5cx_init(&Dev);
  status = vl53l5cx_set_resolution(&Dev, VL53L5CX_RESOLUTION_8X8);
  status = vl53l5cx_set_ranging_frequency_hz(&Dev, 15);        // Set 2Hz ranging frequency
  status = vl53l5cx_set_ranging_mode(&Dev, VL53L5CX_RANGING_MODE_CONTINUOUS);  // Set mode continuous

  printf("Ranging starts\r\n");
  HAL_Delay(100);
  status = vl53l5cx_start_ranging(&Dev);*/

  /*while(1) {
    crc_selftest();
    HAL_Delay(400);
    printf("Test 160\n");
  }*/
  /*for (int i = 0; i < 20; i++) {
    printf("Test 242\n");
    HAL_Delay(200);
  }*/
  get_data_by_polling(&Dev);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  * @brief CRC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CRC_Init(void)
{

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
  hcrc.Instance = CRC;
  hcrc.Init.DefaultPolynomialUse = DEFAULT_POLYNOMIAL_DISABLE;
  hcrc.Init.DefaultInitValueUse = DEFAULT_INIT_VALUE_DISABLE;
  hcrc.Init.GeneratingPolynomial = 7;
  hcrc.Init.CRCLength = CRC_POLYLENGTH_16B;
  hcrc.Init.InitValue = 0;
  hcrc.Init.InputDataInversionMode = CRC_INPUTDATA_INVERSION_NONE;
  hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE;
  hcrc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;
  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 169;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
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
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(S1_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SYNC_IN_Pin */
  GPIO_InitStruct.Pin = SYNC_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SYNC_IN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : S1_LPN_Pin S1_I2C_RST_Pin S1_PWREN_Pin */
  GPIO_InitStruct.Pin = S1_LPN_Pin|S1_I2C_RST_Pin|S1_PWREN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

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
