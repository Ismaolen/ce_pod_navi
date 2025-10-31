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
#include "adc.h"
#include "crc.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include <stdint.h>
#include <stdio.h>
#include "ce_pod.h"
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

/* USER CODE BEGIN PV */
MotorDef motor1;
MotorDef motor2;
MotorDef motor3;

PodDef pod;
PodCtrlState pod_ctrl;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void UserDefInit(void);




/* NEU: Binär-Odometrie + USB-TX-Service (Hintergrund) */
void odometry_step_packed(PodDef *pdef);   // kommt aus ce_pod.c
void usb_tx_service(void);                  // kommt aus ce_pod.c
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USB_Device_Init();
  MX_CRC_Init();
  /* USER CODE BEGIN 2 */
  UserDefInit();
  // Initialisiere den Odometry‐Zeitstempel
  // odo.last_tick_ms = HAL_GetTick();
  BatteryADC_Init();

  enable_motor(&motor1);
  enable_speed_ctrl(&motor1);

  enable_motor(&motor2);
  enable_speed_ctrl(&motor2);

  enable_motor(&motor3);
  enable_speed_ctrl(&motor3);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  set_motor_speed(&motor1, 0);
  set_motor_speed(&motor2, 0);
  set_motor_speed(&motor3, 0);

  uint32_t t = 0;
  uint32_t tick = 0;
  uint32_t last_odom_ms = 0;
  const uint32_t ODOM_PERIOD_MS = 5;



  // while(1) crc_selftest();
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    t = HAL_GetTick();




    if (t - pod_ctrl.last_heartbeat > HEARTBEAT_MAXTIME) {
      pod.safe_mode = true;
      disable_motor(&motor1);
      disable_motor(&motor2);
      disable_motor(&motor3);
      pod_ctrl.good_heartbeats = 0;
    } else {
      pod_ctrl.good_heartbeats += pod_ctrl.good_heartbeats < MAX_GOOD_HEARTBEATS ? 1 : 0;
      if ((pod.safe_mode == true) && (pod_ctrl.good_heartbeats == MAX_GOOD_HEARTBEATS)){
        enable_motor(&motor1);
        enable_speed_ctrl(&motor1);

        enable_motor(&motor2);
        enable_speed_ctrl(&motor2);

        enable_motor(&motor3);
        enable_speed_ctrl(&motor3);
        pod.safe_mode = false;
      }
    }

    speed_ctrl_step(&motor1);
    speed_ctrl_step(&motor2);
    speed_ctrl_step(&motor3);

    /*
    if(tick % 100 == 0)
    {
      //NOTE Use this for periodic logging every second
      //printf("M1: %d, M2: %d, M3: %d\r\n", get_encoder(&motor1), get_encoder(&motor2), get_encoder(&motor3));
      //printf("voltage: %lu mV\r\n", MeasureBatteryVoltage());
      Millivolt batteryVoltage = MeasureBatteryVoltage();
      send_packet(STATUS_PACKET_BATTERY, (uint8_t*)&batteryVoltage, sizeof(Millivolt));
    }
    */


    process_ctrl_packets(&pod_ctrl, &pod);

    /* NEU: alle 10 ms ΔEncoder senden (binary frame, no JSON) */
/*
    if ((t - last_odom_ms) >= ODOM_PERIOD_MS) {

      odometry_step_packed(&pod);
      last_odom_ms = t;
    }
*/
    odometry_step_packed(&pod);

      /* NEU: USB-Hintergrundversand (non-blocking) */
      usb_tx_service();


    /* 10-ms-Takt einhalten – im Wait noch mal TX pumpen */
    while (HAL_GetTick() - t < 10) {
      usb_tx_service();      // Puffer leeren, falls USB beschäftigt
    }
    tick++;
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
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
}

/* USER CODE BEGIN 4 */
static void UserDefInit(void) {

  motor1 = get_motor_def();
  motor1.in1_pwm_src     = &htim1;
  motor1.in2_pwm_src     = &htim1;
  motor1.in1_pwm_channel = TIM_CHANNEL_1;
  motor1.in2_pwm_channel = TIM_CHANNEL_2;
  motor1.in1_ccr         = &(htim1.Instance->CCR1);
  motor1.in2_ccr         = &(htim1.Instance->CCR2);
  motor1.encoder         = &(htim2.Instance->CNT);

  motor2 = get_motor_def();
  motor2.in1_pwm_src     = &htim1;
  motor2.in2_pwm_src     = &htim8;
  motor2.in1_pwm_channel = TIM_CHANNEL_3;
  motor2.in2_pwm_channel = TIM_CHANNEL_2;
  motor2.in1_ccr         = &(htim1.Instance->CCR3);
  motor2.in2_ccr         = &(htim8.Instance->CCR2);
  motor2.encoder         = &(htim3.Instance->CNT);

  motor3 = get_motor_def();
  motor3.in1_pwm_src     = &htim8;
  motor3.in2_pwm_src     = &htim8;
  motor3.in1_pwm_channel = TIM_CHANNEL_1;
  motor3.in2_pwm_channel = TIM_CHANNEL_3;
  motor3.in1_ccr         = &(htim8.Instance->CCR1);
  motor3.in2_ccr         = &(htim8.Instance->CCR3);
  motor3.encoder         = &(htim4.Instance->CNT);

  pod = get_pod_def();
  pod.m1 = &motor1;
  pod.m2 = &motor2;
  pod.m3 = &motor3;

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

  pod_ctrl = get_pod_ctrl_state();
}

void USB_CDC_RxHandler(uint8_t* Buf, uint32_t Len)
{
  //CDC_Transmit_FS(Buf, Len);
  process_ctrl_state_input(&pod_ctrl, Buf, Len);
}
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

#ifdef  USE_FULL_ASSERT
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
