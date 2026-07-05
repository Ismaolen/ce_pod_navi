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
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "rotation/Inc/rotate_in_place.h"
#include "ce_pod.h"
#include "rotation/Inc/usb_ring.h"
#include "conf/config.h"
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
#define TEST_ROUND_COUNT_PACKET_SIZE 6u

static volatile uint8_t  test_round_count = 0u;
static volatile uint8_t test_round_count_received = 0u;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void receive_test_round_count_usb(
    const uint8_t *buf,
    uint32_t len
);
static void UserDefInit(void);


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
volatile uint32_t tim6_overflow_count = 0;

static inline void encoder_ab_sim_init(void)
{
  HAL_TIM_OC_Start(&htim15, TIM_CHANNEL_1);
  HAL_TIM_OC_Start(&htim15, TIM_CHANNEL_2);

  // Advanced-Timer: Master Output Enable + beide Kanäle scharf schalten
  TIM15->BDTR |= TIM_BDTR_MOE;
  TIM15->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E;
  // Anfangswerte: sicherer 50%-Quadratur bei moderater Frequenz
  TIM15->ARR  = 1000u;
  TIM15->CCR1 = 0u;
  TIM15->CCR2 = (TIM15->ARR + 1u) / 4u;
  TIM15->EGR  = TIM_EGR_UG;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6) {
    tim6_overflow_count++;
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
  MX_TIM15_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */


//  HAL_TIM_Base_Start(&htim6);
  HAL_TIM_Base_Start_IT(&htim6);

  tim6_delay_ms(8000);

  UserDefInit();



  // "\n\rCRC OK ✅\n\r"
  UsbBootInfoPayload boot_info = {
    .code  = USB_BOOT_READY,
    .value = 0u
};
  usb_send_packet(USB_PKT_BOOT_INFO, USB_PKT_FLAG_NONE, &boot_info, sizeof(boot_info));
  usb_tx_service();usb_tx_service();usb_tx_service();


  // Timer starten
  // Ohne MOE bleiben die Ausgänge tristate.
  encoder_ab_sim_init();


  // Initialisiere den Odometry‐Zeitstempel
  // odo.last_tick_ms = HAL_GetTick();
  BatteryADC_Init();


  // rotate_in_place_deg_blocking(360.0f, rate_deg_s, cnt_per_360_m3, dir_sign);

  uint8_t round_count = 0u;


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {

      /*
       * Ein neuer Test beginnt erst, nachdem über USB-CDC ein gültiges
       * Paket mit der Rundenzahl empfangen wurde.
       */

     /* Der Test startet erst, nachdem der Raspberry Pi
      * eine gültige Rundenzahl übertragen hat.
      */
      while (test_round_count_received == 0u) {
          usb_tx_service();
          __WFI();
      }

      round_count = test_round_count;

      for (uint16_t round_no = 1; round_no <= round_count; ++round_no){
          // "Rotation-Nummer: %d\n\r"
          UsbRotMarkerPayload rot_start = {
              .rotation_num = round_no,
              .marker       = USB_ROT_MARKER_NUMBER
          };
          usb_send_packet(USB_PKT_ROT_MARKER, USB_PKT_FLAG_NONE, &rot_start, sizeof(rot_start));
          usb_tx_service();
          usb_tx_service();

          usb_tx_service();
          usb_tx_service();
          rotate_in_place_deg_blocking(360.0f, rate_deg_s, cnt_per_360_m3, dir_sign);

        if (round_no == round_count) {
          test_round_count_received = 0u;
        }
          tim6_delay_ms(4000);
      }

      /*
       * Die Schleife beginnt nun von vorne und wartet auf das
       * nächste USB-Paket, das einen neuen Rundenzähler enthält.
      */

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

/*
 * Expected USB packet:
 *
 * Byte 0..3: 'R' 'N' 'D' '1'
 * Byte 4:    round count as uint8_t
 * Byte 5:    XOR checksum over byte 0 to 4
 *
 * Example for 10 rounds:
 * 52 4E 44 31 0A 63
 */
static void receive_test_round_count_usb(
    const uint8_t *buf,
    uint32_t len
)
{
  static uint8_t packet[TEST_ROUND_COUNT_PACKET_SIZE];
  static uint8_t packet_index = 0u;

  static const uint8_t prefix[4] = {
    'R', 'N', 'D', '1'
};

  if (buf == NULL || len == 0u) {
    return;
  }

  for (uint32_t i = 0u; i < len; ++i) {
    uint8_t byte = buf[i];

    /* Detect the fixed RND1 packet prefix. */
    if (packet_index < 4u) {
      if (byte == prefix[packet_index]) {
        packet[packet_index++] = byte;
      } else {
        packet_index = 0u;

        /* The same byte may already start a new packet. */
        if (byte == prefix[0]) {
          packet[packet_index++] = byte;
        }
      }

      continue;
    }

    /* Read one round-count byte and one checksum byte. */
    packet[packet_index++] = byte;

    if (packet_index < TEST_ROUND_COUNT_PACKET_SIZE) {
      continue;
    }

    uint8_t checksum = 0u;

    for (uint8_t j = 0u; j < 5u; ++j) {
      checksum ^= packet[j];
    }

    if (checksum == packet[5]) {
      uint8_t received_round_count = packet[4];

      if (
          received_round_count > 0u
          && test_round_count_received == 0u
      ) {
        test_round_count = received_round_count;

        /* Store the count before publishing the receive flag. */
        __DMB();
        test_round_count_received = 1u;
      }
    }

    packet_index = 0u;
  }
}


void USB_CDC_RxHandler(uint8_t* Buf, uint32_t Len)
{
    receive_test_round_count_usb(Buf, Len);
  // process_ctrl_state_input(&pod_ctrl, Buf, Len);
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
