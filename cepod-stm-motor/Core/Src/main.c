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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void UserDefInit(void);


/* NEU: Binär-Odometrie + USB-TX-Service (Hintergrund) */

/*
void odometry_step_packed(PodDef *pdef, int ticks);   // kommt aus ce_pod.c
void usb_tx_service(void);                  // kommt aus ce_pod.c
*/

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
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
  // TIM15->CCR2 = (TIM15->ARR + 1u) / 2u;
  // Bei Quadratur soll A und B typischerweise um 90° versetzt werden, nicht um 180°.
  TIM15->CCR2 = (TIM15->ARR + 1u) / 4u;
  TIM15->EGR  = TIM_EGR_UG;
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


  HAL_TIM_Base_Start(&htim6);


  tim6_delay_ms(10000);

  UserDefInit();


  printf("\n\rCRC OK ✅\n\r");
  usb_tx_service();usb_tx_service();usb_tx_service();





 // Timer starten
  // Ohne MOE bleiben die Ausgänge tristate.


  encoder_ab_sim_init();  // <— NEU



  /*
  static int32_t last_cnt = 0;
  int32_t cnt = __HAL_TIM_GET_COUNTER(&htim4);   // Motor3-Encoder
  int32_t dcnt = (int32_t)(cnt - last_cnt);
  last_cnt = cnt;

  // counts/ms -> counts/s
  float cps = (float)dcnt * 1000.0f;

  // z.B.: 4 Kanten pro Zählschritt (X4) ausgeben:
  float f_out = fabsf(cps) * 4.0f;   // gewünschte A/B-Kantenrate

  if (f_out < 1.0f) f_out = 1.0f;    // nicht auf 0 gehen (oder gate den Timer)
  uint32_t ARR = (uint32_t)(1000000.0f / (2.0f * f_out)) - 1u;

  TIM15->ARR  = ARR;
  TIM15->CCR1 = 0;
  TIM15->CCR2 = (ARR + 1u) / 2u;
  TIM15->EGR  = TIM_EGR_UG;          // Preload -> Active*/




  // Initialisiere den Odometry‐Zeitstempel
  // odo.last_tick_ms = HAL_GetTick();
  BatteryADC_Init();


  printf("Start rotation %d \n\r", __LINE__);
  usb_tx_service();
  usb_tx_service();

  // rotate_in_place_deg_blocking(360.0f, rate_deg_s, cnt_per_360_m3, dir_sign);

  int8_t loop_20 = 10;
  while (loop_20 != 0) {
    printf("Rotation-Nummer: %d\n\r", loop_20);
    usb_tx_service();
    usb_tx_service();
    rotate_in_place_deg_blocking(360.0f, rate_deg_s, cnt_per_360_m3, dir_sign);
    loop_20--;
    tim6_delay_ms(5000);
 }
  // ab hier läuft die normale Hauptschleife (steht jetzt)



  while (1) {
    // printf("180 grad erreicht %d \n\r", __LINE__);
    // rotate_in_place_deg_blocking(360.0f, rate_deg_s, cnt_per_360_m3, dir_sign);
    /*usb_tx_service();*/
  __WFI();
  }









  /*
  enable_motor(&motor1);
  enable_speed_ctrl(&motor1);
  enable_motor(&motor2);
  enable_speed_ctrl(&motor2);
  enable_motor(&motor3);
  enable_speed_ctrl(&motor3);
  */










  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */



  set_motor_speed(&motor1, 0);
  set_motor_speed(&motor2, 0);
  set_motor_speed(&motor3, 0);



  uint32_t t = 0;
  int tick = 0;
  uint32_t last_odom_ms = 0;
  const uint32_t ODOM_PERIOD_MS = 5;
























  // while(1) crc_selftest();
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    t = HAL_GetTick();
    /* Standalone-Scan: Heartbeat künstlich „am Leben“ halten */
    pod_ctrl.last_heartbeat = t;   // Heartbeat künstlich „am Leben“ halten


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




    /*//10-ms-Takt einhalten – im Wait noch mal TX pumpen #3#
    while (HAL_GetTick() - t < 10) {
      usb_tx_service();      // Puffer leeren, falls USB beschäftigt
    }*/



    /// Encoder Simulation
    // hier existieren Encoder-Delta / cur_speed

    /*
    {
      // 1) Encoder-Delta über 1 ms auswerten (Beispiel: aus motor3 oder direkt TIM4->CNT)
      static int32_t last_cnt_m3 = 0;
      int32_t cnt = (int32_t)(*pod.m3->encoder);        // z.B. TIM4->CNT laut Zuordnung
      int32_t dcnt = (int32_t)cnt - last_cnt_m3;
      last_cnt_m3 = cnt;

      // 2) Kantenrate für Quadratur bestimmen (X4 -> 4 Kanten pro Encoder-Schritt)
      float cps = (float)dcnt * 1000.0f;                 // counts/s (über 1 ms)
      float edge_rate = fabsf(cps) * 4.0f;               // Kanten/s für A/B

      // 3) Schweigeschwelle: Ausgänge muten, wenn langsam/stehend
      if (edge_rate < 1.0f) {
        TIM15->CCER &= ~TIM_CCER_CC1E;
        TIM15->BDTR &= ~TIM_BDTR_MOE;
      } else {
        // 4) Frequenz einstellen: Center-aligned + Toggle → 2 Toggles pro Periode
        //    Timer-Grundtakt = 1 MHz (PSC=169 bei 170 MHz) → ARR aus edge_rate
        uint32_t ARR = (uint32_t)(1000000.0f / (2.0f * edge_rate));
        if (ARR == 0) ARR = 1;

        TIM15->ARR  = ARR;         // Periodenhälfte
        TIM15->CCR1 = 0;           // CH1 Toggle bei 0
        TIM15->CCR2 = (ARR + 1u)/2u; // CH2 um 90° versetzt
        TIM15->EGR  = TIM_EGR_UG;  // Preload → Active (Update-Event)

        // sicherstellen, dass Ausgänge aktiv sind (Advanced Timer!)
        TIM15->BDTR |= TIM_BDTR_MOE;
        TIM15->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E;
      }
    }
    */









    /*if(tick % 20000 == 0) {
      printf("M1: %d, M2: %d, M3: %d\r\n", get_encoder(&motor1), get_encoder(&motor2), get_encoder(&motor3));
    }*/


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

    /*odometry_step_packed(&pod, tick);*/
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

  /////////// User Changes Begin /////////////////////////
  // === Robotergeometrie anpassen ===
  // pod.baseline     = 152.71f;  // R in mm (vom Zentrum zu den Rädern + Gehäuse)
  // Fallback, damit nichts durch 0 geht

  /////////// User Changes END /////////////////////////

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
