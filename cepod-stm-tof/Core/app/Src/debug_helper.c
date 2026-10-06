//
// Created by dondo on 3/9/26.
//

#ifndef CEPOD_STM_TOF_DEBUG_HELPER_H
#define CEPOD_STM_TOF_DEBUG_HELPER_H

#include "../../app/Inc/debug_helper.h"

#include <stdio.h>

#include "main.h"
#include "../../app/Inc/sensor_min.h"


extern I2C_HandleTypeDef hi2c1;
static void tim6_delay_ms_local(uint32_t ms)
{
    // Falls TIM5 auf 1 MHz läuft (1 tick = 1 us):
    while (ms--) {
        uint32_t start = TIM5->CNT;
        while ((uint32_t)(TIM5->CNT - start) < 1000u) { __NOP(); }
    }
}


void i2c_scan_table(void) {

    /* Power OFF (reset sequence) */
    HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_RESET);
    tim6_delay_ms_local(20);

    HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_SET);
    tim6_delay_ms_local(100);

    HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_RESET);
    tim6_delay_ms_local(20);

    HAL_GPIO_WritePin(S1_LPN_GPIO_Port, S1_LPN_Pin, GPIO_PIN_SET);
    tim6_delay_ms_local(100);


    HAL_StatusTypeDef ret;
    uint8_t found = 0;
    uint8_t busy_cnt = 0;
    uint8_t timeout_cnt = 0;
    uint8_t error_cnt = 0;

    printf("\r\n==================================================\r\n");
    tim6_delay_ms_local(25);

    printf("                 I2C SCAN TABLE\r\n");
    tim6_delay_ms_local(25);

    printf("==================================================\r\n");
    tim6_delay_ms_local(25);

    printf("     ");
    for (uint8_t i = 0; i < 16; i++) {
        printf("%02X ", i);
        tim6_delay_ms_local(25);
    }
    printf("\r\n");
    tim6_delay_ms_local(25);

    for (uint8_t row = 0; row < 8; row++) {
        printf("%02X:  ", row << 4);
        tim6_delay_ms_local(25);

        for (uint8_t col = 0; col < 16; col++) {
            uint8_t addr = (row << 4) | col;

            if (addr == 0) {
                printf("-- ");
                tim6_delay_ms_local(25);
                continue;
            }

            ret = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 2, 10);

            if (ret == HAL_OK) {
                printf("%02X ", addr);
                found++;
            } else {
                if (ret == HAL_BUSY) {
                    busy_cnt++;
                } else if (ret == HAL_TIMEOUT) {
                    timeout_cnt++;
                } else {
                    error_cnt++;
                }
                printf("-- ");
            }

            tim6_delay_ms_local(25);
        }

        printf("\r\n");
        tim6_delay_ms_local(25);
    }

    printf("--------------------------------------------------\r\n");
    tim6_delay_ms_local(25);

    printf("Devices found : %u\r\n", found);
    tim6_delay_ms_local(25);

    printf("Busy count    : %u\r\n", busy_cnt);
    tim6_delay_ms_local(25);

    printf("Timeout count : %u\r\n", timeout_cnt);
    tim6_delay_ms_local(25);

    printf("Error count   : %u\r\n", error_cnt);
    tim6_delay_ms_local(25);

    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(0x29 << 1), 2, 10) == HAL_OK) {
        printf("VL53L5CX default address 0x29 / 0x52 detected.\r\n");
    } else {
        printf("VL53L5CX default address 0x29 / 0x52 NOT detected.\r\n");
    }
    tim6_delay_ms_local(25);

    printf("==================================================\r\n\r\n");
    tim6_delay_ms_local(25);


}











void tof_test_20_scans_matrix(void)
{
    sensor_min_frame_t pkt;
    uint32_t got = 0;
    uint32_t tries_without_data = 0;

    /* Bildschirm einmal löschen und Cursor oben links */
    printf("\033[2J\033[H");
    tim6_delay_ms_local(5);

    printf("========================================\r\n");
    printf("[TOF-TEST] Start 20-scan matrix test\r\n");
    printf("[TOF-TEST] Initializing...\r\n");
    printf("========================================\r\n");
    tim6_delay_ms_local(5);

    if (!start_rang()) {
        printf("\033[H");
        printf("========================================\r\n");
        printf("[TOF-TEST] ERROR: start_rang() failed\r\n");
        printf("========================================\r\n");
        tim6_delay_ms_local(5);
        return;
    }

    while (got < 10u) {
        (void)sensor_min_poll(0, 0.0);

        if (sensor_min_pop_packet(&pkt)) {
            got++;

            /* Immer wieder an den Anfang springen */
            printf("\033[H");

            printf("========================================\r\n");
            printf("[TOF-TEST] Scan %lu / 10\r\n", (unsigned long)got);
            printf("[TOF-TEST] t_int_us=%lu  angle_x100=%.0f\r\n",
                   (unsigned long)pkt.t_int_us,
                   pkt.angle_deg_x100);
            printf("[TOF-TEST] res=%ux%u  mask=0x%08lX\r\n",
                   pkt.res_w,
                   pkt.res_h,
                   (unsigned long)pkt.fields_mask);
            printf("----------------------------------------\r\n");

            if (pkt.res_w == 8 && pkt.res_h == 8) {
                for (uint8_t r = 0; r < 8; r++) {
                    for (uint8_t c = 0; c < 8; c++) {
                        uint8_t idx = (uint8_t)(r * 8 + c);
                        printf("%4d ", pkt.distance_mm[idx]);
                    }
                    printf("\r\n");
                }
            } else if (pkt.res_w == 4 && pkt.res_h == 4) {
                for (uint8_t r = 0; r < 4; r++) {
                    for (uint8_t c = 0; c < 4; c++) {
                        uint8_t idx = (uint8_t)(r * 4 + c);
                        printf("%4d ", pkt.distance_mm[idx]);
                    }
                    printf("\r\n");
                }

                /* Restzeilen auffüllen, damit alte 8x8-Ausgabe nicht stehen bleibt */
                for (uint8_t r = 0; r < 4; r++) {
                    printf("\r\n");
                }
            } else {
                printf("[TOF-TEST] WARNING: unexpected resolution %ux%u\r\n",
                       pkt.res_w, pkt.res_h);

                /* genug Leerzeilen, damit alter Inhalt überschrieben wird */
                for (uint8_t i = 0; i < 8; i++) {
                    printf("                                        \r\n");
                }
            }

            printf("----------------------------------------\r\n");
            printf("[TOF-TEST] tries_without_data=%lu\r\n", (unsigned long)tries_without_data);
            printf("========================================\r\n");

            tim6_delay_ms_local(5);
            tries_without_data = 0;
        } else {
            tries_without_data++;
            tim6_delay_ms_local(5);

            if (tries_without_data > 1000u) {
                printf("\033[H");
                printf("========================================\r\n");
                printf("[TOF-TEST] ERROR: no data received for too long\r\n");
                printf("[TOF-TEST] tries_without_data=%lu\r\n", (unsigned long)tries_without_data);
                printf("========================================\r\n");
                tim6_delay_ms_local(5);
                break;
            }
        }
    }

    if (!stop_rang()) {
        printf("\033[H");
        printf("========================================\r\n");
        printf("[TOF-TEST] WARNING: stop_rang() failed\r\n");
        printf("[TOF-TEST] Finished, collected %lu scans\r\n", (unsigned long)got);
        printf("========================================\r\n");
        tim6_delay_ms_local(5);
    } else {
        printf("\033[H");
        printf("========================================\r\n");
        printf("[TOF-TEST] Ranging stopped\r\n");
        printf("[TOF-TEST] Finished, collected %lu scans\r\n", (unsigned long)got);
        printf("========================================\r\n");
        tim6_delay_ms_local(5);
    }
    printf("\r\n\r\n\r\n\r\n\r\n\r\n\r\n");
}









#endif //CEPOD_STM_TOF_DEBUG_HELPER_H


