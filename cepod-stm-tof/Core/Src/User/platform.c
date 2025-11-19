/*******************************************************************************
* Copyright (c) 2020, STMicroelectronics - All Rights Reserved
*
* This file is part of the VL53L5CX Ultra Lite Driver and is dual licensed,
* either 'STMicroelectronics Proprietary license'
* or 'BSD 3-clause "New" or "Revised" License' , at your option.
*
********************************************************************************
*
* 'STMicroelectronics Proprietary license'
*
********************************************************************************
*
* License terms: STMicroelectronics Proprietary in accordance with licensing
* terms at www.st.com/sla0081
*
* STMicroelectronics confidential
* Reproduction and Communication of this document is strictly prohibited unless
* specifically authorized in writing by STMicroelectronics.
*
*
********************************************************************************
*
* Alternatively, the VL53L5CX Ultra Lite Driver may be distributed under the
* terms of 'BSD 3-clause "New" or "Revised" License', in which case the
* following provisions apply instead of the ones mentioned above :
*
********************************************************************************
*
* License terms: BSD 3-clause "New" or "Revised" License.
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are met:
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are met:
*
* 1. Redistributions of source code must retain the above copyright notice, this
* list of conditions and the following disclaimer.
*
* 2. Redistributions in binary form must reproduce the above copyright notice,
* this list of conditions and the following disclaimer in the documentation
* and/or other materials provided with the distribution.
*
* 3. Neither the name of the copyright holder nor the names of its contributors
* may be used to endorse or promote products derived from this software
* without specific prior written permission.
*
* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
* AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
* IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
* DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
* FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
* DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
* SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
* CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
* OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
* OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*
*
*******************************************************************************/

#include "../Inc/User/platform.h"

#include "main.h"



extern I2C_HandleTypeDef 	hi2c1;
#define VL53_I2C_TIMEOUT_MS   (5000U)


static void tim6_delay_ms_local(uint32_t ms)
{
	// Falls TIM5 auf 1 MHz läuft (1 tick = 1 us):
	while (ms--) {
		uint32_t start = TIM5->CNT;
		while ((uint32_t)(TIM5->CNT - start) < 1000u) { __NOP(); }
	}
}


uint8_t VL53L5CX_RdByte(
		VL53L5CX_Platform *p_platform,
		uint16_t RegisterAdress,
		uint8_t *p_value)
{
	uint8_t status = 0;
	uint8_t data_write[2];
	uint8_t data_read[1];

	data_write[0] = (RegisterAdress >> 8) & 0xFF;
	data_write[1] = RegisterAdress & 0xFF;
	status = HAL_I2C_Master_Transmit(&hi2c1, p_platform->address, data_write, 2, 100);
	status = HAL_I2C_Master_Receive(&hi2c1, p_platform->address, data_read, 1, 100);
	*p_value = data_read[0];

	return status;
}

uint8_t VL53L5CX_WrByte(
		VL53L5CX_Platform *p_platform,
		uint16_t RegisterAdress,
		uint8_t value)
{
	uint8_t data_write[3];
	uint8_t status = 0;

	data_write[0] = (RegisterAdress >> 8) & 0xFF;
	data_write[1] = RegisterAdress & 0xFF;
	data_write[2] = value & 0xFF;
	status = HAL_I2C_Master_Transmit(&hi2c1,p_platform->address, data_write, 3, 100);

	return status;
}



uint8_t VL53L5CX_WrMulti(
		VL53L5CX_Platform *p_platform,
		uint16_t RegisterAdress,
		uint8_t *p_values,
		uint32_t size)
{
	uint8_t status = HAL_I2C_Mem_Write(&hi2c1, p_platform->address, RegisterAdress,
									I2C_MEMADD_SIZE_16BIT, p_values, size, 65535);
	return status;
}


uint8_t VL53L5CX_RdMulti(
		VL53L5CX_Platform *p_platform,
		uint16_t RegisterAdress,
		uint8_t *p_values,
		uint32_t size)
{
	uint8_t status;
	uint8_t data_write[2];
	data_write[0] = (RegisterAdress>>8) & 0xFF;
	data_write[1] = RegisterAdress & 0xFF;
	status = HAL_I2C_Master_Transmit(&hi2c1, p_platform->address, data_write, 2, 100);
	status += HAL_I2C_Master_Receive(&hi2c1, p_platform->address, p_values, size, 100);

	return status;
}







/* Hard-Reset-Sequenz des VL53L5CX über PWR_EN (AVDD/VDDIO) + LPN (Low Power).
   Rückgabe: 0 = OK (gemäß ST-Template). */
uint8_t VL53L5CX_Reset_Sensor(VL53L5CX_Platform *p_platform) {
	(void)p_platform; /* hier nicht benötigt, Delay machen wir über WaitMs */

	/* Power OFF (reset sequence) */
	HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_RESET);
	VL53L5CX_WaitMs(p_platform, 100);

	HAL_GPIO_WritePin(S1_LPN_GPIO_Port,   S1_LPN_Pin,   GPIO_PIN_RESET);
	VL53L5CX_WaitMs(p_platform, 100);

	/* Power ON + wake LPN */
	HAL_GPIO_WritePin(S1_PWREN_GPIO_Port, S1_PWREN_Pin, GPIO_PIN_SET);
	VL53L5CX_WaitMs(p_platform, 100);

	HAL_GPIO_WritePin(S1_LPN_GPIO_Port,   S1_LPN_Pin,   GPIO_PIN_SET);
	VL53L5CX_WaitMs(p_platform, 100);

	return 0u;
}

void VL53L5CX_SwapBuffer(
		uint8_t 		*buffer,
		uint16_t 	 	 size)
{
	uint32_t i, tmp;

	/* Example of possible implementation using <string.h> */
	for(i = 0; i < size; i = i + 4)
	{
		tmp = (
		  buffer[i]<<24)
		|(buffer[i+1]<<16)
		|(buffer[i+2]<<8)
		|(buffer[i+3]);

		memcpy(&(buffer[i]), &tmp, 4);
	}
}

uint8_t VL53L5CX_WaitMs(
		VL53L5CX_Platform *p_platform,
               uint32_t TimeMs)
{
	// HAL_Delay(TimeMs);
	tim6_delay_ms_local(TimeMs);
	return 0;
}


/*uint8_t VL53L5CX_Reset_Sensor(VL53L5CX_Platform *p_platform)
{
	/* (Optional) Need to be implemented by customer. This function returns 0 if OK #1#

	/* Set pin LPN to LOW #1#
	/* Set pin AVDD to LOW #1#
	/* Set pin VDDIO  to LOW #1#
	VL53L5CX_WaitMs(p_platform, 100);

	/* Set pin LPN of to HIGH #1#
	/* Set pin AVDD of to HIGH #1#
	/* Set pin VDDIO of  to HIGH #1#
	VL53L5CX_WaitMs(p_platform, 100);

	return 0;
}*/












/*
uint8_t VL53L5CX_WrMulti(
		VL53L5CX_Platform *p_platform,
		uint16_t RegisterAdress,
		uint8_t *p_values,
		uint32_t size)
{
	// Einheitlicher Timeout für große Blöcke (FW-Download, Result-Reads)
	const uint32_t tmo = VL53_I2C_TIMEOUT_MS;
	return HAL_I2C_Mem_Write(&hi2c1,
							 p_platform->address,           // 8-bit I2C-Addr (0x52)
							 RegisterAdress,                // 16-bit Register
							 I2C_MEMADD_SIZE_16BIT,
							 p_values, size,
							 tmo);
}


uint8_t VL53L5CX_RdMulti(
		VL53L5CX_Platform *p_platform,
		uint16_t RegisterAdress,
		uint8_t *p_values,
		uint32_t size)
{
	// Robuster: ein einziger Mem-Read statt separatem TX/RX
	const uint32_t tmo = VL53_I2C_TIMEOUT_MS;
	return HAL_I2C_Mem_Read(&hi2c1,
							p_platform->address,            // 8-bit I2C-Addr (0x52)
							RegisterAdress,                 // 16-bit Register
							I2C_MEMADD_SIZE_16BIT,
							p_values, size,
							tmo);
}
*/















/*
MIT DMA
#include "../Inc/User/platform.h"
#include <string.h>

extern I2C_HandleTypeDef hi2c1;

#define VL53_I2C_TIMEOUT_MS   (5000U)

/* ---- DMA-Flags ---- #1#
static volatile uint8_t i2c_dma_tx_done = 0;
static volatile uint8_t i2c_dma_rx_done = 0;
static volatile uint8_t i2c_dma_err     = 0;

/* ---- Callbacks (HAL ruft diese auf) ---- #1#
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c){
    if (hi2c == &hi2c1) i2c_dma_tx_done = 1;
}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c){
    if (hi2c == &hi2c1) i2c_dma_rx_done = 1;
}
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c){
    if (hi2c == &hi2c1) i2c_dma_err = 1;
}

/* ---- Warten bis DMA fertig/fehler/Timeout ---- #1#
static uint8_t wait_i2c_dma(uint32_t timeout_ms){
    uint32_t t0 = HAL_GetTick();
    for(;;){
        if (i2c_dma_err)                    return HAL_ERROR;
        if (i2c_dma_tx_done || i2c_dma_rx_done) return HAL_OK;
        if ((HAL_GetTick() - t0) >= timeout_ms) return HAL_TIMEOUT;
        __NOP(); /* oder HAL_Delay(1); wenn gewünscht #1#
    }
}

/* ---- Byte-Funktionen unverändert (optional später auch via Mem_Read/Write) ---- #1#
uint8_t VL53L5CX_RdByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t *val){
    uint8_t w[2] = { (uint8_t)(reg>>8), (uint8_t)reg };
    uint8_t r[1];
    uint8_t st = HAL_I2C_Master_Transmit(&hi2c1, p->address, w, 2, 100);
    st |= HAL_I2C_Master_Receive (&hi2c1, p->address, r, 1, 100);
    *val = r[0];
    return st;
}
uint8_t VL53L5CX_WrByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t val){
    uint8_t w[3] = { (uint8_t)(reg>>8), (uint8_t)reg, val };
    return HAL_I2C_Master_Transmit(&hi2c1, p->address, w, 3, 100);
}

/* ---- DMA-Versionen ---- #1#
uint8_t VL53L5CX_WrMulti(
        VL53L5CX_Platform *p,
        uint16_t reg,
        uint8_t *buf,
        uint32_t size)
{
    i2c_dma_tx_done = 0; i2c_dma_rx_done = 0; i2c_dma_err = 0;

    if (HAL_I2C_Mem_Write_DMA(&hi2c1,
                              p->address,
                              reg,
                              I2C_MEMADD_SIZE_16BIT,
                              buf, size) != HAL_OK)
        return HAL_ERROR;

    return wait_i2c_dma(VL53_I2C_TIMEOUT_MS);
}

uint8_t VL53L5CX_RdMulti(
        VL53L5CX_Platform *p,
        uint16_t reg,
        uint8_t *buf,
        uint32_t size)
{
    i2c_dma_tx_done = 0; i2c_dma_rx_done = 0; i2c_dma_err = 0;

    if (HAL_I2C_Mem_Read_DMA(&hi2c1,
                             p->address,
                             reg,
                             I2C_MEMADD_SIZE_16BIT,
                             buf, size) != HAL_OK)
        return HAL_ERROR;

    return wait_i2c_dma(VL53_I2C_TIMEOUT_MS);
}

/* ---- Rest wie gehabt ---- #1#
uint8_t VL53L5CX_Reset_Sensor(VL53L5CX_Platform *p){
    VL53L5CX_WaitMs(p, 100);
    VL53L5CX_WaitMs(p, 100);
    return 0;
}
void VL53L5CX_SwapBuffer(uint8_t *buffer, uint16_t size){
    for(uint32_t i=0;i<size;i+=4){
        uint32_t tmp = (buffer[i]<<24)|(buffer[i+1]<<16)|(buffer[i+2]<<8)|(buffer[i+3]);
        memcpy(&buffer[i], &tmp, 4);
    }
}
uint8_t VL53L5CX_WaitMs(VL53L5CX_Platform *p, uint32_t ms){
    HAL_Delay(ms); return 0;
}
*/
