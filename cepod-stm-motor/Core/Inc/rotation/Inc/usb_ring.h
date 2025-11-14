//
// Created by dondo on 11/11/25.
//

#ifndef CEPOD_STM_MOTOR_USB_RING_H
#define CEPOD_STM_MOTOR_USB_RING_H

#include "usbd_cdc_if.h"
/* ========= Parameter ======== */
#define USB_TX_RING_SIZE   2048       // Großer Byte-Ringpuffer
#define USB_MAX_PKT        64         // FS Bulk MaxPacket
#define USB_WRITE_TIMEOUT  5          // ms: sanfter Best-Effort im _write()

/* ========= Byte-Ring ======== */
static uint8_t  tx_ring[USB_TX_RING_SIZE];
static volatile uint16_t tx_head = 0;  // schreibt
static volatile uint16_t tx_tail = 0;  // liest

static inline uint16_t _ring_free(void) {
  uint16_t head = tx_head, tail = tx_tail;
  return (uint16_t)((tail + USB_TX_RING_SIZE - head - 1u) % USB_TX_RING_SIZE);
}
static inline uint16_t _ring_count(void) {
  uint16_t head = tx_head, tail = tx_tail;
  return (uint16_t)((head + USB_TX_RING_SIZE - tail) % USB_TX_RING_SIZE);
}
static inline void _ring_push_byte(uint8_t b) {
  uint16_t h = tx_head;
  tx_ring[h] = b;
  tx_head = (uint16_t)((h + 1u) % USB_TX_RING_SIZE);
}
static inline uint8_t _ring_pop_byte(uint8_t *out) {
  if (tx_tail == tx_head) return 0;
  uint16_t t = tx_tail;
  *out = tx_ring[t];
  tx_tail = (uint16_t)((t + 1u) % USB_TX_RING_SIZE);
  return 1;
}

/* ========= USB-Status ======== */
extern USBD_HandleTypeDef hUsbDeviceFS;

static inline uint8_t cdc_ready(void) {
  return (hUsbDeviceFS.pClassData != NULL);
}

/* ========= ZLP-Flag ======== */
/* Wenn genau 64 Bytes gesendet wurden und der Ring danach leer ist,
   muss bei FS-CDC oft ein ZLP hinterher, damit die Host-Seite das
   Ende des Transfers erkennt. */
static volatile uint8_t pend_zlp = 0;

/* ========= Service: Packetisieren & Senden ======== */
void usb_tx_service(void);

/* ========= printf-Backend ======== */
int _write(int file, char *ptr, int len);

/* ========= hilfreiche „serving delay“ ========= */
/* Ersetzt lange HAL_Delay, damit USB nicht verhungert */
void usb_friendly_delay(uint32_t ms);






#endif //CEPOD_STM_MOTOR_USB_RING_H