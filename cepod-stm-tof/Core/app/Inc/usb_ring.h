#ifndef CEPOD_STM_TOF_USB_RING_H
#define CEPOD_STM_TOF_USB_RING_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "main.h"
#include "usbd_cdc_if.h"

/* =========================
 * USB TX ring / protocol
 * ========================= */
#define USB_TX_RING_SIZE        4096u
#define USB_MAX_PKT             64u
#define USB_WRITE_TIMEOUT_MS    5u
#define USB_PROTO_MAGIC         0xA55Au

/* optional flags */
#define USB_PKT_FLAG_NONE       0x00u

/* fixed ToF payload geometry */
#define USB_TOF_ZONE_COUNT      64u

/* packet types used on STM-TOF */
typedef enum {
    USB_PKT_TOF_FRAME = 0x01,
} usb_pkt_type_t;

#pragma pack(push, 1)
typedef struct {
    uint16_t magic;   /* USB_PROTO_MAGIC */
    uint8_t  type;    /* usb_pkt_type_t */
    uint8_t  flags;   /* reserved / status */
    uint16_t len;     /* payload length in bytes */
    uint16_t seq;     /* running sequence counter */
    /* uint32_t crc32; */
} UsbPktHdr;
#pragma pack(pop)

/* =========================
 * ToF USB payload
 * =========================
 * Slim payload for efficient USB transfer:
 * - exact timestamp
 * - angle in 0.01 degree units
 * - resolution
 * - distance map only
 */
#pragma pack(push, 1)
typedef struct {
    uint32_t t_int_us;                         /* TIM5-based timestamp in us */
    uint16_t angle_x100;                      /* 0..36000 */
    uint8_t  res_w;                           /* 4 or 8 */
    uint8_t  res_h;                           /* 4 or 8 */
    int16_t  distance_mm[USB_TOF_ZONE_COUNT]; /* 64 zones for 8x8 */
} UsbTofFramePayload;
#pragma pack(pop)

/* exported by USB device stack */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* =========================
 * TX service / send API
 * ========================= */
void usb_tx_service(void);

bool usb_send_bytes(const void *buf, uint16_t len);
bool usb_send_packet(uint8_t type, uint8_t flags, const void *payload, uint16_t len);

void usb_proto_reset_seq(void);
uint16_t usb_proto_next_seq(void);

/* optional printf fallback for rare emergency debug only */
int _write(int file, char *ptr, int len);

/* helper delay that keeps USB draining */
void usb_friendly_delay(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* CEPOD_STM_TOF_USB_RING_H */