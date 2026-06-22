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

/* packet types used on STM-TOF
 */
typedef enum {
    USB_PKT_TOF_FRAME = 0x01,
    USB_PKT_TOF_SYNC_START = 0x02,

    /* Diagnosepaket am ToF-Messende.*/
    USB_PKT_TOF_END_DIAG = 0x03,
} usb_pkt_type_t;

#pragma pack(push, 1)
/**
 * @brief Common USB packet header.
 *
 * This header is placed in front of every USB packet sent by STM-TOF.
 */
typedef struct {
    /** Protocol magic value for packet detection and resynchronization. */
    uint16_t magic;

    /** Packet type, for example USB_PKT_TOF_FRAME. */
    uint8_t  type;

    /** Optional flags, currently reserved. */
    uint8_t  flags;

    /** Payload length in bytes. */
    uint16_t len;

    /** Running packet sequence number. */
    uint16_t seq;

    /* uint32_t crc32; */
} UsbPktHdr;




/* =========================
* ToF USB payload
* =========================
* Slim payload for efficient USB transfer:
* - exact timestamp
* - angle in 0.01 degree units
* - resolution
* - timestamp, triggered angle, encoder angle, resolution, distance map
*/
typedef struct {
    uint32_t t_int_us;                         /* TIM5-based timestamp in us */
    float    angle_encoder_deg;                /* encoder-based actual angle */
    uint16_t angle_x100;                      /* 0..36000 */
    uint8_t  res_w;                           /* 4 or 8 */
    uint8_t  res_h;                           /* 4 or 8 */
    int16_t  distance_mm[USB_TOF_ZONE_COUNT]; /* 64 zones for 8x8 */
} UsbTofFramePayload;


/**
* @brief Payload for ToF sync-start packet.
*
* Text equivalent:
* [TOF] SYNC_START t0_us=...
*/
typedef struct {
    uint32_t t0_us;
} UsbTofSyncStartPayload;


/**
 * @brief Payload for ToF end diagnostic.
 *
 * Dieses Paket beschreibt den Zustand am ToF-Messende.
 * Es wird nicht als reguläres ToF-Frame ausgewertet.
 */
typedef struct {
    uint32_t t_end_us;          /* TIM5-Zeitpunkt der Diagnose */
    uint32_t scan_idx;          /* scan_idx vor dem Abschluss-Retry */
    uint64_t acc_counts_abs;    /* aufsummierte Encoder-Counts */
    uint32_t next_counts;       /* nächste offene Winkelschwelle */

    uint8_t retry_condition;    /* 1: 360°-Abschlussversuch freigegeben:
                                Schwelle erreicht oder innerhalb der Endtoleranz */
    uint8_t retry_success;      /* 1: 360°-Frame wurde im Retry erzeugt */
    uint8_t retry_timeout;      /* 1: Retry lief bis Timeout ohne Erfolg */
    uint8_t reserved;           /* Reserve für saubere Paketgröße */
} UsbTofEndDiagPayload;


#pragma pack(pop)

/* exported by USB device stack */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* =========================
 * TX service / send API
 * ========================= */

/**
 * @brief Drains queued bytes from the ring buffer into the USB CDC driver.
 */
void usb_tx_service(void);

/**
 * @brief Queues raw bytes into the USB transmit ring.
 *
 * @param buf Pointer to source data.
 * @param len Number of bytes to queue.
 * @return true if all bytes were queued, otherwise false.
 */
bool usb_send_bytes(const void *buf, uint16_t len);

/**
 * @brief Builds and queues one structured USB packet.
 *
 *
 * @param type Packet type.
 * @param flags Optional flags.
 * @param payload Pointer to payload bytes.
 * @param len Payload length in bytes.
 * @return true if the packet was queued successfully, otherwise false.
 */
bool usb_send_packet(uint8_t type, uint8_t flags, const void *payload, uint16_t len);

/**
 * @brief Resets the packet sequence counter.
 */
void usb_proto_reset_seq(void);

/**
 * @brief Returns the next packet sequence number.
 */
uint16_t usb_proto_next_seq(void);

/* optional printf fallback for rare emergency debug only */

/**
 * @brief Optional fallback for printf-style output.
 *
 * This should not be the primary path during normal measurement operation.
 */
int _write(int file, char *ptr, int len);

/**
 * @brief Delay helper that keeps USB traffic flowing while waiting.
 */
void usb_friendly_delay(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* CEPOD_STM_TOF_USB_RING_H */