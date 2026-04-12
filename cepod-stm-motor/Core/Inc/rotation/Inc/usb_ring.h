#ifndef CEPOD_STM_MOTOR_USB_RING_H
#define CEPOD_STM_MOTOR_USB_RING_H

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
#define USB_TX_RING_SIZE        2048u
#define USB_MAX_PKT             64u
#define USB_WRITE_TIMEOUT_MS    5u
#define USB_PROTO_MAGIC         0xA55Au

/* optional flags */
#define USB_PKT_FLAG_NONE       0x00u

/* packet types */
typedef enum {
    USB_PKT_ROT_START = 0x01,
    USB_PKT_ROT_RUN   = 0x02,
    USB_PKT_ROT_REACH = 0x03,
    USB_PKT_ROT_END   = 0x04,
    USB_PKT_BAT       = 0x05,
    USB_PKT_STOP_DBG  = 0x06,
    USB_PKT_MOT_DEG   = 0x07,
    USB_PKT_STATUS    = 0x08,
    USB_PKT_ODOM      = 0x09,
    USB_PKT_ERROR     = 0x0A,
    USB_PKT_BOOT_INFO   = 0x0B,
    USB_PKT_ROT_MARKER  = 0x0C,
} usb_pkt_type_t;

enum {
    USB_BOOT_READY        = 0x01,

    USB_ROT_MARKER_START   = 0x01,
    USB_ROT_MARKER_NUMBER  = 0x02
};
#pragma pack(push, 1)
typedef struct {
    uint16_t magic;   /* USB_PROTO_MAGIC */
    uint8_t  type;    /* usb_pkt_type_t */
    uint8_t  flags;   /* reserved / status */
    uint16_t len;     /* payload length in bytes */
    uint16_t seq;     /* running sequence counter */
    // uint32_t crc32;   /* CRC32 over header w/o crc32 + payload */
} UsbPktHdr;
#pragma pack(pop)

/* =========================
 * Example payloads
 * ========================= */
#pragma pack(push, 1)
typedef struct {
    float    deg_cmd;
    float    rate_deg_s;
    int8_t   dir_sign;
    uint8_t  reserved[3];
    uint32_t target_cnt;
    uint32_t tol_cnt;
} UsbRotStartPayload;

typedef struct {
    uint32_t t_rel_ms;
    uint32_t prog;
    float    deg_now;
    int32_t  err_cnt;
    uint32_t tol_cnt;
} UsbRotRunPayload;


typedef struct __attribute__((packed)) {
    uint32_t t_rel_ms;
    uint32_t prog;
    float    deg_prog;
    uint32_t target_cnt;
    uint32_t tol_cnt;
    float    tol_deg;
} UsbRotReachPayload;









typedef struct {
    uint32_t prog_end;
    float    deg_end;
    float    deg_cmd;
    float    deg_err;
    uint32_t u1;
    uint32_t u2;
    uint32_t u3;
} UsbRotEndPayload;

typedef struct {
    uint16_t start_mv;
    uint16_t last_mv;
    uint16_t min_mv;
    uint16_t max_mv;
    float    scale;
} UsbBatPayload;

typedef struct {
    uint16_t dt_ms;
    uint16_t dmed;
    uint16_t a1;
    uint16_t a2;
    uint16_t a3;
} UsbStopDbgPayload;

typedef struct {
    uint16_t deg_now;
    uint16_t reserved;
} UsbMotDegPayload;

typedef struct {
    uint16_t dt_ms;
    int16_t  d1;
    int16_t  d2;
    int16_t  d3;
    uint8_t  flags;
} UsbOdomPayload;

typedef struct {
    uint32_t code;
    uint32_t arg0;
    uint32_t arg1;
} UsbErrorPayload;
#pragma pack(pop)


#pragma pack(push, 1)
    typedef struct {
        uint32_t code;
        uint32_t value;
    } UsbBootInfoPayload;

    typedef struct {
        uint32_t rotation_num;
        uint32_t marker;
    } UsbRotMarkerPayload;
#pragma pack(pop)


/* exported by USB device stack */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* =========================
 * TX service / send API
 * ========================= */
void usb_tx_service(void);

bool usb_send_bytes(const void *buf, uint16_t len);
bool usb_send_packet(uint8_t type, uint8_t flags, const void *payload, uint16_t len);
// bool usb_send_packet_no_crc(uint8_t type, uint8_t flags, const void *payload, uint16_t len);

void usb_proto_reset_seq(void);
uint16_t usb_proto_next_seq(void);

/* optional printf fallback for rare emergency debug only */
int _write(int file, char *ptr, int len);

/* helper delay that keeps USB draining */
void usb_friendly_delay(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* CEPOD_STM_MOTOR_USB_RING_H */