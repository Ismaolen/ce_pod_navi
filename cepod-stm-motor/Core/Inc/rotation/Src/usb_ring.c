#include "../Inc/rotation/Inc/usb_ring.h"

#include <string.h>

/* =========================
 * TX ring state
 * ========================= */
static uint8_t tx_ring[USB_TX_RING_SIZE];
static volatile uint16_t tx_head = 0u;
static volatile uint16_t tx_tail = 0u;
static volatile uint8_t pend_zlp = 0u;

static uint16_t g_usb_seq = 0u;

/* =========================
 * internal helpers
 * ========================= */
static inline bool cdc_ready(void)
{
    return (hUsbDeviceFS.pClassData != NULL);
}

static inline uint16_t ring_count(void)
{
    uint16_t head = tx_head;
    uint16_t tail = tx_tail;
    return (uint16_t)((head + USB_TX_RING_SIZE - tail) % USB_TX_RING_SIZE);
}

static inline uint16_t ring_free(void)
{
    uint16_t head = tx_head;
    uint16_t tail = tx_tail;
    return (uint16_t)((tail + USB_TX_RING_SIZE - head - 1u) % USB_TX_RING_SIZE);
}

static inline void ring_push_byte(uint8_t b)
{
    uint16_t h = tx_head;
    tx_ring[h] = b;
    tx_head = (uint16_t)((h + 1u) % USB_TX_RING_SIZE);
}

static inline bool ring_pop_byte(uint8_t *out)
{
    if (tx_tail == tx_head) {
        return false;
    }

    uint16_t t = tx_tail;
    *out = tx_ring[t];
    tx_tail = (uint16_t)((t + 1u) % USB_TX_RING_SIZE);
    return true;
}

static inline void ring_rollback_bytes(const uint8_t *buf, uint16_t len)
{
    while (len > 0u) {
        len--;
        tx_tail = (uint16_t)((tx_tail + USB_TX_RING_SIZE - 1u) % USB_TX_RING_SIZE);
        tx_ring[tx_tail] = buf[len];
    }
}


static bool usb_ring_write_block(const uint8_t *buf, uint16_t len)
{
    if (len == 0u) {
        return true;
    }

    if (ring_free() < len) {
        return false;
    }

    for (uint16_t i = 0u; i < len; i++) {
        ring_push_byte(buf[i]);
    }

    return true;
}

/* =========================
 * sequence
 * ========================= */
void usb_proto_reset_seq(void)
{
    g_usb_seq = 0u;
}

uint16_t usb_proto_next_seq(void)
{
    uint16_t seq = g_usb_seq;
    g_usb_seq++;
    return seq;
}

/* =========================
 * raw bytes
 * ========================= */
bool usb_send_bytes(const void *buf, uint16_t len)
{
    if ((buf == NULL) && (len > 0u)) {
        return false;
    }

    if (len == 0u) {
        return true;
    }

    /* one best-effort drain attempt before failing */
    if (ring_free() < len) {
        usb_tx_service();
    }

    if (ring_free() < len) {
        return false;
    }

    if (!usb_ring_write_block((const uint8_t *)buf, len)) {
        return false;
    }

    usb_tx_service();
    return true;
}






bool usb_send_packet(uint8_t type, uint8_t flags, const void *payload, uint16_t len)
{
    UsbPktHdr hdr;
    const uint16_t total = (uint16_t)(sizeof(UsbPktHdr) + len);

    if ((payload == NULL) && (len > 0u)) {
        return false;
    }

    if (ring_free() < total) {
        usb_tx_service();
    }

    if (ring_free() < total) {
        return false;
    }

    hdr.magic = USB_PROTO_MAGIC;
    hdr.type  = type;
    hdr.flags = flags;
    hdr.len   = len;
    hdr.seq   = usb_proto_next_seq();
    // hdr.crc32 = 0u; // mit crc
    // hdr.crc32 = crc32_compute_hdr_payload(&hdr, payload); // mit crc

    if (!usb_ring_write_block((const uint8_t *)&hdr, (uint16_t)sizeof(hdr))) {
        return false;
    }

    if ((len > 0u) && !usb_ring_write_block((const uint8_t *)payload, len)) {
        ring_rollback_bytes((const uint8_t *)&hdr, (uint16_t)sizeof(hdr));
        return false;
    }

    usb_tx_service();
    return true;
}

/* =========================
 * USB drain service
 * ========================= */
void usb_tx_service(void)
{
    if (!cdc_ready()) {
        return;
    }

    /* send pending ZLP first */
    if (pend_zlp != 0u) {
        if (CDC_Transmit_FS(NULL, 0u) == USBD_OK) {
            pend_zlp = 0u;
        }
        return;
    }

    if (ring_count() == 0u) {
        return;
    }

    uint8_t pkt[USB_MAX_PKT];
    uint16_t n = 0u;

    while ((n < USB_MAX_PKT) && ring_pop_byte(&pkt[n])) {
        n++;
    }

    if (n == 0u) {
        return;
    }

    if (CDC_Transmit_FS(pkt, n) == USBD_OK) {
        if ((n == USB_MAX_PKT) && (ring_count() == 0u)) {
            pend_zlp = 1u;
        }
    } else {
        /* busy/error -> rollback and retry on next service */
        ring_rollback_bytes(pkt, n);
    }
}

/* =========================
 * optional printf fallback
 * raw bytes only, no CRLF mangling
 * ========================= */
int _write(int file, char *ptr, int len)
{
    (void)file;

    if ((ptr == NULL) || (len <= 0)) {
        return 0;
    }

    const uint8_t *p = (const uint8_t *)ptr;
    uint32_t start = HAL_GetTick();
    int remaining = len;

    while (remaining > 0) {
        while (ring_free() == 0u) {
            usb_tx_service();
            if ((HAL_GetTick() - start) >= USB_WRITE_TIMEOUT_MS) {
                return (len - remaining);
            }
        }

        ring_push_byte(*p++);
        remaining--;

        if ((remaining & 0x0Fu) == 0) {
            usb_tx_service();
        }
    }

    usb_tx_service();
    return len;
}

/* =========================
 * delay helper
 * ========================= */
void usb_friendly_delay(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();

    while ((HAL_GetTick() - t0) < ms) {
        usb_tx_service();
        __NOP();
        __NOP();
        __NOP();
    }
}










// mit crc

/*
static uint32_t crc32_update(uint32_t crc, const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;

    while (len-- > 0u) {
        crc ^= (uint32_t)(*p++);
        for (uint32_t i = 0; i < 8u; i++) {
            if (crc & 1u) {
                crc = (crc >> 1u) ^ 0xEDB88320u;
            } else {
                crc = (crc >> 1u);
            }
        }
    }

    return crc;
}

static uint32_t crc32_compute_hdr_payload(const UsbPktHdr *hdr, const void *payload)
{
    uint32_t crc = 0xFFFFFFFFu;

    crc = crc32_update(crc, hdr, (uint32_t)offsetof(UsbPktHdr, crc32));

    if ((payload != NULL) && (hdr->len > 0u)) {
        crc = crc32_update(crc, payload, hdr->len);
    }

    return ~crc;
}
*/

/* =========================
 * packet send
 * ========================= */
/*
bool usb_send_packet_no_crc(uint8_t type, uint8_t flags, const void *payload, uint16_t len)
{
    UsbPktHdr hdr;
    const uint16_t total = (uint16_t)(sizeof(UsbPktHdr) + len);

    if ((payload == NULL) && (len > 0u)) {
        return false;
    }

    if (ring_free() < total) {
        usb_tx_service();
    }

    if (ring_free() < total) {
        return false;
    }

    hdr.magic = USB_PROTO_MAGIC;
    hdr.type  = type;
    hdr.flags = flags;
    hdr.len   = len;
    hdr.seq   = usb_proto_next_seq();
    hdr.crc32 = 0u;

    if (!usb_ring_write_block((const uint8_t *)&hdr, (uint16_t)sizeof(hdr))) {
        return false;
    }

    if ((len > 0u) && !usb_ring_write_block((const uint8_t *)payload, len)) {
        // rollback header if payload write unexpectedly fails
        ring_rollback_bytes((const uint8_t *)&hdr, (uint16_t)sizeof(hdr));
        return false;
    }

    usb_tx_service();
    return true;
}
*/


