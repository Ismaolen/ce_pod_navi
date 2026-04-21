#ifndef CEPOD_STM_MOTOR_USB_RING_H
#define CEPOD_STM_MOTOR_USB_RING_H

/**
 * @brief Make the declarations in this header usable from C++ code too.
 *
 * When this header is included in a C++ file, the functions inside the block
 * use C linkage. This prevents C++ name mangling and makes the functions
 * link correctly with the C implementation in usb_ring.c.
 */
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

/**
 * @brief Size of the transmit ring buffer in bytes.
 *
 * The ring buffer is a small FIFO-style memory area used to queue outgoing
 * USB data before it is actually sent by the USB CDC driver.
 */
#define USB_TX_RING_SIZE        2048u

/**
 * @brief Maximum Full-Speed USB packet size in bytes.
 *
 * USB CDC over Full-Speed USB typically uses 64-byte packets. The send logic
 * uses this value when splitting larger buffers into USB-sized chunks.
 */
#define USB_MAX_PKT             64u

/**
 * @brief Small timeout used by the printf fallback path.
 *
 * This value is used for best-effort writes in situations where text output
 * is still used. A small timeout avoids blocking too long.
 */
#define USB_WRITE_TIMEOUT_MS    5u

/**
 * @brief Fixed magic value placed at the start of each binary packet header.
 *
 * A magic value is a known constant used to identify the beginning of a valid
 * packet. It helps the receiver detect packet boundaries and reject garbage.
 */
#define USB_PROTO_MAGIC         0xA55Au

/* optional flags */

/**
 * @brief Default flag value when no special flags are needed.
 */
#define USB_PKT_FLAG_NONE       0x00u

/* packet types */

/**
 * @brief Packet type identifiers for the binary USB protocol.
 *
 * Each outgoing binary packet carries one type value so the receiver knows
 * how to interpret the payload.
 */
typedef enum {
    /** Rotation start information. */
    USB_PKT_ROT_START = 0x01,

    /** Periodic rotation progress information while moving. */
    USB_PKT_ROT_RUN   = 0x02,

    /** Marker that the target rotation has been reached. */
    USB_PKT_ROT_REACH = 0x03,

    /** Final rotation result at the end of the motion. */
    USB_PKT_ROT_END   = 0x04,

    /** Battery-related information. */
    USB_PKT_BAT       = 0x05,

    /** Stop-debug information, e.g. stillness / stop checks. */
    USB_PKT_STOP_DBG  = 0x06,

    /** Motor degree information. */
    USB_PKT_MOT_DEG   = 0x07,

    /** General status packet. */
    USB_PKT_STATUS    = 0x08,

    /** Odometry packet. */
    USB_PKT_ODOM      = 0x09,

    /** Error packet. */
    USB_PKT_ERROR     = 0x0A,

    /** Boot or startup information. */
    USB_PKT_BOOT_INFO   = 0x0B,

    /** Rotation marker packet, e.g. start or rotation number. */
    USB_PKT_ROT_MARKER  = 0x0C,

    /** Rotation sync-start packet: marks the local STM time at sync pulse start. */
    USB_PKT_MOTOR_SYNC_START = 0x0D,


} usb_pkt_type_t;


enum {
    USB_BAT_FLAG_START    = 0x01,
    USB_BAT_FLAG_PERIODIC = 0x02,
    USB_BAT_FLAG_END      = 0x03,

    USB_STATUS_FLAG_ENC0  = 0x10,

    USB_ERR_STOP_WARN     = 0x1001,
    USB_ERR_STOP_ABORT    = 0x1002
};

/**
 * @brief Small constant values used as codes inside some packet payloads.
 *
 * These are not packet types themselves. They are payload-level values used
 * inside specific packet kinds such as boot or marker packets.
 */
enum {
    /** Boot/status code meaning the system is ready. */
    USB_BOOT_READY        = 0x01,

    /** Marker meaning "rotation sequence start". */
    USB_ROT_MARKER_START   = 0x01,

    /** Marker carrying a rotation number. */
    USB_ROT_MARKER_NUMBER  = 0x02
};

    /**
     * @brief Pack the following structs with 1-byte alignment.
     *
     * This is important because these structs are sent as raw binary data.
     * Without packing, the compiler could insert padding bytes between fields,
     * which would change the packet layout and break decoding on the receiver.
     *
     * Source:
     * https://gcc.gnu.org/onlinedocs/gcc/Structure-Layout-Pragmas.html
     *
     * Quote from the GCC documentation:
     * "Pushes the current alignment setting on an internal stack"
     * and
     * "Restores the alignment setting to the one saved at the top of the internal stack".
     *
     * In simple words:
     * - #pragma pack(push, 1) saves the current packing mode and switches to 1-byte alignment.
     * - #pragma pack(pop) restores the previous packing mode afterwards.
     * - This helps keep the binary packet layout predictable on both sender and receiver.
     */

#pragma pack(push, 1)

/**
 * @brief Common header placed in front of every binary USB packet.
 *
 * The receiver first reads this header to know:
 * - whether the packet looks valid (`magic`)
 * - what kind of payload follows (`type`)
 * - whether any flags are set (`flags`)
 * - how many payload bytes follow (`len`)
 * - the packet sequence number (`seq`)
 */
typedef struct {
    /** Fixed packet signature. Must be USB_PROTO_MAGIC. */
    uint16_t magic;   /* USB_PROTO_MAGIC */

    /** Packet type from @ref usb_pkt_type_t. */
    uint8_t  type;    /* usb_pkt_type_t */

    /** Optional status or control flags. */
    uint8_t  flags;   /* reserved / status */

    /** Payload length in bytes, not including the header itself. */
    uint16_t len;     /* payload length in bytes */

    /** Running sequence number for packet ordering/debugging. */
    uint16_t seq;     /* running sequence counter */

    /* CRC field is not active at the moment, but left here as a future idea. */
    // uint32_t crc32;   /* CRC32 over header w/o crc32 + payload */
} UsbPktHdr;

/* =========================
 * Example payloads
 * ========================= */

/**
 * @brief Payload for a rotation-start packet.
 *
 * This describes the commanded rotation before the movement begins.
 */
typedef struct {
    /** Requested rotation angle in degrees. */
    float    deg_cmd;

    /** Requested rotation speed in degrees per second. */
    float    rate_deg_s;

    /** Rotation direction sign, usually +1 or -1. */
    int8_t   dir_sign;

    /**
     * @brief Reserved bytes for alignment and future use.
     *
     * "Reserved" means these bytes are intentionally kept unused for now.
     * They may later be used for new fields without changing the packet shape.
     */
    uint8_t  reserved[3];

    /** Target encoder count for the full commanded motion. */
    uint32_t target_cnt;

    uint32_t min_tol_cnt;
    uint32_t min_step_cnt;
} UsbRotStartPayload;

/**
 * @brief Payload for a periodic rotation-progress packet.
 *
 * This is sent while the rotation is running so the host can monitor progress.
 */
typedef struct {
    /** Time since rotation start in microseconds. */
    uint32_t t_rel_us;

    /** Current encoder progress in counts. */
    uint32_t prog;

    /** Current calculated progress angle in degrees. */
    float    deg_prog;

    /** Remaining count error relative to the target. */
    int32_t  err_cnt;

    /** Current tolerance in counts. */
    uint32_t tol_cnt;
} UsbRotRunPayload;


/**
 * @brief Payload for a "target reached" packet.
 *
 * This packet marks the moment when the motion has entered the target window.
 */
typedef struct {
    /** Time since rotation start in milliseconds. */
    uint32_t t_rel_us;

    /** Encoder progress in counts at the reach event. */
    uint32_t prog;

    /** Progress converted to degrees. */
    float    deg_prog;

    /** Target encoder count. */
    uint32_t target_cnt;

    /** Tolerance in counts. */
    uint32_t tol_cnt;

    /** Tolerance converted to degrees for easier host-side interpretation. */
    float    tol_deg;
} UsbRotReachPayload;









/**
 * @brief Payload for the final rotation result packet.
 *
 * This contains the end state after the motion has fully finished.
 */
typedef struct {
    /** Final encoder progress in counts. */
    uint32_t prog_end;

    /** Final measured angle in degrees. */
    float    deg_end;

    /** Commanded angle in degrees. */
    float    deg_cmd;

    /** Final angle error in degrees. */
    float    deg_err;

    /** Additional result/debug value 1. */
    uint32_t u1;

    /** Additional result/debug value 2. */
    uint32_t u2;

    /** Additional result/debug value 3. */
    uint32_t u3;
} UsbRotEndPayload;

/**
 * @brief Payload for battery information packets.
 *
 * This can be used for start, periodic, or end battery reports depending on
 * the packet flags used when the packet is sent.
 */
typedef struct {
    /** Battery voltage at the start of the observation period in mV. */
    uint16_t start_mv;

    /** Most recently measured battery voltage in mV. */
    uint16_t last_mv;

    /** Minimum measured battery voltage in mV. */
    uint16_t min_mv;

    /** Maximum measured battery voltage in mV. */
    uint16_t max_mv;

    /**
     * @brief Optional scaling factor related to battery compensation.
     *
     * A scale factor is a multiplier. For example, 1.0 means "no scaling".
     */
    float    scale;
} UsbBatPayload;



/**
* @brief Payload for periodic battery status during rotation.
*
* This payload mirrors the old periodic text output:
* [BAT] t=... bat=...mV prog=... (...deg)
*/
typedef struct {
/** Time since rotation start in milliseconds. */
uint32_t t_rel_us;

/** Current battery voltage in millivolts. */
uint16_t bat_mv;

/** Reserved field for alignment or future use. */
uint16_t reserved;

/** Current rotation progress in encoder counts. */
uint32_t prog;

/** Current angle derived from progress, in degrees. */
float    deg_prog;
} UsbBatPeriodicPayload;



/**
 * @brief Payload for stop-debug packets.
 *
 * These fields help inspect the logic that decides whether the robot has
 * really stopped.
 */
typedef struct {
    /** Time interval of the stop check in milliseconds. */
    uint16_t dt_ms;

    /** Median movement or median count delta used in the stop logic. */
    uint16_t dmed;

    /** Auxiliary debug value 1. */
    uint16_t a1;

    /** Auxiliary debug value 2. */
    uint16_t a2;

    /** Auxiliary debug value 3. */
    uint16_t a3;
} UsbStopDbgPayload;

/**
 * @brief Payload for a simple motor-angle packet.
 */
typedef struct {
    /** Current angle in degrees, stored as an integer value. */
    uint16_t deg_now;

    /** Reserved field for alignment or future use. */
    uint16_t reserved;
} UsbMotDegPayload;

/**
 * @brief Payload for an odometry packet.
 *
 * "Odometry" means position or motion estimation derived from movement sensors.
 */
typedef struct {
    /** Time step for the odometry update in milliseconds. */
    uint16_t dt_ms;

    /** Delta or component value 1. */
    int16_t  d1;

    /** Delta or component value 2. */
    int16_t  d2;

    /** Delta or component value 3. */
    int16_t  d3;

    /** Small status flag field. */
    uint8_t  flags;
} UsbOdomPayload;

/**
 * @brief Payload for reporting an error condition.
 */
typedef struct {
    /** Numeric error code. */
    uint32_t code;

    /** First optional error argument. */
    uint32_t arg0;

    /** Second optional error argument. */
    uint32_t arg1;
} UsbErrorPayload;



/**
 * @brief Payload for boot or startup information.
 *
 * This can be used to send small key-value style startup messages.
 */
typedef struct {
/** Boot/status code. */
uint32_t code;

/** Value associated with the boot/status code. */
uint32_t value;
} UsbBootInfoPayload;

/**
 * @brief Payload for rotation marker packets.
 *
 * A marker is a simple event-style packet that labels a special moment such as
 * the start of a rotation or the current rotation number.
 */
    typedef struct {
        /** Rotation number or sequence number. */
        uint32_t rotation_num;

        /** Marker kind, e.g. USB_ROT_MARKER_START or USB_ROT_MARKER_NUMBER. */
        uint32_t marker;
    } UsbRotMarkerPayload;



/**
* @brief Payload for rotation sync-start packet.
*
* This packet marks the local Motor-STM timer value at the moment the sync
* pulse is started.
*
* Text equivalent:
* [ROT] SYNC_START t0_us=...
*/
typedef struct {
    /** Local Motor-STM time at sync pulse start in microseconds. */
    uint32_t t0_us;
} UsbRotSyncStartPayload;


typedef struct  {
    uint16_t c1;
    uint16_t c2;
    uint16_t c3;
    uint32_t t0_us;
} UsbRotEnc0Payload;
/**
 * @brief Restore the previous packing/alignment setting.
 *
 * This keeps the packing change local to this header section.
 */
#pragma pack(pop)


/* exported by USB device stack */

/**
 * @brief USB device handle provided by the STM32 USB device stack.
 *
 * This object comes from the USB middleware and is used by the implementation
 * to check whether the CDC class is ready to send data.
 */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* =========================
 * TX service / send API
 * ========================= */

/**
 * @brief Try to move queued TX data from the software ring buffer to USB.
 *
 * Call this function regularly from the main loop or from a suitable service
 * point. It does not create packets; it only sends already queued bytes.
 */
void usb_tx_service(void);

/**
 * @brief Queue raw bytes for USB transmission.
 *
 * This function writes a plain byte block into the TX ring buffer.
 *
 * @param buf Pointer to the byte data to queue.
 * @param len Number of bytes to queue.
 * @return true if all bytes were queued successfully, false otherwise.
 */
bool usb_send_bytes(const void *buf, uint16_t len);

/**
 * @brief Build and queue one binary protocol packet.
 *
 * The function creates a @ref UsbPktHdr and appends the payload bytes after it.
 *
 * @param type Packet type from @ref usb_pkt_type_t.
 * @param flags Optional flags for the packet.
 * @param payload Pointer to the payload data, or NULL if there is no payload.
 * @param len Payload size in bytes.
 * @return true if the full packet was queued successfully, false otherwise.
 */
bool usb_send_packet(uint8_t type, uint8_t flags, const void *payload, uint16_t len);

/**
 * @brief Reset the packet sequence counter to zero.
 *
 * This is useful when starting a new session or wanting predictable sequence
 * numbers for logging and debugging.
 */
void usb_proto_reset_seq(void);

/**
 * @brief Get the next packet sequence number.
 *
 * The implementation returns the current sequence number and then increments it.
 *
 * @return The next sequence number to place into a packet header.
 */
uint16_t usb_proto_next_seq(void);

/* optional printf fallback for rare emergency debug only */

/**
 * @brief Fallback write function used by printf-style output.
 *
 * In this design, binary packets are the preferred normal output method.
 * This function remains available mainly for rare emergency debug text.
 *
 * @param file File descriptor passed by the C library.
 * @param ptr Pointer to the text bytes to write.
 * @param len Number of bytes to write.
 * @return Number of bytes accepted by the function.
 */
int _write(int file, char *ptr, int len);

/* helper delay that keeps USB draining */

/**
 * @brief Delay helper that still gives the USB TX path time to run.
 *
 * This is useful when a plain blocking delay would otherwise prevent queued
 * USB data from being sent in time.
 *
 * @param ms Delay time in milliseconds.
 */
void usb_friendly_delay(uint32_t ms);

/**
 * @brief End of C linkage block for C++ builds.
 */
#ifdef __cplusplus
}
#endif

#endif /* CEPOD_STM_MOTOR_USB_RING_H */