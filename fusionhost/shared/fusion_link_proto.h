/*
 * fusion_link_proto.h — P4 ↔ C3 SPI link protocol (shared by both firmwares).
 *
 * Topology: ESP32-P4 (SPI master, GP-SPI2) ⇄ ESP32-C3 (SPI slave, SPI2).
 * Full-duplex fixed-size 64-byte transactions: while the P4 pushes a
 * payload of one of several types, the C3 simultaneously returns its
 * 64-byte status frame. Type and payload length are encoded in the first
 * header byte so both sides agree on the used length for CRC.
 *
 * All fields little-endian (both CPUs are little-endian RISC-V).
 */
#ifndef FUSION_LINK_PROTO_H
#define FUSION_LINK_PROTO_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FL_FRAME_LEN        64          /* single fixed transaction size */
#define FL_PAYLOAD_MAX       60         /* leaves 4 bytes for magic+type+len+crc */
#define FL_HEADER_LEN        4          /* magic(2) + type(1) + len(1) */
#define FL_CRC_LEN           2
#define FL_PAYLOAD_OFFSET    4
#define FL_CRC_OFFSET       (FL_FRAME_LEN - FL_CRC_LEN)

#define FL_MAGIC_P4_TO_C3   0x4B46u     /* "FK" */
#define FL_MAGIC_C3_TO_P4   0x4B43u     /* "KC" */

/* Frame types (P4 → C3) */
#define FL_TYPE_FUSION      0x01        /* VQF(+NN) orientation at 200 Hz */
#define FL_TYPE_IMU_RAW     0x02        /* downsampled IMU raw + VQF quat */
#define FL_TYPE_CONTROL     0x03        /* start/stop recording with marker */

/* Fusion frame flags (P4 → C3) */
#define FL_FLAG_QUAT_A_VALID   (1u << 0) /* VQF quaternion valid */
#define FL_FLAG_QUAT_B_VALID   (1u << 1) /* NN quaternion valid */
#define FL_FLAG_REST_DETECTED  (1u << 2) /* VQF rest detection active */
#define FL_FLAG_FIFO_OVERFLOW  (1u << 3) /* IMU FIFO overflow since last frame */
#define FL_FLAG_MODE_DUAL      (1u << 4) /* 1=dual fusion, 0=single (VQF only) */
#define FL_FLAG_RECORDING      (1u << 5) /* P4 is currently recording to SD */

/* IMU raw frame flags (P4 → C3) */
#define FL_IRAW_FLAG_BATT_VALID   (1u << 0) /* P4 read C3 batt in last status */

/* Control frame subcommands (P4 → C3, forwarded to C3 control logic) */
#define FL_CTRL_RECORD_START   0x01
#define FL_CTRL_RECORD_STOP    0x02
#define FL_CTRL_MODE_DUAL      0x10
#define FL_CTRL_MODE_SINGLE    0x11

/* Status frame flags (C3 → P4) */
#define FL_SFLAG_WIFI_UP      (1u << 0)
#define FL_SFLAG_TCP_CLIENT   (1u << 1)
#define FL_SFLAG_INA_VALID    (1u << 2) /* ina219_v_mv/ina_i_ua populated */

#pragma pack(push, 1)

/* P4 → C3: one orientation update per 200 Hz tick. */
typedef struct {
    uint8_t  type;              /* FL_TYPE_FUSION */
    uint8_t  len;               /* bytes used in payload (excl. header+crc) */
    uint16_t flags;             /* FL_FLAG_* */
    uint32_t t_ms;              /* P4 timestamp (ms since boot) */
    float    quat_a[4];         /* VQF orientation, w x y z */
    float    quat_b[4];         /* NN orientation, w x y z */
    uint16_t inf_us;            /* NN inference time (µs), 0 if no NN */
    uint16_t dropped;           /* samples dropped since last frame */
} fl_fusion_payload_t;

/* P4 → C3: downsampled IMU raw + VQF quat (single-fusion mode + recording). */
typedef struct {
    uint8_t  type;              /* FL_TYPE_IMU_RAW */
    uint8_t  len;
    uint16_t flags;             /* FL_IRAW_FLAG_* */
    uint32_t t_us;              /* P4 timestamp, µs since boot */
    int32_t  a[3];              /* accel, raw 20-bit */
    int32_t  g[3];              /* gyro, raw 20-bit */
    int16_t  temp_cdeg;         /* temperature, 0.01 °C */
    float    quat_a[4];         /* VQF quaternion, w x y z */
} fl_imu_raw_payload_t;

/* P4 → C3: control frame (P4 receives from C3 control task, forwards to C3) */
typedef struct {
    uint8_t  type;              /* FL_TYPE_CONTROL */
    uint8_t  len;
    uint16_t cmd;               /* FL_CTRL_* */
    uint8_t  marker[36];        /* sync marker (null-terminated ASCII) */
} fl_control_payload_t;

/* C3 → P4: returned in every transaction. */
typedef struct {
    uint8_t  type;              /* reserved (0) */
    uint8_t  len;
    uint8_t  seq_ack;           /* last payload seq received */
    uint8_t  flags;             /* FL_SFLAG_* */
    uint16_t batt_mv;           /* LiPo voltage (100k/200k divider), mV */
    uint16_t ina_v_mv;          /* INA219 bus voltage, mV */
    int32_t  ina_i_ua;          /* INA219 current, µA */
    uint16_t ina_p_mw;          /* INA219 power, mW */
    uint16_t heap_free_kb;      /* free heap on C3, kB */
    uint32_t tcp_clients;       /* connected TCP clients */
    uint32_t ping_ms;           /* last RTT measured by C3, ms */
    uint8_t  ctrl_pending;      /* 1 if a control payload follows */
    uint16_t ctrl_cmd;          /* FL_CTRL_* */
    uint8_t  ctrl_marker[24];   /* sync marker (null-terminated) */
} fl_status_payload_t;

/* The on-wire frame (the actual DMA buffer). */
typedef union {
    struct {
        uint16_t magic;         /* FL_MAGIC_* */
        uint8_t  type;          /* FL_TYPE_* */
        uint8_t  len;
        uint8_t  payload[FL_PAYLOAD_MAX];
        uint16_t crc16;
    } __attribute__((packed)) hdr;
    uint8_t bytes[FL_FRAME_LEN];
} fl_frame_t;

#pragma pack(pop)

_Static_assert(sizeof(fl_fusion_payload_t)  <= FL_PAYLOAD_MAX, "fusion payload too large");
_Static_assert(sizeof(fl_imu_raw_payload_t) <= FL_PAYLOAD_MAX, "imu raw payload too large");
_Static_assert(sizeof(fl_control_payload_t) <= FL_PAYLOAD_MAX, "control payload too large");
_Static_assert(sizeof(fl_status_payload_t)  <= FL_PAYLOAD_MAX, "status payload too large");

/* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), matches common tooling.
 * Used per-direction over [magic..payload[len-1]]. */
static inline uint16_t fl_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* Pack a payload into `out`. Returns the number of payload bytes written. */
static inline size_t fl_pack(fl_frame_t *out, uint16_t magic,
                             const void *payload, size_t payload_len)
{
    out->hdr.magic = magic;
    memcpy(out->hdr.payload, payload, payload_len);
    out->hdr.type  = ((const uint8_t *)payload)[0];
    out->hdr.len   = (uint8_t)(payload_len - FL_HEADER_LEN);
    size_t crc_len = FL_HEADER_LEN + out->hdr.len;
    out->hdr.crc16 = fl_crc16(out->bytes, crc_len);
    /* pad with zeros up to FL_FRAME_LEN - FL_CRC_LEN */
    for (size_t i = crc_len; i < FL_CRC_OFFSET; i++) {
        out->bytes[i] = 0;
    }
    return payload_len;
}

/* Extract a payload. Returns payload length on success (>= FL_HEADER_LEN),
 * or 0 if the frame is invalid. */
static inline size_t fl_unpack(const fl_frame_t *in, uint16_t expected_magic,
                               void *payload_out, size_t payload_max)
{
    if (in->hdr.magic != expected_magic) {
        return 0;
    }
    size_t total = FL_HEADER_LEN + in->hdr.len;
    if (total > FL_PAYLOAD_MAX || in->hdr.len > payload_max - FL_HEADER_LEN) {
        return 0;
    }
    uint16_t crc = fl_crc16(in->bytes, total);
    if (crc != in->hdr.crc16) {
        return 0;
    }
    memcpy(payload_out, in->bytes, total);
    return total;
}

/* Read the C3-pending control sub-payload out of a status payload, into
 * a control payload (zero-fills missing bytes). */
static inline void fl_extract_control(const fl_status_payload_t *st,
                                     fl_control_payload_t *out)
{
    out->type = FL_TYPE_CONTROL;
    /* type byte repeats in the first byte of the wire payload; len is the
     * byte count after the header. We compute len from the full size. */
    out->len = (uint8_t)(sizeof(fl_control_payload_t) - FL_HEADER_LEN);
    out->cmd = st->ctrl_cmd;
    memset(out->marker, 0, sizeof(out->marker));
    /* The status payload is variable; copy up to the marker buffer size. */
    size_t copy = sizeof(st->ctrl_marker);
    if (copy > sizeof(out->marker)) {
        copy = sizeof(out->marker);
    }
    memcpy(out->marker, st->ctrl_marker, copy);
    /* Guarantee NUL termination. */
    out->marker[sizeof(out->marker) - 1] = '\0';
}

#ifdef __cplusplus
}
#endif

#endif /* FUSION_LINK_PROTO_H */
