/*
 * fusion_link.h — P4→C3 SPI link (P4 master side).
 */
#ifndef P4_FUSION_LINK_H
#define P4_FUSION_LINK_H

#include <stdint.h>

#include "esp_err.h"
#include "fusion_engine.h"   /* for fusion_output_cb_t */
#include "fusion_link_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_PIN_SCLK   15
#define LINK_PIN_MOSI   14
#define LINK_PIN_MISO   13
#define LINK_PIN_CS     12

typedef enum {
    LINK_PAYLOAD_FUSION = 1,
    LINK_PAYLOAD_IMU_RAW,
    LINK_PAYLOAD_CONTROL,
} link_payload_kind_t;

/* Generic queued payload. The link task transmits one per SPI transaction. */
typedef struct {
    link_payload_kind_t kind;
    union {
        fl_fusion_payload_t  fusion;
        fl_imu_raw_payload_t imu_raw;
        fl_control_payload_t control;
    } p;
} link_payload_t;

/* Initialize SPI2 master (GPIO matrix pins, 40 MHz, mode 0) and spawn the
 * link task. Frames arrive via fusion_link_post(). */
esp_err_t fusion_link_init(void);

/* Post a payload for transmission (non-blocking; drops if queue full). */
void fusion_link_post(const link_payload_t *p);

/* Most recent status received from the C3 (filled in by the link task). */
typedef struct {
    uint8_t  seq_ack;
    uint8_t  flags;
    uint16_t batt_mv;
    uint16_t ina_v_mv;
    int32_t  ina_i_ua;
    uint16_t ina_p_mw;
    uint16_t heap_free_kb;
    uint32_t tcp_clients;
    uint32_t ping_ms;
} link_status_t;

esp_err_t fusion_link_get_status(link_status_t *out);

/* Fusion-engine output callback bound to this link (queues fusion frames). */
fusion_output_cb_t fusion_link_output_cb(void);

/* Inbound-control callback (breaks the fusion_link ↔ control cycle; set by
 * app_main to control_handle). */
typedef void (*fusion_link_control_cb_t)(const fl_control_payload_t *ctrl);
void fusion_link_set_control_cb(fusion_link_control_cb_t cb);

/* Send a control frame to the P4 (called by the C3 firmware via the SPI
 * slave path — on the P4 side this is a no-op stub kept for symmetry). */
void fusion_link_handle_control(const fl_control_payload_t *ctrl);

#ifdef __cplusplus
}
#endif

#endif /* P4_FUSION_LINK_H */
