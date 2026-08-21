/*
 * tcp_fusion.h — TCP server streaming fusion + IMU-raw frames to desktop
 * clients and accepting control messages to start/stop recording.
 *
 * Contract (matches imumanipulator-webui):
 *   - port 8888, hello frame on connect, NDJSON thereafter.
 *   - control messages (text NDJSON over the same port, with a
 *     "type":"control" field) start/stop P4 SD recording with a sync
 *     marker; the C3 forwards them to the P4 via SPI piggyback.
 */
#ifndef C3_TCP_FUSION_H
#define C3_TCP_FUSION_H

#include <stdint.h>

#include "esp_err.h"
#include "fusion_link_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TCP_FUSION_PORT     8888

/* Callback used to forward a control message to the P4 (set by app_main to
 * break the spi_link ↔ tcp_fusion dependency cycle). */
typedef void (*tcp_fusion_control_cb_t)(uint16_t cmd, const char *marker);

/* Start the server (accept task + broadcast task + control parser). */
esp_err_t tcp_fusion_init(tcp_fusion_control_cb_t ctrl_cb);

/* Enqueue a validated fusion frame for broadcast to all clients.
 * Non-blocking; drops the frame if the queue is full. */
void tcp_fusion_broadcast_fusion(const fl_fusion_payload_t *fp);

/* Same for IMU-raw frames (single-mode downsampled IMU + VQF). */
void tcp_fusion_broadcast_imu_raw(const fl_imu_raw_payload_t *ip);

/* Number of connected clients (for the SPI status frame). */
uint32_t tcp_fusion_client_count(void);

/* Most recent measured ping RTT (ms), for the SPI status frame. */
uint32_t tcp_fusion_last_ping_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* C3_TCP_FUSION_H */
