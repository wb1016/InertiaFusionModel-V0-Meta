/*
 * control.h — handles inbound control frames from the C3 link path.
 *
 * The C3 forwards TCP control messages (start/stop recording, mode change)
 * to the P4 over SPI.  This module converts those into recorder + engine
 * state changes.
 */
#ifndef P4_CONTROL_H
#define P4_CONTROL_H

#include "esp_err.h"
#include "fusion_link_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* One-time setup (mounts SD, default metadata). */
esp_err_t control_init(void);

/* Entry point called by the C3 link layer when a control frame arrives. */
void control_handle(const fl_control_payload_t *ctrl);

/* Current recording state (mirrors sd_recorder_is_active). */
int control_is_recording(void);

/* IMU raw downsample ratio in single mode: 2 kHz / 40 = 50 Hz network
 * stream of IMU-raw frames (fits the Wi-Fi bandwidth comfortably). */
#define CONTROL_IMU_DOWNSAMPLE   40

#ifdef __cplusplus
}
#endif

#endif /* P4_CONTROL_H */
