/*
 * sd_recorder.h — append-only CSV recorder for IMU + VQF training data.
 *
 * File format:
 *   # IMUManipulator training data
 *   # @schema=1
 *   # @accel_odr_hz=2000
 *   # @accel_scale_g=16
 *   # @gyro_odr_hz=2000
 *   # @gyro_scale_dps=2000
 *   # @steps_per_deg=8.8889
 *   # @limit_deg=90
 *   # @fusion=vqf
 *   # @sync_marker=<UUID>
 *   # @started_p4_ms=<uptime at start>
 *   t_us,a_x,a_y,a_z,g_x,g_y,g_z,temp_c,q_w,q_x,q_y,q_z
 *   ...
 */
#ifndef P4_SD_RECORDER_H
#define P4_SD_RECORDER_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SD_REC_MAX_PATH  64

typedef struct {
    /* File metadata (recorded into the header). All are required. */
    const char *sync_marker;       /* free-form marker for desktop alignment */
    int         accel_odr_hz;       /* typically IMU_ODR_HZ */
    int         gyro_odr_hz;        /* typically IMU_ODR_HZ */
    float       accel_scale_g;      /* typically 16 */
    float       gyro_scale_dps;     /* typically 2000 */
    float       steps_per_deg;
    float       limit_deg;
} sd_rec_meta_t;

/* Mount the SD card (SDIO 4-line on the WT9932P4-TINY slot). */
esp_err_t sd_recorder_init(void);

/* Open a new recording file. `name` may be NULL for an auto-generated name
 * (job_<timestamp>.csv); the chosen path is copied into `out_path` (if given).
 * `meta` is required (writes the header). */
esp_err_t sd_recorder_start(const char *name, const sd_rec_meta_t *meta,
                            char *out_path, size_t out_path_len);

/* Append one CSV record. The latest IMU sample + VQF quaternion are taken
 * from the fusion engine. Safe to call at 2 kHz from the IMU task; the
 * recorder handles its own buffering. */
esp_err_t sd_recorder_append(void);

/* Close the current file (flush + close). */
esp_err_t sd_recorder_stop(void);

/* Is a recording currently in progress? */
int sd_recorder_is_active(void);

#ifdef __cplusplus
}
#endif

#endif /* P4_SD_RECORDER_H */
