/*
 * fusion_engine.h — 200 Hz orientation fusion pipeline on the ESP32-P4.
 *
 * Data flow: IMU FIFO (2 kHz, 20-bit hires) → ring buffer → fusion task
 * (5 ms cadence) → VQF (quat A) + NN (quat B) → fusion_output_t to the
 * SPI link task.
 */
#ifndef FUSION_ENGINE_H
#define FUSION_ENGINE_H

#include <stdint.h>

#include "esp_err.h"
#include "imu42688.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FUSION_RATE_HZ      200
#define FUSION_TICK_MS      (1000 / FUSION_RATE_HZ)
#define FUSION_IMU_DT_S     (1.0f / (float)IMU_ODR_HZ)

/* Ring buffer size: 2 s of samples at 2 kHz */
#define FUSION_RING_LEN     4096

/* One timestamped raw sample in the ring buffer. */
typedef struct {
    uint32_t t_us;          /* P4 timestamp, µs since boot */
    int32_t  a[3];          /* accel, raw 20-bit */
    int32_t  g[3];          /* gyro, raw 20-bit */
} fusion_sample_t;

/* One fusion output at 200 Hz. */
typedef struct {
    uint32_t t_ms;
    float    quat_a[4];     /* VQF, w x y z */
    float    quat_b[4];     /* NN, w x y z */
    uint16_t inf_us;        /* NN inference time, µs */
    uint8_t  flags;         /* FUSION_FLAG_* (bit-compatible with FL_FLAG_*) */
} fusion_output_t;

/* Output flags — values MUST match FL_FLAG_* in shared/fusion_link_proto.h
 * (guarded by _Static_assert in fusion_link.c). */
#define FUSION_FLAG_QUAT_A_VALID   (1u << 0)
#define FUSION_FLAG_QUAT_B_VALID   (1u << 1)
#define FUSION_FLAG_REST_DETECTED  (1u << 2)
#define FUSION_FLAG_FIFO_OVERFLOW  (1u << 3)
#define FUSION_FLAG_MODE_DUAL      (1u << 4) /* 1=dual, 0=single (VQF only) */
#define FUSION_FLAG_RECORDING      (1u << 5) /* SD recording in progress */

/* Callback invoked from the fusion task at 200 Hz with a fresh output.
 * Implemented by the SPI link component (queue to C3). */
typedef void (*fusion_output_cb_t)(const fusion_output_t *out, void *ctx);

/**
 * Allocate buffers and initialize VQF + NN model.
 * Must be called before fusion_engine_start().
 */
esp_err_t fusion_engine_init(fusion_output_cb_t cb, void *ctx);

/**
 * Push raw IMU records into the ring buffer (called from the IMU task).
 * `t_us_last` is the timestamp of the LAST record in `samples`; earlier
 * records are back-dated at the exact 2 kHz cadence.
 */
esp_err_t fusion_engine_push(const imu_raw_sample_t *samples, size_t n,
                             uint32_t t_us_last);

/* Spawn the 200 Hz fusion task (core 0, high priority). */
esp_err_t fusion_engine_start(void);

/* Call from the IMU task when the FIFO read hit the batch limit
 * (records had to be left in the FIFO): latched into the next output. */
void fusion_engine_signal_fifo_overflow(void);

/* Switch between dual (VQF + NN) and single (VQF only) mode.
 * Affects fusion task work and the FL_FLAG_MODE_DUAL bit in output flags. */
typedef enum { FUSION_MODE_SINGLE = 0, FUSION_MODE_DUAL = 1 } fusion_mode_t;
esp_err_t fusion_engine_set_mode(fusion_mode_t m);
fusion_mode_t fusion_engine_get_mode(void);

/* Set whether the SD recorder is currently active (sets FL_FLAG_RECORDING). */
void fusion_engine_set_recording(int active);

/* Get the latest raw sample (for SD recording). Returns 1 if a fresh sample
 * is available, 0 otherwise. Safe to call at the IMU task cadence (2 kHz). */
int fusion_engine_get_latest_raw(imu_raw_sample_t *out);

/* Monotonic µs timestamp reconstructed from the 2 kHz sample cadence since
 * boot. Updates each time fusion_engine_get_latest_raw() reports a new
 * sample. Safe to call at the IMU task cadence (2 kHz). */
uint32_t fusion_engine_get_latest_t_us(void);

/* Diagnostics */
uint32_t fusion_engine_missed_ticks(void);
uint32_t fusion_engine_dropped_samples(void);

#ifdef __cplusplus
}
#endif

#endif /* FUSION_ENGINE_H */
