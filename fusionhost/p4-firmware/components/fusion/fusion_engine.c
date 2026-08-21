/*
 * fusion_engine.c — ring buffer + 200 Hz fusion task.
 *
 * Producer: the IMU task (pushes drained FIFO records with back-dated
 * timestamps). Consumer: the fusion task (pops all pending records every
 * 5 ms, feeds VQF + NN, emits one fusion_output_t per tick).
 */
#include "fusion_engine.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "nn_model.h"
#include "vqf_wrapper.h"

#define TAG "fusion"

/* NN input window: 0.2 s of 2 kHz samples */
#define NN_WINDOW_LEN   400

static fusion_sample_t s_ring[FUSION_RING_LEN];
static volatile uint32_t s_head = 0;   /* producer */
static volatile uint32_t s_tail = 0;   /* consumer */

static fusion_output_cb_t s_cb = NULL;
static void *s_cb_ctx = NULL;

static volatile uint32_t s_dropped = 0;
static volatile uint32_t s_missed_ticks = 0;
static volatile uint32_t s_fifo_overflow = 0;
static volatile uint8_t s_running = 0;

static volatile uint8_t s_mode = (uint8_t)FUSION_MODE_DUAL;
static volatile uint8_t s_recording = 0;

static volatile imu_raw_sample_t s_latest_raw = {0};
static volatile uint32_t s_latest_raw_seq = 0;
static volatile uint32_t s_latest_t_us = 0;

static inline uint32_t ring_count(void)
{
    return s_head - s_tail;   /* mod 2^32 arithmetic wraps naturally */
}

/* ------------------------------------------------------------------ */

esp_err_t fusion_engine_init(fusion_output_cb_t cb, void *ctx)
{
    s_cb = cb;
    s_cb_ctx = ctx;
    s_head = s_tail = 0;
    s_dropped = 0;
    s_fifo_overflow = 0;

    esp_err_t ret = vqf_wrapper_init(FUSION_IMU_DT_S);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = g_nn_model->init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NN model init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "fusion engine ready (rate %d Hz, ring %d samples)",
             FUSION_RATE_HZ, FUSION_RING_LEN);
    return ESP_OK;
}

esp_err_t fusion_engine_push(const imu_raw_sample_t *samples, size_t n,
                             uint32_t t_us_last)
{
    /* samples[] are oldest→newest; back-date each from t_us_last at the
     * exact 2 kHz cadence. */
    for (size_t i = 0; i < n; i++) {
        if (ring_count() >= FUSION_RING_LEN) {
            s_tail++;               /* drop oldest */
            s_dropped++;
        }
        fusion_sample_t *slot = &s_ring[s_head % FUSION_RING_LEN];
        const imu_raw_sample_t *s = &samples[i];
        slot->t_us = t_us_last - (uint32_t)((n - 1 - i) * (1000000u / IMU_ODR_HZ));
        memcpy(slot->a, s->a, sizeof(slot->a));
        memcpy(slot->g, s->g, sizeof(slot->g));
        s_head++;
    }
    /* Stash the newest raw sample for the SD recorder / IMU-raw stream. */
    if (n > 0) {
        s_latest_raw = samples[n - 1];
        s_latest_raw_seq++;
        s_latest_t_us = t_us_last;
    }
    return ESP_OK;
}

void fusion_engine_signal_fifo_overflow(void)
{
    s_fifo_overflow = 1;
}

esp_err_t fusion_engine_set_mode(fusion_mode_t m)
{
    s_mode = (uint8_t)m;
    return ESP_OK;
}

fusion_mode_t fusion_engine_get_mode(void)
{
    return (fusion_mode_t)s_mode;
}

void fusion_engine_set_recording(int active)
{
    s_recording = active ? 1u : 0u;
}

int fusion_engine_get_latest_raw(imu_raw_sample_t *out)
{
    out->a[0] = s_latest_raw.a[0];
    out->a[1] = s_latest_raw.a[1];
    out->a[2] = s_latest_raw.a[2];
    out->g[0] = s_latest_raw.g[0];
    out->g[1] = s_latest_raw.g[1];
    out->g[2] = s_latest_raw.g[2];
    return (int)(s_latest_raw_seq > 0);
}

uint32_t fusion_engine_get_latest_t_us(void)
{
    return s_latest_t_us;
}

uint32_t fusion_engine_missed_ticks(void)
{
    return s_missed_ticks;
}

uint32_t fusion_engine_dropped_samples(void)
{
    return s_dropped;
}

/* ------------------------------------------------------------------ */

static void fusion_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    uint32_t last_t_ms = 0;
    uint16_t inf_us;
    float quat_a[4], quat_b[4];

    /* Rolling NN window: newest samples appended in order */
    static fusion_sample_t nn_win[NN_WINDOW_LEN];
    int nn_win_n = 0;

    float gyro_rad[3], acc_mps2[3];   /* scratch */

    while (s_running) {
        /* ---- collect all pending samples ---- */
        uint32_t cnt = ring_count();
        if (cnt > NN_WINDOW_LEN) {
            cnt = NN_WINDOW_LEN;
        }
        for (uint32_t i = 0; i < cnt; i++) {
            const fusion_sample_t *s = &s_ring[s_tail % FUSION_RING_LEN];
            s_tail++;

            /* raw 20-bit → SI units */
            for (int ax = 0; ax < 3; ax++) {
                gyro_rad[ax] = (float)s->g[ax] * IMU_GYRO_LSB_DPS
                               * 0.01745329252f;   /* dps → rad/s */
                acc_mps2[ax] = (float)s->a[ax] * IMU_ACCEL_LSB_G
                               * 9.80665f;         /* g → m/s² */
            }
            vqf_wrapper_update(gyro_rad, acc_mps2, FUSION_IMU_DT_S);

            /* rolling NN window */
            if (nn_win_n < NN_WINDOW_LEN) {
                nn_win[nn_win_n++] = *s;
            } else {
                memmove(nn_win, nn_win + 1, (NN_WINDOW_LEN - 1) * sizeof(*nn_win));
                nn_win[NN_WINDOW_LEN - 1] = *s;
            }
        }

        if (cnt > 0) {
            last_t_ms = s_ring[(s_tail - 1) % FUSION_RING_LEN].t_us / 1000;
        }

        /* ---- fusion outputs: A = VQF, B = NN (only if dual mode) ---- */
        uint8_t flags = FUSION_FLAG_QUAT_A_VALID;
        if (s_mode == FUSION_MODE_DUAL) {
            flags |= FUSION_FLAG_MODE_DUAL;
        }
        vqf_wrapper_get_quat(quat_a);

        if (s_mode == FUSION_MODE_DUAL && nn_win_n > 0 && g_nn_model) {
            g_nn_model->run(nn_win, nn_win_n, quat_b, &inf_us);
            flags |= FUSION_FLAG_QUAT_B_VALID;
        } else {
            quat_b[0] = 1.0f;
            quat_b[1] = quat_b[2] = quat_b[3] = 0.0f;
            inf_us = 0;
        }

        if (vqf_wrapper_rest_detected()) {
            flags |= FUSION_FLAG_REST_DETECTED;
        }
        if (s_fifo_overflow) {
            flags |= FUSION_FLAG_FIFO_OVERFLOW;
            s_fifo_overflow = 0;   /* latched until reported */
        }
        if (s_recording) {
            flags |= FUSION_FLAG_RECORDING;
        }

        fusion_output_t out = {
            .t_ms = last_t_ms,
            .quat_a = { quat_a[0], quat_a[1], quat_a[2], quat_a[3] },
            .quat_b = { quat_b[0], quat_b[1], quat_b[2], quat_b[3] },
            .inf_us = inf_us,
            .flags = flags,
        };
        if (s_cb) {
            s_cb(&out, s_cb_ctx);
        }

        /* ---- strict 5 ms cadence; count missed ticks ---- */
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(FUSION_TICK_MS));
        TickType_t now = xTaskGetTickCount();
        if ((now - wake) >= pdMS_TO_TICKS(FUSION_TICK_MS)) {
            s_missed_ticks++;
            wake = now;   /* resync instead of bursting */
        }
    }
    vTaskDelete(NULL);
}

esp_err_t fusion_engine_start(void)
{
    if (!s_cb) {
        return ESP_ERR_INVALID_STATE;
    }
    s_running = 1;
    BaseType_t ok = xTaskCreatePinnedToCore(fusion_task, "fusion",
                                            8192, NULL, 20, NULL, 0);
    if (ok != pdPASS) {
        s_running = 0;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
