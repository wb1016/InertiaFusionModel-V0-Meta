/*
 * control.c — handle control frames from the C3 link path and emit
 * downsampled IMU-raw frames when in single-fusion mode.
 */
#include "control.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "fusion_engine.h"
#include "fusion_link.h"
#include "imu42688.h"
#include "sd_recorder.h"
#include "vqf_wrapper.h"

#define TAG "control"

static int s_recording = 0;
static volatile uint32_t s_imu_counter = 0;

static void recorder_task(void *arg)
{
    (void)arg;
    while (1) {
        if (sd_recorder_is_active()) {
            sd_recorder_append();
        }
        vTaskDelay(pdMS_TO_TICKS(1000 / IMU_ODR_HZ));   /* 500 µs = 2 kHz */
    }
}

/* In single mode: every CONTROL_IMU_DOWNSAMPLE samples, post an IMU-raw
 * frame to the link. Runs at 2 kHz; emits at ~50 Hz. */
static void imu_downsample_task(void *arg)
{
    (void)arg;
    while (1) {
        imu_raw_sample_t s;
        if (fusion_engine_get_latest_raw(&s)) {
            s_imu_counter++;
            if ((s_imu_counter % CONTROL_IMU_DOWNSAMPLE) == 0
                && fusion_engine_get_mode() == FUSION_MODE_SINGLE) {
                float qa[4];
                vqf_wrapper_get_quat(qa);
                float temp_c = 0.0f;
                if (imu42688_read_temperature(&temp_c) != ESP_OK) {
                    temp_c = 0.0f;
                }
                int16_t temp_cdeg = (int16_t)(temp_c * 100.0f + 0.5f);
                link_payload_t p = {
                    .kind = LINK_PAYLOAD_IMU_RAW,
                    .p.imu_raw = {
                        .type = FL_TYPE_IMU_RAW,
                        .len = (uint8_t)(sizeof(fl_imu_raw_payload_t) -
                                          FL_HEADER_LEN),
                        .flags = 0,
                        .t_us = fusion_engine_get_latest_t_us(),
                        .a = { s.a[0], s.a[1], s.a[2] },
                        .g = { s.g[0], s.g[1], s.g[2] },
                        .temp_cdeg = temp_cdeg,
                        .quat_a = { qa[0], qa[1], qa[2], qa[3] },
                    },
                };
                fusion_link_post(&p);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000 / IMU_ODR_HZ));   /* 500 µs */
    }
}

static void build_default_meta(sd_rec_meta_t *m, const char *marker)
{
    m->sync_marker    = marker;
    m->accel_odr_hz   = IMU_ODR_HZ;
    m->gyro_odr_hz    = IMU_ODR_HZ;
    m->accel_scale_g  = 16.0f;
    m->gyro_scale_dps = 2000.0f;
    m->steps_per_deg  = 8.8889f;
    m->limit_deg      = 90.0f;
}

esp_err_t control_init(void)
{
    esp_err_t err = sd_recorder_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "sd_recorder_init failed: %s", esp_err_to_name(err));
        return err;
    }
    if (xTaskCreate(recorder_task, "recorder", 3072, NULL, 18, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(imu_downsample_task, "imu_down",
                    2048, NULL, 18, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "control handler ready");
    return ESP_OK;
}

void control_handle(const fl_control_payload_t *ctrl)
{
    char marker[37];
    memcpy(marker, ctrl->marker, sizeof(marker));
    marker[sizeof(marker) - 1] = '\0';

    switch (ctrl->cmd) {
    case FL_CTRL_RECORD_START: {
        if (s_recording) {
            ESP_LOGW(TAG, "already recording, ignoring start");
            break;
        }
        sd_rec_meta_t meta;
        build_default_meta(&meta, marker);
        char path[SD_REC_MAX_PATH];
        esp_err_t err = sd_recorder_start(NULL, &meta, path, sizeof(path));
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "start failed: %s", esp_err_to_name(err));
            break;
        }
        s_recording = 1;
        ESP_LOGI(TAG, "recording on (marker=%s, file=%s)", marker, path);
        break;
    }
    case FL_CTRL_RECORD_STOP:
        if (s_recording) {
            sd_recorder_stop();
            s_recording = 0;
            ESP_LOGI(TAG, "recording off");
        }
        break;
    case FL_CTRL_MODE_DUAL:
        fusion_engine_set_mode(FUSION_MODE_DUAL);
        ESP_LOGI(TAG, "mode = dual");
        break;
    case FL_CTRL_MODE_SINGLE:
        fusion_engine_set_mode(FUSION_MODE_SINGLE);
        ESP_LOGI(TAG, "mode = single (VQF only)");
        break;
    default:
        ESP_LOGW(TAG, "unknown ctrl cmd %u", ctrl->cmd);
        break;
    }
}

int control_is_recording(void)
{
    return s_recording;
}
