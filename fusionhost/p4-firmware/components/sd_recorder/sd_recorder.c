/*
 * sd_recorder.c — append-only CSV recorder for IMU + VQF training data.
 *
 * Mounts the SD card over the 4-line SDIO slot (pins must NOT be repurposed
 * per FUSIONHOST_ARCHITECTURE.md §2.3), opens a new file, writes the
 * metadata header, and appends one CSV line per IMU sample. Pulls the
 * latest raw sample + VQF quaternion from the fusion engine — the IMU task
 * can simply call sd_recorder_append() at 2 kHz with no extra sync.
 */
#include "sd_recorder.h"

#include <stdio.h>
#include <string.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "driver/sdmmc_default_configs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "fusion_engine.h"
#include "imu42688.h"
#include "vqf_wrapper.h"

#define TAG "sd_rec"

#define MOUNT_POINT     "/sdcard"
#define BUF_SIZE        4096

static int s_mounted = 0;
static FILE *s_fp = NULL;
static char *s_buf = NULL;
static sdmmc_card_t *s_card = NULL;

esp_err_t sd_recorder_init(void)
{
    if (s_mounted) {
        return ESP_OK;
    }
    esp_vfs_fat_mount_config_t mcfg = {
        .format_if_mount_failed = false,
        .max_files = 4,
        .allocation_unit_size = 16 * 1024,
    };
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();      /* SDIO peripheral, 4-bit */
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    esp_err_t err = esp_vfs_fat_sdmmc_mount(
        MOUNT_POINT, &host, &slot, &mcfg, &s_card);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SD mount failed: %s", esp_err_to_name(err));
        return err;
    }
    s_mounted = 1;
    ESP_LOGI(TAG, "SD card mounted at %s (card: %s)", MOUNT_POINT,
             s_card ? s_card->cid.name : "?");
    return ESP_OK;
}

esp_err_t sd_recorder_start(const char *name, const sd_rec_meta_t *meta,
                            char *out_path, size_t out_path_len)
{
    if (!s_mounted) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!meta || !meta->sync_marker) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_fp) {
        ESP_LOGW(TAG, "recording already active; stopping previous one");
        sd_recorder_stop();
    }
    s_buf = (char *)heap_caps_malloc(BUF_SIZE, MALLOC_CAP_8BIT);
    if (!s_buf) {
        return ESP_ERR_NO_MEM;
    }

    char path[SD_REC_MAX_PATH];
    if (name) {
        snprintf(path, sizeof(path), "%s/%s", MOUNT_POINT, name);
    } else {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        snprintf(path, sizeof(path), "%s/job_%lu.csv", MOUNT_POINT,
                 (unsigned long)tv.tv_sec);
    }
    s_fp = fopen(path, "w");
    if (!s_fp) {
        free(s_buf);
        s_buf = NULL;
        ESP_LOGE(TAG, "fopen(%s) failed", path);
        return ESP_FAIL;
    }
    setvbuf(s_fp, s_buf, _IOFBF, BUF_SIZE);

    uint32_t p4_ms = (uint32_t)(esp_timer_get_time() / 1000);
    fprintf(s_fp, "# IMUManipulator training data\n");
    fprintf(s_fp, "# @schema=1\n");
    fprintf(s_fp, "# @accel_odr_hz=%d\n", meta->accel_odr_hz);
    fprintf(s_fp, "# @accel_scale_g=%.3f\n", (double)meta->accel_scale_g);
    fprintf(s_fp, "# @gyro_odr_hz=%d\n", meta->gyro_odr_hz);
    fprintf(s_fp, "# @gyro_scale_dps=%.3f\n", (double)meta->gyro_scale_dps);
    fprintf(s_fp, "# @steps_per_deg=%.4f\n", (double)meta->steps_per_deg);
    fprintf(s_fp, "# @limit_deg=%.3f\n", (double)meta->limit_deg);
    fprintf(s_fp, "# @fusion=vqf\n");
    fprintf(s_fp, "# @sync_marker=%s\n", meta->sync_marker);
    fprintf(s_fp, "# @started_p4_ms=%lu\n", (unsigned long)p4_ms);
    fprintf(s_fp,
            "t_us,a_x,a_y,a_z,g_x,g_y,g_z,temp_cdeg,q_w,q_x,q_y,q_z\n");
    fflush(s_fp);

    fusion_engine_set_recording(1);

    if (out_path && out_path_len > 0) {
        strncpy(out_path, path, out_path_len - 1);
        out_path[out_path_len - 1] = '\0';
    }
    ESP_LOGI(TAG, "recording started: %s (marker=%s)", path, meta->sync_marker);
    return ESP_OK;
}

esp_err_t sd_recorder_append(void)
{
    if (!s_fp) {
        return ESP_ERR_INVALID_STATE;
    }
    imu_raw_sample_t sample;
    if (!fusion_engine_get_latest_raw(&sample)) {
        return ESP_OK;   /* engine not running yet */
    }
    float qa[4];
    vqf_wrapper_get_quat(qa);

    float temp_c = 0.0f;
    if (imu42688_read_temperature(&temp_c) != ESP_OK) {
        temp_c = 0.0f;
    }
    int temp_cdeg = (int)(temp_c * 100.0f + 0.5f);

    fprintf(s_fp,
            "%lu,%d,%d,%d,%d,%d,%d,%d,%.6f,%.6f,%.6f,%.6f\n",
            (unsigned long)fusion_engine_get_latest_t_us(),
            (int)sample.a[0], (int)sample.a[1], (int)sample.a[2],
            (int)sample.g[0], (int)sample.g[1], (int)sample.g[2],
            temp_cdeg,
            (double)qa[0], (double)qa[1],
            (double)qa[2], (double)qa[3]);
    return ESP_OK;
}

esp_err_t sd_recorder_stop(void)
{
    if (!s_fp) {
        return ESP_ERR_INVALID_STATE;
    }
    fflush(s_fp);
    fclose(s_fp);
    s_fp = NULL;
    free(s_buf);
    s_buf = NULL;
    fusion_engine_set_recording(0);
    ESP_LOGI(TAG, "recording stopped");
    return ESP_OK;
}

int sd_recorder_is_active(void)
{
    return s_fp != NULL;
}
