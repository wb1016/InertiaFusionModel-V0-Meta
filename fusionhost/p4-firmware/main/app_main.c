/*
 * app_main.c — FusionHost ESP32-P4 firmware entry.
 *
 * Task layout:
 *   core 0: imu_task   (prio 19) — INT1-driven FIFO drain → ring buffer
 *   core 0: fusion_task(prio 20) — 200 Hz VQF + NN → fusion_output_t
 *   core 1: link_task  (prio 15) — SPI2 full-duplex frames to the C3
 */
#include <assert.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "control.h"
#include "fusion_engine.h"
#include "fusion_link.h"
#include "imu42688.h"

#define TAG "app"

/* Max records per FIFO drain: ~64 ms of data at 2 kHz */
#define IMU_BATCH_MAX       128

static imu_raw_sample_t s_batch[IMU_BATCH_MAX];
static SemaphoreHandle_t s_int1_sem = NULL;

/* ------------------------------------------------------------------ */

static void IRAM_ATTR int1_isr(void *arg)
{
    (void)arg;
    BaseType_t hpw = pdFALSE;
    xSemaphoreGiveFromISR(s_int1_sem, &hpw);
    portYIELD_FROM_ISR(hpw);
}

static void imu_task(void *arg)
{
    (void)arg;
    while (1) {
        /* Wait for the INT1 FIFO watermark; on timeout check the FIFO
         * anyway (covers missed edges on a busy system). */
        xSemaphoreTake(s_int1_sem, pdMS_TO_TICKS(20));

        size_t n = 0;
        esp_err_t err = imu42688_read_fifo(s_batch, IMU_BATCH_MAX, &n);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "FIFO read failed: %s", esp_err_to_name(err));
            continue;
        }
        if (n == 0) {
            continue;
        }
        if (n >= IMU_BATCH_MAX) {
            /* Hit the batch limit: records were left in the FIFO. */
            fusion_engine_signal_fifo_overflow();
        }
        fusion_engine_push(s_batch, n, (uint32_t)esp_timer_get_time());
    }
}

/* ------------------------------------------------------------------ */

void app_main(void)
{
    ESP_LOGI(TAG, "FusionHost P4 firmware starting (200 Hz fusion output)");

    /* ---- hardware ---- */
    ESP_ERROR_CHECK(imu42688_init());
    ESP_ERROR_CHECK(control_init());
    ESP_ERROR_CHECK(fusion_link_init());
    fusion_link_set_control_cb(control_handle);

    /* ---- fusion engine (VQF + NN stub) ---- */
    ESP_ERROR_CHECK(fusion_engine_init(fusion_link_output_cb(), NULL));

    /* ---- INT1 interrupt ---- */
    s_int1_sem = xSemaphoreCreateBinary();
    assert(s_int1_sem);
    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));
    ESP_ERROR_CHECK(gpio_isr_handler_add(IMU_PIN_INT1, int1_isr, NULL));

    /* ---- tasks ---- */
    BaseType_t ok = xTaskCreatePinnedToCore(imu_task, "imu",
                                            4096, NULL, 19, NULL, 0);
    assert(ok == pdPASS);
    ESP_ERROR_CHECK(fusion_engine_start());

    ESP_LOGI(TAG, "running: IMU 2 kHz → fusion 200 Hz → SPI2 → C3");

    /* ---- periodic diagnostics ---- */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        link_status_t st = {0};
        fusion_link_get_status(&st);
        ESP_LOGI(TAG,
                 "diag: missed_ticks=%lu dropped=%lu | C3 batt=%d mV "
                 "wifi=%d tcp=%lu heap=%d kB",
                 (unsigned long)fusion_engine_missed_ticks(),
                 (unsigned long)fusion_engine_dropped_samples(),
                 st.batt_mv, (st.flags & FL_SFLAG_WIFI_UP) ? 1 : 0,
                 (unsigned long)st.tcp_clients, st.heap_free_kb);
    }
}
