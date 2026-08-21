/*
 * battery.c — 1 Hz ADC sampling of the LiPo divider (FUSIONHOST_ARCHITECTURE
 * §6): GPIO3 = ADC1_CH3, 12-bit, 12 dB. batt_mv = raw/4095 × 3.3 × 1000 × 1.5.
 *
 * Note: ESP32-C3 only supports ADC_ATTEN_DB_0 and ADC_ATTEN_DB_12 (verified
 * against esp_adc/esp32c2/.../adc_cali_line_fitting.c).  At 12 dB the full
 * scale is ≈3.3 V, which is fine for our 2.80 V max divider output.
 */
#include "battery.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "battery"

#define BAT_ADC_UNIT        ADC_UNIT_1
#define BAT_ADC_CHANNEL     ADC_CHANNEL_3
#define BAT_ATTEN           ADC_ATTEN_DB_12   /* ESP32-C3: only DB_0 or DB_12 */
#define BAT_BITWIDTH        ADC_BITWIDTH_12
#define BAT_ADC_MAX_V       3.3f              /* ADC range at 12 dB attenuation */
#define BAT_DIVIDER         1.5f              /* (R1+R2)/R2 = 300k/200k */

static adc_oneshot_unit_handle_t s_adc = NULL;
static volatile uint16_t s_batt_mv = 0;

static void battery_task(void *arg)
{
    (void)arg;
    while (1) {
        int raw = 0;
        if (adc_oneshot_read(s_adc, BAT_ADC_CHANNEL, &raw) == ESP_OK) {
            float v = (float)raw / 4095.0f * BAT_ADC_MAX_V * BAT_DIVIDER;
            s_batt_mv = (uint16_t)(v * 1000.0f);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

esp_err_t battery_init(void)
{
    adc_oneshot_unit_init_cfg_t cfg = {
        .unit_id = BAT_ADC_UNIT,
        .clk_src = ADC_DIGI_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t err = adc_oneshot_new_unit(&cfg, &s_adc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_new_unit failed: %s", esp_err_to_name(err));
        return err;
    }

    adc_oneshot_chan_cfg_t chan = {
        .atten = BAT_ATTEN,
        .bitwidth = BAT_BITWIDTH,
    };
    err = adc_oneshot_config_channel(s_adc, BAT_ADC_CHANNEL, &chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_config_channel failed: %s", esp_err_to_name(err));
        return err;
    }

    if (xTaskCreate(battery_task, "battery", 2048, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "battery monitor started (ADC1_CH3, 1 Hz, 12 dB)");
    return ESP_OK;
}

uint16_t battery_get_mv(void)
{
    return s_batt_mv;
}
