/*
 * app_main.c — FusionHost ESP32-C3 firmware.
 *
 * Data flow:
 *   ESP32-P4 ──SPI (48-byte full-duplex frames @200 Hz)──▶ C3 SPI slave task
 *       │                                                      │
 *       │   status frame (battery, Wi-Fi, TCP clients, heap)   │
 *       ◀──────────────────────────────────────────────────────┘
 *                                                              ▼
 *                          TCP server :8888 — NDJSON fusion stream to desktop
 *
 * The C3 is the wireless modem for the FusionHost: it never blocks the SPI
 * path on Wi-Fi/TCP work (all TCP I/O is non-blocking, in its own tasks).
 */
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "battery.h"
#include "ina219.h"
#include "spi_link.h"
#include "tcp_fusion.h"

#define TAG "app"

/* ------------------------------------------------------------------ */
/*  Wi-Fi                                                             */
/* ------------------------------------------------------------------ */

static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    (void)arg;
    (void)data;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "Wi-Fi disconnected, reconnecting…");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Wi-Fi connected, IP: " IPSTR, IP2STR(&ev->ip_info.ip));
    }
}

static esp_err_t wifi_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler, NULL));

    wifi_config_t wcfg = {0};
    snprintf((char *)wcfg.sta.ssid, sizeof(wcfg.sta.ssid), "%s",
             CONFIG_FUSIONHOST_WIFI_SSID);
    snprintf((char *)wcfg.sta.password, sizeof(wcfg.sta.password), "%s",
             CONFIG_FUSIONHOST_WIFI_PASSWORD);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wcfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    return ESP_OK;
}

/* ------------------------------------------------------------------ */

void app_main(void)
{
    ESP_LOGI(TAG, "FusionHost C3 firmware starting");

    ESP_ERROR_CHECK(wifi_init());
    ESP_ERROR_CHECK(battery_init());
    ESP_ERROR_CHECK(ina219_driver_init());
    ESP_ERROR_CHECK(tcp_fusion_init(spi_link_post_control));
    ESP_ERROR_CHECK(spi_link_init(tcp_fusion_broadcast_fusion));

    ESP_LOGI(TAG, "running: SPI slave + TCP :%d + battery ADC + INA219", TCP_FUSION_PORT);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        ESP_LOGI(TAG, "diag: batt=%d mV clients=%lu heap=%lu kB",
                 battery_get_mv(),
                 (unsigned long)tcp_fusion_client_count(),
                 (unsigned long)(esp_get_free_heap_size() / 1024));
    }
}
