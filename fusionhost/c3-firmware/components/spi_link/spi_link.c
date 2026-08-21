/*
 * spi_link.c — ESP32-C3 SPI slave receiving 64-byte frames from the
 * ESP32-P4 and returning its status frame (with INA219 readings, RTT and
 * an optional piggybacked control payload) in the same full-duplex
 * transaction.
 *
 * The slave must always have a fresh status frame queued: after every
 * completed transaction the status is rebuilt from the latest telemetry
 * (battery, INA219, Wi-Fi state, TCP clients, free heap, last RTT) plus
 * any pending control command from the TCP control channel.
 */
#include "spi_link.h"

#include <string.h>

#include "driver/spi_slave.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "battery.h"
#include "ina219.h"
#include "tcp_fusion.h"

#define TAG "spi_link"

/* DMA-capable, 32-bit-aligned transaction buffers (internal RAM by default) */
__attribute__((aligned(4))) static fl_frame_t s_tx_status;
__attribute__((aligned(4))) static fl_frame_t s_rx_frame;

static spi_link_frame_cb_t s_cb = NULL;
static uint8_t s_last_seq = 0;

/* Pending control payload to forward to the P4 on the next transaction.
 * The TCP control handler populates this; the SPI task consumes it. */
static volatile int s_ctrl_pending = 0;
static uint16_t s_ctrl_cmd = 0;
static char s_ctrl_marker[37] = {0};
static portMUX_TYPE s_ctrl_lock = portMUX_INITIALIZER_UNLOCKED;

/* ------------------------------------------------------------------ */
/*  Control queueing (called from tcp_fusion)                          */
/* ------------------------------------------------------------------ */

void spi_link_post_control(uint16_t cmd, const char *marker)
{
    taskENTER_CRITICAL(&s_ctrl_lock);
    s_ctrl_cmd = cmd;
    strncpy(s_ctrl_marker, marker ? marker : "", sizeof(s_ctrl_marker) - 1);
    s_ctrl_marker[sizeof(s_ctrl_marker) - 1] = '\0';
    s_ctrl_pending = 1;
    taskEXIT_CRITICAL(&s_ctrl_lock);
}

static int take_control(fl_control_payload_t *out)
{
    int taken = 0;
    taskENTER_CRITICAL(&s_ctrl_lock);
    if (s_ctrl_pending) {
        out->type = FL_TYPE_CONTROL;
        out->len  = (uint8_t)(sizeof(fl_control_payload_t) - FL_HEADER_LEN);
        out->cmd  = s_ctrl_cmd;
        memset(out->marker, 0, sizeof(out->marker));
        strncpy((char *)out->marker, s_ctrl_marker, sizeof(out->marker) - 1);
        s_ctrl_pending = 0;
        taken = 1;
    }
    taskEXIT_CRITICAL(&s_ctrl_lock);
    return taken;
}

/* ------------------------------------------------------------------ */
/*  Status payload construction                                        */
/* ------------------------------------------------------------------ */

static void fill_status(void)
{
    memset(&s_tx_status, 0, sizeof(s_tx_status));
    fl_status_payload_t st = {
        .type = 0,
        .len = (uint8_t)(sizeof(fl_status_payload_t) - FL_HEADER_LEN),
        .seq_ack = s_last_seq,
        .flags = 0,
        .batt_mv = battery_get_mv(),
        .ina_v_mv = 0,
        .ina_i_ua = 0,
        .ina_p_mw = 0,
        .heap_free_kb = (uint16_t)(esp_get_free_heap_size() / 1024),
        .tcp_clients = tcp_fusion_client_count(),
        .ping_ms = tcp_fusion_last_ping_ms(),
    };

    ina219_reading_t ina;
    if (ina219_read(&ina) == ESP_OK) {
        st.ina_v_mv = ina.bus_mv;
        st.ina_i_ua = ina.current_ua;
        st.ina_p_mw = ina.power_mw;
        st.flags |= FL_SFLAG_INA_VALID;
    }

    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (netif && esp_netif_is_netif_up(netif)) {
        st.flags |= FL_SFLAG_WIFI_UP;
    }
    if (st.tcp_clients > 0) {
        st.flags |= FL_SFLAG_TCP_CLIENT;
    }

    fl_control_payload_t ctrl;
    if (take_control(&ctrl)) {
        st.ctrl_pending = 1;
        st.ctrl_cmd = ctrl.cmd;
        memset(st.ctrl_marker, 0, sizeof(st.ctrl_marker));
        strncpy((char *)st.ctrl_marker, (const char *)ctrl.marker,
                sizeof(st.ctrl_marker) - 1);
    }

    fl_pack(&s_tx_status, FL_MAGIC_C3_TO_P4, &st, sizeof(st));
}

/* ------------------------------------------------------------------ */
/*  SPI task                                                           */
/* ------------------------------------------------------------------ */

static void spi_task(void *arg)
{
    (void)arg;
    uint32_t bad_frames = 0;
    uint32_t bad_crc = 0;

    while (1) {
        fill_status();
        memset(&s_rx_frame, 0, sizeof(s_rx_frame));

        spi_slave_transaction_t t = {
            .length = FL_FRAME_LEN * 8,
            .tx_buffer = &s_tx_status,
            .rx_buffer = &s_rx_frame,
        };
        esp_err_t err = spi_slave_transmit(SPI2_HOST, &t, portMAX_DELAY);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "spi_slave_transmit failed: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (s_rx_frame.hdr.magic != FL_MAGIC_P4_TO_C3) {
            bad_frames++;
            continue;
        }
        if (fl_unpack(&s_rx_frame, FL_MAGIC_P4_TO_C3, &t.rx_buffer,
                      0) == 0) {
            bad_crc++;
            continue;
        }
        s_last_seq = s_rx_frame.bytes[2];

        /* Dispatch payload by type. */
        switch (s_rx_frame.hdr.type) {
        case FL_TYPE_FUSION: {
            fl_fusion_payload_t fp;
            if (fl_unpack(&s_rx_frame, FL_MAGIC_P4_TO_C3, &fp, sizeof(fp)) > 0
                && s_cb) {
                tcp_fusion_broadcast_fusion(&fp);
            }
            break;
        }
        case FL_TYPE_IMU_RAW: {
            fl_imu_raw_payload_t ip;
            if (fl_unpack(&s_rx_frame, FL_MAGIC_P4_TO_C3, &ip, sizeof(ip)) > 0) {
                tcp_fusion_broadcast_imu_raw(&ip);
            }
            break;
        }
        case FL_TYPE_CONTROL:
            /* P4 → C3 control frames are not expected; ignore. */
            break;
        default:
            break;
        }

        if ((bad_frames + bad_crc) && ((bad_frames + bad_crc) % 1000) == 0) {
            ESP_LOGW(TAG, "%lu magic, %lu crc errors so far",
                     (unsigned long)bad_frames, (unsigned long)bad_crc);
        }
    }
}

/* ------------------------------------------------------------------ */

esp_err_t spi_link_init(spi_link_frame_cb_t cb)
{
    s_cb = cb;

    spi_bus_config_t bus = {
        .mosi_io_num = SPI_LINK_PIN_MOSI,
        .miso_io_num = SPI_LINK_PIN_MISO,
        .sclk_io_num = SPI_LINK_PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = FL_FRAME_LEN,
    };
    spi_slave_interface_config_t slave = {
        .spics_io_num = SPI_LINK_PIN_CS,
        .queue_size = 4,
        .mode = 0,
        .flags = 0,
    };
    esp_err_t err = spi_slave_initialize(SPI2_HOST, &bus, &slave, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_slave_initialize failed: %s", esp_err_to_name(err));
        return err;
    }

    if (xTaskCreate(spi_task, "spi_slave", 3072, NULL, 15, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "SPI slave ready (%d-byte frames, pins CLK%d MOSI%d MISO%d CS%d)",
             FL_FRAME_LEN, SPI_LINK_PIN_SCLK, SPI_LINK_PIN_MOSI,
             SPI_LINK_PIN_MISO, SPI_LINK_PIN_CS);
    return ESP_OK;
}
