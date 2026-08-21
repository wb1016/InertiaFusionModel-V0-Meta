/*
 * fusion_link.c — SPI2 master link to the ESP32-C3 (P4 side).
 *
 * Each transaction sends one of three payload kinds (fusion / imu_raw /
 * control) and receives the C3 status frame in the same full-duplex
 * transaction. Frame format: shared/fusion_link_proto.h.
 */
#include "fusion_link.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "fusion_engine.h"

#define TAG "link"

#define QUEUE_DEPTH     4

/* Engine flags must map 1:1 onto wire flags. */
_Static_assert(FUSION_FLAG_QUAT_A_VALID   == FL_FLAG_QUAT_A_VALID,   "flag drift");
_Static_assert(FUSION_FLAG_QUAT_B_VALID   == FL_FLAG_QUAT_B_VALID,   "flag drift");
_Static_assert(FUSION_FLAG_REST_DETECTED  == FL_FLAG_REST_DETECTED,  "flag drift");
_Static_assert(FUSION_FLAG_FIFO_OVERFLOW  == FL_FLAG_FIFO_OVERFLOW,  "flag drift");
_Static_assert(FUSION_FLAG_MODE_DUAL      == FL_FLAG_MODE_DUAL,      "flag drift");
_Static_assert(FUSION_FLAG_RECORDING      == FL_FLAG_RECORDING,      "flag drift");

static spi_device_handle_t s_dev = NULL;

/* Queue between the fusion task (producer) and the link task (consumer). */
static link_payload_t s_queue[QUEUE_DEPTH];
static volatile uint32_t s_q_head = 0;
static volatile uint32_t s_q_tail = 0;

/* DMA-capable transaction buffers (static, aligned). */
__attribute__((aligned(4))) static fl_frame_t s_tx_frame;
__attribute__((aligned(4))) static fl_frame_t s_rx_frame;

static link_status_t s_status = {0};
static fusion_link_control_cb_t s_control_cb = NULL;

/* ------------------------------------------------------------------ */

static void post_payload(const link_payload_t *p)
{
    uint32_t head = s_q_head;
    if (head - s_q_tail >= QUEUE_DEPTH) {
        /* Link is behind: drop the newest frame (keep latency bounded). */
        return;
    }
    s_queue[head % QUEUE_DEPTH] = *p;
    s_q_head = head + 1;
}

static void on_fusion_output(const fusion_output_t *out, void *ctx)
{
    (void)ctx;
    link_payload_t p = {
        .kind = LINK_PAYLOAD_FUSION,
        .p.fusion = {
            .type = FL_TYPE_FUSION,
            .len  = (uint8_t)(sizeof(fl_fusion_payload_t) - FL_HEADER_LEN),
            .flags = out->flags,
            .t_ms = out->t_ms,
        },
    };
    memcpy(p.p.fusion.quat_a, out->quat_a, sizeof(p.p.fusion.quat_a));
    memcpy(p.p.fusion.quat_b, out->quat_b, sizeof(p.p.fusion.quat_b));
    p.p.fusion.inf_us = out->inf_us;
    p.p.fusion.dropped = 0;
    post_payload(&p);
}

void fusion_link_post(const link_payload_t *p)
{
    post_payload(p);
}

void fusion_link_set_control_cb(fusion_link_control_cb_t cb)
{
    s_control_cb = cb;
}

/* ------------------------------------------------------------------ */

static void link_task(void *arg)
{
    (void)arg;
    uint32_t next_status_log = 0;

    while (1) {
        while (s_q_tail == s_q_head) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        const link_payload_t *q = &s_queue[s_q_tail % QUEUE_DEPTH];
        s_q_tail++;

        memset(&s_tx_frame, 0, sizeof(s_tx_frame));
        memset(&s_rx_frame, 0, sizeof(s_rx_frame));

        const void *payload_src = NULL;
        size_t payload_len = 0;
        uint8_t payload_type = 0;
        switch (q->kind) {
        case LINK_PAYLOAD_FUSION:
            payload_src = &q->p.fusion;
            payload_len = sizeof(fl_fusion_payload_t);
            payload_type = FL_TYPE_FUSION;
            break;
        case LINK_PAYLOAD_IMU_RAW:
            payload_src = &q->p.imu_raw;
            payload_len = sizeof(fl_imu_raw_payload_t);
            payload_type = FL_TYPE_IMU_RAW;
            break;
        case LINK_PAYLOAD_CONTROL:
            payload_src = &q->p.control;
            payload_len = sizeof(fl_control_payload_t);
            payload_type = FL_TYPE_CONTROL;
            break;
        }

        fl_pack(&s_tx_frame, FL_MAGIC_P4_TO_C3, payload_src, payload_len);
        (void)payload_type;     /* fl_pack reads type from payload[0] */

        spi_transaction_t t = {
            .length = FL_FRAME_LEN * 8,
            .tx_buffer = &s_tx_frame,
            .rx_buffer = &s_rx_frame,
        };
        esp_err_t err = spi_device_transmit(s_dev, &t);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "SPI transaction failed: %s", esp_err_to_name(err));
            continue;
        }

        /* Validate status payload */
        fl_status_payload_t st;
        if (fl_unpack(&s_rx_frame, FL_MAGIC_C3_TO_P4, &st, sizeof(st)) > 0) {
            s_status.seq_ack     = st.seq_ack;
            s_status.flags       = st.flags;
            s_status.batt_mv     = st.batt_mv;
            s_status.ina_v_mv    = st.ina_v_mv;
            s_status.ina_i_ua    = st.ina_i_ua;
            s_status.ina_p_mw    = st.ina_p_mw;
            s_status.heap_free_kb = st.heap_free_kb;
            s_status.tcp_clients = st.tcp_clients;
            s_status.ping_ms     = st.ping_ms;

            if (st.ctrl_pending && s_control_cb) {
                fl_control_payload_t ctrl;
                fl_extract_control(&st, &ctrl);
                s_control_cb(&ctrl);
            }
        }

        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (now_ms >= next_status_log) {
            next_status_log = now_ms + 1000;
            ESP_LOGI(TAG,
                     "C3: batt=%d mV ina=%.1f V %.1f mA %.0f mW wifi=%d "
                     "tcp=%lu heap=%d kB ping=%lu ms",
                     s_status.batt_mv,
                     s_status.ina_v_mv / 1000.0f,
                     s_status.ina_i_ua / 1000.0f,
                     (double)s_status.ina_p_mw,
                     (s_status.flags & FL_SFLAG_WIFI_UP) ? 1 : 0,
                     (unsigned long)s_status.tcp_clients,
                     s_status.heap_free_kb,
                     (unsigned long)s_status.ping_ms);
        }
    }
}

/* ------------------------------------------------------------------ */

esp_err_t fusion_link_init(void)
{
    spi_bus_config_t bus = {
        .mosi_io_num = LINK_PIN_MOSI,
        .miso_io_num = LINK_PIN_MISO,
        .sclk_io_num = LINK_PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = FL_FRAME_LEN,
    };
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
        return err;
    }

    spi_device_interface_config_t dev = {
        .mode = 0,
        .clock_speed_hz = 40 * 1000 * 1000,  /* C3 slave limit 60 MHz */
        .spics_io_num = LINK_PIN_CS,
        .queue_size = 4,
        .input_delay_ns = 0,
    };
    err = spi_bus_add_device(SPI2_HOST, &dev, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device failed: %s", esp_err_to_name(err));
        return err;
    }

    BaseType_t ok = xTaskCreatePinnedToCore(link_task, "link",
                                            4096, NULL, 15, NULL, 1);
    if (ok != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "SPI link to C3 ready (%d-byte frames, 40 MHz)", FL_FRAME_LEN);
    return ESP_OK;
}

esp_err_t fusion_link_get_status(link_status_t *out)
{
    if (!out) {
        return ESP_ERR_INVALID_ARG;
    }
    *out = s_status;
    return ESP_OK;
}

fusion_output_cb_t fusion_link_output_cb(void)
{
    return on_fusion_output;
}
