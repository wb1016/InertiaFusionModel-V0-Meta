/*
 * imu42688.c — ICM-42688-P SPI driver (FIFO stream mode).
 *
 * Register facts from TDK DS-000347 Rev 1.9; FIFO packet parsing follows the
 * packet layout in §6.1 (20-byte hires format) and is cross-checked against
 * the SlimeVR nRF ICM42688 driver.
 */
#include "imu42688.h"

#include <string.h>

#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "imu42688"

/* ------------------------------------------------------------------ */
/*  Register map (user bank 0)                                        */
/* ------------------------------------------------------------------ */
#define IMU_REG_DEVICE_CONFIG   0x11
#define IMU_REG_INT_CONFIG      0x14
#define IMU_REG_FIFO_CONFIG     0x16
#define IMU_REG_FIFO_COUNTH     0x2E
#define IMU_REG_FIFO_COUNTL     0x2F
#define IMU_REG_FIFO_DATA       0x30
#define IMU_REG_TEMP_DATA1      0x1D   /* temperature, 16-bit (datasheet §14.5) */
#define IMU_REG_INTF_CONFIG0    0x4C
#define IMU_REG_PWR_MGMT0       0x4E
#define IMU_REG_GYRO_CONFIG0    0x4F
#define IMU_REG_ACCEL_CONFIG0   0x50
#define IMU_REG_FIFO_CONFIG1    0x5F
#define IMU_REG_FIFO_CONFIG2    0x60
#define IMU_REG_INT_CONFIG1     0x64
#define IMU_REG_INT_SOURCE0     0x65
#define IMU_REG_WHO_AM_I        0x75
#define IMU_REG_BANK_SEL        0x76

#define IMU_WHO_AM_I_VALUE      0x47

/* INT_CONFIG (0x14): INT1 latched + push-pull, active low */
#define IMU_INT_CONFIG_VAL      0x06
/* INT_CONFIG1 (0x64): INT_ASYNC_RESET must be 0 for proper INT pin operation */
#define IMU_INT_CONFIG1_VAL     0x00
/* FIFO_CONFIG (0x16): stream-to-FIFO */
#define IMU_FIFO_CONFIG_STREAM  0x40
/* FIFO_CONFIG1 (0x5F): hires (20-byte) packets, no temp/timestamp */
#define IMU_FIFO_CFG1_HIRES     0x10
/* INT_SOURCE0 (0x65): FIFO threshold interrupt on INT1 */
#define IMU_INT_FIFO_THS        0x04
/* PWR_MGMT0 (0x4E): gyro LN + accel LN */
#define IMU_PWR_LN              0x0F
/* GYRO_CONFIG0/ACCEL_CONFIG0: FS=±2000dps / ±16g, ODR=2 kHz (code 5) */
#define IMU_ODR_2K              0x05
/* INTF_CONFIG0 (0x4C): FIFO_COUNT + FIFO_WM in records */
#define IMU_INTF0_RECORDS       0x44

static spi_device_handle_t s_dev = NULL;

/* ------------------------------------------------------------------ */
/*  Low-level helpers                                                 */
/* ------------------------------------------------------------------ */

static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    esp_err_t ret;
    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = NULL,
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
    };
    t.tx_data[0] = reg & 0x7F;      /* R/W bit = 0 */
    t.tx_data[1] = val;
    ret = spi_device_polling_transmit(s_dev, &t);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "write reg 0x%02X failed: %s", reg, esp_err_to_name(ret));
    }
    return ret;
}

static esp_err_t reg_read(uint8_t reg, uint8_t *val)
{
    esp_err_t ret;
    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = NULL,
        .rx_buffer = NULL,
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
    };
    t.tx_data[0] = reg | 0x80;      /* R/W bit = 1 */
    t.tx_data[1] = 0x00;
    ret = spi_device_polling_transmit(s_dev, &t);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "read reg 0x%02X failed: %s", reg, esp_err_to_name(ret));
        return ret;
    }
    *val = t.rx_data[1];
    return ESP_OK;
}

static esp_err_t burst_read(uint8_t reg, uint8_t *dst, size_t len)
{
    spi_transaction_t t = {
        .length = (len + 1) * 8,
        .addr = 0,
        .tx_buffer = NULL,
        .rx_buffer = dst,
        .flags = SPI_TRANS_USE_TXDATA,
    };
    t.tx_data[0] = reg | 0x80;      /* burst read */
    return spi_device_polling_transmit(s_dev, &t);
}

/* ------------------------------------------------------------------ */
/*  Public API                                                        */
/* ------------------------------------------------------------------ */

esp_err_t imu42688_init(void)
{
    esp_err_t ret;

    /* ---- SPI3 master, 24 MHz, mode 0, via GPIO matrix ---- */
    spi_bus_config_t bus = {
        .mosi_io_num = IMU_PIN_MOSI,
        .miso_io_num = IMU_PIN_MISO,
        .sclk_io_num = IMU_PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 2048 + 1,
    };
    ret = spi_bus_initialize(IMU_SPI_HOST, &bus, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(ret));
        return ret;
    }

    spi_device_interface_config_t dev = {
        .command_bits = 0,
        .address_bits = 0,
        .mode = 0,                  /* CPOL=0 CPHA=0 */
        .clock_speed_hz = 24 * 1000 * 1000,   /* IMU datasheet max */
        .spics_io_num = IMU_PIN_CS,
        .queue_size = 1,
    };
    ret = spi_bus_add_device(IMU_SPI_HOST, &dev, &s_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* ---- soft reset, then wait for boot ---- */
    reg_write(IMU_REG_DEVICE_CONFIG, 0x01);
    vTaskDelay(pdMS_TO_TICKS(50));

    /* ---- verify identity ---- */
    uint8_t who = 0;
    ret = reg_read(IMU_REG_WHO_AM_I, &who);
    if (ret != ESP_OK || who != IMU_WHO_AM_I_VALUE) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: 0x%02X (expected 0x%02X)",
                 who, IMU_WHO_AM_I_VALUE);
        return ESP_ERR_NOT_FOUND;
    }

    /* ---- configure ---- */
    reg_write(IMU_REG_BANK_SEL, 0x00);
    reg_write(IMU_REG_INT_CONFIG1, IMU_INT_CONFIG1_VAL);   /* INT_ASYNC_RESET=0 */
    reg_write(IMU_REG_INT_CONFIG, IMU_INT_CONFIG_VAL);     /* INT1 latched, PP, low */
    reg_write(IMU_REG_INTF_CONFIG0, IMU_INTF0_RECORDS);    /* FIFO counts in records */
    reg_write(IMU_REG_PWR_MGMT0, IMU_PWR_LN);              /* gyro+accel LN */
    reg_write(IMU_REG_GYRO_CONFIG0, IMU_ODR_2K);           /* ±2000 dps, 2 kHz */
    reg_write(IMU_REG_ACCEL_CONFIG0, IMU_ODR_2K);          /* ±16 g, 2 kHz */
    reg_write(IMU_REG_FIFO_CONFIG1, IMU_FIFO_CFG1_HIRES);  /* 20-byte packets */
    reg_write(IMU_REG_FIFO_CONFIG2, IMU_FIFO_WM_RECORDS);  /* watermark 16 rec */
    reg_write(IMU_REG_INT_SOURCE0, 0x00);                  /* clear default ints */
    reg_write(IMU_REG_INT_SOURCE0, IMU_INT_FIFO_THS);      /* FIFO_WM → INT1 */
    reg_write(IMU_REG_FIFO_CONFIG, IMU_FIFO_CONFIG_STREAM);/* start streaming */

    /* INT1 input (active low) */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << IMU_PIN_INT1,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ret = gpio_config(&io);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config(INT1) failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "ICM-42688-P ready: 2 kHz LN, hires FIFO (%d B/rec), INT1 watermark %d",
             IMU_FIFO_PACKET_SIZE, IMU_FIFO_WM_RECORDS);
    return ESP_OK;
}

esp_err_t imu42688_fifo_count(uint16_t *records)
{
    uint8_t buf[2];
    esp_err_t ret = burst_read(IMU_REG_FIFO_COUNTH, buf, 2);
    if (ret != ESP_OK) {
        return ret;
    }
    *records = (uint16_t)((buf[0] << 8) | buf[1]);
    return ESP_OK;
}

esp_err_t imu42688_read_temperature(float *out_celsius)
{
    uint8_t buf[2];
    esp_err_t ret = burst_read(IMU_REG_TEMP_DATA1, buf, 2);
    if (ret != ESP_OK) {
        return ret;
    }
    int16_t raw = (int16_t)((uint16_t)(buf[0] << 8) | buf[1]);
    *out_celsius = (float)raw / 132.48f + 25.0f;
    return ESP_OK;
}

esp_err_t imu42688_read_fifo(imu_raw_sample_t *out, size_t max, size_t *count)
{
    uint16_t records = 0;
    esp_err_t ret = imu42688_fifo_count(&records);
    if (ret != ESP_OK) {
        return ret;
    }
    *count = 0;
    if (records == 0) {
        return ESP_OK;
    }
    if (records > max) {
        records = (uint16_t)max;
    }

    static uint8_t fifo_buf[2048];  /* 2 KB FIFO max */
    size_t bytes = (size_t)records * IMU_FIFO_PACKET_SIZE;
    ret = burst_read(IMU_REG_FIFO_DATA, fifo_buf, bytes);
    if (ret != ESP_OK) {
        return ret;
    }

    size_t n = 0;
    for (uint16_t i = 0; i < records; i++) {
        const uint8_t *p = &fifo_buf[i * IMU_FIFO_PACKET_SIZE];
        imu_raw_sample_t *s = &out[n];

        /* Header: 0x80 = empty packet, 0x7F low bits = empty packet */
        if ((p[0] & 0x80) == 0x80 || (p[0] & 0x7F) == 0x7F) {
            continue;
        }

        /*
         * 20-byte hires packet (§6.1 Packet 4):
         *   [0] header, [1..6] accel 16 MSBs (BE), [7..12] gyro 16 MSBs (BE),
         *   [17..19] extension: accel low nibble (bits 7:4), gyro low nibble
         *   (bits 3:0) for X, Y, Z.
         * Assemble into sign-extended 20-bit values.
         */
        for (int ax = 0; ax < 3; ax++) {
            int32_t a = (int32_t)(((uint32_t)p[1 + ax * 2] << 24) |
                                  ((uint32_t)p[2 + ax * 2] << 16) |
                                  ((uint32_t)(p[17 + ax] & 0xF0) << 8));
            int32_t g = (int32_t)(((uint32_t)p[7 + ax * 2] << 24) |
                                  ((uint32_t)p[8 + ax * 2] << 16) |
                                  ((uint32_t)(p[17 + ax] & 0x0F) << 12));
            s->a[ax] = a >> 8;   /* sign-extended 20-bit */
            s->g[ax] = g >> 12;  /* sign-extended 20-bit */
        }
        n++;
    }
    *count = n;
    return ESP_OK;
}
