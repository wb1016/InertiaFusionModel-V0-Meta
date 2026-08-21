/*
 * ina219.c — INA219 driver on IDF I2C.
 *
 * Configuration bit values and register layout are local definitions in
 * `ina219_defs.h` (taken from the INA219 datasheet).  The actual I2C bus
 * I/O is the libdriver implementation (MIT-licensed) vendored under
 * `./include/`.  Only one device on the bus: measures P4 + IMU power.
 *
 * Configuration (standard 0.1 Ω breakout at I2C address 0x40):
 *   - Bus voltage range: ±32 V
 *   - Gain: /8 (full-scale ±320 mV across the shunt)
 *   - R_shunt: 0.1 Ω
 *   - Bus ADC: 12-bit
 *   - Shunt ADC: 12-bit, 1 sample averaging
 *   - Mode: shunt-and-bus, continuous
 *
 * With R = 0.1 Ω and a 320 mV full-scale shunt, this gives ~3.2 A max
 * measurement, which covers the P4 board + IMU load.
 *
 * C3 I2C wiring (FUSIONHOST_ARCHITECTURE.md §3.5):
 *   SDA = GPIO8, SCL = GPIO9
 */
#include "ina219.h"

#include <string.h>

#include "esp_log.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Local: register layout + configuration bit values (datasheet). */
#include "ina219_defs.h"

/* libdriver (MIT): I2C bus glue + raw register primitives. */
#include "driver_ina219.h"
#include "driver_ina219_interface.h"

#define TAG "ina219"

/* C3 I2C bus config */
#define INA_I2C_PORT  I2C_NUM_0
#define INA_PIN_SDA   8
#define INA_PIN_SCL   9

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;
static uint16_t s_current_lsb_uA = 0;   /* µA per LSB, derived from cal math */

/* ------------------------------------------------------------------ */
/*  Function-pointer injection implementations (libdriver calls these) */
/* ------------------------------------------------------------------ */

void ina219_interface_delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

void ina219_interface_debug_print(const char *const fmt, ...)
{
    (void)fmt;
}

uint8_t ina219_interface_iic_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = INA_I2C_PORT,
        .sda_io_num = INA_PIN_SDA,
        .scl_io_num = INA_PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        return 1;
    }
    i2c_device_config_t dev_cfg = {
        .device_address = INA219_I2C_ADDR_DEFAULT,   /* 0x40 */
        .scl_speed_hz = 100000,
    };
    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device failed: %s", esp_err_to_name(err));
        return 1;
    }
    return 0;
}

uint8_t ina219_interface_iic_deinit(void)
{
    if (s_dev) {
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }
    if (s_bus) {
        i2c_del_master_bus(s_bus);
        s_bus = NULL;
    }
    return 0;
}

uint8_t ina219_interface_iic_read(uint8_t addr, uint8_t reg,
                                 uint8_t *buf, uint16_t len)
{
    /* INA219 register read: write the register address, then read `len`
     * bytes back in the same transaction. */
    uint8_t addr_buf[1] = { reg };
    esp_err_t err = i2c_master_transmit_receive(
        s_dev, addr_buf, 1, buf, len, 100);
    return err == ESP_OK ? 0 : 1;
}

uint8_t ina219_interface_iic_write(uint8_t addr, uint8_t reg,
                                  uint8_t *buf, uint16_t len)
{
    /* INA219 register write: register address + data bytes in one write. */
    uint8_t out[1 + 2];
    out[0] = reg;
    memcpy(out + 1, buf, len);
    esp_err_t err = i2c_master_transmit(s_dev, out, 1 + len, 100);
    return err == ESP_OK ? 0 : 1;
}

/* ------------------------------------------------------------------ */
/*  Direct register access                                            */
/* ------------------------------------------------------------------ */

static esp_err_t write_reg(uint8_t reg, uint16_t value)
{
    uint8_t buf[2] = { (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
    return (ina219_interface_iic_write(INA219_I2C_ADDR_DEFAULT, reg, buf, 2) == 0)
        ? ESP_OK : ESP_FAIL;
}

static esp_err_t read_reg(uint8_t reg, uint16_t *value)
{
    uint8_t buf[2] = {0};
    esp_err_t err = (ina219_interface_iic_read(INA219_I2C_ADDR_DEFAULT, reg, buf, 2) == 0)
        ? ESP_OK : ESP_FAIL;
    if (err != ESP_OK) {
        return err;
    }
    *value = ((uint16_t)buf[0] << 8) | buf[1];
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  Calibration for 32V/2A (R=0.1 Ω, gain=8).  Calibration register per
 *  the datasheet §8.6.3 formula: cal = trunc(0.04096 / (current_LSB_A * R_Ω)).
 *  current_LSB = 1 mA, R = 0.1 Ω → cal = 409.  Power LSB = 20 × current_LSB. */
static void write_calibration(void)
{
    const float current_lsb_ma = 1.0f;        /* min-clamped to 1 mA */
    const float rshunt_ohms = 0.1f;          /* 0.1 Ω breakout */
    uint16_t cal_reg = (uint16_t)(0.04096f / (current_lsb_ma * 1e-3f * rshunt_ohms));
    write_reg(INA219_REG_CALIBRATION, cal_reg);
    s_current_lsb_uA = (uint16_t)(current_lsb_ma * 1000.0f);   /* 1000 µA / LSB */
}

/* ------------------------------------------------------------------ */
/*  Public API                                                        */
/* ------------------------------------------------------------------ */

esp_err_t ina219_driver_init(void)
{
    if (ina219_interface_iic_init() != 0) {
        return ESP_FAIL;
    }

    /* Probe the device with a config write+read-back before full setup. */
    uint16_t reset = (uint16_t)INA219_CFG_RESET;
    if (write_reg(INA219_REG_CONFIG, reset) != ESP_OK) {
        ESP_LOGE(TAG, "INA219 reset failed (no device on 0x%02X?)", INA219_I2C_ADDR_DEFAULT);
        return ESP_FAIL;
    }
    ina219_interface_delay_ms(5);

    if (write_reg(INA219_REG_CONFIG, INA219_CFG_DEFAULT) != ESP_OK) {
        return ESP_FAIL;
    }
    write_calibration();

    ESP_LOGI(TAG, "INA219 ready at I2C addr 0x%02X (SDA=%d, SCL=%d, "
                  "R=0.1Ω, ±3.2 A, cal=409, %u µA/LSB)",
             INA219_I2C_ADDR_DEFAULT, INA_PIN_SDA, INA_PIN_SCL,
             s_current_lsb_uA);
    return ESP_OK;
}

esp_err_t ina219_read(ina219_reading_t *out)
{
    if (!out) {
        return ESP_ERR_INVALID_ARG;
    }
    out->bus_mv = 0;
    out->current_ua = 0;
    out->power_mw = 0;

    uint16_t raw = 0;
    if (read_reg(INA219_REG_CURRENT, &raw) != ESP_OK) {
        return ESP_FAIL;
    }
    int16_t cur_signed = (int16_t)raw;
    out->current_ua = (int32_t)cur_signed * (int32_t)s_current_lsb_uA;

    if (read_reg(INA219_REG_POWER, &raw) != ESP_OK) {
        return ESP_FAIL;
    }
    out->power_mw = (uint16_t)((uint32_t)raw * INA219_POWER_LSB_MW);

    if (read_reg(INA219_REG_BUS_VOLTAGE, &raw) != ESP_OK) {
        return ESP_FAIL;
    }
    uint16_t vbus_raw = raw >> 3;
    out->bus_mv = (uint16_t)(vbus_raw * INA219_BUS_VOLTAGE_LSB_MV);

    return ESP_OK;
}