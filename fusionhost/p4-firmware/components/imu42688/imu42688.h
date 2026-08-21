/*
 * imu42688.h — ICM-42688-P driver (SPI, FIFO mode) for ESP32-P4.
 *
 * Reference: TDK DS-000347 Rev 1.9; FIFO packet layout cross-checked against
 * the SlimeVR nRF ICM42688 driver (Tlera Corp / SlimeVR, MIT/attribution).
 */
#ifndef IMU42688_H
#define IMU42688_H

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/spi_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Pin mapping (FUSIONHOST_ARCHITECTURE.md §3.3): P4 left header → IMU */
#define IMU_SPI_HOST    SPI3_HOST
#define IMU_PIN_SCLK    16
#define IMU_PIN_MOSI    17
#define IMU_PIN_MISO    18
#define IMU_PIN_CS      19
#define IMU_PIN_INT1    20

/* ODR: 2 kHz gyro + accel, low-noise mode */
#define IMU_ODR_HZ      2000

/* Hires FIFO packet: 20 bytes (accel 20-bit + gyro 20-bit, ±16 g / ±2000 dps) */
#define IMU_FIFO_PACKET_SIZE  20
#define IMU_FIFO_WM_RECORDS   16   /* INT1 watermark: 16 records (~8 ms) */

/* Conversion of 20-bit signed raw values */
#define IMU_ACCEL_LSB_G      (16.0f / 524288.0f)    /* 16.0f / 2^19 */
#define IMU_GYRO_LSB_DPS     (2000.0f / 524288.0f)  /* 2000.0f / 2^19 */

/* One FIFO record, raw 20-bit signed values */
typedef struct {
    int32_t a[3];       /* accel, raw 20-bit */
    int32_t g[3];       /* gyro, raw 20-bit */
} imu_raw_sample_t;

/**
 * Initialize SPI3 master + IMU (2 kHz LN, hires FIFO stream, INT1 watermark).
 */
esp_err_t imu42688_init(void);

/**
 * Drain the FIFO into `out` (at most `max` records).
 * Returns the number of records in `*count`. Non-blocking.
 */
esp_err_t imu42688_read_fifo(imu_raw_sample_t *out, size_t max, size_t *count);

/* Read back the FIFO record counter (diagnostics). */
esp_err_t imu42688_fifo_count(uint16_t *records);

/* Read the current die temperature (°C). Reads TEMP_DATA[15:0] directly; the
 * result is in °C with a typical resolution of 0.01 °C (datasheet §14.5). */
esp_err_t imu42688_read_temperature(float *out_celsius);

#ifdef __cplusplus
}
#endif

#endif /* IMU42688_H */
