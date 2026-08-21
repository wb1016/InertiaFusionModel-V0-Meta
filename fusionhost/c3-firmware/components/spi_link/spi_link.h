/*
 * spi_link.h — SPI slave link to the ESP32-P4 (C3 side).
 *
 * Full-duplex 64-byte transactions: the P4 master writes a payload of one of
 * several types and the C3 simultaneously returns its status frame.
 */
#ifndef C3_SPI_LINK_H
#define C3_SPI_LINK_H

#include "esp_err.h"
#include "fusion_link_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* C3 default FSPI (SPI2) pins */
#define SPI_LINK_PIN_SCLK   6
#define SPI_LINK_PIN_MOSI   7
#define SPI_LINK_PIN_MISO   2
#define SPI_LINK_PIN_CS     10

/* Callback invoked with every validated fusion frame (from the SPI task). */
typedef void (*spi_link_frame_cb_t)(const fl_fusion_payload_t *fp);

/* Initialize the SPI slave and spawn the transaction task. */
esp_err_t spi_link_init(spi_link_frame_cb_t cb);

/* Queue a control payload to be piggybacked on the next status frame so
 * the P4 reads it. `marker` is copied (max 36 chars + NUL). */
void spi_link_post_control(uint16_t cmd, const char *marker);

#ifdef __cplusplus
}
#endif

#endif /* C3_SPI_LINK_H */
