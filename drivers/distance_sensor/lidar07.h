#ifndef LIDAR07_H
#define LIDAR07_H

#include "xmc_usic.h"
#include "xmc_gpio.h"

typedef struct lidar07_t lidar07_t;

typedef enum {
    UART_OK,
    UART_ERR_TIMEOUT,
} uart_err_t;

typedef enum {
    LIDAR07_OK,
    LIDAR07_ERR_CRC_FAIL,
    LIDAR07_ERR_OUT_OF_RANGE,        // no target between 0.2 m and 12 m (nobody there, or too close)
    LIDAR07_ERR_NOT_INIT,            // handle was not produced by a successful lidar07_init
    LIDAR07_ERR_TOO_MANY_INSTANCES,  // all instance slots are already in use
    LIDAR07_ERR_NULL,                // a required pointer argument was NULL
    LIDAR07_ERR_CHANNEL_USED_TWICE,  // another sensor already owns this USIC channel
    LIDAR07_ERR_BAD_HEADER,          // reply did not start with 0xFA (wiring, baud, or stale bytes)
    LIDAR07_ERR_BAD_CMD,             // reply was for a different command
    LIDAR07_ERR_BAD_LENGTH,          // reply had an unexpected data length
    LIDAR07_ERR_CRC,                 // reply was corrupted in transit; retrying is safe
    LIDAR07_ERR_AMPLITUDE,           // signal too weak or too strong to trust (dark target, bright light)
    LIDAR07_ERR_UART,                // no complete reply before the timeout (power, wiring, pins)
} lidar07_err_t;

typedef struct {
    XMC_USIC_CH_t   *channel;
    XMC_GPIO_PORT_t *tx_port;
    uint8_t          tx_pin;
    XMC_GPIO_MODE_t  tx_alt;
    XMC_GPIO_PORT_t *rx_port;
    uint8_t          rx_pin;
    uint8_t          rx_source;
} lidar07_config_t;

/*
 * REQUIRES: cfg and lidar are non-NULL. cfg's channel, pins, tx_alt, and rx_source
 *           match the board's wiring, and *cfg stays valid for the whole program
 *           (the driver keeps the pointer). The sensor is powered.
 * MODIFIES: cfg's USIC channel (UART 115200 8N1, half of its module's FIFO buffer),
 *           cfg's TX and RX pins, one internal instance slot, *lidar.
 * EFFECTS:  Checks that a slot is free, the pointers are non-NULL, and no other sensor
 *           uses cfg's channel. Then configures the hardware and asks the sensor for its
 *           firmware version (up to 3 tries, 100 ms each) to confirm it responds.
 *           On success, sets *lidar to the new handle and returns LIDAR07_OK.
 *           On failure, returns the error and leaves *lidar unchanged with no slot
 *           claimed, so init may be retried. A UART or frame error means the hardware
 *           was configured but the sensor did not answer correctly.
 */
lidar07_err_t lidar07_init(const lidar07_config_t *cfg, lidar07_t **lidar);

/*
 * REQUIRES: lidar came from a successful lidar07_init.
 * MODIFIES: *distance_mm (on success only), the channel's RX FIFO (flushed first).
 * EFFECTS:  Triggers one measurement and blocks until the full reply arrives or
 *           100 ms pass. On success, writes the distance in mm (200 to 12000) and
 *           returns LIDAR07_OK. Otherwise returns the error and leaves *distance_mm
 *           unchanged: OUT_OF_RANGE and AMPLITUDE mean no trustworthy target,
 *           and UART or frame errors mean a communication fault.
 */
lidar07_err_t lidar07_get_distance(lidar07_t *lidar, uint16_t *distance_mm);

#endif
