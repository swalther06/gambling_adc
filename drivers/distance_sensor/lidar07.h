#ifndef LIDAR07_H
#define LIDAR07_H

#include "xmc_usic.h"
#include "xmc_gpio.h"

typedef enum {
    LIDAR07_OK,
    LIDAR07_CRC_FAIL,
    LIDAR07_OUT_OF_RANGE,
    LIDAR07_NOT_INIT,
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

typedef struct {
    bool initialized;
    const lidar07_config_t *config;
} lidar07_t;

#endif