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
    LIDAR07_ERR_OUT_OF_RANGE,
    LIDAR07_ERR_NOT_INIT,
    LIDAR07_ERR_TOO_MANY_INSTANCES,
    LIDAR07_ERR_NULL,
    LIDAR07_ERR_CHANNEL_USED_TWICE,    
    LIDAR07_ERR_BAD_HEADER,
    LIDAR07_ERR_BAD_CMD,
    LIDAR07_ERR_BAD_LENGTH,
    LIDAR07_ERR_CRC,
    LIDAR07_ERR_AMPLITUDE,
    LIDAR07_ERR_UART,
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

lidar07_err_t lidar07_init(const lidar07_config_t *cfg, lidar07_t **lidar);

lidar07_err_t lidar07_get_distance(lidar07_t *lidar, uint16_t *distance_mm);

#endif