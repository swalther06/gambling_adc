#include "lidar07.h"
#include "cybsp.h"

typedef struct {
    XMC_USIC_CH_t   *channel;
    XMC_GPIO_PORT_t *tx_port;
    uint8_t          tx_pin;
    XMC_GPIO_MODE_t  tx_alt;
    XMC_GPIO_PORT_t *rx_port;
    uint8_t          rx_pin;
    uint8_t          rx_source;
} lidar07_config_t;

const lidar07_config_t lidar_cfg = {
                                        .channel   = LIDAR07_0_UART_HW,          /* or LIDAR07_0_UART_HW if you name the UART in the configurator */
                                        .tx_port   = LIDAR07_0_TX_PORT,      /* P3.8, alias "LIDAR07_0_TX" */
                                        .tx_pin    = LIDAR07_0_TX_PIN,
                                        .tx_alt    = P3_8_AF_U2C0_DOUT0,
                                        .rx_port   = LIDAR07_0_RX_PORT,      /* P3.7, alias "LIDAR07_0_RX" */
                                        .rx_pin    = LIDAR07_0_RX_PIN,
                                        .rx_source = USIC2_C0_DX0_P3_7,
                                    }
