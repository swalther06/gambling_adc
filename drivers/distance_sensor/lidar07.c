#include "lidar07.h"

#include "xmc_uart.h"
#include "xmc_common.h"

#define MAX_NUM_LIDAR07 3
#define LIDAR07_TXFIFO_OFFSET 16U
#define LIDAR07_FIFO_CH0_BASE 0U   // this value so that channel zero of the module owns
                                    // the first half of the 64 entries per module
#define LIDAR07_FIFO_CH1_BASE 32U   // this value so that channel one of the module owns
                                    // the second half of the 64 entries per module

struct lidar07_t {
    bool initialized;
    const lidar07_config_t *config;
};

static lidar07_t lidars[MAX_NUM_LIDAR07];
static uint8_t num_lidars = 0;

// UART config as specified in lidar07's datasheet
static const XMC_UART_CH_CONFIG_t lidar07_uart_config = {
    .baudrate     = 115200,
    .data_bits    = 8,
    .frame_length = 8,
    .stop_bits    = 1,
    .parity_mode  = XMC_USIC_CH_PARITY_MODE_NONE,
};

static bool is_ch1(const XMC_USIC_CH_t *ch) {
    return ch == XMC_USIC0_CH1 || ch == XMC_USIC1_CH1 || ch == XMC_USIC2_CH1;
}

static void lidar07_usic_init(const lidar07_config_t * const cfg) {
    XMC_UART_CH_Init(cfg->channel, &lidar07_uart_config);
    XMC_UART_CH_SetInputSource(cfg->channel, XMC_UART_CH_INPUT_RXD, cfg->rx_source);
    
    // enable fifos so driver is functional if future versions add interrupts
    // not strictly necessary without interrupts
    uint32_t fifo_base = is_ch1(cfg->channel) ? LIDAR07_FIFO_CH1_BASE : LIDAR07_FIFO_CH0_BASE;
    XMC_USIC_CH_RXFIFO_Configure(cfg->channel, fifo_base,  XMC_USIC_CH_FIFO_SIZE_16WORDS, 0);
    XMC_USIC_CH_TXFIFO_Configure(cfg->channel, fifo_base + LIDAR07_TXFIFO_OFFSET, XMC_USIC_CH_FIFO_SIZE_16WORDS, 0);

    XMC_UART_CH_Start(cfg->channel);

}

static void lidar07_rx_pin_init(const lidar07_config_t * const cfg) {
    const XMC_GPIO_CONFIG_t rx_pin_config = {
        .mode               = XMC_GPIO_MODE_INPUT_PULL_UP,
        .output_level       = XMC_GPIO_OUTPUT_LEVEL_HIGH, // meaningless
        .output_strength    = XMC_GPIO_OUTPUT_STRENGTH_MEDIUM, // meaningless
    };

    XMC_GPIO_Init(cfg->rx_port, cfg->rx_pin, &rx_pin_config);
}

static void lidar07_tx_pin_init(const lidar07_config_t * const cfg) {
    const XMC_GPIO_CONFIG_t tx_pin_config = {
        .mode               = (XMC_GPIO_MODE_t)(XMC_GPIO_MODE_OUTPUT_PUSH_PULL | cfg->tx_alt),
        .output_level       = XMC_GPIO_OUTPUT_LEVEL_HIGH,
        .output_strength    = XMC_GPIO_OUTPUT_STRENGTH_MEDIUM,
    };

    XMC_GPIO_Init(cfg->tx_port, cfg->tx_pin, &tx_pin_config);
}

// ordering matters to avoid a glitch
static void lidar07_hardware_init(const lidar07_config_t * const cfg) {
    lidar07_usic_init(cfg);

    lidar07_rx_pin_init(cfg);

    lidar07_tx_pin_init(cfg);
}

lidar07_err_t lidar07_init(const lidar07_config_t *cfg, lidar07_t **lidar) {
    if (num_lidars >= MAX_NUM_LIDAR07) {
        return LIDAR07_ERR_TOO_MANY_INSTANCES;
    }

    if (cfg == NULL || lidar == NULL) {
        return LIDAR07_ERR_NULL;
    }

    for (uint8_t i = 0; i < num_lidars; ++i) {
        if (lidars[i].config->channel == cfg->channel) {
            return LIDAR07_ERR_CHANNEL_USED_TWICE;
        }
    }

    lidar07_hardware_init(cfg);

    lidars[num_lidars].config = cfg;
    
    lidars[num_lidars].initialized = true;
    *lidar = &lidars[num_lidars];
    ++num_lidars;
    return LIDAR07_OK;
}

