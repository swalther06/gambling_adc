#include "lidar07.h"

#include "xmc_uart.h"
#include "xmc_common.h"

#define MAX_NUM_LIDAR07 3
#define LIDAR07_TXFIFO_OFFSET 16U
#define LIDAR07_FIFO_CH0_BASE 0U   // this value so that channel zero of the module owns
                                    // the first half of the 64 entries per module
#define LIDAR07_FIFO_CH1_BASE 32U   // this value so that channel one of the module owns
                                    // the second half of the 64 entries per module

#define LIDAR07_TIMEOUT_US           100000
#define LIDAR07_SELF_TEST_TRIES      3

#define LIDAR07_CMD_START_STOP       0xE0
#define LIDAR07_CMD_READ_VERSION     0x43
#define LIDAR07_START_MEASUREMENT    1U

#define LIDAR07_HOST_HEADER              0xF5
#define LIDAR07_TRANSMIT_LENGTH_BYTES    10
#define LIDAR07_DATA_OFFSET              2
#define LIDAR07_CRC_CHECK_RANGE          6

#define LIDAR07_RESP_HEADER          0xFA
#define LIDAR07_RESP_CMD_OFFSET      1
#define LIDAR07_RESP_LEN_OFFSET      2
#define LIDAR07_RESP_DATA_OFFSET     4

#define LIDAR07_RECEIVE_LENGTH_BYTES 24
#define LIDAR07_RESP_DATA_LEN        16
#define LIDAR07_RESP_DIST_OFFSET     4
#define LIDAR07_RESP_AMP_OFFSET      8

#define LIDAR07_VERSION_RESP_BYTES   12   // 4 header + 4 data + 4 CRC
#define LIDAR07_VERSION_DATA_LEN     4

#define LIDAR07_MIN_DIST_MM          200
#define LIDAR07_MAX_DIST_MM          12000
#define LIDAR07_MIN_AMPLITUDE        3400
#define LIDAR07_MAX_AMPLITUDE        7000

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

static bool is_ch1(const XMC_USIC_CH_t *ch);
static void lidar07_usic_init(const lidar07_config_t * const cfg);
static void lidar07_rx_pin_init(const lidar07_config_t * const cfg);
static void lidar07_tx_pin_init(const lidar07_config_t * const cfg);
static void lidar07_hardware_init(const lidar07_config_t * const cfg);
static lidar07_err_t lidar07_self_test(lidar07_t *lidar);

static lidar07_err_t lidar07_transaction(lidar07_t *lidar, uint8_t cmd, uint32_t data,
                                         uint8_t *resp, uint32_t resp_len);
static void lidar07_send_command(lidar07_t *lidar, uint8_t cmd, uint32_t data);
static lidar07_err_t lidar07_check_frame(const uint8_t * const resp, uint8_t expected_cmd, uint16_t expected_data_len);
static lidar07_err_t lidar07_validate_response(const uint8_t * const resp);

static uint32_t compute_CRC32(const uint8_t * const message, uint32_t num_bytes);
static void u32_to_array_of_bytes(uint32_t value, uint8_t *out);
static uint16_t bytes_to_u16(const uint8_t * const b);
static uint32_t bytes_to_u32(const uint8_t * const b);

static void uart_send_byte(XMC_USIC_CH_t * ch, uint8_t byte);
static void uart_send_bytes(XMC_USIC_CH_t * ch, const uint8_t * const bytes, uint32_t num_bytes);
static uart_err_t uart_read_byte(XMC_USIC_CH_t * ch, uint8_t *read_into, uint32_t *waited_us, uint32_t timeout_us);
static uart_err_t uart_read_bytes(XMC_USIC_CH_t * ch, uint8_t *read_into, uint32_t num_bytes, uint32_t timeout_us);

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

    lidars[num_lidars].config = cfg;   // self test needs the config

    lidar07_err_t status = lidar07_self_test(&lidars[num_lidars]);
    if (status != LIDAR07_OK) {
        return status;                 // slot not claimed, so init can be retried
    }

    lidars[num_lidars].initialized = true;
    *lidar = &lidars[num_lidars];
    ++num_lidars;
    return LIDAR07_OK;
}

lidar07_err_t lidar07_get_distance(lidar07_t *lidar, uint16_t *distance_mm) {
    if (lidar == NULL || distance_mm == NULL) {
        return LIDAR07_ERR_NULL;
    }
    if (!lidar->initialized) {
        return LIDAR07_ERR_NOT_INIT;
    }

    uint8_t response[LIDAR07_RECEIVE_LENGTH_BYTES];

    lidar07_err_t status = lidar07_transaction(lidar, LIDAR07_CMD_START_STOP, LIDAR07_START_MEASUREMENT,
                                               response, LIDAR07_RECEIVE_LENGTH_BYTES);
    if (status == LIDAR07_OK) {
        status = lidar07_validate_response(response);
    }

    if (status == LIDAR07_OK) {
        *distance_mm = bytes_to_u16(response + LIDAR07_RESP_DIST_OFFSET);
    }

    return status;
}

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

// asks for the firmware version; any valid reply proves wiring, pins, baud, and CRC
static lidar07_err_t lidar07_self_test(lidar07_t *lidar) {
    uint8_t response[LIDAR07_VERSION_RESP_BYTES];
    lidar07_err_t status = LIDAR07_ERR_UART;

    for (uint8_t attempt = 0; attempt < LIDAR07_SELF_TEST_TRIES; ++attempt) {
        status = lidar07_transaction(lidar, LIDAR07_CMD_READ_VERSION, 0, response, LIDAR07_VERSION_RESP_BYTES);
        if (status == LIDAR07_OK) {
            status = lidar07_check_frame(response, LIDAR07_CMD_READ_VERSION, LIDAR07_VERSION_DATA_LEN);
        }
        if (status == LIDAR07_OK) {
            break;
        }
    }
    return status;
}

// flushes stale bytes, sends one command, and reads a reply of resp_len bytes
static lidar07_err_t lidar07_transaction(lidar07_t *lidar, uint8_t cmd, uint32_t data,
                                         uint8_t *resp, uint32_t resp_len) {
    XMC_USIC_CH_RXFIFO_Flush(lidar->config->channel);
    lidar07_send_command(lidar, cmd, data);

    if (uart_read_bytes(lidar->config->channel, resp, resp_len, LIDAR07_TIMEOUT_US) != UART_OK) {
        return LIDAR07_ERR_UART;
    }
    return LIDAR07_OK;
}

static void lidar07_send_command(lidar07_t *lidar, uint8_t cmd, uint32_t data) {
    uint8_t send_arr[LIDAR07_TRANSMIT_LENGTH_BYTES];

    send_arr[0] = LIDAR07_HOST_HEADER;
    send_arr[1] = cmd;
    u32_to_array_of_bytes(data, send_arr + LIDAR07_DATA_OFFSET);

    uint32_t crc_val = compute_CRC32(send_arr, LIDAR07_CRC_CHECK_RANGE);
    u32_to_array_of_bytes(crc_val, send_arr + LIDAR07_CRC_CHECK_RANGE);

    uart_send_bytes(lidar->config->channel, send_arr, LIDAR07_TRANSMIT_LENGTH_BYTES);
}

// checks header, echoed CMD, data length, and CRC for any reply
static lidar07_err_t lidar07_check_frame(const uint8_t * const resp, uint8_t expected_cmd, uint16_t expected_data_len) {
    uint32_t crc_offset = LIDAR07_RESP_DATA_OFFSET + expected_data_len;

    if (resp[0] != LIDAR07_RESP_HEADER) {
        return LIDAR07_ERR_BAD_HEADER;
    }
    if (resp[LIDAR07_RESP_CMD_OFFSET] != expected_cmd) {
        return LIDAR07_ERR_BAD_CMD;
    }
    if (bytes_to_u16(resp + LIDAR07_RESP_LEN_OFFSET) != expected_data_len) {
        return LIDAR07_ERR_BAD_LENGTH;
    }
    if (compute_CRC32(resp, crc_offset) != bytes_to_u32(resp + crc_offset)) {
        return LIDAR07_ERR_CRC;
    }
    return LIDAR07_OK;
}

static lidar07_err_t lidar07_validate_response(const uint8_t * const resp) {
    lidar07_err_t status = lidar07_check_frame(resp, LIDAR07_CMD_START_STOP, LIDAR07_RESP_DATA_LEN);
    if (status != LIDAR07_OK) {
        return status;
    }

    uint16_t distance_mm = bytes_to_u16(resp + LIDAR07_RESP_DIST_OFFSET);
    if (distance_mm < LIDAR07_MIN_DIST_MM || distance_mm > LIDAR07_MAX_DIST_MM) {
        return LIDAR07_ERR_OUT_OF_RANGE;
    }

    uint16_t amplitude = bytes_to_u16(resp + LIDAR07_RESP_AMP_OFFSET);
    if (amplitude < LIDAR07_MIN_AMPLITUDE || amplitude > LIDAR07_MAX_AMPLITUDE) {
        return LIDAR07_ERR_AMPLITUDE;
    }

    return LIDAR07_OK;
}

// gives the expected CRC number given a message
static uint32_t compute_CRC32(const uint8_t * const message, uint32_t num_bytes) {
    bool is_top_bit_one;

    uint32_t remainder = 0xFFFFFFFF;
    const uint32_t TOP_BIT_MASK = 0x80000000;
    const uint32_t polynomial = 0x04C11DB7;
    
    for (uint32_t i = 0; i < num_bytes; ++i) {
        remainder ^= (((uint32_t)message[i]) << 24);
        for (uint8_t j = 0; j < 8; ++j) {
            is_top_bit_one = ((remainder & TOP_BIT_MASK) != 0);
            remainder = remainder << 1;
            if (is_top_bit_one) {
                remainder ^= polynomial;
            }
        }
    }

    return remainder;
}

static void u32_to_array_of_bytes(uint32_t value, uint8_t *out) {
    out[0] = (uint8_t)(value);
    out[1] = (uint8_t)(value >> 8);
    out[2] = (uint8_t)(value >> 16);
    out[3] = (uint8_t)(value >> 24);
}

static uint16_t bytes_to_u16(const uint8_t * const b) {
    return (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

static uint32_t bytes_to_u32(const uint8_t * const b) {
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

// uart send byte
static void uart_send_byte(XMC_USIC_CH_t * ch, uint8_t byte) {
    while(XMC_USIC_CH_TXFIFO_IsFull(ch)){}
    XMC_UART_CH_Transmit(ch, byte);
}

// uart send bytes
// bytes sent from index 0 to num - 1
static void uart_send_bytes(XMC_USIC_CH_t * ch, const uint8_t * const bytes, uint32_t num_bytes) {
    for (uint32_t i = 0; i < num_bytes; ++i) {
        uart_send_byte(ch, bytes[i]);
    }
}

static uart_err_t uart_read_byte(XMC_USIC_CH_t * ch, uint8_t *read_into, uint32_t *waited_us, uint32_t timeout_us) {
    const uint32_t delay = 5;
    while (XMC_USIC_CH_RXFIFO_IsEmpty(ch)) {
        if (*waited_us >= timeout_us) {
            return UART_ERR_TIMEOUT;
        }
        XMC_DelayUs(delay);
        *waited_us += delay;
    }

    read_into[0] = (uint8_t)XMC_UART_CH_GetReceivedData(ch);
    return UART_OK;
}

static uart_err_t uart_read_bytes(XMC_USIC_CH_t * ch, uint8_t *read_into, uint32_t num_bytes, uint32_t timeout_us) {
    uart_err_t status;
    uint32_t waited_us = 0;
    
    for (uint32_t i = 0; i < num_bytes; ++i) {
        status = uart_read_byte(ch, read_into + i, &waited_us, timeout_us);
        if (status != UART_OK) {
            return status;
        }
    }

    return UART_OK;
}
