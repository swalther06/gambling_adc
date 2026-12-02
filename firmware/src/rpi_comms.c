#include "rpi_comms.h"

bool read_rpi(rpi_inp_t* inp) {
    bool valid = false;

    while (!XMC_USIC_CH_RXFIFO_IsEmpty(RPI_UART_HW)) {
        volatile uint8_t data = (uint8_t)XMC_UART_CH_GetReceivedData(RPI_UART_HW);

        if ((data & SYNC_MASK) != SYNC) // invalid data sent
            continue;

        uint8_t move = (data >> 2) & 0x3;

        inp->player = (data >> 5) & 1;
        inp->skip = (data >> 4) & 1;
        inp->left = (move == RPI_MOVE_LEFT);
        inp->right = (move == RPI_MOVE_RIGHT);
        inp->center = (move == RPI_MOVE_CENTER);
        inp->speed = data & 0x3;
        valid = true;
    }

    return valid;
}

void write_rpi(rpi_out_t* out) {
    uint8_t dir_bit = (out->dir == DIRECTION_CW) ? 1 : 0;
    volatile uint8_t data = SYNC | (out->enable & 1) << 2 | dir_bit << 1 | (out->reset & 1);
    XMC_UART_CH_Transmit(RPI_UART_HW, data);
}