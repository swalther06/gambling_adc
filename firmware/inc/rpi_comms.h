#ifndef RPI_COMMS_H
#define RPI_COMMS_H

#include "xmc_uart.h"
#include "cycfg_peripherals.h"
#include "direction.h"

// XMC -> Pi byte: [7:5] sync 101 | [4:2] unused | [1] dir (1 = cw, 0 = ccw) | [0] reset
#define SYNC (uint8_t)(0b101 << 5)

// Pi -> XMC byte: [7:6] sync 10 | [5] player | [4] skip | [3:2] move | [1:0] speed
#define RPI_IN_SYNC      (uint8_t)(0b10 << 6)
#define RPI_IN_SYNC_MASK (uint8_t)0xC0

// values of the 2-bit move field
#define RPI_MOVE_NONE   0U // no target: keep scanning
#define RPI_MOVE_LEFT   1U
#define RPI_MOVE_RIGHT  2U
#define RPI_MOVE_CENTER 3U // target centered: hold

typedef struct {
    uint8_t left;
    uint8_t right;
    uint8_t center;
    uint8_t speed;  // 0 (slowest) to 3 (fastest), meaningful when left or right is set
    uint8_t player;
    uint8_t skip;
} rpi_inp_t;


typedef struct {
    uint8_t reset;
    direction_t dir;  // scan direction: DIRECTION_CW or DIRECTION_CCW
} rpi_out_t;

bool read_rpi(rpi_inp_t* inp);

void write_rpi(rpi_out_t* out);


#endif