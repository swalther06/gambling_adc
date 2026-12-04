#ifndef RPI_COMMS_H
#define RPI_COMMS_H

#include "xmc_uart.h"
#include "cycfg_peripherals.h"
#include "direction.h"

// every byte, both directions, starts with sync 10 in bits [7:6]
//   XMC -> Pi byte: [7:6] sync 10 | [5:3] unused | [2] enable | [1] dir (1 = cw, 0 = ccw) | [0] reset
//   Pi -> XMC byte: [7:6] sync 10 | [5] player | [4] skip | [3:2] move | [1:0] speed
#define SYNC      (uint8_t)(0b10 << 6)
#define SYNC_MASK (uint8_t)0xC0

// values of the 2-bit move field
#define RPI_MOVE_NONE   0U // no target: keep scanning
#define RPI_MOVE_LEFT   1U
#define RPI_MOVE_RIGHT  2U
#define RPI_MOVE_CENTER 3U // target centered: hold

// values of the 2-bit speed field (turn speed toward a face)
#define RPI_SPEED_SLOW  0U
#define RPI_SPEED_FAST  1U

typedef struct {
    uint8_t left;
    uint8_t right;
    uint8_t center;
    uint8_t speed;  // RPI_SPEED_SLOW or RPI_SPEED_FAST, meaningful when left or right is set
    uint8_t player;
    uint8_t skip;
} rpi_inp_t;


typedef struct {
    uint8_t enable;   // 1 = scan running, Pi camera on; 0 = Pi in low power, camera off
    uint8_t reset;    // 1 = Pi holds in IDLE (between people, or no scan running)
    direction_t dir;  // scan direction: DIRECTION_CW or DIRECTION_CCW
} rpi_out_t;

bool read_rpi(rpi_inp_t* inp);

void write_rpi(rpi_out_t* out);


#endif