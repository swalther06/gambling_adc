#ifndef DIRECTION_H
#define DIRECTION_H

// Rotation direction, shared by every module (stepper driver, FSM, Pi link).
// The values are signed so a step count can be updated with `position += dir`.
// On the UART link to the Pi, direction is a single bit: 1 = DIRECTION_CW, 0 = DIRECTION_CCW.
typedef enum {
    DIRECTION_CCW  = -1,
    DIRECTION_STOP =  0,
    DIRECTION_CW   =  1,
} direction_t;

#endif
