#ifndef BUTTONS_H
#define BUTTONS_H

#include <stdbool.h>

// up = P5.0, middle = P5.2, down = P5.4 (active low)
typedef struct {
    bool up_pressed;
    bool middle_pressed;
    bool down_pressed;
    bool misdeal_pressed;
} buttons_t;

//input:    nothing
//modifies: remembers each button's last level (for edge detection)
//returns:  which buttons were pressed since the last call. A button reads true only
//          on the call where it goes from released to pressed, not while it's held.
//          Waits 20 ms to debounce when any button is down.
buttons_t buttons_read(void);

#endif
