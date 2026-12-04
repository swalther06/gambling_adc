#include "cybsp.h"
#include "xmc_gpio.h"
#include "xmc_common.h"

#include "buttons.h"

buttons_t buttons_read(void){
    static bool prev_up = false;
    static bool prev_mid = false;
    static bool prev_down = false;
    static bool prev_misdeal = false;

    /* Active-low check: 0 means the button is physically pressed */
    bool raw_up   = (XMC_GPIO_GetInput(P5_0) == 0);
    bool raw_mid  = (XMC_GPIO_GetInput(P5_2) == 0);
    bool raw_down = (XMC_GPIO_GetInput(P5_4) == 0);
    bool raw_misdeal = (XMC_GPIO_GetInput(P5_6) == 0);

    /* Debounce when any button is pressed */
    if (raw_up || raw_mid || raw_down || raw_misdeal) {
        XMC_Delay(20);
        raw_up   = (XMC_GPIO_GetInput(P5_0) == 0);
        raw_mid  = (XMC_GPIO_GetInput(P5_2) == 0);
        raw_down = (XMC_GPIO_GetInput(P5_4) == 0);
        raw_misdeal = (XMC_GPIO_GetInput(P5_6) == 0);
    }

    buttons_t b;
    /* Edge detection: true ONLY on the initial transition from released to pressed */
    b.up_pressed     = (raw_up && !prev_up);
    b.middle_pressed = (raw_mid && !prev_mid);
    b.down_pressed   = (raw_down && !prev_down);
    b.misdeal_pressed   = (raw_misdeal && !prev_misdeal);

    /* Save states for the next call */
    prev_up   = raw_up;
    prev_mid  = raw_mid;
    prev_down = raw_down;
    prev_misdeal = raw_misdeal;

    return b;
}
