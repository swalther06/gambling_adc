#ifndef STEPPER
#define STEPPER

#include "xmc_gpio.h"
#include "direction.h"
#include <stdint.h>
#include <assert.h>


#define REVOLUTION_STEPS 200

//define ports/pins for dir, sleep, step pins 
typedef struct{
    XMC_GPIO_PORT_t *DIRPORT; 
    uint8_t DIRPIN; 
    XMC_GPIO_PORT_t *STEPPORT; 
    uint8_t STEPPIN; 
    XMC_GPIO_PORT_t *SLEEPPORT; 
    uint8_t SLEEPPIN; 

    direction_t direction;   // current DIR pin setting: DIRECTION_CW or DIRECTION_CCW
    int64_t position;

    // non-blocking motion state (stepper_run / stepper_update)
    direction_t run_dir;     // DIRECTION_STOP when not running
    uint32_t step_interval;  // CPU cycles between steps
    uint32_t last_step;      // cycle count when the last step was issued
} stepper;

//input: stepper details
//modifies: nothing 
//returns: stepper object by value
stepper stepper_factory(XMC_GPIO_PORT_t *const dirport, const uint8_t dirpin,
                                   XMC_GPIO_PORT_t *const stepport, const uint8_t steppin,
                                   XMC_GPIO_PORT_t *const sleepport, const uint8_t sleeppin);

//input: specific stepper struct pointer
//modifies: configures gpio for step, direction, and enable line. Configures I/O and intializes output. Resets position. 
//returns: nothing
void stepper_init(stepper *const uniqueStepper);

//input: specific stepper struct pointer
//modifies: sets direction to ccw
//returns: nothing
void stepper_set_dir_ccw(stepper *const uniqueStepper);

//input: specific stepper struct pointer
//modifies: sets direction to cw
//returns: nothing
void stepper_set_dir_cw(stepper *const uniqueStepper);

//input: specific stepper struct pointer
//modifies: Increments motor by one unit and updates position
//returns: nothing
void stepper_increment(stepper *const uniqueStepper);

//input: position to move to, specific stepper struct pointer
//modifies: moves stepper to desired position 
//returns: nothing
void stepper_reposition(int64_t wanted_pos, stepper *const uniqueStepper);

//input: direction: DIRECTION_CW or DIRECTION_CCW, specific stepper struct pointer
//modifies: moves stepper one revolution in desired direction
//returns: nothing
void stepper_revolution(direction_t direction, stepper *const uniqueStepper);


void stepper_rot_ccw(stepper *const uniqueStepper);


void stepper_rot_cw(stepper *const uniqueStepper);


int64_t stepper_get_pos(stepper *const uniqueStepper);


// Non-blocking motion. stepper_run/stepper_stop set what the motor should do;
// stepper_update issues the steps, so call it every main loop iteration.
// Don't call the blocking functions above (increment, reposition, revolution,
// rot_cw/ccw) while the stepper is running.

//input: specific stepper struct pointer, dir (DIRECTION_CW, DIRECTION_CCW, or DIRECTION_STOP), speed in steps per second
//modifies: sets the direction pin and the step rate used by stepper_update. Does not step by itself.
//returns: nothing
void stepper_run(stepper *const uniqueStepper, direction_t dir, uint32_t steps_per_sec);

//input: specific stepper struct pointer
//modifies: stops non-blocking motion
//returns: nothing
void stepper_stop(stepper *const uniqueStepper);

//input: specific stepper struct pointer
//modifies: if running and a step is due, pulses STEP once and updates position. Never blocks longer than one step pulse.
//returns: nothing
void stepper_update(stepper *const uniqueStepper);

#endif