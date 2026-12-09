#ifndef STEPPER
#define STEPPER

#include <stdint.h>
#include "xmc_gpio.h"
#include "direction.h"


// Stepper driver module (opaque handle)
// Usage:
//   1. Create:  stepper *motor = stepper_factory(dirport, dirpin,
//                                                stepport, steppin,
//                                                sleepport, sleeppin,
//                                                total_steps, gear_ratio);
//   returns NULL if no slots are left or gear_ratio <= 0 or total_steps <= 0
//   2. Init:    stepper_init(motor);   //configures GPIO and wakes driver
//   3. Move:    stepper_reposition(motor, target, delay);   // or stepper_revolution / stepper_step
//
// Direction uses direction_t (direction.h) like the rest of the project:
//   DIRECTION_CW:  DIR pin low,  position counts up
//   DIRECTION_CCW: DIR pin high, position counts down
//   If the motor physically turns the wrong way, swap one coil's wires
//   (or the two DIR levels in stepper_set_dir) so CW really is clockwise.
//
// Wiring (driver pins):
//   DIR:   level sets rotation direction (see above)
//   STEP:  one step per rising edge (low -> high)
//   SLEEP: high = driver awake, coils energized; low = asleep, motor turns freely
//
// stepper is an opaque handle. its contents are private to stepper.c.
// Use the stepper_* functions to control it and read its state.
typedef struct stepper stepper;


//input:    GPIO port/pin for the driver's DIR, STEP, and SLEEP lines
//          number of steps in one revolution of stepper motor (total_steps cannot <= 0, if <=0 will return null pointer)
//          gear ratio where the ratio is ratio:1 (gear_ratio cannot <= 0, if <=0 will return null pointer)
//modifies: adds stepper object to internal array of steppers
//          position set to 0 and direction set to DIRECTION_CW by default.
//returns:  stepper object pointer or NULL if no slots remain
stepper *stepper_factory(XMC_GPIO_PORT_t *const dirport, const uint8_t dirpin,
                         XMC_GPIO_PORT_t *const stepport, const uint8_t steppin,
                         XMC_GPIO_PORT_t *const sleepport, const uint8_t sleeppin,
                         const uint16_t total_steps, const float gear_ratio);


//input: specific stepper struct pointer
//modifies: configures gpio for step, direction, and sleep line. Configures I/O and intializes output. Resets position. Enables the DWT cycle counter.
//returns: nothing
void stepper_init(stepper *const uniqueStepper);

void stepper_zero_position(stepper *const uniqueStepper);

//input:    specific stepper struct pointer
//modifies: nothing
//returns:  current DIR pin setting: DIRECTION_CW or DIRECTION_CCW
direction_t stepper_get_direction(const stepper *const uniqueStepper);

//input:    specific stepper struct pointer
//modifies: nothing
//returns:  current absolute position in steps, relative to where stepper_init was called
int64_t stepper_get_position_steps(const stepper *const uniqueStepper);

//input:    specific stepper struct pointer
//modifies: nothing
//returns:  current absolute position in degrees (gearbox adjusted), rounded to nearest integer, relative to where stepper_init was called
int64_t stepper_get_position_degrees(const stepper *const uniqueStepper);

//input:    specific stepper struct pointer
//modifies: nothing
//returns:  motor steps in one full revolution of the output (gearbox adjusted), rounded to nearest integer
int64_t stepper_get_revolution_steps(const stepper *const uniqueStepper);


//input: stepper pointer, absolute position to move to in degrees (gear box adjusted), increment delay in ms
//modifies: moves stepper to desired position (gear box adjusted) at desired increment delay, updates position and direction
//returns: nothing
//NOTE: the function does not return until move finishes i.e the processor is occupied during duration of movement
void stepper_reposition(stepper *const uniqueStepper, const int64_t wanted_pos, const uint32_t delay);

//input: stepper pointer, direction of spin (DIRECTION_CW, or anything else for CCW), stepper increment delay in ms
//modifies: moves stepper one revolution (gear box adjusted) in desired direction at desired increment delay, updates position and direction
//returns: nothing
//NOTE: the function does not return until move finishes i.e the processor is occupied during duration of movement
void stepper_revolution(stepper *const uniqueStepper, const direction_t dir, const uint32_t delay);

//input: stepper pointer, direction (DIRECTION_CW or DIRECTION_CCW; DIRECTION_STOP does nothing), delay after the step in ms
//modifies: moves stepper one step in desired direction, then waits delay ms; updates position and direction
//returns: nothing
//NOTE: blocks for delay ms
void stepper_step(stepper *const uniqueStepper, const direction_t dir, const uint32_t delay);
#endif
