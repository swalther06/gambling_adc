#include "stepper.h"
#include "xmc_common.h"
#include "xmc_gpio.h"
#include <stdint.h>

// STEP pulse width; must be at least the driver's minimum (A4988: 1 us, DRV8825: 1.9 us)
#define STEP_PULSE_US 5U

//stepper struct
//defines GPIO pins for DIRECTION, STEP, SLEEP pins on driver and stepper total steps and gear ratio
//maintains last set direction and  global position of stepper in steps (not in degrees)
struct stepper{
    XMC_GPIO_PORT_t *dirport;
    uint8_t dirpin;
    XMC_GPIO_PORT_t *stepport;
    uint8_t steppin;
    XMC_GPIO_PORT_t *sleepport;
    uint8_t sleeppin;

    uint16_t total_steps;
    float gear_ratio;

    direction_t direction;   // current DIR pin setting: DIRECTION_CW or DIRECTION_CCW
    int64_t position;

    // non-blocking motion state (stepper_run / stepper_update)
    direction_t run_dir;     // DIRECTION_STOP when not running
    uint32_t step_interval;  // CPU cycles between steps
    uint32_t last_step;      // cycle count when the last step was issued
};

enum{STEPPERS_CAPACITY = 5}; //global arrays size determined at build time thus must be compile time constant instead of varaible
static stepper steppers[STEPPERS_CAPACITY]; //array to hold stepper object created by factory fcn
static uint8_t steppers_count = 0; //count tracker

//factory function to create stepper object and return by pointer
//position set to 0 and direction set to DIRECTION_CW by default
stepper *stepper_factory(XMC_GPIO_PORT_t *const dirport, const uint8_t dirpin,
                         XMC_GPIO_PORT_t *const stepport, const uint8_t steppin,
                         XMC_GPIO_PORT_t *const sleepport, const uint8_t sleeppin,
                         const uint16_t total_steps, const float gear_ratio){

    if(gear_ratio <= 0){return NULL;}
    if(total_steps <= 0){return NULL;}
    if (steppers_count >= STEPPERS_CAPACITY){return NULL;} //return NULL if steppers array is full

    stepper instance = {.dirport = dirport, .dirpin = dirpin,
                        .stepport = stepport, .steppin = steppin,
                        .sleepport = sleepport, .sleeppin = sleeppin,
                        .total_steps = total_steps, .gear_ratio = gear_ratio,
                        .direction = DIRECTION_CW, .position = 0,
                        .run_dir = DIRECTION_STOP}; // remaining fields start at 0

    steppers[steppers_count++] = instance; //copy the local copy into steppers
    return &steppers[steppers_count-1]; //return address of non-local copy 
}


//config struct set to medium strength, push/pull, output 0
static const XMC_GPIO_CONFIG_t stpr_gpio_config_low = {XMC_GPIO_MODE_OUTPUT_PUSH_PULL, XMC_GPIO_OUTPUT_LEVEL_LOW,XMC_GPIO_OUTPUT_STRENGTH_MEDIUM};
//config struct set to medium strength, push/pull, output 1
static const XMC_GPIO_CONFIG_t stpr_gpio_config_high = {XMC_GPIO_MODE_OUTPUT_PUSH_PULL, XMC_GPIO_OUTPUT_LEVEL_HIGH,XMC_GPIO_OUTPUT_STRENGTH_MEDIUM};


//direction pin set to medium strength, push/pull, output 0 (DIRECTION_CW)
static void stepper_init_direction(stepper *const uniqueStepper){
    XMC_GPIO_Init(uniqueStepper->dirport, uniqueStepper->dirpin, &stpr_gpio_config_low);
    uniqueStepper->direction = DIRECTION_CW;
}

//step pin set to medium strength, push/pull, output 0
static void stepper_init_step(stepper *const uniqueStepper){
    XMC_GPIO_Init(uniqueStepper->stepport, uniqueStepper->steppin, &stpr_gpio_config_low);
}

//sleep pin set to medium strength, push/pull, output 1
static void stepper_init_sleep(stepper *const uniqueStepper){
    XMC_GPIO_Init(uniqueStepper->sleepport, uniqueStepper->sleeppin, &stpr_gpio_config_high);
}

//enables the Cortex-M4 cycle counter (DWT->CYCCNT), used to time steps without blocking
static void stepper_init_timebase(void){
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void stepper_init(stepper *const uniqueStepper){
    //initialize direction
    stepper_init_direction(uniqueStepper);

    //initialize step
    stepper_init_step(uniqueStepper);

    //initialize sleep
    stepper_init_sleep(uniqueStepper);

    //initialize non-blocking motion (stopped)
    stepper_init_timebase();
    uniqueStepper->run_dir = DIRECTION_STOP;
    uniqueStepper->step_interval = 0;
    uniqueStepper->last_step = DWT->CYCCNT;

    uniqueStepper->position = 0;

    XMC_Delay(2u);//delay for driver to wake after turned on with sleep pin

}


direction_t stepper_get_direction(const stepper *const uniqueStepper){
    return uniqueStepper->direction;
}

int64_t stepper_get_position_steps(const stepper *const uniqueStepper){
    return uniqueStepper->position;
}

int64_t stepper_get_position_degrees(const stepper *const uniqueStepper){
    if(uniqueStepper->position >=0){
        return (int64_t)(uniqueStepper->position * 360 / (float)uniqueStepper->total_steps / uniqueStepper->gear_ratio + 0.5f); //steps converted to degrees (nearest int)
    }
    else{
        return (int64_t)(uniqueStepper->position * 360 / (float)uniqueStepper->total_steps / uniqueStepper->gear_ratio - 0.5f); //steps converted to degrees (nearest int)
    }
}

int64_t stepper_get_revolution_steps(const stepper *const uniqueStepper){
    return (int64_t)(uniqueStepper->total_steps * uniqueStepper->gear_ratio + 0.5f);
}


//sets DIR pin for DIRECTION_CW (low) or DIRECTION_CCW (high); DIRECTION_STOP leaves it alone
static void stepper_set_dir(stepper *const uniqueStepper, const direction_t dir){

    if(dir == DIRECTION_CW){
        XMC_GPIO_SetOutputLow(uniqueStepper->dirport, uniqueStepper->dirpin);
        uniqueStepper->direction = DIRECTION_CW;
    }
    else if(dir == DIRECTION_CCW){
        XMC_GPIO_SetOutputHigh(uniqueStepper->dirport, uniqueStepper->dirpin);
        uniqueStepper->direction = DIRECTION_CCW;
    }
    else{
        return;
    }

    XMC_DelayUs(2); //buffer to allow driver to register direction
}

//one STEP pulse; the driver steps on the rising edge and STEP is left low
static void stepper_pulse(stepper *const uniqueStepper){
    XMC_GPIO_SetOutputHigh(uniqueStepper->stepport, uniqueStepper->steppin);
    XMC_DelayUs(STEP_PULSE_US); //buffer to allow driver to process
    XMC_GPIO_SetOutputLow(uniqueStepper->stepport, uniqueStepper->steppin);
}

//increments stepper motor with increment_delay as the delay in milliseconds between each step
//the delay allows motor shaft to physically move before attempting to step again
//this delay must be tuned as weight increases
static void stepper_increment(stepper *const uniqueStepper, const uint32_t increment_delay){
    stepper_pulse(uniqueStepper);
    XMC_Delay(increment_delay);
    uniqueStepper->position += uniqueStepper->direction;
}

//used for moving to a certian step. all units in steps
static void stepper_reposition_steps(stepper *const uniqueStepper, const int64_t wanted_pos_step, const uint32_t delay){
    stepper_stop(uniqueStepper); //a blocking move replaces any non-blocking motion
    (wanted_pos_step > uniqueStepper->position)? stepper_set_dir(uniqueStepper, DIRECTION_CW):stepper_set_dir(uniqueStepper, DIRECTION_CCW);
    while(wanted_pos_step != uniqueStepper->position){stepper_increment(uniqueStepper, delay);}
}

void stepper_reposition(stepper *const uniqueStepper, const int64_t wanted_pos, const uint32_t delay){
    //convert degress to position
    int64_t wanted_pos_step;
    if(wanted_pos >=0){
        wanted_pos_step = (int64_t)(wanted_pos * uniqueStepper->gear_ratio / 360 * uniqueStepper->total_steps + 0.5f);
    }
    else{
        wanted_pos_step = (int64_t)(wanted_pos * uniqueStepper->gear_ratio / 360 * uniqueStepper->total_steps - 0.5f);
    }

    stepper_reposition_steps(uniqueStepper, wanted_pos_step, delay);
}

void stepper_revolution(stepper *const uniqueStepper, const direction_t dir, const uint32_t delay){
    // dir is +1 (CW), -1 (CCW) or 0 (STOP: stays put)
    stepper_reposition_steps(uniqueStepper,
                             uniqueStepper->position + (int64_t)dir * stepper_get_revolution_steps(uniqueStepper),
                             delay);
}


void stepper_run(stepper *const uniqueStepper, const direction_t dir, const uint32_t steps_per_sec){
    if(dir == DIRECTION_STOP || steps_per_sec == 0){
        stepper_stop(uniqueStepper);
        return;
    }

    if(dir != uniqueStepper->direction){stepper_set_dir(uniqueStepper, dir);}

    uniqueStepper->run_dir = uniqueStepper->direction;
    uniqueStepper->step_interval = SystemCoreClock / steps_per_sec;
}


void stepper_stop(stepper *const uniqueStepper){
    uniqueStepper->run_dir = DIRECTION_STOP;
}


void stepper_update(stepper *const uniqueStepper){
    if(uniqueStepper->run_dir == DIRECTION_STOP){return;}

    // unsigned subtraction handles the counter wrapping (every ~30 s at 144 MHz)
    uint32_t now = DWT->CYCCNT;
    if((uint32_t)(now - uniqueStepper->last_step) < uniqueStepper->step_interval){return;}

    uniqueStepper->last_step = now;
    stepper_pulse(uniqueStepper);
    uniqueStepper->position += uniqueStepper->run_dir;
}
