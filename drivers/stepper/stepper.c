#include "stepper.h"
#include "xmc_common.h"

// STEP pulse width; must be at least the driver's minimum (A4988: 1 us, DRV8825: 1.9 us)
#define STEP_PULSE_US 5U


//factory function to create stepper object and return by value
//position starts at 0; stepper_init sets the direction
stepper stepper_factory(XMC_GPIO_PORT_t *const dirport, const uint8_t dirpin,
                                   XMC_GPIO_PORT_t *const stepport, const uint8_t steppin,
                                   XMC_GPIO_PORT_t *const sleepport, const uint8_t sleeppin){
    stepper instance = {.DIRPORT = dirport, .DIRPIN = dirpin,
                        .STEPPORT = stepport, .STEPPIN = steppin,
                        .SLEEPPORT = sleepport, .SLEEPPIN = sleeppin};
    return instance; // all other fields (direction, position, run state) start at 0
}


//config struct set to medium strength, push/pull, output 0
static const XMC_GPIO_CONFIG_t stpr_gpio_config_low = {XMC_GPIO_MODE_OUTPUT_PUSH_PULL, XMC_GPIO_OUTPUT_LEVEL_LOW,XMC_GPIO_OUTPUT_STRENGTH_MEDIUM};
//config struct set to medium strength, push/pull, output 1
static const XMC_GPIO_CONFIG_t stpr_gpio_config_high = {XMC_GPIO_MODE_OUTPUT_PUSH_PULL, XMC_GPIO_OUTPUT_LEVEL_HIGH,XMC_GPIO_OUTPUT_STRENGTH_MEDIUM};


//direction pin set to medium strength, push/pull, output 0
static void stepper_init_direction(stepper *const uniqueStepper){
    XMC_GPIO_Init(uniqueStepper->DIRPORT, uniqueStepper->DIRPIN, &stpr_gpio_config_high);
    uniqueStepper->direction = DIRECTION_CCW; // DIR pin high = ccw
}

//step pin set to medium strength, push/pull, output 0
static void stepper_init_step(stepper *const uniqueStepper){
    XMC_GPIO_Init(uniqueStepper->STEPPORT, uniqueStepper->STEPPIN, &stpr_gpio_config_low);
}

//sleep pin set to medium strength, push/pull, output 1
static void stepper_init_sleep(stepper *const uniqueStepper){
    XMC_GPIO_Init(uniqueStepper->SLEEPPORT, uniqueStepper->SLEEPPIN, &stpr_gpio_config_high);
}

//enables the Cortex-M4 cycle counter (DWT->CYCCNT), used to time steps without blocking
static void stepper_init_timebase(void){
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void stepper_init(stepper *const uniqueStepper){
    //initalize direction
    stepper_init_direction(uniqueStepper);

    //intalize step
    stepper_init_step(uniqueStepper);

    //intalize sleep
    stepper_init_sleep(uniqueStepper);

    //initialize non-blocking motion (stopped)
    stepper_init_timebase();
    uniqueStepper->run_dir = DIRECTION_STOP;
    uniqueStepper->step_interval = 0;
    uniqueStepper->last_step = DWT->CYCCNT;

    uniqueStepper->position = 0;
}

void stepper_set_dir_ccw(stepper *const uniqueStepper){
    XMC_GPIO_SetOutputHigh(uniqueStepper->DIRPORT, uniqueStepper->DIRPIN);
    uniqueStepper->direction = DIRECTION_CCW;
    for(volatile int i = 0; i < 500; ++i){} //buffer to allow driver to register direction
}

void stepper_set_dir_cw(stepper *const uniqueStepper){
    XMC_GPIO_SetOutputLow(uniqueStepper->DIRPORT, uniqueStepper->DIRPIN);
    uniqueStepper->direction = DIRECTION_CW;
    for(volatile int i = 0; i < 500; ++i){} //buffer to allow driver to register direction 
}

void stepper_increment(stepper *const uniqueStepper){
    XMC_GPIO_SetOutputLow(uniqueStepper->STEPPORT, uniqueStepper->STEPPIN); 
    for(volatile int i = 0; i < 500; ++i){} //buffer to allow driver to process
    XMC_GPIO_SetOutputHigh(uniqueStepper->STEPPORT, uniqueStepper->STEPPIN); 
    for(volatile int i = 0; i < 500; ++i){} //buffer to allow driver to process
    XMC_GPIO_SetOutputLow(uniqueStepper->STEPPORT, uniqueStepper->STEPPIN); 
    for(volatile int i = 0; i < 30000; ++i){} //buffer to allow motor to physically move. MUST TUNE AS WEIGHT INCREASES
    uniqueStepper->position += uniqueStepper->direction;
}

void stepper_reposition(int64_t wanted_pos, stepper *const uniqueStepper){
    (wanted_pos > uniqueStepper->position)? stepper_set_dir_cw(uniqueStepper):stepper_set_dir_ccw(uniqueStepper);
    while(wanted_pos != uniqueStepper->position){stepper_increment(uniqueStepper);}
}


void stepper_revolution(direction_t direction, stepper *const uniqueStepper){
    assert(direction == DIRECTION_CW || direction == DIRECTION_CCW);
    stepper_reposition(uniqueStepper->position + (int64_t)direction * REVOLUTION_STEPS, uniqueStepper);
}


void stepper_rot_ccw(stepper *const uniqueStepper) {
    if (uniqueStepper->direction != DIRECTION_CCW)
        stepper_set_dir_ccw(uniqueStepper);
    stepper_increment(uniqueStepper);
}


void stepper_rot_cw(stepper *const uniqueStepper) {
    if (uniqueStepper->direction != DIRECTION_CW)
        stepper_set_dir_cw(uniqueStepper);
    stepper_increment(uniqueStepper);
}


int64_t stepper_get_pos(stepper *const uniqueStepper) {
    return uniqueStepper->position;
}


void stepper_run(stepper *const uniqueStepper, direction_t dir, uint32_t steps_per_sec) {
    if (dir == DIRECTION_STOP || steps_per_sec == 0) {
        uniqueStepper->run_dir = DIRECTION_STOP;
        return;
    }

    if (dir == DIRECTION_CW && uniqueStepper->direction != DIRECTION_CW)
        stepper_set_dir_cw(uniqueStepper);
    else if (dir == DIRECTION_CCW && uniqueStepper->direction != DIRECTION_CCW)
        stepper_set_dir_ccw(uniqueStepper);

    uniqueStepper->run_dir = uniqueStepper->direction;
    uniqueStepper->step_interval = SystemCoreClock / steps_per_sec;
}


void stepper_stop(stepper *const uniqueStepper) {
    uniqueStepper->run_dir = DIRECTION_STOP;
}


void stepper_update(stepper *const uniqueStepper) {
    if (uniqueStepper->run_dir == DIRECTION_STOP)
        return;

    // unsigned subtraction handles the counter wrapping (every ~30 s at 144 MHz)
    uint32_t now = DWT->CYCCNT;
    if ((uint32_t)(now - uniqueStepper->last_step) < uniqueStepper->step_interval)
        return;

    uniqueStepper->last_step = now;
    XMC_GPIO_SetOutputHigh(uniqueStepper->STEPPORT, uniqueStepper->STEPPIN);
    XMC_DelayUs(STEP_PULSE_US);
    XMC_GPIO_SetOutputLow(uniqueStepper->STEPPORT, uniqueStepper->STEPPIN);
    uniqueStepper->position += uniqueStepper->run_dir;
}



