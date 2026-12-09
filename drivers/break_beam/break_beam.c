#include "break_beam.h"
#include "xmc_ccu4.h"
#include "xmc_common.h"
#include "xmc_gpio.h"
#include "xmc_scu.h"
#include <stdint.h>
#include <stdbool.h>

#define DEBOUNCE_CONSEC_COUNT 5u
#define DEBOUNCE_READ_DELAY_US 1u
#define CAPTURE_PRESCALER XMC_CCU4_SLICE_PRESCALER_16384
#define CAPTURE_PERIOD 0xFFFFu

struct break_beam{
    XMC_GPIO_PORT_t *read_port;
    uint8_t read_pin;

    //timer data
    bool is_capture;
    XMC_CCU4_MODULE_t *capture_module;
    XMC_CCU4_SLICE_t *capture_slice;
    uint8_t capture_slice_number; //must match capture_slice
    XMC_CCU4_SLICE_INPUT_t capture_slice_input; //must match read_pin 
}; 

enum{BREAK_BEAM_CAPACITY = 5}; //global arrays size determined at build time thus must be compile time constant instead of varaible
static break_beam_t break_beams[BREAK_BEAM_CAPACITY]; //array to hold break beam object created by factory fcn
static uint8_t break_beams_count = 0; //count tracker 

break_beam_t *break_beam_factory(XMC_GPIO_PORT_t *const readport, const uint8_t readpin){
    break_beam_t instance = {readport, readpin,false}; 
    
    if(break_beams_count >= BREAK_BEAM_CAPACITY){return NULL;} //return NULL if break beams array is full
    break_beams[break_beams_count++] = instance; //copy the local copy into break beams
    return &break_beams[break_beams_count - 1]; //return address of non-local copy 
}


break_beam_t *break_beam_factory_capture(XMC_GPIO_PORT_t *const readport, const uint8_t readpin,
                                         XMC_CCU4_MODULE_t *const capture_module, XMC_CCU4_SLICE_t *const capture_slice,
                                         const uint8_t capture_slice_number, const XMC_CCU4_SLICE_INPUT_t capture_slice_input){

    break_beam_t instance = {readport, readpin,
                             true, capture_module,
                             capture_slice, capture_slice_number,
                             capture_slice_input};
    
    if(break_beams_count >= BREAK_BEAM_CAPACITY){return NULL;} //return NULL if break beams array is full
    break_beams[break_beams_count++] = instance; //copy the local copy into break beams
    return &break_beams[break_beams_count - 1]; //return address of non-local copy 
}


void break_beam_init(break_beam_t *const uniqueBreakBeam){ 
    //config struct set to pull up input 
    static const XMC_GPIO_CONFIG_t bb_gpio_config = {.mode = XMC_GPIO_MODE_INPUT_PULL_UP};
    XMC_GPIO_Init(uniqueBreakBeam->read_port, uniqueBreakBeam->read_pin, &bb_gpio_config);

    if(uniqueBreakBeam->is_capture){
        //module is not initialized by the GUI so enable it and start its prescaler 
        XMC_CCU4_Init(uniqueBreakBeam->capture_module, XMC_CCU4_SLICE_MCMS_ACTION_TRANSFER_PR_CR);

        //configure timer slice 
        const XMC_CCU4_SLICE_CAPTURE_CONFIG_t capture_config = {
        .fifo_enable         = false,                                   //prevents 4 register queue on any edge, instead has 2, 2 register queses for rising and falling edges
        .timer_clear_mode    = XMC_CCU4_SLICE_TIMER_CLEAR_MODE_CAP_LOW, //timer resets on falling edge
        .same_event          = false,                                   //low pair <- event 0 (falling), high pair <- event 1 (rising), prevents both pairs using same event
        .ignore_full_flag    = true,                                    //always capture, even if the last value wasn't read
        .prescaler_mode      = XMC_CCU4_SLICE_PRESCALER_MODE_NORMAL,    //fixed clock divider
        .prescaler_initval   = CAPTURE_PRESCALER,           //divider value: sets tick length and max measurable pulse
        .float_limit         = 0,                                       //only used in floating prescaler mode
        .timer_concatenation = false                                    //16-bit timer, not chained with neighbor slice
        };
        XMC_CCU4_SLICE_CaptureInit(uniqueBreakBeam->capture_slice, &capture_config);

        //event 0 = falling edge (card enters), event 1 = rising edge (card leaves)
        const XMC_CCU4_SLICE_EVENT_CONFIG_t falling_config = {
            .mapped_input = uniqueBreakBeam->capture_slice_input,                //slice input line wired to the beam pin
            .edge         = XMC_CCU4_SLICE_EVENT_EDGE_SENSITIVITY_FALLING_EDGE,  //high -> low: card enters beam
            .level        = XMC_CCU4_SLICE_EVENT_LEVEL_SENSITIVITY_ACTIVE_HIGH,  //unused by capture (edge triggered)
            .duration     = XMC_CCU4_SLICE_EVENT_FILTER_7_CYCLES                 //glitch filter: input must hold ~50ns
        };
        const XMC_CCU4_SLICE_EVENT_CONFIG_t rising_config = {
            .mapped_input = uniqueBreakBeam->capture_slice_input,
            .edge         = XMC_CCU4_SLICE_EVENT_EDGE_SENSITIVITY_RISING_EDGE,   
            .level        = XMC_CCU4_SLICE_EVENT_LEVEL_SENSITIVITY_ACTIVE_HIGH,
            .duration     = XMC_CCU4_SLICE_EVENT_FILTER_7_CYCLES
        };
        XMC_CCU4_SLICE_ConfigureEvent(uniqueBreakBeam->capture_slice, XMC_CCU4_SLICE_EVENT_0, &falling_config);
        XMC_CCU4_SLICE_ConfigureEvent(uniqueBreakBeam->capture_slice, XMC_CCU4_SLICE_EVENT_1, &rising_config);

        //event 0 fires = save the timer into the low pair
        XMC_CCU4_SLICE_Capture0Config(uniqueBreakBeam->capture_slice, XMC_CCU4_SLICE_EVENT_0);
        //event 1 fires = save the timer into the high pair
        XMC_CCU4_SLICE_Capture1Config(uniqueBreakBeam->capture_slice, XMC_CCU4_SLICE_EVENT_1);

        //set period to be longest possible (16 bit range)
        XMC_CCU4_SLICE_SetTimerPeriodMatch(uniqueBreakBeam->capture_slice, CAPTURE_PERIOD);
        //request shadow transfer 
        XMC_CCU4_EnableShadowTransfer(uniqueBreakBeam->capture_module,
                                      (uint32_t)XMC_CCU4_SHADOW_TRANSFER_SLICE_0 << (4U * uniqueBreakBeam->capture_slice_number));

        XMC_CCU4_EnableClock(uniqueBreakBeam->capture_module, uniqueBreakBeam->capture_slice_number);
        XMC_CCU4_SLICE_StartTimer(uniqueBreakBeam->capture_slice);
    }
}


//returns the first value that reads consecutively for DEBOUNCE_CONSEC_COUNT times
//NOTE: never returns if consecutive values aren't read
break_beam_state_t break_beam_read(const break_beam_t *const uniqueBreakBeam){
    uint8_t consec_count = 0; 
    uint32_t prev = 0; 
    uint32_t curr; 
    while(consec_count < DEBOUNCE_CONSEC_COUNT){
        curr = XMC_GPIO_GetInput(uniqueBreakBeam->read_port, uniqueBreakBeam->read_pin);
        if(curr == prev){
            ++consec_count;
        }
        else{
            consec_count = 1;
        }
        prev = curr;
        XMC_DelayUs(DEBOUNCE_READ_DELAY_US); //delay between reads
    }

    return curr ? BREAK_BEAM_CLEAR : BREAK_BEAM_BLOCKED;
}


uint32_t break_beam_capture_read(const break_beam_t *const uniqueBreakBeam){
    if(!uniqueBreakBeam->is_capture){return 0;} //polling beam so returns 0

    //read register bits
    uint32_t upper_register  = XMC_CCU4_SLICE_GetCaptureRegisterValue(uniqueBreakBeam->capture_slice, 3U);//3U is the upper high pair register number

    //check flag bit to determine if new pulse arrived 
    if(!(upper_register & CCU4_CC4_CV_FFL_Msk)){return 0;} 

    uint32_t ticks = upper_register & CCU4_CC4_CV_CAPTV_Msk;  //timer value is the lower 16 bits
    uint32_t clock_freq_mhz = XMC_SCU_CLOCK_GetCcuClockFrequency() / 1000000u;
    return (ticks * (1u << CAPTURE_PRESCALER)) / clock_freq_mhz;                    
}