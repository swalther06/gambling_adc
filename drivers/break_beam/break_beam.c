#include "break_beam.h"
#include "xmc_common.h"
#include "xmc_gpio.h"
#include <stdint.h>

#define DEBOUNCE_CONSEC_COUNT 5u
#define DEBOUNCE_READ_DELAY_US 1u

struct break_beam{
    XMC_GPIO_PORT_t *read_port;
    uint8_t read_pin; 
}; 

enum{BREAK_BEAM_CAPACITY = 5}; //global arrays size determined at build time thus must be compile time constant instead of varaible
static break_beam_t break_beams[BREAK_BEAM_CAPACITY]; //array to hold break beam object created by factory fcn
static uint8_t break_beams_count = 0; //count tracker 

break_beam_t *break_beam_factory(XMC_GPIO_PORT_t *const readport, const uint8_t readpin){
    break_beam_t instance = {readport, readpin}; 
    
    if(break_beams_count >= BREAK_BEAM_CAPACITY){return NULL;} //return NULL if break beams array is full
    break_beams[break_beams_count++] = instance; //copy the local copy into break beams
    return &break_beams[break_beams_count - 1]; //return address of non-local copy 
}

//config struct set to pull up input 
static const XMC_GPIO_CONFIG_t bb_gpio_config = {.mode = XMC_GPIO_MODE_INPUT_PULL_UP};

void break_beam_init(break_beam_t *const uniqueBreakBeam){ 
    XMC_GPIO_Init(uniqueBreakBeam->read_port, uniqueBreakBeam->read_pin, &bb_gpio_config);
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
