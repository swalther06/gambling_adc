#ifndef BREAKBEAM
#define BREAKBEAM

#include <stdint.h>
#include <xmc_gpio.h>

//Break beam state as seen by the receiver
//Receiver output is open collector: pulled low when blocked, pulled up (high) when clear.
typedef enum : uint8_t{
    BREAK_BEAM_BLOCKED,
    BREAK_BEAM_CLEAR
} break_beam_state_t;


//Break beam driver module (opaque handle)
//Usage:
//   1. Create:  break_beam_t *beam = break_beam_factory(BREAK_BREAM_READ_PORT, BREAK_BEAM_READ_PIN);
//   returns NULL if no slots are left
//   2. Init:    break_beam_init(beam);   //configures GPIO as input with internal pull-up
//   3. Read:    break_beam_read(beam);
//
//Wiring (receiver pins):
//   OUT:   open collector; high = beam clear, low = beam blocked
//          relies on the internal pull-up set by break_beam_init
//
//break_beam is an opaque handle. its contents are private to break_beam.c.
//Use the break_beam_* functions to configure it and read its state.
typedef struct break_beam break_beam_t;

//input:    GPIO port/pin for the receiver's output pin.
//          use configurator to name the pin (leave unchecked, init configures it) and input macro name as argument.
//modifies: adds break beam object to internal array of break beams
//returns:  break beam object pointer or NULL if no slots remain
break_beam_t *break_beam_factory(XMC_GPIO_PORT_t *const readport, const uint8_t readpin);

//input:    specific break beam struct pointer
//modifies: configures gpio for read line as input with internal pull-up
//returns:  nothing
void break_beam_init(break_beam_t *const uniqueBreakBeam);

//input:    specific break beam struct pointer
//modifies: nothing
//returns:  current beam state (BREAK_BEAM_BLOCKED or BREAK_BEAM_CLEAR)
//NOTES:    samples the pin once per call i.e. a card that passes between calls is missed
//          poll fast enough (or use capture) to catch short interruptions
//TODO DETERMINE HOW TO CLEARN NOISE 
break_beam_state_t break_beam_read(const break_beam_t *const uniqueBreakBeam);

#endif
