#ifndef BREAKBEAM
#define BREAKBEAM

#include <stdint.h>
#include <xmc_gpio.h>
#include <xmc_ccu4.h>

//Break beam state as seen by the receiver
//Receiver output is open collector: pulled low when blocked, pulled up (high) when clear.
typedef enum : uint8_t{
    BREAK_BEAM_BLOCKED,
    BREAK_BEAM_CLEAR
} break_beam_state_t;


//Break beam driver module (opaque handle)
//Usage:
//   1. Create:  break_beam_t *beam = break_beam_factory(BREAK_BEAM_READ_PORT, BREAK_BEAM_READ_PIN);
//               capture beams: break_beam_factory_capture(port, pin, module, slice, slice_number, slice_input);
//   returns NULL if no slots are left
//   2. Init:    break_beam_init(beam);  
//   3. Read:    break_beam_read(beam);
//               capture beams: break_beam_capture_read(beam);   
//
//Wiring (receiver pins):
//   OUT:   open collector; high = beam clear, low = beam blocked
//          relies on the internal pull-up set by break_beam_init
//
//break_beam is an opaque handle. its contents are private to break_beam.c.
//Use the break_beam_* functions to configure it and read its state.
typedef struct break_beam break_beam_t;

//input:    GPIO port/pin: use configurator to name the pin (leave unchecked, init configures it) and input macro name as argument.
//modifies: adds break beam object to internal array of break beams
//returns:  break beam object pointer or NULL if no slots remain
break_beam_t *break_beam_factory(XMC_GPIO_PORT_t *const readport, const uint8_t readpin);

//input:    GPIO port/pin: use configurator to name the pin (leave unchecked, init configures it) and input macro name as argument.
//          CCU4 module, slice, slice number, slice input: defined manually (leave unchecked in configurator, init configures them),
//          must match each other and the pin.
//modifies: marks this break beam as capture break beam and adds break beam object to internal array of break beams
//returns:  break beam object pointer or NULL if no slots remain
break_beam_t *break_beam_factory_capture(XMC_GPIO_PORT_t *const readport, const uint8_t readpin,
                                         XMC_CCU4_MODULE_t *const capture_module, XMC_CCU4_SLICE_t *const capture_slice,
                                         const uint8_t capture_slice_number, const XMC_CCU4_SLICE_INPUT_t capture_slice_input);
 
//input:    specific break beam struct pointer
//modifies: configures gpio for read line as input with internal pull-up
//          configures timer peripheral for capture break beams
//returns:  nothing
void break_beam_init(break_beam_t *const uniqueBreakBeam);

//input:    specific break beam struct pointer
//modifies: nothing
//returns:  current beam state (BREAK_BEAM_BLOCKED or BREAK_BEAM_CLEAR)
//NOTES:    reads until several consecutive samples match (denoise)
//          never returns if the signal keeps changing
break_beam_state_t break_beam_read(const break_beam_t *const uniqueBreakBeam);

//input:    specific break beam struct pointer
//modifies: consumes the latest capture, later calls return 0 until a new pulse
//returns:  returns time in us that beam was broken for
uint32_t break_beam_capture_read(const break_beam_t *const uniqueBreakBeam);

#endif
