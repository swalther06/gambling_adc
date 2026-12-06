#ifndef FSM
#define FSM

#include <stdint.h> 
#include <stdbool.h> 

//FSM Module 
//Usage:
//   0. GUI: Only Name pins/peripherals configured by their driver in the configuration GUI
//           Name and Configure pins/peripherals not configured by the driver in the configuration GUI
//   1. Create: fsm_config_t config = {//config arguments}; 
//   NOTE: use macros defined in hw_config.h in order to initialize struct       
//
//   2. Init:    if (!fsm_init(&config)) { /*error handling*/ }
//   3. Step:    while(1){fsm_step();}


//configuration struct for tunable parameters only 
//tunable parameters: passed from main into this struct via macros defined in hw_config.h
//hardware pins/peripherals: named in GUI and macro names used directly when calling driver fcns so they are NOT included in this struct
//this struct is not opaque since it only holds things that should be modified externally
typedef struct{
    //stepper non-pin config parameters  
    uint16_t turret_total_steps; 
    float turret_gear_ratio; 
    uint16_t eccentric_total_steps; 
    float eccentric_gear_ratio; 

    //dc_motor non-pin config parameters  
    float flywheel_ramp_time; //in seconds 
    float flywheel_max_duty;  //range [0:1]
    float flywheel_pwm_frequency; //in Hz

    //lcd_display only configures UART. This is done entirely in GUI for simplicity. 
    //FIX: lcd_display should name in GUI (instead of hardcoding) and configure in c code.
    //     with fix, there will be configuration members for this struct such as baud rate

    //buttons only have pins to select and nothing else.
    //FIX: pins should be named in GUI configured in c code
    //     even with fix, there will be no configuration members for this struct 

    //speaker configures timers.  This is done entirely in GUI for simplicity. 
    //FIX: speaker should name in GUI and configure in c code.
    //     with fix, there might be configuration members

    //audio is just data. no configuration needed.

}fsm_config_t; 

//input:    pointer of configuration struct 
//modifies: configures hardware and sets FSM's starting variables
//returns:  returns false if config is invalid or hardware setup fails
//          returns true if all initialization successful
bool fsm_init(const fsm_config_t *fsm_cfg);

//input:    nothing
//modifies: processes current state and updates state and relevant variables
//returns:  nothing
//NOTE:     this process may be blocking 
void fsm_step(void); 

#endif 