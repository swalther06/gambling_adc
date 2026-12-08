#ifndef FSM
#define FSM

#include <stdbool.h> 

//FSM Module 
//Usage:
//   0. GUI: Only Name pins/peripherals configured by their driver in the configuration GUI
//           Name and Configure pins/peripherals not configured by the driver in the configuration GUI   
//   1. hw_config.h: Configure non-mcu hardware parameters in hw_config.h
//   2. Init:    if (!fsm_init()) { /*error handling*/ }
//   3. Step:    while(1){fsm_step();}


//input:    nothing 
//modifies: configures hardware and sets FSM's starting variables
//returns:  returns false if hardware setup fails
//          returns true if all initialization successful
bool fsm_init(void);

//input:    nothing
//modifies: processes current state and updates state and relevant variables
//returns:  nothing
//NOTE:     this process may be blocking 
void fsm_step(void); 

#endif 