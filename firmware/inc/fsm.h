#ifndef FSM_H
#define FSM_H

#include "rpi_comms.h"
#include "stepper.h"
#include "xmc_ccu4.h"
#include "cycfg_pins.h"

// turret stepper: motor steps per revolution, and gearbox ratio (ratio:1, so 1.0f = direct drive)
#define TURRET_MOTOR_STEPS 200U
#define TURRET_GEAR_RATIO  1.0f

#define ADVANCE_STEP_MARGIN 10
#define MAX_PLAYERS 16

// turret speeds in motor steps/s (200 steps/rev, so 1 step/s = 1.8 deg/s at the motor,
// divided by TURRET_GEAR_RATIO at the turret); starting points, tune on hardware
#define SCAN_SPEED    80U  // no target: searching (about the old blocking loop's rate)
#define ADVANCE_SPEED 40U  // moving past a player or bystander
#define TRACK_SPEEDS  {8U, 20U, 40U, 80U}  // turning toward a face, for Pi speed levels 0 (slowest) to 3

// states
typedef enum {
    STATE_IDLE,
    STATE_FOLLOW,
    STATE_ADVANCE,
    STATE_DONE,
    STATE_COUNT // just number of states
    // TODO add more     
} state_t;


// holds current state of everything -> only instantiate 1 copy
// and pass by pointer
typedef struct {
    rpi_inp_t from_rpi;
    bool rpi_rd_valid;
    rpi_out_t to_rpi;

    stepper *turret; // opaque handle from stepper_factory

    int64_t start_step_pos;
    int64_t advance_start;
    int64_t player_angles[MAX_PLAYERS]; // is this how we want to store players? yes probs
    int num_players;

    bool start_scan;


    // TODO add more
    
} fsm_ctxt_t;


state_t state_idle_run(fsm_ctxt_t *ctxt);
state_t state_follow_run(fsm_ctxt_t *ctxt);
state_t state_advance_run(fsm_ctxt_t *ctxt);
state_t state_done_run(fsm_ctxt_t *ctxt);

void fsm_step(fsm_ctxt_t *ctxt);

void context_init(fsm_ctxt_t *ctxt);


#endif
