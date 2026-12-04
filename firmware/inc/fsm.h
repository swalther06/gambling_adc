#ifndef FSM_H
#define FSM_H

#include <stdbool.h>
#include <stdint.h>

#include "rpi_comms.h"
#include "stepper.h"
#include "speaker.h"
#include "DC_Motor.h"
#include "cycfg_pins.h"

// turret stepper: motor steps per revolution, and gearbox ratio (ratio:1, so 1.0f = direct drive)
#define TURRET_MOTOR_STEPS 70U
#define TURRET_GEAR_RATIO  3.7f

#define ADVANCE_STEP_MARGIN 7
#define MAX_PLAYERS 22

// card dispense stepper: motor steps per revolution, and geabox ratio
#define CARD_DISPENSE_MOTOR_STEPS 200U
#define CARD_DISPENSE_GEAR_RATIO 1.0F

// game config limits (set in the CONFIG menu)
#define DEFAULT_NUM_PLAYERS 4U
#define MIN_HOLDEM_PLAYERS  2U
#define MAX_HOLDEM_PLAYERS  22U // max number of players on one deck

// wait after each turret step in ms (sets the turn speed: 10 ms = 100 steps/s = 180 deg/s
// at the motor, divided by TURRET_GEAR_RATIO at the turret); tune on hardware
#define STEP_DELAY_MS 8U

// turning toward a face: wait after each step in ms, for the Pi's slow and fast speeds
// (slow when the face is near center). Scanning and advancing use STEP_DELAY_MS.
#define TRACK_STEP_DELAY_SLOW_MS 60U
#define TRACK_STEP_DELAY_FAST_MS 8U

// states, run by fsm_step


typedef enum {
    STATE_CONFIG,       // pick game and number of players

    // player scan: one full turret rotation, recording each player's position
    STATE_SCAN_DELAY,   // 1s delay before starting scan
    STATE_SCAN_IDLE,    // start of scan
    STATE_SCAN_FOLLOW,  // scanning / turning toward a face, as the Pi says; goes to READY after a full rotation
    STATE_SCAN_ADVANCE, // moving past a player or bystander

    STATE_READY,
    STATE_DEAL,
    STATE_IDLE,
    STATE_NEXT_HAND,
    STATE_FLOP,
    STATE_TURN,
    STATE_RIVER,
    STATE_DEAL_X_FLOP,
    STATE_DEAL_X_TURN,
    STATE_DEAL_X_RIVER,
    STATE_EJECT_DECK,
    STATE_COUNT // just number of states
} state_t;


// holds current state of everything -> only instantiate 1 copy
// and pass by pointer
typedef struct {
    // game config
    bool is_holdem;
    uint8_t num_players;    // chosen in the CONFIG menu

    // Pi link
    rpi_inp_t from_rpi;
    bool rpi_rd_valid;
    rpi_out_t to_rpi;

    stepper *turret; // opaque handle from stepper_factory
    speaker_t speaker;
    stepper *card_dispenser;
    
    dc_motor_t flywheel;

    // player scan
    int64_t start_step_pos;
    int64_t advance_start;
    int64_t player_angles[MAX_PLAYERS]; // step position of each player found
    int players_found;
    // TODO add more

} fsm_ctxt_t;


state_t state_config_run(fsm_ctxt_t *ctxt);
state_t state_scan_delay_run(fsm_ctxt_t *ctxt);
state_t state_scan_idle_run(fsm_ctxt_t *ctxt);
state_t state_scan_follow_run(fsm_ctxt_t *ctxt);
state_t state_scan_advance_run(fsm_ctxt_t *ctxt);
state_t state_ready_run(fsm_ctxt_t *ctxt);
state_t state_deal_run(fsm_ctxt_t *ctxt);
state_t state_idle_run(fsm_ctxt_t *ctxt);
state_t state_next_hand_run(fsm_ctxt_t *ctxt);
state_t state_flop_run(fsm_ctxt_t *ctxt);
state_t state_turn_run(fsm_ctxt_t *ctxt);
state_t state_river_run(fsm_ctxt_t *ctxt);
state_t state_deal_x_flop_run(fsm_ctxt_t *ctxt);
state_t state_deal_x_turn_run(fsm_ctxt_t *ctxt);
state_t state_deal_x_river_run(fsm_ctxt_t *ctxt);
state_t state_eject_deck_run(fsm_ctxt_t *ctxt);

// runs one step of the FSM; call every main loop iteration
void fsm_step(fsm_ctxt_t *ctxt);

void context_init(fsm_ctxt_t *ctxt);


#endif
