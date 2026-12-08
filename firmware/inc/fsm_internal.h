//this file should be private to the fsm
//include only from fsm.c and fsm_states.c
#ifndef FSM_INTERNAL
#define FSM_INTERNAL

#include "stepper.h"
#include "DC_Motor.h"
#include "nhd_lib.h"
#include "buttons.h"
#include "speaker.h"
#include "break_beam.h"

#include <stdint.h>
#include <stdbool.h> 

#define MAX_PLAYERS_HOLDEM 16u 
#define MIN_PLAYERS_HOLDEM 2u
#define MAX_RUNS 7u

//all fsm inputs
typedef enum : uint8_t{
    MISDEAL_INPUT,
    NEXT_DEAL_INPUT,
    NEXT_HAND_INPUT,
    RUN_IT_INPUT, 
} input_t; 

typedef enum : uint8_t{
    POKER_GAME,
    EUCHRE_GAME
} game_t;

typedef struct{ 
    int64_t angular_position; //in degrees
    uint16_t linear_distance;  //in mm
} player_t;

//all fsm relevant data 
typedef struct{
    //game & player relevant data 
    player_t players[MAX_PLAYERS_HOLDEM]; 
    uint8_t player_count; 
    uint8_t dealer_idx;
    game_t game;
    uint8_t run_out_count; //how many times cards are dealt in all-in scenario
    
    //driver relevant data
    stepper_t *turret; 
    stepper_t *eccentric; 
    dc_motor_t flywheel; 
    speaker_t speaker; 
    break_beam_t *eccentric_break_beam;
    break_beam_t *flywheel_break_beam;
} ctxt_t; 

//state functions 
void config_state(ctxt_t *ctx);

bool scan_state(ctxt_t *ctx);

void ready_state(ctxt_t *ctx);

void deal_players_state(ctxt_t *ctx);

input_t preflop_state(ctxt_t *ctx);

input_t flop_state(ctxt_t *ctx);

void flop_x_times_state(ctxt_t *ctx);

input_t turn_state(ctxt_t *ctx);

void turn_x_times_state(ctxt_t *ctx);

void river_state(ctxt_t *ctx);

void river_x_times_state(ctxt_t *ctx);

void next_hand_state(ctxt_t *ctx);

#endif