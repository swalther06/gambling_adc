#include "fsm.h"
#include "break_beam.h"
#include "cycfg_pins.h"
#include "fsm_internal.h"
#include "hw_config.h"
#include "cybsp.h"

#include "stepper.h"
#include "DC_Motor.h"
#include "nhd_lib.h"
#include "buttons.h"
#include "speaker.h"

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

//all fsm states 
typedef enum : uint8_t{
    CONFIG_STATE,
    SCAN_STATE, 
    READY_STATE,
    DEAL_PLAYERS_STATE, 
    PREFLOP_STATE,
    FLOP_STATE,
    TURN_STATE,
    RIVER_STATE,
    FLOP_X_TIMES_STATE, 
    TURN_X_TIMES_STATE,
    RIVER_X_TIMES_STATE,
    NEXT_HAND_STATE,
} state_t; 

static state_t curr_state; 
static ctxt_t ctxt;

bool fsm_init(void){
    //set inital state 
    curr_state = CONFIG_STATE; 

    //set inital ctxt values 
    ctxt = (ctxt_t){.players = {{0}},
                    .player_count = 2,
                    .dealer_idx = 0,
                    .game = POKER_GAME,
                    .run_out_count = 1};
    
    //init all drivers 
    //steppers 
    ctxt.turret = stepper_factory(DIR0_PORT, DIR0_PIN, 
                                  STEP0_PORT, STEP0_PIN, 
                                  SLEEP0_PORT, SLEEP0_PIN, 
                                  TURRET_TOTAL_STEPS, TURRET_GEAR_RATIO);
    if(!ctxt.turret){return false;}

    ctxt.eccentric = stepper_factory(DIR1_PORT, DIR1_PIN, 
                                     STEP1_PORT, STEP1_PIN, 
                                     SLEEP1_PORT, SLEEP1_PIN, 
                                     ECCENTRIC_TOTAL_STEPS, ECCENTRIC_GEAR_RATIO); 
    if(!ctxt.eccentric){return false;}

    stepper_init(ctxt.turret);
    stepper_init(ctxt.eccentric);
    
    //dc motor 
    dc_motor_config_t flywheel_config = {.timer_module = ccu4_0_HW,
                                         .timer_slice = DC_MOTOR_SLICE_HW,
                                         .slice_mask = XMC_CCU4_SHADOW_TRANSFER_SLICE_0 << (4U * DC_MOTOR_SLICE_NUM),
                                         .ramp_time_sec = FLYWHEEL_RAMP_TIME_S,
                                         .max_duty_cycle = DBH12V_MAX_DUTY,
                                         .PWM_frequency_hz = DBH12V_PWM_FREQ_HZ}; 
    if(!dc_motor_init(&ctxt.flywheel, &flywheel_config)){return false;}

    //speaker 
    speaker_config_t speaker_config = {.dma_config = &SPEAKER_DMA_config,
                                       .dma_number = SPEAKER_DMA_HW,
                                       .dma_channel = SPEAKER_DMA_NUM,
                                       .dac_number = SPEAKER_DAC_HW,
                                       .dac_channel = SPEAKER_DAC_NUM}; 
    if(!speaker_init(&ctxt.speaker, &speaker_config)){return false;}

    //LCD 
    NHD_LCD_Init();

    //PI?

    //Distance Sensor??

    //Break beams
    ctxt.eccentric_break_beam = break_beam_factory(ECCENTRIC_BREAK_BEAM_READ_PORT, ECCENTRIC_BREAK_BEAM_READ_PIN);
    if(!ctxt.eccentric_break_beam){return false;} 
    break_beam_init(ctxt.eccentric_break_beam);

    ctxt.flywheel_break_beam = break_beam_factory_capture(FLYWHEEL_BREAK_BEAM_READ_PORT, FLYWHEEL_BREAK_BEAM_READ_PIN,
                                                          FLYWHEEL_BREAK_BEAM_MODULE_HW, FLYWHEEL_BREAK_BEAM_SLICE_HW,
                                                          FLYWHEEL_BREAK_BEAM_SLICE_NUM, FLYWHEEL_BREAK_BEAM_SLICE_INPUT);
    if(!ctxt.flywheel_break_beam){return false;} 
    break_beam_init(ctxt.flywheel_break_beam);

    return true; //everything successful
}


void fsm_step(void){
    switch(curr_state){
        case CONFIG_STATE: 
            config_state(&ctxt);
            curr_state = SCAN_STATE;
            break;

        case SCAN_STATE:
            curr_state = scan_state(&ctxt) ? READY_STATE : SCAN_STATE;
            break;
    
        case READY_STATE: 
            ready_state(&ctxt);
            curr_state = DEAL_PLAYERS_STATE; 
            break;

        case DEAL_PLAYERS_STATE: 
            deal_players_state(&ctxt);
            curr_state = PREFLOP_STATE;
            break;
        
        case PREFLOP_STATE: 
            switch(preflop_state(&ctxt)){
                case MISDEAL_INPUT: 
                    curr_state = READY_STATE;
                    break;
                case NEXT_DEAL_INPUT: 
                    curr_state = FLOP_STATE;
                    break;
                case NEXT_HAND_INPUT: 
                    curr_state = NEXT_HAND_STATE;
                    break;
                case RUN_IT_INPUT: 
                    curr_state = FLOP_X_TIMES_STATE;
                    break;
                default: 
                    printf("ERROR: wrong input return by preflop state"); 
                    break;
            }
            break;
        
        case FLOP_STATE: 
            switch(flop_state(&ctxt)){
                case NEXT_DEAL_INPUT: 
                    curr_state = TURN_STATE;
                    break;
                case NEXT_HAND_INPUT: 
                    curr_state = NEXT_HAND_STATE; 
                    break;
                case RUN_IT_INPUT: 
                    curr_state = TURN_X_TIMES_STATE; 
                    break;
                default: 
                printf("ERROR: wrong input return by flop state"); 
            }
            break;

        case FLOP_X_TIMES_STATE: 
            flop_x_times_state(&ctxt);
            curr_state = TURN_X_TIMES_STATE;
            break;

        case TURN_STATE: 
            switch(turn_state(&ctxt)){
                case NEXT_DEAL_INPUT: 
                    curr_state = RIVER_STATE;
                    break;
                case NEXT_HAND_INPUT: 
                    curr_state = NEXT_HAND_STATE; 
                    break;
                case RUN_IT_INPUT: 
                    curr_state = RIVER_X_TIMES_STATE; 
                    break;
                default: 
                printf("ERROR: wrong input return by turn state"); 
            }
            break;

        case TURN_X_TIMES_STATE: 
            turn_x_times_state(&ctxt);
            curr_state = RIVER_X_TIMES_STATE;
            break;
        
        case RIVER_STATE: 
            river_state(&ctxt);
            curr_state = NEXT_HAND_STATE;
            break;

        case RIVER_X_TIMES_STATE: 
            river_x_times_state(&ctxt);
            curr_state = NEXT_HAND_STATE;
            break;

        case NEXT_HAND_STATE: 
            next_hand_state(&ctxt);
            curr_state = READY_STATE;
            break;
    }
    
}


