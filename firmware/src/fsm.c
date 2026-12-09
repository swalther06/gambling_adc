#include "fsm.h"
#include "deal.h"
#include "rpi_comms.h"
#include "nhd_lib.h"
#include "buttons.h"
#include "xmc_common.h"
#include "hw_config.h"
#include "audio.h"
#include "speaker.h"
//#include "SEGGER_RTT.h"
#include "cy_utils.h"
#include "cycfg_dmas.h"
#include <stdlib.h>

#include <stdlib.h>
#include <stdio.h>

// fsm_step runs one state per main loop pass.
// The scan states (STATE_SCAN_*) take at most one turret step (blocking, SCAN_STEP_DELAY_MS or TRACK_STEP_DELAY_*_MS)
// per pass and return, so main keeps reading from and writing to the Pi between steps.
// The other states wait on buttons and block; the turret is stopped while they run.

// wait after each step while turning toward a face, for the Pi's speed (RPI_SPEED_*)
static uint32_t track_step_delay_ms(uint8_t speed) {
    return (speed == RPI_SPEED_FAST) ? TRACK_STEP_DELAY_FAST_MS : TRACK_STEP_DELAY_SLOW_MS;
}

static void copy_raw_into_final(fsm_ctxt_t *ctxt) {
    for (uint8_t i = 0; i < ctxt->num_players; ++i) {
        ctxt->final_players[i] = ctxt->raw_players[i];
    }
    ctxt->dealer_index = 0; // seating changed: restart the dealer at seat 0
}

static void select_num_players(fsm_ctxt_t *ctxt) {
    NHD_LCD_Clear();
    NHD_LCD_Print("Select # of Players:");
    NHD_LCD_SetCursor(1,1);
    NHD_LCD_PrintUint8(ctxt->num_players);

    while(1){
        buttons_t b = buttons_read();
        if(b.up_pressed){
            if(ctxt->is_holdem && ctxt->num_players < MAX_HOLDEM_PLAYERS) ++(ctxt->num_players);
            //else it will be euchre, always print 4, that how many people play euchre
            NHD_LCD_SetCursor(1,1);
            NHD_LCD_PrintUint8(ctxt->num_players);
        }

        if(b.middle_pressed){
            break;
        }

        if(b.down_pressed){
            //!maybe add wrap around to 22?
            if(ctxt->is_holdem && ctxt->num_players > MIN_HOLDEM_PLAYERS) --(ctxt->num_players); //cant wrap around to 255 players
            //else it will be euchre, always print 4, that how many people play euchre
            NHD_LCD_SetCursor(1,1);
            NHD_LCD_PrintUint8(ctxt->num_players);
        }
    }
}

// Betting stage timer (no interrupts): each poll waits 1 ms, so the loop count is ~ms.
// Passes where buttons_read() debounces (20 ms) still count as 1, which only matters
// while a button that does nothing in the current stage is held.
// Call round_timer_start right before a hold'em betting loop and round_timer_poll once
// per pass. Euchre is skipped: its idle loop waits through the whole hand.
static void round_timer_start(fsm_ctxt_t *ctxt) {
    ctxt->round_loop_count = 0;
}

static void round_timer_poll(fsm_ctxt_t *ctxt) {
    if (!ctxt->is_holdem) return;
    XMC_Delay(1);
    if (++ctxt->round_loop_count >= ROUND_TIMEOUT_MS) {
        play_sound(&ctxt->speaker, SOUND_NAME_BOO); // non-blocking (DMA)
        ctxt->round_loop_count = 0;                 // boo again in another minute
    }
}

state_t state_config_run(fsm_ctxt_t *ctxt) {
    NHD_LCD_Init();
    NHD_LCD_Print("Select Game:");
    NHD_LCD_SetCursor(1,0);
    NHD_LCD_PutByte(ARROW_CHAR);
    NHD_LCD_Print("Texas Hold'em");
    NHD_LCD_SetCursor(2,0);
    NHD_LCD_Print(" Euchre");

    while(1){
        buttons_t b = buttons_read();
        if(b.up_pressed){
            if(!ctxt->is_holdem){
                NHD_LCD_SetCursor(1,0);
                NHD_LCD_PutByte(ARROW_CHAR);
                NHD_LCD_SetCursor(2,0);
                NHD_LCD_PutChar(' ');
                ctxt->is_holdem = true;
            }
        }

        if(b.middle_pressed){
            break;
        }

        if(b.down_pressed){
            if(ctxt->is_holdem){
                NHD_LCD_SetCursor(1,0);
                NHD_LCD_PutChar(' ');
                NHD_LCD_SetCursor(2,0);
                NHD_LCD_PutByte(ARROW_CHAR);
                ctxt->is_holdem = false;
            }
        }
    }

    select_num_players(ctxt);

    return STATE_SCAN_IDLE;
}


// start of a scan: entered once, after STATE_CONFIG
state_t state_scan_idle_run(fsm_ctxt_t *ctxt) {
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Scan beginning, get in your spots!");
    XMC_Delay(2000);

    NHD_LCD_Clear();
    NHD_LCD_Print("Scanning players...");

    ctxt->players_found = 0;
    ctxt->start_step_pos = stepper_get_position_steps(ctxt->turret);
    ctxt->to_rpi.enable = true;  // Pi turns its camera on
    ctxt->to_rpi.reset = false;  // let the Pi start searching
    write_rpi(&ctxt->to_rpi); // send NOW so auto-exposure has time to settle
    XMC_Delay(1500);
    return STATE_SCAN_FOLLOW;
}


state_t state_scan_follow_run(fsm_ctxt_t *ctxt) {
    int64_t step_pos = stepper_get_position_steps(ctxt->turret);
    int64_t steps_turned = step_pos - ctxt->start_step_pos;
    int64_t rev_steps = stepper_get_revolution_steps(ctxt->turret); // gearbox adjusted

    if ((steps_turned >= rev_steps || steps_turned <= -rev_steps)) {// full rotation: scan done
        ctxt->start_step_pos = step_pos;
        ctxt->to_rpi.reset = true;
        ctxt->to_rpi.enable = false; // Pi turns its camera off
        write_rpi(&ctxt->to_rpi); // send now because next states are blocking
        stepper_reposition(ctxt->turret, 0, STEP_DELAY_MS);

        if (ctxt->players_found != ctxt->num_players) {
            return STATE_MISMATCH_IN_NUM_PLAYERS;
        }
        
        else {
            copy_raw_into_final(ctxt);
            return STATE_CONFIRM_NUM_PLAYERS;
        }
    }

    // from_rpi holds the last message received, so between Pi messages
    // the turret keeps doing what the last message asked
    const rpi_inp_t *in = &ctxt->from_rpi;

    if (in->player || in->skip) {
        if (in->player && ctxt->players_found < MAX_PLAYERS){
            player_info_t *p = &ctxt->raw_players[ctxt->players_found++];
            p->step_pos = step_pos;
            p->distance_mm = DEFAULT_PLAYER_DISTANCE_MM;
            // retry until a valid reading, up to 10 tries; on failure distance_mm keeps the default
            lidar07_err_t lidar_status = LIDAR07_ERR_UART;
            for (int i = 0; i < 10 && lidar_status != LIDAR07_OK; ++i) {
                lidar_status = lidar07_get_distance(ctxt->distance_sensor, &p->distance_mm);
            }
            NHD_LCD_Clear();
            NHD_LCD_Print("Player");
            NHD_LCD_SetCursor(0,7);
            NHD_LCD_PrintUint8(ctxt->players_found);
            NHD_LCD_Print("found!");
            // TEMP: show the lidar reading
            NHD_LCD_SetCursor(1,0);
            if (lidar_status == LIDAR07_OK) {
                char line[21];
                snprintf(line, sizeof(line), "Dist: %u mm", (unsigned)p->distance_mm);
                NHD_LCD_Print(line);
            } else {
                NHD_LCD_Print("distance reading");
                NHD_LCD_SetCursor(2,0);
                NHD_LCD_Print("failed");
            }
        } else if (in->skip) {
            NHD_LCD_Clear();
            NHD_LCD_Print("Skipping...");
        }

        ctxt->advance_start = step_pos;
        ctxt->to_rpi.reset = true;
        return STATE_SCAN_ADVANCE;
    }

    // one step per pass; turning toward a face waits longer after each step at the slow speed
    if (in->left){
        stepper_step(ctxt->turret, DIRECTION_CCW, track_step_delay_ms(in->speed));
    } else if (in->right){
        stepper_step(ctxt->turret, DIRECTION_CW, track_step_delay_ms(in->speed));
    } else if (in->center){
        ; // centered on a face: hold still
    } else // no target: keep scanning
        stepper_step(ctxt->turret, ctxt->to_rpi.dir, SCAN_STEP_DELAY_MS);

    return STATE_SCAN_FOLLOW;
}


state_t state_scan_advance_run(fsm_ctxt_t *ctxt) {
    int64_t steps_turned = stepper_get_position_steps(ctxt->turret) - ctxt->advance_start;

    // move past the player/bystander, one step per pass
    if (steps_turned < ADVANCE_STEP_MARGIN && steps_turned > -ADVANCE_STEP_MARGIN) {
        stepper_step(ctxt->turret, ctxt->to_rpi.dir, SCAN_STEP_DELAY_MS);
        return STATE_SCAN_ADVANCE;
    }

    // keep reset high until a fresh message shows the Pi has dropped player/skip
    if (!ctxt->rpi_rd_valid || ctxt->from_rpi.player || ctxt->from_rpi.skip)
        return STATE_SCAN_ADVANCE;

    ctxt->to_rpi.reset = false;
    return STATE_SCAN_FOLLOW;
}

state_t state_confirm_num_players_run(fsm_ctxt_t *ctxt) {
    NHD_LCD_Clear();
    NHD_LCD_SetCursor(0, 0);
    NHD_LCD_Print("Play with ");
    NHD_LCD_PrintUint8(ctxt->num_players);
    NHD_LCD_Print("players?");
    NHD_LCD_SetCursor(1, 1);
    NHD_LCD_Print("Y-let's run it!");
    NHD_LCD_SetCursor(2, 1);
    NHD_LCD_Print("N-change # players");
    
    // By default, we assume player doesn't
    // want to change number of players
    NHD_LCD_SetCursor(1, 0);
    NHD_LCD_PutByte(ARROW_CHAR);
    bool change_num_players = false;

    while(1) {
        buttons_t b = buttons_read();
        
        // up selects that the player wants to
        // use the displayed number of players
        if (b.up_pressed) {
            if (change_num_players) {
                NHD_LCD_SetCursor(1, 0);
                NHD_LCD_PutByte(ARROW_CHAR);
                NHD_LCD_SetCursor(2, 0);
                NHD_LCD_PutChar(' ');
                change_num_players = false;
            }
        }

        // middle chooses whatever selection cursor points to
        else if (b.middle_pressed) {
            break;
        }

        // down selects that the player wants
        // to change the number of players
        else if (b.down_pressed) {
            // number of players is always 4 for euchre
            // so you can only change num players if in hold em
            if(!change_num_players && ctxt->is_holdem) {
                NHD_LCD_SetCursor(2, 0);
                NHD_LCD_PutByte(ARROW_CHAR);
                NHD_LCD_SetCursor(1, 0);
                NHD_LCD_PutChar(' ');
                change_num_players = true;
            }
        }
    }

    if (change_num_players) {
        return STATE_SELECT_NEW_NUM_PLAYERS;
    }
    else {
        return STATE_READY;
    }
}


state_t state_mismatch_in_num_players_run(fsm_ctxt_t *ctxt) {
    NHD_LCD_Clear();
    NHD_LCD_SetCursor(0, 0);
    NHD_LCD_Print("Num players mismatch");
    NHD_LCD_SetCursor(1, 1);
    NHD_LCD_Print("Expected: ");
    NHD_LCD_PrintUint8(ctxt->num_players);
    NHD_LCD_SetCursor(2, 1);
    NHD_LCD_Print("CV found: ");
    NHD_LCD_PrintUint8(ctxt->players_found);
    NHD_LCD_SetCursor(3, 1);
    NHD_LCD_Print("Rerun scan");

    play_sound(&ctxt->speaker, SOUND_NAME_SPONGEBOB_FAIL);

    
    // By default, we assume player wants to use
    // the number of expected players
    NHD_LCD_SetCursor(1, 0);
    NHD_LCD_PutByte(ARROW_CHAR);
    bool cv_is_right = false;

    while(1) {
        buttons_t b = buttons_read();
        
        // up selects that the player wants to
        // use the expected number of players
        if (b.up_pressed) {
            if (cv_is_right) {
                NHD_LCD_SetCursor(1, 0);
                NHD_LCD_PutByte(ARROW_CHAR);
                NHD_LCD_SetCursor(2, 0);
                NHD_LCD_PutChar(' ');
                cv_is_right = false;
            }
        }

        // middle chooses whatever selection cursor points to
        else if (b.middle_pressed) {
            break;
        }

        // fourth button reruns the scan
        else if (b.misdeal_pressed) {
            return STATE_SCAN_IDLE;
        }

        // down selects that the player wants
        // to use the number of players found by CV
        else if (b.down_pressed) {
            // number of players is always 4 for euchre
            // so you can only trust CV if we're not playing euchre
            // and if CV found a valid number of players
            if(!cv_is_right && ctxt->is_holdem &&
               ctxt->players_found >= MIN_HOLDEM_PLAYERS &&
               ctxt->players_found <= MAX_HOLDEM_PLAYERS) {
                NHD_LCD_SetCursor(2, 0);
                NHD_LCD_PutByte(ARROW_CHAR);
                NHD_LCD_SetCursor(1, 0);
                NHD_LCD_PutChar(' ');
                cv_is_right = true;
            }
        }
    }

    if (cv_is_right) {
        ctxt->num_players = ctxt->players_found;
        // directly copy raw positions into final positions
        copy_raw_into_final(ctxt);
        return STATE_CONFIRM_NUM_PLAYERS;
    }

    // if the player wants to use the expected number of players
    else {
        return STATE_COMPUTE_POSITIONS;
    }
}

static int64_t standard_step(int64_t step_pos, int64_t rev_steps) {
    step_pos = step_pos % rev_steps;
    if (step_pos < 0) {step_pos += rev_steps;}
    return step_pos;
}

state_t state_compute_positions_run(fsm_ctxt_t *ctxt) {
    int64_t rev_steps = stepper_get_revolution_steps(ctxt->turret); // gearbox adjusted
    NHD_LCD_Clear();
    NHD_LCD_SetCursor(0, 0);
    NHD_LCD_PrintWrapped("Computing estimated player positions...");

    player_info_t new_players[MAX_PLAYERS];
    int8_t curr_index = 1;

    if (ctxt->players_found > 0) {
        new_players[0] = ctxt->raw_players[0];
    }

    // if no players found
    else {
        new_players[0].step_pos = 0;
        new_players[0].distance_mm = DEFAULT_PLAYER_DISTANCE_MM;
    }

    // fill in all other positions
    bool angle_found = false;
    int64_t ideal_next_position;
    int64_t ideal_spacing = (int64_t)(rev_steps / (float)(ctxt->num_players));
    int64_t dist_from_anchor;
    for (uint8_t i = 1; i < ctxt->num_players; ++i) {
        dist_from_anchor = (i * rev_steps / ctxt->num_players);
        ideal_next_position = standard_step(new_players[0].step_pos + dist_from_anchor, rev_steps);
        for (uint8_t j = 0; j < ctxt->players_found; ++j) {
            int64_t difference_from_ideal = llabs(standard_step(ctxt->raw_players[j].step_pos, rev_steps) - ideal_next_position);

            // account for wrapping
            if (difference_from_ideal > rev_steps / 2) {
                difference_from_ideal = rev_steps - difference_from_ideal;
            }

            if (difference_from_ideal < ideal_spacing / 2) {
                    new_players[curr_index++] = ctxt->raw_players[j];
                    angle_found = true;
                    break;
            }
        }
        if (!angle_found) {
            new_players[curr_index].step_pos = ctxt->start_step_pos + standard_step(ideal_next_position - ctxt->start_step_pos, rev_steps); // CCW scan: start_step_pos = scan end, scan covered [end, end+rev]
            new_players[curr_index++].distance_mm = DEFAULT_PLAYER_DISTANCE_MM; // not measured
        }
        angle_found = false;
    }

    for (uint8_t i = 0; i < ctxt->num_players; ++i) {
        ctxt->final_players[i] = new_players[i];
    }
    ctxt->dealer_index = 0; // seating changed: restart the dealer at seat 0

    return STATE_CONFIRM_NUM_PLAYERS;
}

state_t state_select_new_num_players_run(fsm_ctxt_t *ctxt) {
    select_num_players(ctxt);
    return STATE_COMPUTE_POSITIONS;
}

state_t state_ready_run(fsm_ctxt_t *ctxt) {
    // implement logic for the ready state
    // print "load deck, and press middle button to cont" or something like that
    ctxt->dispenser_fault = home_card_dispenser(ctxt);
    if (ctxt->dispenser_fault != DISPENSER_OK) return STATE_DISPENSER_FAULT;
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Load deck and press middle button to continue.");
    while(1){
        buttons_t b = buttons_read();
        if(b.middle_pressed){
            return STATE_DEAL;
        }
    }
}

state_t state_deal_run(fsm_ctxt_t *ctxt) {
    // if misdeal, go back to STATE_READY
    // otherwise print "press middle button for flop" and do whats needed for that
    // also implement running it x times (have menu for chosing deal turn or run x times)
    NHD_LCD_Clear();
    NHD_LCD_Print("dealing");
    // to change, make these deal holdem and deal euchre
    if (ctxt->is_holdem) {
        // non-blocking (DMA): the clip plays while the hole cards are dealt
        play_sound(&ctxt->speaker, SOUND_NAME_READY_TO_RUMBLE);
        deal_holdem(ctxt);
    }
    // deal for euchre;
    else if (!ctxt->is_holdem) {
        deal_euchre(ctxt);
    }
    if (ctxt->dispenser_fault != DISPENSER_OK) return STATE_DISPENSER_FAULT;

    XMC_Delay(3000);
    return STATE_IDLE;
}

state_t state_idle_run(fsm_ctxt_t *ctxt) {
    // misdeal button press goes to STATE_DEAL
    // next hand button goes to STATE_NEXT_HAND
    // run it x times goes to STATE_DEAL_X_FLOP
    NHD_LCD_Clear();
    NHD_LCD_Print("Press up for nxt hnd");
    NHD_LCD_SetCursor(1,0);
    NHD_LCD_Print("Press mid to flop");
    NHD_LCD_SetCursor(2,0);
    NHD_LCD_Print("Press down to run");
    NHD_LCD_SetCursor(3,0);
    NHD_LCD_Print("more than once");
    round_timer_start(ctxt); // pre-flop betting
    while(1){
        buttons_t b = buttons_read();
        round_timer_poll(ctxt);
        if(b.misdeal_pressed){
            if(ctxt->is_holdem){
                return STATE_EJECT_DECK;
            }
        }

        if(b.up_pressed){
            return STATE_NEXT_HAND; // both games: move the dealer
        }

        if(b.middle_pressed){
            if(ctxt->is_holdem){
                return STATE_FLOP;
            }
        }

        if(b.down_pressed){
            if(ctxt->is_holdem){
                return STATE_DEAL_X_FLOP;
            }
        }
    }
}

state_t state_next_hand_run(fsm_ctxt_t *ctxt) {
    increment_dealer_index(ctxt);
    return STATE_EJECT_DECK;
}

// ! the 6 states below could have logic for misdeals if our thing is bad.
state_t state_flop_run(fsm_ctxt_t *ctxt) {
    
    deal_flop(ctxt);
    if (ctxt->dispenser_fault != DISPENSER_OK) return STATE_DISPENSER_FAULT;

    // deal either turn or deal turn x times
    // or if next hand button is pressed go to STATE_NEXT_HAND
    NHD_LCD_Clear();
    NHD_LCD_Print("Press up for nxt hnd");
    NHD_LCD_SetCursor(1,0);
    NHD_LCD_Print("Press middle to turn");
    NHD_LCD_SetCursor(2,0);
    NHD_LCD_Print("Press down to turn");
    NHD_LCD_SetCursor(3,0);
    NHD_LCD_Print("more than once");
    round_timer_start(ctxt); // flop betting
    while(1){
        buttons_t b = buttons_read();
        round_timer_poll(ctxt);
        if(b.up_pressed){
            if(ctxt->is_holdem){
                return STATE_NEXT_HAND;
            }
        }

        if(b.middle_pressed){
            if(ctxt->is_holdem){
                return STATE_TURN;
            }
        }

        if(b.down_pressed){
            if(ctxt->is_holdem){
                return STATE_DEAL_X_TURN;
            }
        }
    }
}

state_t state_turn_run(fsm_ctxt_t *ctxt) {
    
    deal_turn(ctxt);
    if (ctxt->dispenser_fault != DISPENSER_OK) return STATE_DISPENSER_FAULT;

    //deal rither river or deal river x times
    // or if next hand button is pressed go to STATE_NEXT_HAND
    NHD_LCD_Clear();
    NHD_LCD_Print("Press up for nxt hnd");
    NHD_LCD_SetCursor(1,0);
    NHD_LCD_Print("Press mid for river");
    NHD_LCD_SetCursor(2,0);
    NHD_LCD_Print("Press down to river");
    NHD_LCD_SetCursor(3,0);
    NHD_LCD_Print("more than once");
    round_timer_start(ctxt); // turn betting
    while(1){
        buttons_t b = buttons_read();
        round_timer_poll(ctxt);
        if(b.misdeal_pressed){
            if(ctxt->is_holdem){
                return STATE_EJECT_DECK;
            }
        }

        if(b.up_pressed){
            if(ctxt->is_holdem){
                return STATE_NEXT_HAND;
            }
        }

        if(b.middle_pressed){
            if(ctxt->is_holdem){
                return STATE_RIVER;
            }
        }

        if(b.down_pressed){
            if(ctxt->is_holdem){
                return STATE_DEAL_X_RIVER;
            }
        }
    }
}

state_t state_river_run(fsm_ctxt_t *ctxt) {
    
    deal_river(ctxt);
    if (ctxt->dispenser_fault != DISPENSER_OK) return STATE_DISPENSER_FAULT;

    // go to next hand state on button push
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Press up for next hand");
    round_timer_start(ctxt); // river betting
    while(1){
        buttons_t b = buttons_read();
        round_timer_poll(ctxt);
        if(b.up_pressed){
            if(ctxt->is_holdem){
                return STATE_NEXT_HAND;
            }
        }
    }
}

state_t state_deal_x_flop_run(fsm_ctxt_t *ctxt) {
    // continue button press goes to STATE_DEAL_X_TURN
    return STATE_DEAL_X_TURN;
}

state_t state_deal_x_turn_run(fsm_ctxt_t *ctxt) {
    // continue button press goes to STATE_DEAL_X_RIVER
    return STATE_DEAL_X_RIVER;
}

state_t state_deal_x_river_run(fsm_ctxt_t *ctxt) {
    // continue button press goes to STATE_NEXT_HAND
    return STATE_NEXT_HAND;
}

state_t state_eject_deck_run(fsm_ctxt_t *ctxt) {
    // eject the deck
    // move to STATE_READY
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Take deck out of the holder and press middle to continue");
    XMC_Delay(3000);
    while(1){
        buttons_t b = buttons_read();
        if(b.middle_pressed){
            return STATE_READY; // both games
        }
    }
}

state_t state_dispenser_fault_run(fsm_ctxt_t *ctxt) {
    NHD_LCD_Clear();
    if (ctxt->dispenser_fault == DISPENSER_JAMMED) {
        NHD_LCD_PrintWrapped("Card dispenser jammed. Clear it and press middle to continue");
    } else {
        NHD_LCD_PrintWrapped("No card detected. Check the deck and press middle to continue");
    }
    ctxt->dispenser_fault = DISPENSER_OK;
    XMC_Delay(3000);
    while(1){
        buttons_t b = buttons_read();
        if(b.middle_pressed){
            return STATE_READY;
        }
    }
}


typedef state_t (*state_fn)(fsm_ctxt_t *);

static const state_fn state_table[STATE_COUNT] = {
    [STATE_CONFIG]                  = state_config_run,
    [STATE_SCAN_IDLE]               = state_scan_idle_run,
    [STATE_SCAN_FOLLOW]             = state_scan_follow_run,
    [STATE_SCAN_ADVANCE]            = state_scan_advance_run,
    [STATE_CONFIRM_NUM_PLAYERS]     = state_confirm_num_players_run,
    [STATE_MISMATCH_IN_NUM_PLAYERS] = state_mismatch_in_num_players_run,
    [STATE_COMPUTE_POSITIONS]       = state_compute_positions_run,
    [STATE_SELECT_NEW_NUM_PLAYERS]  = state_select_new_num_players_run,
    [STATE_READY]                   = state_ready_run,
    [STATE_DEAL]                    = state_deal_run,
    [STATE_IDLE]                    = state_idle_run,
    [STATE_NEXT_HAND]               = state_next_hand_run,
    [STATE_FLOP]                    = state_flop_run,
    [STATE_TURN]                    = state_turn_run,
    [STATE_RIVER]                   = state_river_run,
    [STATE_DEAL_X_FLOP]             = state_deal_x_flop_run,
    [STATE_DEAL_X_TURN]             = state_deal_x_turn_run,
    [STATE_DEAL_X_RIVER]            = state_deal_x_river_run,
    [STATE_EJECT_DECK]              = state_eject_deck_run,
    [STATE_DISPENSER_FAULT]         = state_dispenser_fault_run,
};

static state_t current = STATE_CONFIG;

void fsm_step(fsm_ctxt_t *ctxt) {
    current = state_table[current](ctxt);
}


void context_init(fsm_ctxt_t *ctxt) {
    XMC_Delay(3000);
    ctxt->is_holdem = true;
    ctxt->num_players = DEFAULT_NUM_PLAYERS;
    ctxt->dealer_index = 0;

    ctxt->turret = stepper_factory(XMC_GPIO_PORT1, 0,   // DIR
                                   XMC_GPIO_PORT1, 1,   // STEP
                                   XMC_GPIO_PORT1, 8,   // SLEEP
                                   TURRET_MOTOR_STEPS, TURRET_GEAR_RATIO);
    CY_ASSERT(ctxt->turret != NULL); // only fails on bad constants or more than 5 steppers
    stepper_init(ctxt->turret);

    ctxt->card_dispenser = stepper_factory(XMC_GPIO_PORT3, 12,   // DIR
                                           XMC_GPIO_PORT0, 12,   // STEP
                                           XMC_GPIO_PORT0, 15,   // SLEEP
                                           CARD_DISPENSE_MOTOR_STEPS, CARD_DISPENSE_GEAR_RATIO);
    CY_ASSERT(ctxt->card_dispenser != NULL); // only fails on bad constants or more than 5 steppers
    stepper_init(ctxt->card_dispenser);

    dc_motor_config_t flywheel_config = {  ccu4_0_HW,
                                           DC_MOTOR_SLICE_HW,
                                           XMC_CCU4_SHADOW_TRANSFER_SLICE_0 << (4U * DC_MOTOR_SLICE_NUM),
                                           FLYWHEEL_RAMP_TIME_S,
                                           DBH12V_MAX_DUTY,
                                           DBH12V_PWM_FREQ_HZ};
    bool flywheel_ok = dc_motor_init(&ctxt->flywheel, &flywheel_config);
    CY_ASSERT(flywheel_ok); // init is outside the assert so Release builds still run it
    (void)flywheel_ok;

    // flywheel break beam on P1.10, timed by CCU41 slice 2 (same wiring as fix-fsm-rewrite)
    ctxt->flywheel_break_beam = break_beam_factory_capture(XMC_GPIO_PORT1, 10,
                                                           CCU41, CCU41_CC42,
                                                           2U, CCU41_IN2_P1_10);
    CY_ASSERT(ctxt->flywheel_break_beam != NULL);
    break_beam_init(ctxt->flywheel_break_beam);

    ctxt->card_dispenser_break_beam = break_beam_factory(XMC_GPIO_PORT3, 15);
    CY_ASSERT(ctxt->card_dispenser_break_beam != NULL);
    break_beam_init(ctxt->card_dispenser_break_beam);


    ctxt->to_rpi.dir = DIRECTION_CCW; // scan direction (zero would be DIRECTION_STOP)
    ctxt->to_rpi.reset = true;        // Pi holds in IDLE until STATE_SCAN_IDLE starts a scan
    ctxt->to_rpi.enable = false;

    speaker_config_t speaker_cfg = {
        &SPEAKER_DMA_config, SPEAKER_DMA_HW, SPEAKER_DMA_NUM,
        SPEAKER_DAC_HW, SPEAKER_DAC_NUM
    };
    bool speaker_ok = speaker_init(&ctxt->speaker, &speaker_cfg);
    CY_ASSERT(speaker_ok);
    (void)speaker_ok;

    // // TEMPORARY speaker test: the second FAH starts after the first clip's full 16-block
    // // list (~8.2 s) has finished; silence on the second one means LLP_SRC_EN isn't re-armed
    // play_sound(&ctxt->speaker, SOUND_NAME_FAH);
    // XMC_Delay(10000);
    // play_sound(&ctxt->speaker, SOUND_NAME_FAH);
    // XMC_Delay(3000);

    static const lidar07_config_t lidar_cfg = {.channel   = LIDAR07_0_UART_HW}; // static: the driver keeps this pointer
    volatile lidar07_err_t status = lidar07_init(&ctxt->distance_sensor, &lidar_cfg);
    if (status != LIDAR07_OK) {
        CY_ASSERT(0);
    }
}
