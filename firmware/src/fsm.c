#include "fsm.h"
#include "rpi_comms.h"
#include "SEGGER_RTT.h"
#include "cy_utils.h"

static const uint32_t track_speed[4] = TRACK_SPEEDS;

state_t state_idle_run(fsm_ctxt_t *ctxt) {
    if (ctxt->start_scan) {
        ctxt->start_scan = 0;
        ctxt->to_rpi.reset = false;
        return STATE_FOLLOW;
    }

    ctxt->start_step_pos = stepper_get_position_steps(ctxt->turret);
    return STATE_IDLE;


}


state_t state_follow_run(fsm_ctxt_t *ctxt) {
    int64_t step_pos = stepper_get_position_steps(ctxt->turret);
    int64_t steps_turned = step_pos - ctxt->start_step_pos;
    int64_t rev_steps = stepper_get_revolution_steps(ctxt->turret); // gearbox adjusted

    if (steps_turned >= rev_steps || steps_turned <= -rev_steps) {// full rotation
        stepper_stop(ctxt->turret);
        ctxt->start_step_pos = step_pos;
        ctxt->to_rpi.reset = true;
        return STATE_DONE;
    }

    // between Pi messages the stepper keeps doing what the last message asked
    if (!ctxt->rpi_rd_valid)
        return STATE_FOLLOW;

    const rpi_inp_t *in = &ctxt->from_rpi;

    if (in->player || in->skip) {
        if (in->player && ctxt->num_players < MAX_PLAYERS)
            ctxt->player_angles[ctxt->num_players++] = step_pos;
        
        ctxt->advance_start = step_pos;
        ctxt->to_rpi.reset = true;
        stepper_run(ctxt->turret, ctxt->to_rpi.dir, ADVANCE_SPEED);
        return STATE_ADVANCE;
    }

    if (in->left)
        stepper_run(ctxt->turret, DIRECTION_CCW, track_speed[in->speed & 0x3]);
    else if (in->right)
        stepper_run(ctxt->turret, DIRECTION_CW, track_speed[in->speed & 0x3]);
    else if (in->center)
        stepper_stop(ctxt->turret);
    else // no target: keep scanning
        stepper_run(ctxt->turret, ctxt->to_rpi.dir, SCAN_SPEED);

    return STATE_FOLLOW;
}


state_t state_advance_run(fsm_ctxt_t *ctxt) {
    int64_t steps_turned = stepper_get_position_steps(ctxt->turret) - ctxt->advance_start;

    // still moving past the player/bystander (started when FOLLOW entered this state)
    if (steps_turned < ADVANCE_STEP_MARGIN && steps_turned > -ADVANCE_STEP_MARGIN)
        return STATE_ADVANCE;

    stepper_stop(ctxt->turret);

    // keep reset high until a fresh message shows the Pi has dropped player/skip
    if (!ctxt->rpi_rd_valid || ctxt->from_rpi.player || ctxt->from_rpi.skip)
        return STATE_ADVANCE;

    ctxt->to_rpi.reset = false;
    return STATE_FOLLOW;
}


state_t state_done_run(fsm_ctxt_t *ctxt) {
    stepper_stop(ctxt->turret);
    return STATE_DONE;
}





typedef state_t (*state_fn)(fsm_ctxt_t *);

static const state_fn state_table[STATE_COUNT] = {
    [STATE_IDLE] = state_idle_run,
    [STATE_FOLLOW] = state_follow_run,
    [STATE_ADVANCE] = state_advance_run,
    [STATE_DONE] = state_done_run,
};

static state_t current = STATE_IDLE;

void fsm_step(fsm_ctxt_t *ctxt) {
    current = state_table[current](ctxt);
}


void context_init(fsm_ctxt_t *ctxt) {
    ctxt->turret = stepper_factory(XMC_GPIO_PORT1, 0,   // DIR
                                   XMC_GPIO_PORT1, 1,   // STEP
                                   XMC_GPIO_PORT1, 8,   // SLEEP
                                   TURRET_MOTOR_STEPS, TURRET_GEAR_RATIO);
    CY_ASSERT(ctxt->turret != NULL); // only fails on bad constants or more than 5 steppers
    stepper_init(ctxt->turret);
    ctxt->to_rpi.dir = DIRECTION_CCW; // scan direction (zero would be DIRECTION_STOP)
    ctxt->start_scan = 1;
}




/******************************************************************************
* File Name:   main.c
*
* Description: The FSM
*
* Notes: The GameContext struct is basically the global variables
*           if you have any globals, add them there. It is passed along via a
*           pointer to the one declared in main.
*
******************************************************************************/

#include "cybsp.h"
#include "cy_utils.h"
#include "xmc_gpio.h"
#include "nhd_lib.h"
#include "lidar07.h"
typedef struct {
    bool up_pressed;
    bool middle_pressed;
    bool down_pressed;
} Buttons;

typedef struct {
    bool is_holdem;
    Buttons b;
    uint8_t num_players;
} GameContext;

typedef enum {
    STATE_CONFIG,
    STATE_SCAN,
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
    STATE_COUNT
} State;


// Forward declarations for all state functions
State state_config_run(GameContext *ctx);
State state_scan_run(GameContext *ctx);
State state_ready_run(GameContext *ctx);
State state_deal_run(GameContext *ctx);
State state_idle_run(GameContext *ctx);
State state_next_hand_run(GameContext *ctx);
State state_flop_run(GameContext *ctx);
State state_turn_run(GameContext *ctx);
State state_river_run(GameContext *ctx);
State state_deal_x_flop_run(GameContext *ctx);
State state_deal_x_turn_run(GameContext *ctx);
State state_deal_x_river_run(GameContext *ctx);
State state_eject_deck_run(GameContext *ctx);

void domenu(GameContext *ctx); // Forward declaration for domenu

Buttons checkForUpdate();

typedef State (*StateFunc)(GameContext *ctx);

static const StateFunc state_table[STATE_COUNT] = {
    [STATE_CONFIG]          = state_config_run,
    [STATE_SCAN]            = state_scan_run,
    [STATE_READY]           = state_ready_run,
    [STATE_DEAL]            = state_deal_run,
    [STATE_IDLE]            = state_idle_run,
    [STATE_NEXT_HAND]       = state_next_hand_run,
    [STATE_FLOP]            = state_flop_run,
    [STATE_TURN]            = state_turn_run,
    [STATE_RIVER]           = state_river_run,
    [STATE_DEAL_X_FLOP]     = state_deal_x_flop_run,
    [STATE_DEAL_X_TURN]     = state_deal_x_turn_run,
    [STATE_DEAL_X_RIVER]    = state_deal_x_river_run,
    [STATE_EJECT_DECK]      = state_eject_deck_run,
};

//! Below is where you write the code for each of the states.

State state_config_run(GameContext *ctx) {
    NHD_LCD_Init();
    NHD_LCD_Print("Select Game:");
    NHD_LCD_SetCursor(1,0);
    NHD_LCD_PutByte(0x7E);
    NHD_LCD_Print("Texas Hold'em");
    NHD_LCD_SetCursor(2,0);
    NHD_LCD_Print(" Euchre");

    while(1){
        Buttons b = checkForUpdate();
        if(b.up_pressed){
            if(!ctx->is_holdem){
                NHD_LCD_SetCursor(1,0);
                NHD_LCD_PutByte(0x7E);
                NHD_LCD_SetCursor(2,0);
                NHD_LCD_PutChar(' ');
                ctx->is_holdem = true;
            }
        }

        if(b.middle_pressed){
            break;
        }

        if(b.down_pressed){
            if(ctx->is_holdem){
                NHD_LCD_SetCursor(1,0);
                NHD_LCD_PutChar(' ');
                NHD_LCD_SetCursor(2,0);
                NHD_LCD_PutByte(0x7E);
                ctx->is_holdem = false;
            }
        }
    }

    NHD_LCD_Clear();
    NHD_LCD_Print("Select # of Players:");
    NHD_LCD_SetCursor(1,1);
    NHD_LCD_PrintUint8(ctx->num_players);

    while(1){
        Buttons b = checkForUpdate();
        if(b.up_pressed){
            if(ctx->is_holdem && ctx->num_players < 22) ++(ctx->num_players); // max number of players on one deck is 22
            //else it will be euchre, always print 4, that how many people play euchre
            NHD_LCD_SetCursor(1,1);
            NHD_LCD_PrintUint8(ctx->num_players);
        }
        
        if(b.middle_pressed){
            break;
        }

        if(b.down_pressed){
            //!maybe add wrap around to 22?
            if(ctx->is_holdem && ctx->num_players > 2) --(ctx->num_players); //cant wrap around to 255 players, min of 2 players
            //else it will be euchre, always print 4, that how many people play euchre
            NHD_LCD_SetCursor(1,1);
            NHD_LCD_PrintUint8(ctx->num_players);
        }
    }
    return STATE_SCAN;
}

State state_scan_run(GameContext *ctx) {
    // implement logic for scanning
    // read sensor data, store in data structure
    // move to ready state
    NHD_LCD_Clear();
    NHD_LCD_Print("in scan state");
    XMC_Delay(3000);
    return STATE_READY;
}

State state_ready_run(GameContext *ctx) {
    // implement logic for the ready state
    // print "load deck, and press middle button to cont" or something like that
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Load deck and press middle button to continue.");
    while(1){
        Buttons b = checkForUpdate();
        if(b.middle_pressed){
            return STATE_DEAL;
        }
    }
}

State state_deal_run(GameContext *ctx) {
    // if misdeal, go back to STATE_READY
    // otherwise print "press middle button for flop" and do whats needed for that
    // also implement running it x times (have menu for chosing deal turn or run x times)
    NHD_LCD_Clear();
    NHD_LCD_Print("dealing");
    XMC_Delay(3000);
    return STATE_IDLE;
}

State state_idle_run(GameContext *ctx) {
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
    while(1){
        Buttons b = checkForUpdate();
        if(b.up_pressed){
            if(ctx->is_holdem){
                return STATE_NEXT_HAND; //eject if misdeal
            }
        }

        if(b.middle_pressed){
            if(ctx->is_holdem){
                return STATE_FLOP; 
            }
        }

        if(b.down_pressed){
            if(ctx->is_holdem){
                return STATE_DEAL_X_FLOP;
            }
        }
    }
}

State state_next_hand_run(GameContext *ctx) {
    // increment dealer index
    // proceed to STATE_EJECT_DECK 
    NHD_LCD_Clear();
    NHD_LCD_Print("in next hand state");
    XMC_Delay(3000);
    return STATE_EJECT_DECK;
}
// ! the 6 states below could have logic for misdeals if our thing is bad.
State state_flop_run(GameContext *ctx) {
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
    while(1){
        Buttons b = checkForUpdate();
        if(b.up_pressed){
            if(ctx->is_holdem){
                return STATE_NEXT_HAND;
            }
        }

        if(b.middle_pressed){
            if(ctx->is_holdem){
                return STATE_TURN; 
            }
        }

        if(b.down_pressed){
            if(ctx->is_holdem){
                return STATE_DEAL_X_TURN;
            }
        }
    }
}

State state_turn_run(GameContext *ctx) {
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
    while(1){
        Buttons b = checkForUpdate();
        if(b.up_pressed){
            if(ctx->is_holdem){
                return STATE_NEXT_HAND;
            }
        }

        if(b.middle_pressed){
            if(ctx->is_holdem){
                return STATE_RIVER; 
            }
        }

        if(b.down_pressed){
            if(ctx->is_holdem){
                return STATE_DEAL_X_RIVER;
            }
        }
    }
}

State state_river_run(GameContext *ctx) {
    // go to next hand state on button push
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Press up for next hand");
    while(1){
        Buttons b = checkForUpdate();
        if(b.up_pressed){
            if(ctx->is_holdem){
                return STATE_NEXT_HAND;
            }
        }
    }
}

State state_deal_x_flop_run(GameContext *ctx) {
    // continue button press goes to STATE_DEAL_X_TURN
    return STATE_DEAL_X_TURN;
}

State state_deal_x_turn_run(GameContext *ctx) {
    // continue button press goes to STATE_DEAL_X_RIVER
    return STATE_DEAL_X_RIVER;
}

State state_deal_x_river_run(GameContext *ctx) {
    // continue button press goes to STATE_NEXT_HAND
    return STATE_NEXT_HAND;
}

State state_eject_deck_run(GameContext *ctx) {
    // eject the deck
    // move to STATE_READY
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Take deck out of the holder and press middle to continue");
    XMC_Delay(3000);
    while(1){
        Buttons b = checkForUpdate();
        if(b.middle_pressed){
            if(ctx->is_holdem){
                return STATE_READY;
            }
        }
    }
}


Buttons checkForUpdate(void){
    static bool prev_up = false;
    static bool prev_mid = false;
    static bool prev_down = false;

    /* Active-low check: 0 means the button is physically pressed */
    bool raw_up   = (XMC_GPIO_GetInput(P5_0) == 0);
    bool raw_mid  = (XMC_GPIO_GetInput(P5_2) == 0);
    bool raw_down = (XMC_GPIO_GetInput(P5_4) == 0);

    /* Debounce when any button is pressed */
    if (raw_up || raw_mid || raw_down) {
        XMC_Delay(20);
        raw_up   = (XMC_GPIO_GetInput(P5_0) == 0);
        raw_mid  = (XMC_GPIO_GetInput(P5_2) == 0);
        raw_down = (XMC_GPIO_GetInput(P5_4) == 0);
    }

    Buttons b;
    /* Edge detection: true ONLY on the initial transition from released to pressed */
    b.up_pressed     = (raw_up && !prev_up);
    b.middle_pressed = (raw_mid && !prev_mid);
    b.down_pressed   = (raw_down && !prev_down);

    /* Save states for the next call */
    prev_up   = raw_up;
    prev_mid  = raw_mid;
    prev_down = raw_down;

    return b;
}

void domenu(GameContext *ctx)
{
    NHD_LCD_Init();
    NHD_LCD_Print("Select Game:");
    NHD_LCD_SetCursor(1,0);
    NHD_LCD_PutByte(0x7E);
    NHD_LCD_Print("Texas Hold'em");
    NHD_LCD_SetCursor(2,0);
    NHD_LCD_Print(" Euchre");

    while(1){
        Buttons b = checkForUpdate();
        if(b.up_pressed){
            if(!ctx->is_holdem){
                NHD_LCD_SetCursor(1,0);
                NHD_LCD_PutByte(0x7E);
                NHD_LCD_SetCursor(2,0);
                NHD_LCD_PutChar(' ');
                ctx->is_holdem = true;
            }
        }

        if(b.middle_pressed){
            break;
        }

        if(b.down_pressed){
            if(ctx->is_holdem){
                NHD_LCD_SetCursor(1,0);
                NHD_LCD_PutChar(' ');
                NHD_LCD_SetCursor(2,0);
                NHD_LCD_PutByte(0x7E);
                ctx->is_holdem = false;
            }
        }
    }
    
    NHD_LCD_Clear();
    NHD_LCD_Print("Select # of Players:");
    NHD_LCD_SetCursor(1,1);
    //XMC_Delay(100);
    NHD_LCD_PrintUint8(ctx->num_players);

    while(1){
        Buttons b = checkForUpdate();
        if(b.up_pressed){
            if(ctx->is_holdem && ctx->num_players < 22) ++(ctx->num_players); // max number of players on one deck is 22
            //else it will be euchre, always print 4, that how many people play euchre
            NHD_LCD_SetCursor(1,1);
            NHD_LCD_PrintUint8(ctx->num_players);
        }
        
        if(b.middle_pressed){
            break;
        }

        if(b.down_pressed){
            //!maybe add wrap around to 22?
            if(ctx->is_holdem && ctx->num_players > 2) --(ctx->num_players); //cant wrap around to 255 players, min of 2 players
            //else it will be euchre, always print 4, that how many people play euchre
            NHD_LCD_SetCursor(1,1);
            NHD_LCD_PrintUint8(ctx->num_players);
        }
    }


    // NHD_LCD_Clear();
    // NHD_LCD_Print("All set! Game:");
    // NHD_LCD_SetCursor(1,0);
    // if(is_holdem){
    //     NHD_LCD_Print(" Texas Hold'em");
    // } else {
    //     NHD_LCD_Print(" Euchre");
    // }
    // NHD_LCD_SetCursor(2,0);
    // NHD_LCD_Print("Number of Players:");
    // NHD_LCD_SetCursor(3,0);
    // NHD_LCD_Print(" ");
    // NHD_LCD_PrintUint8(num_players);
}

int main(){
    cybsp_init();
    GameContext ctx;
    ctx.is_holdem = true;
    ctx.num_players = 4;

    Buttons but;
    but.up_pressed = false;
    but.middle_pressed = false;
    but.down_pressed = false;

    ctx.b = but;
    
    State current_state = STATE_CONFIG;
    //State last_state = STATE_COUNT; // useful to detect on-entry logic

    while (1) {
        // Optional: Entry action when switching into a new state
        // if (current_state != last_state) {
        //     on_state_enter(current_state, &ctx);
        //     last_state = current_state;
        // }
        // Run the current state logic
        if (state_table[current_state] != NULL) {
            current_state = state_table[current_state](&ctx);
        }
    }
}
    
