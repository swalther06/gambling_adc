#include "break_beam.h"
#include "fsm_internal.h"

#include "stepper.h"
#include "DC_Motor.h"
#include "nhd_lib.h"
#include "buttons.h"
#include "speaker.h"
#include "xmc_common.h"
#include <stdint.h>

//TODO TUNE 
#define TURRET_SCAN_STEP_DELAY_MS 10u 
#define TURRET_DEAL_STEP_DELAY_MS 3u
#define ECCENTRIC_STEP_DELAY_MS 7u 
#define ECCENTRIC_DISPENSE_DEG 170
#define COMMUNITY_DISTANCE_MM 70
#define BOARD_OFFSETS_DEG 10
#define BREAK_BEAM_MIN_BREAK_TIME_US 10000u
#define MAX_FEED_ATTEMPTS 5u 

typedef enum : uint8_t{
    UP_BTN,
    MIDDLE_BTN,
    DOWN_BTN,
} btn_single_t;

//helper functions 

//polls until one singular button is pressed and returns btn_single_t
//NOTE: similtaneous button presses are ignored
static btn_single_t btn_poller(void){
    buttons_t raw;
    while(1){
        raw = buttons_read();
        if(raw.up_pressed && !raw.middle_pressed && !raw.down_pressed) {
            return UP_BTN;
        }

        if(!raw.up_pressed && raw.middle_pressed && !raw.down_pressed) {
            return MIDDLE_BTN;
        }

        if(!raw.up_pressed && !raw.middle_pressed && raw.down_pressed) {
            return DOWN_BTN;
        }
    }
}

//displays menu select for up to 4 options and returns row number of selected option
//NOTE: count must be greater than 0 and less than or equal to 4
static uint8_t menu_select(const char *const options[], uint8_t count){
    if(count > NHD_LCD_ROWS){count = NHD_LCD_ROWS;}

    NHD_LCD_Clear();
    for(uint8_t row = 0; row < count; ++row){
        NHD_LCD_SetCursor(row, 1); NHD_LCD_Print(options[row]); 
    }

    uint8_t cursor_row = 0;
    NHD_LCD_SetCursor(0, 0); NHD_LCD_PutByte(0x7E);
 
    while(1){
        switch(btn_poller()){
            case UP_BTN: 
                if(cursor_row > 0){
                    NHD_LCD_SetCursor(cursor_row, 0); NHD_LCD_PutChar(' ');
                    --cursor_row;
                    NHD_LCD_SetCursor(cursor_row, 0); NHD_LCD_PutByte(0x7E);
                }
                break; 
            case DOWN_BTN: 
                if(cursor_row < count-1){
                    NHD_LCD_SetCursor(cursor_row, 0); NHD_LCD_PutChar(' ');
                    ++cursor_row;
                    NHD_LCD_SetCursor(cursor_row, 0); NHD_LCD_PutByte(0x7E);
                }
                break; 
            case MIDDLE_BTN: 
                return cursor_row; 
        }
    }
}

//displays count select and returns selected count value 
//NOTE: unit can be at most 7 characters.
static uint8_t count_select(const char* const unit, const uint8_t lower_inclusive, const uint8_t upper_inclusive){
    uint8_t count = lower_inclusive; 

    NHD_LCD_Clear();
    NHD_LCD_Print("Select # of "); NHD_LCD_Print(unit); NHD_LCD_Print(":");
    NHD_LCD_SetCursor(1, 0); NHD_LCD_PrintUint8(count);
    NHD_LCD_SetCursor(2, 0); NHD_LCD_Print("Up/Down to change");
    NHD_LCD_SetCursor(3, 0); NHD_LCD_Print("Middle to confirm");

    while(true){
        switch(btn_poller()){
            case UP_BTN: 
                if(count < upper_inclusive){count++;}
                NHD_LCD_SetCursor(1, 0); NHD_LCD_PrintUint8(count); 
                break; 
            case DOWN_BTN: 
                if(count > lower_inclusive){count--;}
                NHD_LCD_SetCursor(1, 0); NHD_LCD_PrintUint8(count); 
                break; 
            case MIDDLE_BTN: 
                return count;
        }
    }
}

//converts flywheel distance (mm) to shoot to duty cycle 
static float distance_to_duty(uint16_t dis){
    return dis / 300.0f;  //TODO CALIBRATE
}

static int64_t wrap_deg(int64_t deg){
    int64_t wrapped = deg % 360;                    
    return (wrapped < 0) ? wrapped + 360 : wrapped; 
}

//move eccentric motor backwards until break beam is cleared and changes that position to 0
static void eccentric_home(ctxt_t *ctx){
     while(BREAK_BEAM_BLOCKED == break_beam_read(ctx->eccentric_break_beam)){
        stepper_increment(ctx->eccentric, STEPPER_DIR_REV, ECCENTRIC_STEP_DELAY_MS);
    }
    stepper_zero_position(ctx->eccentric);
}

//strokes the eccentric once and returns true if a card crossed the flywheel break beam
static bool feed_card(ctxt_t *ctx){
    //discard any stale capture so that we know the capture occured from the card breaking the beam
    (void)break_beam_capture_read(ctx->flywheel_break_beam); 

    stepper_reposition(ctx->eccentric, ECCENTRIC_DISPENSE_DEG, ECCENTRIC_STEP_DELAY_MS);
    XMC_Delay(100);
    eccentric_home(ctx);

    return break_beam_capture_read(ctx->flywheel_break_beam) >= BREAK_BEAM_MIN_BREAK_TIME_US;
}

//sets flywheel speed for dis, turns to ang degrees, and dispenses one card. 
//NOTE: the flywheel does NOT stop after this function returns. must be explicitly stopped
//      the angle is wrapped into [0,360) 
static void deal_card(ctxt_t *ctx, int64_t ang, uint16_t dis){
    float target_duty = distance_to_duty(dis); 
    dc_motor_set_duty_cycle(&ctx->flywheel, target_duty); 
    stepper_reposition(ctx->turret, wrap_deg(ang), TURRET_DEAL_STEP_DELAY_MS); 

    uint8_t attempts = 0;
    while(!feed_card(ctx)){
        if(++attempts >= MAX_FEED_ATTEMPTS){
            return;
        }
    } 
}


//state functions 

//takes user input for game selection and player count
void config_state(ctxt_t *ctx){
    //choose game 
    const char* const game_names[] = {"Texas Hold'em",
                                      "Euchre"}; 
    switch(menu_select(game_names, 2)){
        case 0: 
            ctx->game = POKER_GAME;
            break;
        case 1: 
            ctx->game = EUCHRE_GAME;
            break;
    }

    ctx->player_count = count_select("Players", MIN_PLAYERS_HOLDEM, MAX_PLAYERS_HOLDEM);
}

bool scan_state(ctxt_t *ctx){
    //MAKE SURE TO NEVER TRUN MORE THAN 360
    //scan for people 

    //determine distance and angle of players 

    //return true if actual == detected
    
    //DUMMY IMPLEMENTATION 
    for(uint8_t i = 0; i < ctx->player_count; ++i){
        ctx->players[i].angular_position = (int64_t)i * 180 / ctx->player_count;
        ctx->players[i].linear_distance  = 150; 
    }
    return true; 
}

//waits for deal button to be pressed 
void ready_state(ctxt_t *ctx){
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Load deck and press middle to deal"); 

    eccentric_home(ctx);

    while(MIDDLE_BTN != btn_poller()){}
}

//deals cards to players
void deal_players_state(ctxt_t *ctx){
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Dealing..."); 

    for(uint8_t i = 0; i < 2; ++i){
        for(uint8_t j = 0; j < ctx->player_count ; ++j){
            uint8_t dlr_to_abs_idx = (j + 1 + ctx->dealer_idx) % ctx->player_count;
            deal_card(ctx, ctx->players[dlr_to_abs_idx].angular_position, ctx->players[dlr_to_abs_idx].linear_distance);
        }
    }

    XMC_Delay(1000); //for cards that need time to catch onto flywheel
    dc_motor_set_duty_cycle(&ctx->flywheel, 0.0f);
}

input_t preflop_state(ctxt_t *ctx){
    static const char* const input_options[] = {"Show Flop",
                                                "Next Hand",
                                                "Run it",
                                                "Misdeal"}; 

    switch(menu_select(input_options, 4)){
        case 0: 
            return NEXT_DEAL_INPUT;
        case 1: 
            return NEXT_HAND_INPUT;
        case 2: 
            ctx->run_out_count = count_select("Runs", 1, MAX_RUNS);
            return RUN_IT_INPUT;
        case 3: 
            return MISDEAL_INPUT;
    }

    return MISDEAL_INPUT; //to prevent compiler warning
}

input_t flop_state(ctxt_t *ctx){
    //deal 3 cards for flop (to dealer position for now)
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Dealing Flop..."); 
    for(uint8_t i = 0; i < 3; ++i){
        deal_card(ctx, ctx->players[ctx->dealer_idx].angular_position, COMMUNITY_DISTANCE_MM); 
    }
    XMC_Delay(1000); //for cards that need time to catch onto flywheel
    dc_motor_set_duty_cycle(&ctx->flywheel, 0.0f);

    //wait for button press decision
    static const char* const input_options[] = {"Show Turn",
                                                "Next Hand",
                                                "Run it"}; 

    switch(menu_select(input_options, 3)){
        case 0: 
            return NEXT_DEAL_INPUT;
        case 1: 
            return NEXT_HAND_INPUT;
        case 2: 
            ctx->run_out_count = count_select("Runs", 1, MAX_RUNS);
            return RUN_IT_INPUT;
    }

    return NEXT_HAND_INPUT; //to prevent compiler warning
}

void flop_x_times_state(ctxt_t *ctx){
    //deal flop x times 
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Running It Out..."); 
    for(uint8_t board = 0; board < ctx->run_out_count; ++board){
        int64_t board_offset = board * BOARD_OFFSETS_DEG;
        for(uint8_t cards = 0; cards < 3; ++cards){
            deal_card(ctx, ctx->players[ctx->dealer_idx].angular_position + board_offset, COMMUNITY_DISTANCE_MM);
        }
    }
    //note that motor is left running for turn and river
}

input_t turn_state(ctxt_t *ctx){
    //deal 1 card for turn (to dealer position for now)
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Dealing Turn..."); 
    deal_card(ctx, ctx->players[ctx->dealer_idx].angular_position, COMMUNITY_DISTANCE_MM);
    XMC_Delay(1000); //for cards that need time to catch onto flywheel
    dc_motor_set_duty_cycle(&ctx->flywheel, 0.0f);

    //wait for button press decision
    static const char* const input_options[] = {"Show River",
                                                "Next Hand",
                                                "Run it"}; 

    switch(menu_select(input_options, 3)){
        case 0: 
            return NEXT_DEAL_INPUT;
        case 1: 
            return NEXT_HAND_INPUT;
        case 2: 
            ctx->run_out_count = count_select("Runs", 1, MAX_RUNS);
            return RUN_IT_INPUT;
    }

    return NEXT_HAND_INPUT; //to prevent compiler warning
}

void turn_x_times_state(ctxt_t *ctx){
    //deal turn x times 
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Running It Out..."); 
    for(uint8_t board = 0; board < ctx->run_out_count; ++board){
        int64_t board_offset = board * BOARD_OFFSETS_DEG;
        deal_card(ctx, ctx->players[ctx->dealer_idx].angular_position + board_offset, COMMUNITY_DISTANCE_MM);
    }
    //note that motor is left running for river
}

void river_state(ctxt_t *ctx){
    //deal 1 card for river (to dealer position for now)
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Dealing River..."); 
    deal_card(ctx, ctx->players[ctx->dealer_idx].angular_position, COMMUNITY_DISTANCE_MM);
    XMC_Delay(1000); //for cards that need time to catch onto flywheel
    dc_motor_set_duty_cycle(&ctx->flywheel, 0.0f);

    static const char* const input_options[] = {"Next Hand"};
    (void)menu_select(input_options, 1);
}

void river_x_times_state(ctxt_t *ctx){
    //deal river x times 
    NHD_LCD_Clear();
    NHD_LCD_PrintWrapped("Running It Out..."); 
    for(uint8_t board = 0; board < ctx->run_out_count; ++board){
        int64_t board_offset = board * BOARD_OFFSETS_DEG;
        deal_card(ctx, ctx->players[ctx->dealer_idx].angular_position + board_offset, COMMUNITY_DISTANCE_MM);
    }
    XMC_Delay(1000); //for cards that need time to catch onto flywheel
    dc_motor_set_duty_cycle(&ctx->flywheel, 0.0f);

    static const char* const input_options[] = {"Next Hand"};
    (void)menu_select(input_options, 1);
}

void next_hand_state(ctxt_t *ctx){
    ctx->dealer_idx = (ctx->dealer_idx + 1) % ctx->player_count;
}

