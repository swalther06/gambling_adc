#include "deal.h"

// turret angle (degrees) for community cards: same spot as +90, but kept inside the
// scan's 0 to -360 range so the turret never swings more than one turn (wires)
#define BOARD_ANGLE_DEG -0
#define DISPENSE_ORIGINAL_POSITION 0U
#define DISPENSE_FORWARD_POSITION 170U

// how long point_at_dealer holds the turret on the new dealer, at minimum
// (turn_to_player adds its own 500 ms on top)
#define DEALER_POINT_HOLD_MS 3000U

void stop_flywheel(fsm_ctxt_t *context) {
    dc_motor_set_duty_cycle(&(context->flywheel), 0.0f);
}

void increment_dealer_index(fsm_ctxt_t *context) {
    context->dealer_index = (context->dealer_index + 1) % context->num_players;
}

static void deal_one_card(fsm_ctxt_t * context, float distance) {
    dc_motor_set_duty_cycle(&(context->flywheel), distance);
    stepper_reposition(context->card_dispenser, DISPENSE_ORIGINAL_POSITION, STEP_DELAY_MS);
    stepper_reposition(context->card_dispenser, DISPENSE_FORWARD_POSITION, STEP_DELAY_MS);
}

static void turn_to_player(fsm_ctxt_t *context, int64_t angle) {
    // angle is in steps (from the scan); stepper_reposition wants degrees
    stepper_reposition(context->turret, angle * 360 / stepper_get_revolution_steps(context->turret), STEP_DELAY_MS);
}

void point_at_dealer(fsm_ctxt_t *context) {
    turn_to_player(context, context->final_positions[context->dealer_index]);
    XMC_Delay(DEALER_POINT_HOLD_MS);
}

void deal_holdem(fsm_ctxt_t *context) {
    for (uint8_t round = 0; round < 2; ++round) {
        for (uint8_t i = 0; i < context->num_players; ++i) {
            turn_to_player(context, context->final_positions[i]);
            deal_one_card(context, 0.3f);
        }
    }
    stop_flywheel(context);
}

void deal_euchre(fsm_ctxt_t *context) {
    if (context->players_found < 4) return; // euchre needs 4 scanned players
    turn_to_player(context, context->final_positions[0]);
    for (uint8_t i = 0; i < 3; ++i) {
        deal_one_card(context, 0.5f);
    }
    turn_to_player(context, context->final_positions[1]);
    for (uint8_t i = 0; i < 2; ++i) {
        deal_one_card(context, 0.5f);
    }
    turn_to_player(context, context->final_positions[2]);
    for (uint8_t i = 0; i < 3; ++i) {
        deal_one_card(context, 0.5f);
    }
    turn_to_player(context, context->final_positions[3]);
    for (uint8_t i = 0; i < 2; ++i) {
        deal_one_card(context, 0.5f);
    }
    turn_to_player(context, context->final_positions[0]);
    for (uint8_t i = 0; i < 2; ++i) {
        deal_one_card(context, 0.5f);
    }
    turn_to_player(context, context->final_positions[1]);
    for (uint8_t i = 0; i < 3; ++i) {
        deal_one_card(context, 0.5f);
    }
    turn_to_player(context, context->final_positions[2]);
    for (uint8_t i = 0; i < 2; ++i) {
        deal_one_card(context, 0.5f);
    }
    turn_to_player(context, context->final_positions[3]);
    for (uint8_t i = 0; i < 3; ++i) {
        deal_one_card(context, 0.5f);
    }
    stop_flywheel(context);
}

void deal_flop(fsm_ctxt_t *context) {
    stepper_reposition(context->turret, BOARD_ANGLE_DEG, STEP_DELAY_MS);
    for (uint8_t i = 0; i < 3; ++i) {
        deal_one_card(context, 0.5f);
    }
    stop_flywheel(context);
}

void deal_turn(fsm_ctxt_t *context) {
    stepper_reposition(context->turret, BOARD_ANGLE_DEG, STEP_DELAY_MS);
    deal_one_card(context, 0.5f);
    stop_flywheel(context);
}

void deal_river(fsm_ctxt_t *context) {
    stepper_reposition(context->turret, BOARD_ANGLE_DEG, STEP_DELAY_MS);
    deal_one_card(context, 0.5f);
    stop_flywheel(context);
}