#include "deal.h"

// turret angle (degrees) for community cards: same spot as +90, but kept inside the
// scan's 0 to -360 range so the turret never swings more than one turn (wires)
#define BOARD_ANGLE_DEG -0
#define DISPENSE_ORIGINAL_POSITION 0U
#define DISPENSE_FORWARD_POSITION 170U
#define DUTY_MIDDLE_CARDS 0.4f

// how long point_at_dealer holds the turret on the new dealer, at minimum
// (turn_to_player adds its own 500 ms on top)
#define DEALER_POINT_HOLD_MS 3000U

// flywheel duty vs player distance: linear between these two points, clamped outside them.
// MAX_DEAL_DUTY caps the throw so a bad lidar reading deals short, not off the table.
// TODO tune on hardware (placeholders match the old fixed duties of 0.3 and 0.5)
#define MIN_DEAL_DISTANCE_MM 300U
#define MAX_DEAL_DISTANCE_MM 1000U
#define MIN_DEAL_DUTY 0.3f
#define MAX_DEAL_DUTY 0.7f

void stop_flywheel(fsm_ctxt_t *ctxt) {
    dc_motor_set_duty_cycle(&(ctxt->flywheel), 0.0f);
}

void increment_dealer_index(fsm_ctxt_t *context) {
    context->dealer_index = (context->dealer_index + 1) % context->num_players;
}

static void deal_one_card(fsm_ctxt_t * ctxt, float distance) {
    dc_motor_set_duty_cycle(&(ctxt->flywheel), distance);
    stepper_reposition(ctxt->card_dispenser, DISPENSE_ORIGINAL_POSITION, STEP_DELAY_MS);
    stepper_reposition(ctxt->card_dispenser, DISPENSE_FORWARD_POSITION, STEP_DELAY_MS);
}

static void deal_cards(fsm_ctxt_t *ctxt, float distance, uint8_t num_cards) {
    for (uint8_t i = 0; i < num_cards; ++i) {
        deal_one_card(ctxt, distance);
    }
}

static void turn_to_player(fsm_ctxt_t *ctxt, int64_t angle) {
    // angle is in steps (from the scan); stepper_reposition wants degrees
    stepper_reposition(ctxt->turret, angle * 360 / stepper_get_revolution_steps(ctxt->turret), STEP_DELAY_MS);
}

void point_at_dealer(fsm_ctxt_t *context) {
    turn_to_player(context, context->final_players[context->dealer_index].step_pos);
    XMC_Delay(DEALER_POINT_HOLD_MS);
}

// flywheel duty for a player distance_mm away
static float distance_to_duty(uint16_t distance_mm) {
    if (distance_mm <= MIN_DEAL_DISTANCE_MM) return MIN_DEAL_DUTY;
    if (distance_mm >= MAX_DEAL_DISTANCE_MM) return MAX_DEAL_DUTY;
    float t = (float)(distance_mm - MIN_DEAL_DISTANCE_MM) / (float)(MAX_DEAL_DISTANCE_MM - MIN_DEAL_DISTANCE_MM);
    return MIN_DEAL_DUTY + t * (MAX_DEAL_DUTY - MIN_DEAL_DUTY);
}

void deal_holdem(fsm_ctxt_t *ctxt) {
    for (uint8_t round = 0; round < 2; ++round) {
        for (uint8_t i = 0; i < ctxt->num_players; ++i) {
            turn_to_player(ctxt, ctxt->final_players[i].step_pos);
            deal_one_card(ctxt, distance_to_duty(ctxt->final_players[i].distance_mm));
        }
    }
    stop_flywheel(ctxt);
}

void deal_euchre(fsm_ctxt_t *ctxt) {
    if (ctxt->num_players < 4) return; // euchre needs 4 players in final_players

    // cards per player in each round: 3-2-3-2, then 2-3-2-3 (5 each)
    static const uint8_t euchre_cards[2][4] = {
        {3, 2, 3, 2},
        {2, 3, 2, 3},
    };

    for (uint8_t round = 0; round < 2; ++round) {
        for (uint8_t i = 0; i < 4; ++i) {
            const player_info_t *p = &ctxt->final_players[i];
            turn_to_player(ctxt, p->step_pos);
            deal_cards(ctxt, distance_to_duty(p->distance_mm), euchre_cards[round][i]);
        }
    }
    stop_flywheel(ctxt);
}

void deal_flop(fsm_ctxt_t *ctxt) {
    stepper_reposition(ctxt->turret, BOARD_ANGLE_DEG, STEP_DELAY_MS);
    deal_cards(ctxt, DUTY_MIDDLE_CARDS, 3);
    stop_flywheel(ctxt);
}

void deal_turn(fsm_ctxt_t *ctxt) {
    stepper_reposition(ctxt->turret, BOARD_ANGLE_DEG, STEP_DELAY_MS);
    deal_one_card(ctxt, DUTY_MIDDLE_CARDS);
    stop_flywheel(ctxt);
}

void deal_river(fsm_ctxt_t *ctxt) {
    stepper_reposition(ctxt->turret, BOARD_ANGLE_DEG, STEP_DELAY_MS);
    deal_one_card(ctxt, DUTY_MIDDLE_CARDS);
    stop_flywheel(ctxt);
}