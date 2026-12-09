#include "deal.h"

#define DISPENSE_FORWARD_POSITION 170U
#define DUTY_MIDDLE_CARDS 0.4f
#define BREAK_BEAM_MIN_BREAK_TIME_US 10000U // shorter blocks are treated as noise, not a card
#define MAX_FEED_ATTEMPTS 5U

// how long point_at_dealer holds the turret on the new dealer, at minimum
// (turn_to_player adds its own 500 ms on top)
#define DEALER_POINT_HOLD_MS 3000U

// flywheel duty vs where the card should land (mm from the turret center), from a
// least-squares line through the calibration shots (duty -> landing distance):
//   30% -> 10 in (254 mm), 40% -> 16 in (406 mm), 50% -> 24 in (610 mm)
//   duty = DEAL_DUTY_INTERCEPT + DEAL_DUTY_PER_MM * landing_mm   (within 1% duty of all 3)
// The lidar sits LIDAR_CENTER_OFFSET_MM out from the turret center toward the player, so
// player distance from center = lidar reading + LIDAR_CENTER_OFFSET_MM. Cards are aimed
// DEAL_DISTANCE_OFFSET_MM short of that, so they land in front of the player.
// Duty is clamped to the calibrated range, so a bad lidar reading deals at most ~24 in;
// lidar readings under ~318 mm get 30% and over ~676 mm get 50%.
#define DEAL_DUTY_PER_MM        0.00055863f
#define DEAL_DUTY_INTERCEPT     0.16351f
#define LIDAR_CENTER_OFFSET_MM  76U  // 3 in
#define DEAL_DISTANCE_OFFSET_MM 150U
#define MIN_DEAL_DUTY 0.30f
#define MAX_DEAL_DUTY 0.50f

void stop_flywheel(fsm_ctxt_t *ctxt) {
    dc_motor_set_duty_cycle(&(ctxt->flywheel), 0.0f);
}

void increment_dealer_index(fsm_ctxt_t *context) {
    context->dealer_index = (context->dealer_index + 1) % context->num_players;
}

dispenser_fault_t home_card_dispenser(fsm_ctxt_t *ctxt) {
    int64_t steps_left = stepper_get_revolution_steps(ctxt->card_dispenser);
    while (BREAK_BEAM_BLOCKED == break_beam_read(ctxt->card_dispenser_break_beam)) {
        if (steps_left-- <= 0) return DISPENSER_JAMMED;
        stepper_step(ctxt->card_dispenser, DIRECTION_CCW, STEP_DELAY_MS);
    }
    stepper_zero_position(ctxt->card_dispenser);
    return DISPENSER_OK;
}

static void deal_one_card(fsm_ctxt_t * ctxt, float distance) {
    if (ctxt->dispenser_fault != DISPENSER_OK) return;
    dc_motor_set_duty_cycle(&(ctxt->flywheel), distance);
    for (uint8_t attempt = 0; attempt < MAX_FEED_ATTEMPTS; ++attempt) {
        (void)break_beam_capture_read(ctxt->flywheel_break_beam);

        stepper_reposition(ctxt->card_dispenser, DISPENSE_FORWARD_POSITION, STEP_DELAY_MS);
        XMC_Delay(100);
        ctxt->dispenser_fault = home_card_dispenser(ctxt);
        if (ctxt->dispenser_fault != DISPENSER_OK) return;

        if (break_beam_capture_read(ctxt->flywheel_break_beam) >= BREAK_BEAM_MIN_BREAK_TIME_US) {
            return;
        }
        XMC_Delay(500U);
    }
    ctxt->dispenser_fault = DISPENSER_NO_CARD;
}

static void deal_cards(fsm_ctxt_t *ctxt, float distance, uint8_t num_cards) {
    for (uint8_t i = 0; i < num_cards; ++i) {
        deal_one_card(ctxt, distance);
    }
}

static void turn_to_player(fsm_ctxt_t *ctxt, int64_t angle) {
    stepper_reposition(ctxt->turret, angle * 360 / stepper_get_revolution_steps(ctxt->turret), STEP_DELAY_MS);
}

void point_at_dealer(fsm_ctxt_t *context) {
    turn_to_player(context, context->final_players[context->dealer_index].step_pos);
    XMC_Delay(DEALER_POINT_HOLD_MS);
}

// flywheel duty for a player whose lidar reading is distance_mm
static float distance_to_duty(uint16_t distance_mm) {
    // lidar reading -> distance from the turret center -> where the card should land
    // (in float, so a very close reading can't wrap around)
    float landing_mm = (float)distance_mm + (float)LIDAR_CENTER_OFFSET_MM
                       - (float)DEAL_DISTANCE_OFFSET_MM;
    if (landing_mm < 0.0f) landing_mm = 0.0f;
    float duty = DEAL_DUTY_INTERCEPT + DEAL_DUTY_PER_MM * landing_mm;
    if (duty < MIN_DEAL_DUTY) return MIN_DEAL_DUTY;
    if (duty > MAX_DEAL_DUTY) return MAX_DEAL_DUTY;
    return duty;
}

void deal_holdem(fsm_ctxt_t *ctxt) {
    for (uint8_t round = 0; round < 2; ++round) {
        for (uint8_t i = 0; i < ctxt->num_players; ++i) {
            const player_info_t *p = &ctxt->final_players[(ctxt->dealer_index + 1 + i) % ctxt->num_players]; // start left of dealer
            turn_to_player(ctxt, p->step_pos);
            deal_one_card(ctxt, distance_to_duty(p->distance_mm));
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
            const player_info_t *p = &ctxt->final_players[(ctxt->dealer_index + 1 + i) % 4]; // start left of dealer
            turn_to_player(ctxt, p->step_pos);
            deal_cards(ctxt, distance_to_duty(p->distance_mm), euchre_cards[round][i]);
        }
    }
    stop_flywheel(ctxt);
}

void deal_flop(fsm_ctxt_t *ctxt) {
    turn_to_player(ctxt, ctxt->final_players[ctxt->dealer_index].step_pos); // community cards go toward the dealer
    deal_cards(ctxt, DUTY_MIDDLE_CARDS, 3);
    stop_flywheel(ctxt);
}

void deal_turn(fsm_ctxt_t *ctxt) {
    turn_to_player(ctxt, ctxt->final_players[ctxt->dealer_index].step_pos); // community cards go toward the dealer
    deal_one_card(ctxt, DUTY_MIDDLE_CARDS);
    stop_flywheel(ctxt);
}

void deal_river(fsm_ctxt_t *ctxt) {
    turn_to_player(ctxt, ctxt->final_players[ctxt->dealer_index].step_pos); // community cards go toward the dealer
    deal_one_card(ctxt, DUTY_MIDDLE_CARDS);
    stop_flywheel(ctxt);
}