/* Higher level functions for dealing cards.*/

#ifndef DEAL_H
#define DEAL_H

#include "fsm.h"

// ramps the flywheel down to 0 (blocking until the ramp finishes)
void stop_flywheel(fsm_ctxt_t *ctxt);

void deal_holdem(fsm_ctxt_t *ctxt);

void deal_euchre(fsm_ctxt_t *ctxt);

void deal_flop(fsm_ctxt_t *ctxt);

void deal_turn(fsm_ctxt_t *ctxt);

void deal_river(fsm_ctxt_t *ctxt);

// moves the dealer one seat, wrapping back to seat 0 after the last player
void increment_dealer_index(fsm_ctxt_t *ctxt);

// turns the turret to face the current dealer and holds it there for at least
// DEALER_POINT_HOLD_MS (blocking)
void point_at_dealer(fsm_ctxt_t *ctxt);

#endif