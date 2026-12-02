/* Higher level functions for dealing cards.*/

#ifndef DEAL_H
#define DEAL_H

#include "fsm.h"

// ramps the flywheel down to 0 (blocking until the ramp finishes)
void stop_flywheel(fsm_ctxt_t *context);

void deal_holdem(fsm_ctxt_t *context);

void deal_euchre(fsm_ctxt_t *context);

void deal_flop(fsm_ctxt_t *context);

void deal_turn(fsm_ctxt_t *context);

void deal_river(fsm_ctxt_t *context);

#endif