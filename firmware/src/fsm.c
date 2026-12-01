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





