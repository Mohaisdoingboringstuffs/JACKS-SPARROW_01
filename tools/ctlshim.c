/*
 * ctlshim.c - thin wrapper that lets tools/sim_lfr.py (Python, ctypes) drive the
 * real control code from src/control.c on a PC.  Not used by the robot.
 */
#include <stddef.h>
#include "control.h"

size_t lfr_sizeof_ctrl(void) { return sizeof(lfr_ctrl_t); }
size_t lfr_sizeof_cfg(void) { return sizeof(lfr_cfg_t); }
size_t lfr_offset_last_cfg(void) { return offsetof(lfr_cfg_t, invert); }

void lfr_defaults(lfr_cfg_t *k, float full_speed) { lfr_cfg_defaults(k, full_speed); }
void lfr_init_w(lfr_ctrl_t *c, lfr_cfg_t *k) { lfr_init(c, k); }
uint8_t lfr_fault_of(lfr_ctrl_t *c) { return c->fault; }

void lfr_step_w(lfr_ctrl_t *c, const uint16_t *adc, uint16_t el, uint16_t er, uint16_t vref,
                int16_t *pwm, uint8_t *led, uint8_t *state)
{
    lfr_out_t out;
    out.pwm[0] = 0;
    out.pwm[1] = 0;
    lfr_step(c, adc, el, er, vref, &out);
    pwm[0] = out.pwm[0];
    pwm[1] = out.pwm[1];
    *led = out.led;
    *state = out.state;
}

/* Numbers that explain a decision, for the simulator's trace output:
 * lock, dir, sdir, lost, line error x 100, steering x 100, left speed, right speed (counts/tick x 10) */
void lfr_dbg_w(lfr_ctrl_t *c, int32_t *out)
{
    out[0] = c->lock;
    out[1] = c->dir;
    out[2] = c->sdir;
    out[3] = (int32_t)c->lost;
    out[4] = (int32_t)(c->err_prev * 100.0f);
    out[5] = (int32_t)(c->steer_n * 100.0f);
    out[6] = c->vsum[0] * 10 / 4;
    out[7] = c->vsum[1] * 10 / 4;
}
