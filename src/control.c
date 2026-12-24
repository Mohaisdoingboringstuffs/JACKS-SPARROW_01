/*
 * control.c - line follower control algorithm (no hardware calls in here)
 *
 * One tick (1 ms) in lfr_step():
 *   1. encoder counters -> wheel speed, averaged over the last 4 ticks
 *   2. state machine
 *        CALIB  spin on the spot and remember the lightest and darkest reading of every sensor
 *        WAIT   rest before the start
 *        RUN    find the line, steer around it, hold each wheel at its target speed
 *        STOP   motors off (fault, or the line has been missing for too long)
 *   3. LED pattern that shows the state
 *
 * Two control loops are nested:
 *   outer loop  line error (sensor pitches) -> steering -> target speed of each wheel
 *   inner loop  target speed - measured speed -> motor power, one per wheel
 */
#include <string.h>
#include "control.h"

#define PWM_DEADBAND 50             /* power below this is too little to matter: coast */

static float afabs(float x)
{
    return x < 0.0f ? -x : x;
}

static int32_t iabs(int32_t x)
{
    return x < 0 ? -x : x;
}

void lfr_cfg_defaults(lfr_cfg_t *k, float full_speed)
{
    memset(k, 0, sizeof(*k));

    /* speeds: fractions of the speed the wheels reach at full power */
    k->base_speed = 0.55f * full_speed;
    k->max_speed = 1.60f * full_speed;
    k->cal_speed = 0.30f * full_speed;
    k->ramp_ticks = 150.0f;
    k->cal_ticks = 2000;
    k->wait_ticks = 1500;
    k->enc_min_counts = 300;

    k->kp = 1.0f;
    k->kd = 12.0f;
    k->slow = 0.5f;
    k->min_base_frac = 0.35f;
    k->search_steer = 1.2f;
    k->search_frac = 0.5f;
    k->track_width = 0.10f;
    k->counts_per_m = 880.0f / (3.1415926f * 0.030f);   /* 880 counts a turn, 30 mm wheels */
    k->lock_radius = 0.033f;
    k->lock_speed = 0.90f * full_speed;
    k->hold_ticks = 10;
    k->gap_ticks = 60;
    k->flip_ticks = 500;
    k->lost_ticks = 3000;

    k->adc_full = 4095;
    k->line_is_high = 1;
    k->line_auto = 1;
    k->line_sign = 1;
    k->min_span_pct = 10;
    k->dead = 32;
    k->min_sum = 128;

    /* wheel loop gains: chosen for a motor that needs about 25 ms to change speed */
    k->wheel_ff = 1000.0f / full_speed;
    k->wheel_kp = 1.5f * k->wheel_ff;
    k->wheel_ki = 0.0625f * k->wheel_ff;
    k->i_max = 400.0f;
    k->rev_coast_ticks = 3;
    k->cal_pwm_max = 500;

    k->stall_pwm = 600;
    k->stall_ticks = 300;
    k->vref_pct = 3;
    k->vref_hits = 5;

    k->invert[LFR_L] = 1;
    k->invert[LFR_R] = 1;
}

void lfr_init(lfr_ctrl_t *c, const lfr_cfg_t *cfg)
{
    int i;

    memset(c, 0, sizeof(*c));
    c->cfg = *cfg;
    for (i = 0; i < LFR_NSENS; i++) {
        c->adc_min[i] = 0xFFFF;
    }
    c->line_high = cfg->line_is_high ? 1 : 0;
    c->enc_sign[LFR_L] = 1;
    c->enc_sign[LFR_R] = 1;
    c->dir = 1;
    c->sdir = 1;
    c->state = LFR_ST_CALIB;
}

void lfr_stop(lfr_ctrl_t *c, uint8_t fault)
{
    c->state = LFR_ST_STOP;
    c->fault = fault;
    c->state_ticks = 0;
}

/*
 * Turn the 8 readings into one number: where the line is, in sensor pitches.
 * 0 = under the middle of the sensor bar, +3.5 = under sensor 8, -3.5 = under sensor 1.
 * Returns 0 when there is no line under the bar, 1 when err holds the line's
 * position, 2 when the bar lies across a sharp corner itself (both legs have run
 * into one wide patch: there is no single line to follow, the turn must go on).
 */
static int line_error(lfr_ctrl_t *c, const uint16_t *adc, float *err)
{
    const lfr_cfg_t *k = &c->cfg;
    int w[LFR_NSENS];
    int i, sum = 0, pos = 0;

    /* 1. every sensor gets a weight: 0 = mat, 256 = line.  The weight is shifted so
     *    that a faint trace of line counts as nothing, but without a jump. */
    for (i = 0; i < LFR_NSENS; i++) {
        int t = 0;
        if (c->used[i]) {
            if (c->line_high) {
                t = (int)(((int32_t)adc[i] - (int32_t)c->lo[i]) * LFR_WMAX / (int32_t)c->span[i]);
            } else {
                t = (int)(((int32_t)c->hi[i] - (int32_t)adc[i]) * LFR_WMAX / (int32_t)c->span[i]);
            }
            if (t <= k->dead) {
                t = 0;
            } else if (t >= LFR_WMAX) {
                t = LFR_WMAX;
            } else {
                t = (t - k->dead) * LFR_WMAX / (LFR_WMAX - k->dead);
            }
        }
        w[i] = t;
    }

    /* 2. Separate runs of lit sensors.  Both legs of a sharp corner can be in view at once:
     *    the leg the robot is on and the leg it must turn into.  Follow the run that is
     *    farthest from the line seen last tick (the new leg), remember which side it is on
     *    (c->lock) and keep to that side until the corner has been turned. */
    {
        int rs[LFR_NSENS], re[LFR_NSENS], nr = 0, r, pick = 0;
        uint8_t single = 0;
        for (i = 0; i < LFR_NSENS;) {
            if (w[i] >= 64) {
                rs[nr] = i;
                while (i < LFR_NSENS && w[i] >= 64) {
                    i++;
                }
                re[nr++] = i - 1;
            } else {
                i++;
            }
        }
        if (nr >= 2) {
            int8_t was = c->lock;
            if (c->lock < 0) {
                pick = 0;
            } else if (c->lock > 0) {
                pick = nr - 1;
            } else {
                float best = -1.0f;
                for (r = 0; r < nr; r++) {
                    int s2 = 0, p2 = 0;
                    float mid;
                    for (i = rs[r]; i <= re[r]; i++) {
                        s2 += w[i];
                        p2 += w[i] * (2 * i - 7);
                    }
                    mid = (float)p2 / (2.0f * (float)s2) * (float)k->line_sign;
                    if (afabs(mid - c->err_prev) > best) {
                        best = afabs(mid - c->err_prev);
                        pick = r;
                    }
                }
            }
            c->lock = (pick == 0) ? -1 : ((pick == nr - 1) ? 1 : 0);
            if (c->lock != 0 && was == 0) {
                c->turn = 0.0f;          /* the corner starts here: count the turn from now */
            }
            for (r = 0; r < nr; r++) {
                if (r != pick) {
                    for (i = rs[r]; i <= re[r]; i++) {
                        w[i] = 0;
                    }
                }
            }
        } else if (nr == 1 && c->lock != 0) {
            single = 1;                   /* decided below, once the middle of the run is known */
        } else {
            c->lock = 0;
        }

        /* 3. weighted middle of the weights */
        for (i = 0; i < LFR_NSENS; i++) {
            sum += w[i];
            pos += w[i] * (2 * i - 7);
        }
        if (sum < (int)k->min_sum) {
            return 0;
        }
        *err = (float)pos / (2.0f * (float)sum);

        if (single) {
            /* One run while a corner is being turned.  It is the new leg only once the robot
             * has swung round some way and the run sits on the side it came from.  Before that
             * it is either the old leg or the corner itself, where both legs meet: the middle
             * of such a patch says nothing, so the turn simply goes on. */
            int wide = (re[0] - rs[0] + 1 >= LFR_WIDE);
            float need = LFR_LOCK_TURN * k->track_width * k->counts_per_m;
            float side = *err * (float)c->lock;
            if (wide || (need > 0.0f && afabs(c->turn) < need) || side < -0.5f) {
                return 2;
            }
            c->lock = 0;
        }
    }
    return 1;
}

/*
 * Inner loop for one wheel: make it hold target (counts per tick).
 * Power = feed-forward for the target + correction for the speed error + memory of past errors.
 */
static void wheel_run(lfr_ctrl_t *c, int i, float target, int limit, lfr_out_t *out)
{
    const lfr_cfg_t *k = &c->cfg;
    float speed = (float)c->vsum[i] * 0.25f;
    float e = target - speed;
    float p;
    int s, sat;

    if (c->coast[i] > 0) {
        c->coast[i]--;
        out->pwm[i] = 0;
        return;
    }

    p = k->wheel_ff * target + k->wheel_kp * e + c->integral[i];
    if (p > (float)limit) {
        p = (float)limit;
    }
    if (p < -(float)limit) {
        p = -(float)limit;
    }

    /* Grow the memory unless the power is already at its limit and the error pushes further that way */
    sat = (p >= (float)limit) - (p <= -(float)limit);
    if (sat == 0 || (sat > 0 && e < 0.0f) || (sat < 0 && e > 0.0f)) {
        c->integral[i] += k->wheel_ki * e;
        if (c->integral[i] > k->i_max) {
            c->integral[i] = k->i_max;
        }
        if (c->integral[i] < -k->i_max) {
            c->integral[i] = -k->i_max;
        }
    }

    if (p > -(float)PWM_DEADBAND && p < (float)PWM_DEADBAND) {
        out->pwm[i] = 0;
        return;
    }

    /* A wheel that has to turn the other way first coasts for a few ticks */
    s = (p > 0.0f) - (p < 0.0f);
    if (s != c->last_sign[i]) {
        if (c->last_sign[i] != 0) {
            c->coast[i] = k->rev_coast_ticks;
            c->integral[i] = 0.0f;
            c->last_sign[i] = (int8_t)s;
            out->pwm[i] = 0;
            return;
        }
        c->last_sign[i] = (int8_t)s;
    }
    out->pwm[i] = (int16_t)p;
}

void lfr_step(lfr_ctrl_t *c, const uint16_t adc[LFR_NSENS], uint16_t enc_l, uint16_t enc_r,
              uint16_t vref, lfr_out_t *out)
{
    const lfr_cfg_t *k = &c->cfg;
    uint16_t now[2];
    float target[2] = { 0.0f, 0.0f };
    float base = 0.0f;
    float err = 0.0f;
    int i;

    now[LFR_L] = enc_l;
    now[LFR_R] = enc_r;
    c->ticks++;
    c->state_ticks++;

    /* ---- wheel speed: change of the encoder counter, averaged over 4 ticks ---- */
    for (i = 0; i < 2; i++) {
        int16_t d = (int16_t)(now[i] - c->enc_last[i]);
        c->enc_last[i] = now[i];
        c->enc_total[i] += iabs(d);
        d = (int16_t)(d * c->enc_sign[i]);
        c->vsum[i] += d - c->vhist[i][c->vidx];
        c->vhist[i][c->vidx] = d;
    }
    c->vidx = (c->vidx + 1) & 3;

    /* The first half of the calibration spins the left wheel forwards and the
     * right wheel backwards.  If an encoder counts the other way, remember to negate it. */
    if (c->state == LFR_ST_CALIB && c->state_ticks <= 400) {
        for (i = 0; i < 2; i++) {
            int j;
            if (c->enc_checked[i] || (c->vsum[i] < 8 && c->vsum[i] > -8)) {
                continue;
            }
            if ((c->vsum[i] > 0) != (i == LFR_L)) {
                c->enc_sign[i] = (int8_t)-c->enc_sign[i];
                for (j = 0; j < 4; j++) {
                    c->vhist[i][j] = (int16_t)-c->vhist[i][j];
                }
                c->vsum[i] = -c->vsum[i];
            }
            c->enc_checked[i] = 1;
        }
    }

    switch (c->state) {
    case LFR_ST_CALIB:
        for (i = 0; i < LFR_NSENS; i++) {
            if (adc[i] < c->adc_min[i]) {
                c->adc_min[i] = adc[i];
            }
            if (adc[i] > c->adc_max[i]) {
                c->adc_max[i] = adc[i];
            }
            /* Which reading is the line?  The sensors spend most of the spin over the mat,
             * so the rarer reading is the line. */
            if (adc[i] > (uint16_t)(((uint32_t)c->adc_min[i] + c->adc_max[i]) / 2)) {
                c->above++;
            }
        }
        if (c->state_ticks < k->cal_ticks / 2) {
            target[LFR_L] = k->cal_speed;
            target[LFR_R] = -k->cal_speed;
        } else {
            target[LFR_L] = -k->cal_speed;
            target[LFR_R] = k->cal_speed;
        }
        if (c->state_ticks >= k->cal_ticks) {
            uint32_t min_span = (uint32_t)k->adc_full * k->min_span_pct / 100;
            int n = 0;
            for (i = 0; i < LFR_NSENS; i++) {
                uint32_t span = (uint32_t)c->adc_max[i] - c->adc_min[i];
                c->lo[i] = c->adc_min[i];
                c->hi[i] = c->adc_max[i];
                c->span[i] = (span >= min_span) ? span : (min_span ? min_span : 1);
                c->used[i] = (span >= min_span);
                n += c->used[i];
            }
            if (n < 3) {
                lfr_stop(c, LFR_F_NO_LINE);
            } else {
                if (k->line_auto) {
                    c->line_high = (2U * c->above < (uint32_t)LFR_NSENS * k->cal_ticks) ? 1 : 0;
                }
                if (c->enc_total[LFR_L] < (uint32_t)k->enc_min_counts
                    || c->enc_total[LFR_R] < (uint32_t)k->enc_min_counts) {
                    lfr_stop(c, LFR_F_ENCODER);
                } else {
                    c->state = LFR_ST_WAIT;
                    c->state_ticks = 0;
                }
            }
        }
        break;

    case LFR_ST_WAIT:
        if (c->go || c->state_ticks >= k->wait_ticks) {
            c->state = LFR_ST_RUN;
            c->state_ticks = 0;
        }
        break;

    case LFR_ST_RUN:
        /* soft start: cruise speed ramps up over ramp_ticks */
        base = k->base_speed;
        if (k->ramp_ticks > 0.0f && c->state_ticks < k->ramp_ticks) {
            base *= (float)c->state_ticks / k->ramp_ticks;
        }

        {
            int seen = line_error(c, adc, &err);
            /* what the bar shows: 1 = one line, 2 = two legs of a corner, 3 = the corner itself */
            uint8_t mode = (seen == 2) ? 3 : ((seen && c->lock != 0) ? 2 : (uint8_t)seen);
            if (seen) {
                /* line seen: positive error means the line is to the robot's right.
                 * The rate of change is taken over the last 8 ticks, which averages out the noise.
                 * While the corner is being turned the line's position moves quickly because the
                 * robot itself is turning, so there the steering follows the position alone. */
                float e = (seen == 2) ? 1.5f * (float)c->lock * (float)k->line_sign
                                      : err * (float)k->line_sign;
                float d = 0.0f;
                if (mode != c->had_line) {
                    for (i = 0; i < LFR_EHIST; i++) {
                        c->ehist[i] = e;
                    }
                } else if (mode == 1) {
                    d = (e - c->ehist[c->eidx]) * 0.125f;
                }
                c->ehist[c->eidx] = e;
                c->eidx = (uint8_t)((c->eidx + 1) & (LFR_EHIST - 1));
                c->err_prev = e;
                c->had_line = mode;
                c->lost = 0;
                c->steer_n = k->kp * e + k->kd * d;
                if (c->lock != 0) {
                    c->dir = (int8_t)(c->lock * k->line_sign);
                } else if (e > 0.15f) {
                    c->dir = 1;
                } else if (e < -0.15f) {
                    c->dir = -1;
                }
            } else {
                /* no line: keep steering briefly, then turn towards the side where the line was last seen */
                uint16_t hold = (afabs(c->err_prev) >= 0.5f) ? k->hold_ticks : k->gap_ticks;
                c->had_line = 0;
                c->lost++;
                if (c->lost > k->lost_ticks) {
                    lfr_stop(c, LFR_F_LOST);
                } else if (c->lost > hold) {
                    if (c->lost == (uint32_t)hold + 1) {
                        c->sdir = c->dir;
                    } else if (k->flip_ticks > 0 && (c->lost - hold) % k->flip_ticks == 0) {
                        c->sdir = (int8_t)-c->sdir;      /* not there: try the other side */
                    }
                    c->steer_n = k->search_steer * (float)c->sdir;
                    base *= k->search_frac;
                }
            }
        }

        {
            /* steering is positive to the right: left wheel faster, right wheel slower.
             * A sharp turn also lowers the cruise speed, but never below min_base_frac.
             * While a corner is being turned the robot follows an arc of lock_radius:
             * the turn rate is limited, so it swings round the corner instead of
             * spinning on the spot, and the outer wheel is kept below lock_speed. */
            float steer = base * c->steer_n;
            float vb = base - k->slow * afabs(steer);
            float turn = 0.25f * (float)(c->vsum[LFR_R] - c->vsum[LFR_L]);
            if (vb < base * k->min_base_frac) {
                vb = base * k->min_base_frac;
            }
            c->turn += turn;               /* heading change = turn / (track width * counts per metre) */
            if (c->lock != 0 && k->lock_radius > 0.0f && k->track_width > 0.0f) {
                /* steering / cruise speed = (turn rate * half the track width) / cruise speed */
                float s = k->track_width / (2.0f * k->lock_radius);
                float lim = s * vb;
                float vcap = k->lock_speed / (1.0f + s);
                if (vb > vcap) {
                    vb = vcap;
                    lim = s * vb;
                }
                if (steer > lim) {
                    steer = lim;
                } else if (steer < -lim) {
                    steer = -lim;
                }
            }
            target[LFR_L] = vb + steer;
            target[LFR_R] = vb - steer;
            for (i = 0; i < 2; i++) {
                if (target[i] > k->max_speed) {
                    target[i] = k->max_speed;
                }
                if (target[i] < -k->max_speed) {
                    target[i] = -k->max_speed;
                }
            }
        }
        break;

    default:                        /* LFR_ST_STOP */
        break;
    }

    /* ---- motor power ---- */
    for (i = 0; i < 2; i++) {
        if (c->state == LFR_ST_WAIT || c->state == LFR_ST_STOP) {
            c->integral[i] = 0.0f;
            c->coast[i] = 0;
            c->last_sign[i] = 0;
            c->stall[i] = 0;
            out->pwm[i] = 0;
        } else {
            int limit = (c->state == LFR_ST_CALIB) ? (int)k->cal_pwm_max : LFR_PWM_MAX;
            wheel_run(c, i, target[i], limit, out);
            out->pwm[i] = (int16_t)(out->pwm[i] * k->invert[i]);
        }
    }

    /* ---- stall protection: a wheel at high power that does not turn ---- */
    if (c->state == LFR_ST_RUN) {
        for (i = 0; i < 2; i++) {
            if (iabs(out->pwm[i]) >= (int32_t)k->stall_pwm && c->vsum[i] == 0) {
                if (++c->stall[i] >= k->stall_ticks) {
                    lfr_stop(c, LFR_F_STALL);
                }
            } else {
                c->stall[i] = 0;
            }
        }
    }

    /* ---- low battery: the 3.3 V rail starts to sag when the cell is empty, and the
     *      internal reference then reads higher.  Checked every 100 ticks. ---- */
    if (vref != 0 && (c->ticks % 100) == 0) {
        if (c->state != LFR_ST_RUN) {
            if (c->vref_base == 0 || vref < c->vref_base) {
                c->vref_base = vref;
            }
            c->vref_count = 0;
        } else if ((uint32_t)vref * 100 > c->vref_base * (100 + k->vref_pct)) {
            if (++c->vref_count >= k->vref_hits) {
                lfr_stop(c, LFR_F_LOW_CELL);
            }
        } else {
            c->vref_count = 0;
        }
    }

    /* ---- LED ---- */
    switch (c->state) {
    case LFR_ST_CALIB:
        out->led = 1;
        break;
    case LFR_ST_WAIT:
        out->led = (uint8_t)((c->ticks / 125) & 1);
        break;
    case LFR_ST_RUN:
        out->led = (uint8_t)((c->ticks % 1000) < 40);
        break;
    default:                        /* STOP: blink the fault code, then pause */
        out->led = (uint8_t)((c->ticks % 1200) < (uint32_t)c->fault * 150 && ((c->ticks % 1200) / 75 & 1) == 0);
        break;
    }
    out->state = c->state;
}
