/*
 * control.h - line follower control algorithm (no hardware calls in here)
 *
 * One call to lfr_step() per tick (1 ms).  The caller supplies the raw sensor
 * readings and encoder counters and receives the motor power for each wheel.
 * Because nothing in this file touches the STM32, the same code is compiled on
 * a PC by tools/sim_lfr.py and driven through simulated tracks.
 */
#ifndef LFR_CONTROL_H
#define LFR_CONTROL_H

#include <stdint.h>

#define LFR_NSENS 8                 /* QTR-8A has 8 sensors               */
#define LFR_L 0                     /* index of the left wheel            */
#define LFR_R 1                     /* index of the right wheel           */
#define LFR_WMAX 256                /* a sensor fully over the line       */
#define LFR_PWM_MAX 1000            /* full power, in per mille           */
#define LFR_EHIST 8                 /* ticks over which the line error's change is measured */
#define LFR_WIDE 5                  /* a row of this many lit sensors is wider than a line */
#define LFR_LOCK_TURN 1.0472f       /* 60 degrees in radians: the least turn made before a corner may be called finished */

enum lfr_state {
    LFR_ST_CALIB = 0,               /* spinning on the line, learning light and dark */
    LFR_ST_WAIT,                    /* motors off, waiting for the start         */
    LFR_ST_RUN,                     /* following the line                        */
    LFR_ST_STOP,                    /* motors off for good (fault or line lost)  */
};

enum lfr_fault {
    LFR_OK = 0,
    LFR_F_NO_LINE = 1,              /* calibration never crossed a line          */
    LFR_F_ENCODER = 2,              /* a wheel turned but its encoder did not count */
    LFR_F_STALL = 3,                /* a wheel is pushed hard but does not turn  */
    LFR_F_LOW_CELL = 4,             /* 3.3 V rail sagged: battery is empty       */
    LFR_F_LOST = 5,                 /* line missing for longer than lost_ticks   */
};

typedef struct {
    /* ---- speeds, in encoder counts per tick (one tick = 1 ms) ---- */
    float base_speed;               /* cruise speed                                */
    float max_speed;                /* limit for each wheel target                 */
    float cal_speed;                /* wheel speed during the calibration spin     */
    float ramp_ticks;               /* soft start: cruise speed reached after this many ticks */
    uint16_t cal_ticks;             /* length of the calibration spin             */
    uint16_t wait_ticks;            /* pause between calibration and start        */
    uint16_t enc_min_counts;        /* each encoder must count this far during calibration */

    /* ---- steering: the outer loop turns line error into a speed difference ---- */
    float kp;                       /* steering per sensor pitch of error         */
    float kd;                       /* steering per sensor pitch of change per tick */
    float slow;                     /* cruise speed removed per count/tick of steering */
    float min_base_frac;            /* cruise speed never drops below this fraction */
    float search_steer;             /* steering used while looking for a lost line */
    float search_frac;              /* cruise fraction used while looking          */
    float track_width;              /* distance between the two wheels, metres     */
    float counts_per_m;             /* encoder counts a wheel makes per metre of travel */
    float lock_radius;              /* radius of the arc round a sharp corner, metres */
    float lock_speed;               /* fastest wheel speed while swinging round that corner */
    uint16_t hold_ticks;            /* keep steering when the line leaves at the side */
    uint16_t gap_ticks;             /* drive straight this long when the line vanishes under the middle */
    uint16_t flip_ticks;            /* guess the other way after this long         */
    uint16_t lost_ticks;            /* give up (stop) after the line is missing this long */

    /* ---- line detection ---- */
    uint16_t adc_full;              /* largest reading the ADC can produce (4095 for 12 bit) */
    uint8_t line_is_high;           /* 1: the line reads darker (higher ADC) than the mat, 0: the opposite */
    uint8_t line_auto;              /* 1: decide from the calibration spin which reading is the line */
    int8_t line_sign;               /* +1 when sensor 8 is on the robot's right, -1 when it is on the left */
    uint8_t min_span_pct;           /* a sensor must show at least this percent of adc_full between mat and line */
    uint8_t dead;                   /* a sensor's weight (0..256) below this is noise */
    uint16_t min_sum;               /* no line when the total of all weights (0..256 each) is below this */

    /* ---- wheel speed loop: the inner loop makes each wheel hold its target speed ---- */
    float wheel_ff;                 /* power per count/tick of target speed        */
    float wheel_kp;                 /* power per count/tick of speed error         */
    float wheel_ki;                 /* power per count/tick of error, added each tick */
    float i_max;                    /* largest value the error memory may hold     */
    uint16_t rev_coast_ticks;       /* a wheel coasts this many ticks before it reverses */
    uint16_t cal_pwm_max;           /* power limit during the calibration spin     */

    /* ---- protections ---- */
    uint16_t stall_pwm;             /* a wheel at this power that is not turning is stalled */
    uint16_t stall_ticks;           /* ... for this many ticks                     */
    uint8_t vref_pct;               /* percent rise of the internal reference that means the 3.3 V rail sagged */
    uint8_t vref_hits;              /* ... seen this many checks in a row (one check per 100 ticks) */

    /* ---- wiring ---- */
    int8_t invert[2];               /* -1 if a motor runs backwards for positive power */
} lfr_cfg_t;

typedef struct {
    lfr_cfg_t cfg;

    /* state */
    uint8_t state;
    uint8_t fault;
    uint8_t go;                     /* set by the hardware layer to leave LFR_ST_WAIT (start button) */
    uint32_t ticks;                 /* ticks since boot                           */
    uint32_t state_ticks;           /* ticks since entering the current state     */

    /* calibration */
    uint16_t adc_min[LFR_NSENS];
    uint16_t adc_max[LFR_NSENS];
    uint16_t lo[LFR_NSENS];         /* reading of the mat                          */
    uint16_t hi[LFR_NSENS];         /* reading of the line                         */
    uint32_t span[LFR_NSENS];       /* difference between the two                  */
    uint8_t used[LFR_NSENS];        /* 0 when a sensor saw no line during calibration */
    uint8_t line_high;              /* 1 when a high reading means line (learned when cfg.line_auto) */
    uint32_t above;                 /* calibration ticks in which a sensor read above its middle */
    uint8_t enc_checked[2];         /* encoder direction confirmed                 */

    /* wheels */
    uint16_t enc_last[2];           /* previous encoder counter                    */
    uint32_t enc_total[2];          /* counts travelled since boot, used by the encoder test */
    int8_t enc_sign[2];             /* learned: +1 or -1                           */
    int16_t vhist[2][4];            /* last four encoder deltas                    */
    int32_t vsum[2];                /* their sum, so speed = vsum / 4 counts/tick  */
    uint8_t vidx;
    float integral[2];              /* error memory of the wheel loop              */
    int8_t last_sign[2];            /* direction a wheel was last driven           */
    uint16_t coast[2];              /* ticks of coasting left before a reversal    */
    uint16_t stall[2];              /* ticks the wheel has been stalled            */

    /* line */
    float err_prev;                 /* last line error, sensor pitches             */
    float ehist[LFR_EHIST];         /* line error of the last LFR_EHIST ticks      */
    uint8_t eidx;                   /* next slot to fill in ehist                   */
    float steer_n;                  /* last steering, as a fraction of cruise speed */
    uint8_t had_line;               /* what the bar saw last tick: 0 nothing, 1 one line,
                                     * 2 two legs of a corner, 3 the corner itself */
    int8_t lock;                    /* -1 or +1: side of the leg of a corner being followed */
    float turn;                     /* while locked: right wheel travel minus left wheel travel, counts */
    int8_t dir;                     /* side where the line was last seen          */
    int8_t sdir;                    /* side currently being searched               */
    uint32_t lost;                  /* ticks since the line was last seen          */
    uint32_t vref_base;             /* internal reference reading on a full battery */
    uint8_t vref_count;
} lfr_ctrl_t;

typedef struct {
    int16_t pwm[2];                 /* power for the left and right wheel, -1000..1000 */
    uint8_t led;                    /* 1 = LED on                                   */
    uint8_t state;                  /* enum lfr_state                               */
} lfr_out_t;

/*
 * Fill cfg with settings that suit the robot.  full_speed is how many encoder
 * counts per tick the wheels make at full power (an estimate is good enough).
 */
void lfr_cfg_defaults(lfr_cfg_t *cfg, float full_speed);

/* Set up a controller. cfg is copied into the controller. */
void lfr_init(lfr_ctrl_t *c, const lfr_cfg_t *cfg);

/* Put the controller into LFR_ST_STOP with the given fault code. */
void lfr_stop(lfr_ctrl_t *c, uint8_t fault);

/*
 * Run one tick.
 *   adc     raw readings of the 8 line sensors, 0..cfg.adc_full
 *   enc_l   left encoder counter as a free-running 16-bit value
 *   enc_r   right encoder counter as a free-running 16-bit value
 *   vref    reading of the chip's internal reference (0 disables the low battery check)
 */
void lfr_step(lfr_ctrl_t *c, const uint16_t adc[LFR_NSENS], uint16_t enc_l, uint16_t enc_r,
              uint16_t vref, lfr_out_t *out);

#endif
