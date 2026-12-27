#ifndef SPEED_TUNE_H
#define SPEED_TUNE_H
/* SpeedTune. Units: encoder counts/8 ms and PWM/10000. */
/* Fixed 2.20 ground PID ABI. Use the same header for the core and caller. */
#ifndef ST_GROUND_TUNE
#define ST_GROUND_TUNE 1
#endif
#if !ST_GROUND_TUNE || defined(ST_R1_LADRC) || defined(ST_BACKEND_CONFIG)
#error This build supports ground PID only
#endif
#define ST_WHEELS 2
#define ST_LOW 10
#define ST_HIGH 20
#define ST_BAND 2
#define ST_RISE_LIMIT 14       /* ticks to traverse 10% to 90% */
#define ST_T90_LIMIT 16        /* ticks from command to 90% */
#define ST_SETTLE 24
#define ST_HOLD 18
#define ST_OVERSHOOT_PCT 20    /* relative to the step amplitude */
#define ST_BIAS_X100 100       /* abs mean error in the last ST_HOLD samples */
#define ST_REPEATS 3
#define ST_WINDOW (ST_SETTLE+ST_HOLD)
#define ST_MAE_LIMIT_X100 200   /* group mean, in hundredths of a count/tick */
#define ST_MAE_RANGE_X100 100   /* maximum run-to-run MAE spread */
#if ST_REPEATS < 2 || ST_REPEATS > 8 || ST_WINDOW > 100
#error Unsupported repeat window
#endif
#define ST_GOOD_ROUNDS 2
#define ST_CONFIRM_FAILURE_LIMIT 2
#define ST_RING_LIMIT 8 /* ticks from first to last opposite out-of-band excursion */
#define ST_REST_TICKS 12
#define ST_MAX_ROUNDS 14
#define ST_MAX_PWM 1600
/* R1: 65 mm wheels, 1920 raw counts/rev. Origin at midpoint of a clear 10 m lane. */
#define ST_SPEED_LIMIT 32
#define ST_RADIUS 37500L        /* nominal radius, including the coast reserve */
#define ST_COAST_RESERVE 9400L  /* about 1 m, reserved after drive cut */
#define ST_PATH_LIMIT 300000L
#define ST_TIME_LIMIT 27000
#define ST_GROUND_HOLD 125
#define ST_GROUND_DWELL_MAX (ST_SETTLE+ST_GROUND_HOLD)
#define ST_GROUND_BRAKE_MAX 112 /* includes ST_REST_TICKS of zero feedback */
#define ST_GROUND_BRAKE_DISTANCE 1400L
#define ST_GROUND_STEP_MAX 72    /* total ticks, including ST_HOLD in-band ticks */
#define ST_GROUND_PROBE_TICKS 32
#define ST_GROUND_PROBE_DISTANCE 320L
#define ST_GROUND_PROBE_RETRIES 2
#define ST_GROUND_PROBE_INCREMENT 100
#define ST_GROUND_LEVELS 5
#define ST_GROUND_RETURN_TRIGGER 6500L
#define ST_GROUND_RETURN_NEAR 600L
#define ST_GROUND_RETURN_TICKS 3400
#define ST_GROUND_FF_SOFT_LIMIT 29
#define ST_GROUND_FF_RETRIES 6
#define ST_GROUND_FF_POINTS 3
#define ST_GROUND_FF_MIN 125
#define ST_GROUND_FF_HALF 16
#define ST_GROUND_FF_INITIAL (ST_GROUND_FF_MIN+4*ST_GROUND_FF_HALF)
#define ST_GROUND_FF_MAX (ST_GROUND_FF_MIN+12*ST_GROUND_FF_HALF)
#define ST_GROUND_FF_FIRST 500
#define ST_GROUND_FF_MIDDLE 1000
#define ST_GROUND_FF_LAST 1500
#define ST_GROUND_FF_GAP 30
#if ST_GROUND_STEP_MAX < ST_WINDOW || ST_GROUND_STEP_MAX >= 100
#error Invalid ground step observation window
#endif
#define ST_TWIST_LIMIT 450L    /* accumulated left minus right displacement */
#define ST_FF_TICKS 60
#define ST_STALL_TICKS 20
#define ST_FF_LOW 400
#define ST_CENTER 15
#define ST_AMPLITUDE 6
#define ST_BINS 3
#define ST_STEPS 3
#define ST_CHALLENGERS 3 /* retained for the existing test interface */
#define ST_DIST_PWM 160 /* subtract duty while holding ST_LOW */
#define ST_DIST_WINDOW 40
#define ST_RECOVER_LIMIT 24
#define ST_SWEEP_RESIDUAL_RMS 2 /* counts/tick outside fitted fundamental */
#if ST_CENTER <= ST_AMPLITUDE || ST_HIGH <= ST_LOW || ST_SETTLE < 1 || ST_HOLD < 1 || ST_GOOD_ROUNDS < 2 || ST_MAX_ROUNDS < ST_GOOD_ROUNDS || ST_COAST_RESERVE >= ST_RADIUS || ST_GROUND_FF_LAST > ST_MAX_PWM || ST_FF_LOW >= ST_GROUND_FF_LAST || ST_TIME_LIMIT >= 32767
#error Invalid tune profile
#endif

enum StPhase { ST_REST, ST_FF, ST_STEP, ST_SWEEP, ST_PASS, ST_FAIL, ST_DISTURB,
    ST_G_PROBE, ST_G_LEVEL, ST_G_BRAKE, ST_G_RETURN };
enum StFault { ST_OK, ST_MOVING, ST_REVERSE, ST_FAST, ST_DISTANCE, ST_TIMEOUT,
    ST_NO_RESPONSE, ST_BAD_PROBE, ST_MISMATCH, ST_CRITERIA, ST_PATH, ST_SWEEP_UNRESPONSIVE,
    ST_STEP_NO_PROGRESS, ST_G_SPACE, ST_G_BRAKE_LIMIT, ST_G_RETURN_LIMIT, ST_G_COAST_SLOW };
enum StIssue { ST_SLOW=1, ST_PEAK=2, ST_LATE=4, ST_BIAS=8, ST_FREQ_LOW=16,
               ST_FREQ_PEAK=32, ST_PHASE_LAG=64, ST_DISTURBANCE=128, ST_ERROR_MEAN=256, ST_REPEAT_SPREAD=512,
               ST_FREQ_RESIDUAL=1024, ST_RING=2048 };
enum StStepCause { ST_DIAG_NONE, ST_DIAG_SLOW, ST_DIAG_TAIL, ST_DIAG_RING };
enum StGroundFlag { ST_G_STEADY=1, ST_G_FF_FORWARD=2, ST_G_FF_REVERSE=4 };
typedef struct { int duty,speed16,ticks; long pulses; } StGroundPoint;
typedef struct {
    int t10,t50,t63,t90,last_outside,overshoot,side,first_cross,ring_ticks;
    int first_peak_tick,peak_candidate_tick,peak_progress;
    long tail_error,abs_sum;
} StMetric;
typedef struct {
    long total_abs;
    int runs,min_abs,max_abs,t90_sum,outside_sum,worst_peak;
    int hits[3],excess[3]; /* slow, late settling, ringing */
    unsigned char lo[3],hi[3]; /* range across all repeats, in ticks */
    int ring_sum;
} StRepeat;
int st_mean_mae_x100(const StRepeat *a);
int st_run_mae_x100(int abs_sum);
typedef struct { int gain_pct,lag_deg,residual_mse_x100,floor_ticks; } StBin;
typedef struct { int slope_q7,offset; float input_gain; } StFeed;

#define ST_PID_BACKEND 1
#define ST_PID_STEP_TRIGGER 4 /* counts/tick of change in the reference */
#define ST_SWEEP_WEAK_PCT 5
#define ST_SWEEP_PROGRESS_PCT 2
typedef struct {
    long integral,decel_q7[2];
    int decel_enabled,best_decel,prev_y,last_ref,step_left;
    int gain_p,gain_i,gain_d,best_p,best_i,best_d;
    int weak_stage,weak_dir,weak_gain,weak_baseline,weak_p,weak_i,weak_round;
    int diag,diag_round,diag_dir,diag_step,diag_pct,diag_base_pct,diag_p,diag_i,diag_d,diag_retry;
    int fit_axis,fit_g1,fit_m1,fit_g2,fit_m2,fit_g3;
    int prior_sum,prior_lo,prior_hi;
    int coast_ticks,coast_misses[2];
    long position,path,tail1,tail2,step_area;
    int injected_loss,plateau16,probe2,pwm,quiet_drive,wrong,issue; /* ABI slots retained */
    StFeed feed[2];                 /* forward, reverse */
    StMetric metric[2][ST_STEPS];   /* direction, step */
    StRepeat stats[2][ST_STEPS];
    StBin bins[2][ST_BINS];
    int recovery[2],drop[2],restore[2];
    long ys,yc,y_energy;
} StWheel;
typedef struct {
    StWheel wheel[ST_WHEELS];
    int phase,fault,age,total,quiet,stage,dir,index,ref,round,streak,adjustments,mismatch;
    int repeat,challenges,confirming,has_best,best_score;
    int confirm_failures,retunes;
    /* Interval being evaluated: retained on a terminal stop. */
    int sample_phase,sample_stage,sample_dir,sample_index,sample_tick,sample_repeat;
    int sample_y[2],sample_pwm[2];
    int run_active,run_dir[2],run_quiet[2];
    int ground_probes,ground_hold,ground_motion[2],ground_high_stop,ground_swept;
    int ground_flags,ground_sample_steady,ground_ff_retries[2];
    int ground_probe_retries[2],ground_ff_resume;
    int ground_ff_cap[ST_GROUND_FF_POINTS],ground_ff_min[2],ground_ff_max[2],ground_ff_quiet[2];
    float ground_ff_lag[2];
    StGroundPoint ground_ff[2][ST_WHEELS][ST_GROUND_FF_POINTS];
    int ground_t90[2],ground_peak[2],ground_worst90[2],ground_worst_peak[2];
    int ground_brake_ticks[2],ground_failed_test,ground_failed_dir,ground_failed_level;
    int ground_failed_round,ground_sample_ref;
    long ground_origin[2],ground_brake_distance[2];
    long rs,rc;
} SpeedTune;
/* One wheel of the calibrated loop. ref is a nonnegative magnitude in the test envelope. */
void st_drive(StWheel *w,int dir,int ref,int measured);
void st_start(SpeedTune *s);
/* y is RAW signed travel during the preceding control interval, including +/-1.
   wheel[].pwm is the signed command for the next interval. */
void st_tick(SpeedTune *s,int left,int right);
/* In-RAM handoff after ST_PASS. Call begin with the bridge stopped.
   tick consumes signed targets (0 or +/-[ST_LOW,ST_HIGH]) and raw signed
   counts. Apply both wheel PWM outputs only on ST_RUN_OK. External board
   faults and deadlines must be handled by the caller before enabling drive. */
enum StRunStatus { ST_RUN_OK, ST_RUN_NOT_READY, ST_RUN_BAD_TARGET, ST_RUN_OVERSPEED };
int st_run_begin(SpeedTune *s);
int st_run_tick(SpeedTune *s,int ref_left,int ref_right,int left,int right);
#endif
