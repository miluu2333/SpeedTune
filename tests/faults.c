/* Host-only tests. Guard boundaries use injected state and raw feedback.
   Handoff uses a completed tune with ideal synthetic encoder feedback. */
#include "speed_tune.h"
#include <stdio.h>
#include <stdlib.h>

static int failures;

static void report(const char *name, const char *condition, int expected, int actual,
                   long want, long got, const SpeedTune *s) {
    int pass = expected == actual && want == got;
    printf("%s,%s,%d,%d,%ld,%ld,%d,%d,%s\n", name, condition, expected, actual,
           want, got, s->wheel[0].pwm, s->wheel[1].pwm, pass ? "PASS" : "FAIL");
    failures += !pass;
}

static int stopped(const SpeedTune *s) {
    return !s->wheel[0].pwm && !s->wheel[1].pwm;
}

static void guard(const char *name, const char *condition, SpeedTune *s,
                  int left, int right, int fault) {
    int before = s->phase;
    st_tick(s, left, right);
    int expected = fault ? ST_FAIL : before;
    int valid = s->phase == expected && (!fault || stopped(s));
    report(name, condition, fault, s->fault, 1, valid, s);
}

static void probe(SpeedTune *s) {
    st_start(s);
    for (int i = 0; i < ST_REST_TICKS; ++i) st_tick(s, 0, 0);
}

static void feedforward(SpeedTune *s) {
    st_start(s);
    s->ground_probes = 2;
    for (int i = 0; i < ST_REST_TICKS; ++i) st_tick(s, 0, 0);
}

static void boundaries(void) {
    SpeedTune s;
    for (int sign = -1; sign <= 1; sign += 2) {
        probe(&s);
        guard("speed", sign < 0 ? "-32 count/tick" : "+32 count/tick",
              &s, sign * 32, sign * 32, ST_OK);
        guard("speed", sign < 0 ? "-33 count/tick" : "+33 count/tick",
              &s, sign * 33, sign * 33, ST_FAST);
        guard("fault_latch", "zero feedback after overspeed", &s, 0, 0, ST_FAST);

        feedforward(&s);
        s.wheel[0].position = s.wheel[1].position = sign * 28098L;
        guard("origin", sign < 0 ? "-28099 count" : "+28099 count", &s, sign, sign, ST_OK);
        guard("origin", sign < 0 ? "-28100 count" : "+28100 count", &s, sign, sign, ST_DISTANCE);
    }

    probe(&s);
    s.wheel[1].path = 299998L;
    guard("travel", "299999 count", &s, 1, 1, ST_OK);
    guard("travel", "300000 count", &s, 1, 1, ST_PATH);

    probe(&s);
    s.total = 26999;
    guard("timeout", "27000 ticks", &s, 0, 0, ST_OK);
    guard("timeout", "27001 ticks", &s, 0, 0, ST_TIMEOUT);

    feedforward(&s);
    s.wheel[1].position = 448;
    guard("wheel_skew", "449 count", &s, 0, 1, ST_OK);
    guard("wheel_skew", "450 count", &s, 0, 1, ST_MISMATCH);

    probe(&s);
    guard("wrong_way", "-1 count/tick", &s, -1, 0, ST_OK);
    guard("wrong_way", "-2 count/tick for 1 tick", &s, -2, 0, ST_OK);
    guard("wrong_way", "-2 count/tick for 2 ticks", &s, -2, 0, ST_OK);
    guard("wrong_way", "-2 count/tick for 3 ticks", &s, -2, 0, ST_REVERSE);

    feedforward(&s);
    s.wheel[0].pwm = s.wheel[1].pwm = 400;
    for (int i = 0; i < 18; ++i) st_tick(&s, 1, 1);
    guard("stall", "400 PWM with 1 count/tick for 19 ticks", &s, 1, 1, ST_OK);
    guard("stall", "400 PWM with 1 count/tick for 20 ticks", &s, 1, 1, ST_NO_RESPONSE);
    int status = st_run_begin(&s);
    report("handoff", "after failed tune", ST_RUN_NOT_READY, status, 1, stopped(&s), &s);

    st_start(&s);
    for (int i = 0; i < 119; ++i) st_tick(&s, 1, 1);
    guard("moving", "120 ticks without rest", &s, 1, 1, ST_OK);
    guard("moving", "121 ticks without rest", &s, 1, 1, ST_MOVING);

    feedforward(&s);
    guard("soft_limit", "28 count/tick during FF", &s, 28, 28, ST_OK);
    st_tick(&s, 29, 29);
    report("soft_limit", "29 count/tick during FF: retry without drive", ST_OK, s.fault,
           1, stopped(&s) && s.phase == ST_REST && s.ground_ff_retries[0] == 1, &s);
    feedforward(&s);
    s.ground_ff_retries[0] = ST_GROUND_FF_RETRIES;
    guard("soft_limit", "29 count/tick after 6 FF retries", &s, 29, 29, ST_BAD_PROBE);

    feedforward(&s);
    guard("wheel_gap", "18 count/tick difference", &s, 18, 0, ST_OK);
    for (int i = 0; i < 2; ++i) st_tick(&s, 19, 0);
    guard("wheel_gap", "19 count/tick difference for 3 ticks", &s, 19, 0, ST_OK);
    guard("wheel_gap", "19 count/tick difference for 4 ticks", &s, 19, 0, ST_MISMATCH);

    st_start(&s);
    s.phase = ST_G_BRAKE;
    s.wheel[0].position = s.wheel[1].position = 1398;
    guard("brake_distance", "1399 count", &s, 1, 1, ST_OK);
    guard("brake_distance", "1400 count", &s, 1, 1, ST_G_BRAKE_LIMIT);

    st_start(&s);
    s.phase = ST_G_BRAKE;
    s.age = 110;
    guard("brake_time", "111 ticks", &s, 1, 1, ST_OK);
    guard("brake_time", "112 ticks", &s, 1, 1, ST_G_BRAKE_LIMIT);

    st_start(&s);
    s.phase = ST_G_RETURN;
    s.dir = 1;
    s.age = 3399;
    s.wheel[0].position = s.wheel[1].position = 6500;
    guard("return_time", "3400 ticks", &s, -2, -2, ST_OK);
    guard("return_time", "3401 ticks", &s, -2, -2, ST_G_RETURN_LIMIT);

    st_start(&s);
    s.ground_probes = 2;
    s.wheel[0].position = s.wheel[1].position = 28100 - (32 * 189 + 1400);
    for (int i = 0; i < ST_REST_TICKS - 1; ++i) st_tick(&s, 0, 0);
    guard("space", "projected 28100 count before FF", &s, 0, 0, ST_G_SPACE);
}

static void handoff(void) {
    SpeedTune s;
    st_start(&s);
    int status = st_run_begin(&s);
    report("handoff", "before tuning", ST_RUN_NOT_READY, status, 1, stopped(&s), &s);
    for (int ticks = 0; ticks <= ST_TIME_LIMIT && s.phase != ST_PASS && s.phase != ST_FAIL; ++ticks) {
        int y = s.ref;
        if (s.phase == ST_G_PROBE) y = 4;
        if (s.phase == ST_FF) y = 5 * (s.index + 1);
        if (s.phase == ST_REST || s.phase == ST_G_BRAKE) y = 0;
        if (s.dir) y = -y;
        st_tick(&s, y, y);
    }
    report("handoff", "synthetic tune confirmation streak", ST_PASS, s.phase, 2, s.streak, &s);
    status = st_run_begin(&s);
    report("handoff", "after PASS", ST_RUN_OK, status, 1, stopped(&s), &s);
    for (int i = 0; i < 11; ++i) status = st_run_tick(&s, 10, 20, 0, 0);
    report("start", "11 quiet ticks", ST_RUN_OK, status, 1, stopped(&s), &s);
    status = st_run_tick(&s, 10, 20, 0, 0);
    report("start", "12 quiet ticks both wheels positive", ST_RUN_OK, status, 1,
           s.wheel[0].pwm > 0 && s.wheel[1].pwm > 0, &s);
    status = st_run_tick(&s, -10, 20, 10, 20);
    report("reverse", "left only while moving", ST_RUN_OK, status, 1,
           !s.wheel[0].pwm && s.wheel[1].pwm > 0, &s);
    for (int i = 0; i < 11; ++i) st_run_tick(&s, -10, 20, 0, 20);
    status = st_run_tick(&s, -10, 20, 1, 20);
    report("reverse", "1 pulse restarts wait", ST_RUN_OK, status, 0, s.run_quiet[0], &s);
    for (int i = 0; i < 11; ++i) status = st_run_tick(&s, -10, 20, 0, 20);
    report("reverse", "11 quiet ticks after pulse", ST_RUN_OK, status, 0, s.wheel[0].pwm, &s);
    status = st_run_tick(&s, -10, 20, 0, 20);
    report("reverse", "12 quiet ticks after pulse", ST_RUN_OK, status, 1,
           s.wheel[0].pwm < 0 && s.wheel[1].pwm > 0, &s);
    status = st_run_tick(&s, -20, 20, 0, 0);
    report("saturation", "both wheels PWM magnitude", ST_RUN_OK, status, 1600,
           abs(s.wheel[0].pwm), &s);
    report("saturation", "right wheel positive PWM", ST_RUN_OK, status, 1600,
           s.wheel[1].pwm, &s);
    status = st_run_tick(&s, -20, 9, 0, 0);
    report("bad_target", "9 count/tick", ST_RUN_BAD_TARGET, status, 1,
           stopped(&s) && !s.run_active, &s);
    status = st_run_tick(&s, 10, 20, 0, 0);
    report("handoff", "after rejected target", ST_RUN_NOT_READY, status, 1, stopped(&s), &s);
    st_run_begin(&s);
    status = st_run_tick(&s, -21, 10, 0, 0);
    report("bad_target", "-21 count/tick", ST_RUN_BAD_TARGET, status, 1,
           stopped(&s) && !s.run_active, &s);
    st_run_begin(&s);
    for (int i = 0; i < 12; ++i) st_run_tick(&s, 10, 10, 0, 0);
    status = st_run_tick(&s, 10, 10, -32768, 0);
    report("overspeed", "-32768 count/tick", ST_RUN_OVERSPEED, status, 1,
           stopped(&s) && !s.run_active, &s);
}

int main(void) {
    puts("case,condition,expected_code,observed_code,expected_value,observed_value,pwm_L,pwm_R,result");
    boundaries();
    handoff();
    return failures != 0;
}
