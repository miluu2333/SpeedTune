#include "speed_tune.h"
#include <assert.h>
#include <stdio.h>
#include "ground_key.inc"

static int sign_of(const SpeedTune *s) { return s->dir ? -1 : 1; }

static void enter_confirmation(SpeedTune *s) {
    st_start(s);
    s->ground_probes=2;
    s->stage=2;
    s->confirming=1;
    s->round=1;
    s->has_best=1;
    s->challenges=ST_CHALLENGERS;
    for(int i=0;i<2;++i) {
        for(int d=0;d<2;++d) {
            s->wheel[i].feed[d].input_gain=.01f;
            s->wheel[i].feed[d].slope_q7=1600;
        }
#ifndef ST_PID_BACKEND
        s->wheel[i].b0=.01f;
        s->wheel[i].wc=.22f;
        s->wheel[i].wo=.46f;
#endif
    }
}

static void test_confirmations(void) {
    static const int levels[]={10,15,20,15,10};
    SpeedTune s;
    int count[2][2]={0},brakes[2][2]={0},last_dir=-1,quiet=0,delayed=0;
    enter_confirmation(&s);
    while(s.phase!=ST_PASS && s.phase!=ST_FAIL) {
        int phase=s.phase,d=s.dir,level=s.index,age=s.age,kind=s.ground_high_stop;
        int powered=phase==ST_STEP || phase==ST_SWEEP || phase==ST_G_LEVEL ||
            phase==ST_DISTURB || phase==ST_G_RETURN;
        int y=powered ? sign_of(&s)*s.ref : 0;
        if(phase==ST_G_LEVEL && !delayed && age==10) {
            y=sign_of(&s)*(s.ref-3);
            delayed=1;
        }
        if(powered && last_dir!=d) {
            assert(quiet>=ST_REST_TICKS);
            last_dir=d;
        }
        quiet=y ? 0 : quiet+1;
        if(phase==ST_G_BRAKE) assert(!s.wheel[0].pwm && !s.wheel[1].pwm);
        st_tick(&s,y,y);
        if(phase==ST_G_LEVEL && delayed==1 && age==10) {
            assert(s.ground_hold==0);
            assert(!s.ground_sample_steady);
            delayed=2;
        }
        if(phase==ST_G_LEVEL && (s.phase!=phase || s.index!=level)) {
            assert(s.ground_sample_steady && !(s.ground_flags&ST_G_STEADY));
            assert(s.ground_hold==ST_GROUND_HOLD || s.phase==ST_G_LEVEL);
            assert(y==sign_of(&s)*(kind==2 ? ST_HIGH : levels[level]));
            assert(age+1>=ST_GROUND_HOLD);
            ++count[d][kind-1];
        }
        if(phase==ST_G_BRAKE && s.phase!=phase) ++brakes[d][kind-1];
    }
    assert(delayed==2 && s.phase==ST_PASS && s.streak==2);
    for(int d=0;d<2;++d) {
        assert(count[d][0]==10 && count[d][1]==2);
        assert(brakes[d][0]==2 && brakes[d][1]==2);
    }
}

static void test_stops(void) {
    SpeedTune s;
    int i;
    st_start(&s);
    for(i=0;i<100 && s.ground_probes<2;++i) {
        int y=s.phase==ST_G_PROBE ? 4*sign_of(&s) : 0;
        st_tick(&s,y,y);
    }
    assert(s.ground_probes==2 && s.phase==ST_REST);
    st_start(&s);
    for(i=0;i<100 && s.phase!=ST_FAIL;++i) st_tick(&s,0,0);
    assert(s.fault==ST_NO_RESPONSE);

    enter_confirmation(&s);
    /* FF stage has no controller to return on. */
    s.stage=0;
    s.wheel[0].position=s.wheel[1].position=27500;
    for(i=0;i<ST_REST_TICKS;++i) st_tick(&s,0,0);
    assert(s.fault==ST_G_SPACE && !s.wheel[0].pwm && !s.wheel[1].pwm);

    enter_confirmation(&s);
    s.ground_high_stop=1;
    for(i=0;i<ST_REST_TICKS;++i) st_tick(&s,0,0);
    for(i=0;i<ST_GROUND_DWELL_MAX;++i) st_tick(&s,7,7);
    assert(s.phase==ST_G_BRAKE && (s.wheel[0].issue&ST_LATE));
    assert(!s.ground_sample_steady && !(s.ground_flags&ST_G_STEADY));
    assert(s.ground_failed_round==s.round && s.ground_failed_level==ST_LOW);
    for(i=0;i<=ST_GROUND_BRAKE_MAX && s.phase==ST_G_BRAKE;++i) st_tick(&s,2,2);
    assert(s.fault==ST_G_BRAKE_LIMIT && !s.wheel[0].pwm && !s.wheel[1].pwm);
    assert(s.sample_phase==ST_G_BRAKE && s.ground_sample_ref==0 &&
           s.ground_failed_level==ST_LOW);

    st_start(&s);
    s.wheel[0].position=s.wheel[1].position=ST_RADIUS-ST_COAST_RESERVE-1;
    st_tick(&s,1,1);
    assert(s.fault==ST_DISTANCE);
    st_start(&s);
    st_tick(&s,ST_SPEED_LIMIT+1,0);
    assert(s.fault==ST_FAST);

    enter_confirmation(&s);
    s.wheel[0].position=s.wheel[1].position=7000;
    for(i=0;i<ST_REST_TICKS;++i) st_tick(&s,0,0);
    assert(s.phase==ST_G_RETURN && s.dir==1 && s.stage==2);
    for(i=0;i<800 && s.phase==ST_G_RETURN;++i) st_tick(&s,-10,-10);
    assert(s.phase==ST_REST && s.wheel[0].position>0 &&
           s.wheel[0].position<=ST_GROUND_RETURN_NEAR && s.wheel[0].path>0);
    for(i=0;i<ST_REST_TICKS;++i) st_tick(&s,0,0);
    assert(s.phase==ST_STEP && s.dir==0);
}

static void begin_delayed_upstep(SpeedTune *s) {
    enter_confirmation(s);
    s->confirming=0;
    s->has_best=0;
    s->repeat=ST_REPEATS-1;
    for(int i=0;i<ST_REST_TICKS;++i) st_tick(s,0,0);
    assert(s->phase==ST_STEP && s->ref==ST_LOW);
    for(int i=0;i<ST_WINDOW;++i) st_tick(s,ST_LOW,ST_LOW);
    assert(s->phase==ST_STEP && s->ref==ST_HIGH && s->age==0);
}

static void test_delayed_step(void) {
    SpeedTune s;
    const int delay=50;
    begin_delayed_upstep(&s);
    for(int i=0;i<delay;++i) {
        st_tick(&s,ST_HIGH,ST_LOW+2);
        assert(s.phase==ST_STEP && s.ref==ST_HIGH);
        assert(!s.ground_sample_steady);
    }
    for(int i=1;i<ST_HOLD;++i) {
        st_tick(&s,ST_HIGH,ST_HIGH);
        assert(s.phase==ST_STEP && s.ref==ST_HIGH);
    }
    st_tick(&s,ST_HIGH,ST_HIGH);
    assert(s.phase==ST_STEP && s.ref==ST_LOW && s.index==2);
    assert(s.ground_sample_steady && !(s.ground_flags&ST_G_STEADY));
    assert(s.wheel[0].metric[0][1].t90==1);
    assert(s.wheel[1].metric[0][1].t90==delay+1);
    assert(!(s.wheel[0].issue&(ST_SLOW|ST_LATE)));
    assert((s.wheel[1].issue&(ST_SLOW|ST_LATE))==(ST_SLOW|ST_LATE));

    begin_delayed_upstep(&s);
    for(int i=1;i<ST_GROUND_STEP_MAX;++i) {
        st_tick(&s,ST_LOW,ST_LOW);
        assert(s.phase==ST_STEP && s.ref==ST_HIGH);
    }
    st_tick(&s,ST_LOW,ST_LOW);
    assert(s.phase==ST_REST && s.stage==3 && s.sample_index==1);
    assert(s.sample_tick==ST_GROUND_STEP_MAX && s.ground_swept==0);
    assert(!s.ground_sample_steady);
    assert(s.wheel[0].stats[0][1].runs==1 && s.wheel[0].stats[0][2].runs==0);
    assert((s.wheel[0].issue&(ST_SLOW|ST_LATE))==(ST_SLOW|ST_LATE));
    assert(!s.wheel[0].pwm && !s.wheel[1].pwm);
    st_tick(&s,ST_LOW,ST_LOW);
    assert(s.phase==ST_REST && s.quiet==0);

    begin_delayed_upstep(&s);
    s.wheel[0].position=s.wheel[1].position=18000;
    for(int i=0;i<ST_WINDOW;++i) st_tick(&s,ST_LOW,ST_LOW);
    assert(s.phase==ST_FAIL && s.fault==ST_G_SPACE);
    assert(!s.wheel[0].pwm && !s.wheel[1].pwm);
}

static void test_feed_retry(void) {
    for(int dir=0;dir<2;++dir) {
        SpeedTune s;
        int sign=dir ? -1 : 1;
        st_start(&s);
        s.ground_probes=2;
        s.stage=dir;
        for(int i=0;i<ST_REST_TICKS;++i) st_tick(&s,0,0);
        assert(s.phase==ST_FF && s.index==0 && s.wheel[0].pwm==sign*500);
        st_tick(&s,sign*ST_GROUND_FF_SOFT_LIMIT,sign*ST_GROUND_FF_SOFT_LIMIT);
        assert(s.phase==ST_REST && s.ground_ff_retries[dir]==1);
        assert(!s.wheel[0].pwm && !s.wheel[1].pwm);
        st_tick(&s,sign*4,sign*4);
        for(int i=1;i<ST_REST_TICKS;++i) {
            st_tick(&s,0,0);
            assert(s.phase==ST_REST);
        }
        st_tick(&s,0,0);
        assert(s.phase==ST_FF && s.index==0 && s.wheel[0].pwm==sign*250);
        s.ground_ff_retries[dir]=ST_GROUND_FF_RETRIES;
        st_tick(&s,sign*ST_GROUND_FF_SOFT_LIMIT,sign*ST_GROUND_FF_SOFT_LIMIT);
        assert(s.phase==ST_FAIL && s.fault==ST_BAD_PROBE && !s.wheel[0].pwm);
    }
}

static void test_three_point_feed(void) {
    static const int duty[]={500,1000,1500};
    SpeedTune s;
    st_start(&s);
    s.ground_probes=2;
    for(int dir=0;dir<2;++dir) {
        int sign=dir ? -1 : 1;
        for(int i=0;i<ST_REST_TICKS;++i) st_tick(&s,0,0);
        for(int k=0;k<3;++k) {
            int v=5*(k+1)-2*dir;
            assert(s.phase==ST_FF && s.dir==dir && s.index==k);
            assert(s.wheel[0].pwm==sign*duty[k]);
            for(int i=1;i<=ST_GROUND_FF_MIN;++i) {
                /* The right wheel is still changing at the one-second mark. */
                int unsettled=dir==0 && k==0 && i>ST_GROUND_FF_MIN-16 && i%2;
                st_tick(&s,sign*v,sign*(v+4*unsettled));
                if(i<ST_GROUND_FF_MIN || (dir==0 && k==0)) {
                    assert(s.phase==ST_FF && s.index==k && !s.ground_sample_steady);
                }
            }
            if(dir==0 && k==0) for(int i=0;i<2*ST_GROUND_FF_HALF;++i)
                st_tick(&s,sign*v,sign*v);
            assert(s.ground_sample_steady && !(s.ground_flags&ST_G_STEADY));
            assert(s.ground_ff[dir][0][k].ticks>=ST_GROUND_FF_MIN);
            assert(s.ground_ff[dir][0][k].pulses==v*s.ground_ff[dir][0][k].ticks);
            assert(s.ground_ff[dir][1][k].speed16==16*v);
        }
        assert(s.phase==ST_REST && !s.wheel[0].pwm);
        assert(s.ground_flags & (dir ? ST_G_FF_REVERSE : ST_G_FF_FORWARD));
    }
    assert(s.round==1 && s.wheel[0].feed[0].slope_q7==12800);
    assert(s.wheel[0].feed[1].slope_q7==12800);
    assert(s.wheel[0].feed[0].offset==0 && s.wheel[0].feed[1].offset==200);
    st_start(&s);
    s.ground_probes=2;
    for(int i=0;i<ST_REST_TICKS;++i) st_tick(&s,0,0);
    for(int i=0;i<ST_GROUND_FF_MAX;++i) st_tick(&s,8,(i%2) ? 5 : 11);
    assert(s.phase==ST_FAIL && s.fault==ST_BAD_PROBE && !s.ground_sample_steady);
    assert(!(s.ground_flags&ST_G_FF_FORWARD) && !s.wheel[0].pwm);
}

static void test_key(void) {
    unsigned char state=0,ticks=0;
    int events=0;
    for(int i=0;i<500;++i) assert(!ground_start_key(&state,&ticks,1));
    for(int i=0;i<5;++i) assert(!ground_start_key(&state,&ticks,0));
    for(int i=0;i<3;++i) assert(!ground_start_key(&state,&ticks,1));
    assert(!ground_start_key(&state,&ticks,0));
    for(int i=0;i<30;++i) assert(!ground_start_key(&state,&ticks,1));
    for(int i=0;i<30;++i) events+=ground_start_key(&state,&ticks,0);
    assert(events==1);
}

#ifdef ST_PID_BACKEND
/* Replay a downstep with a slow wheel. A single nonzero duty breaks the
   zero-duty evidence. Reaching 90% on the deadline counts as success. */
static void test_coast_limit(int pulse_tick,int reach_tick,int expected) {
    SpeedTune s;
    begin_delayed_upstep(&s);
    for(int tick=0;tick<ST_WINDOW;++tick) st_tick(&s,ST_HIGH,ST_HIGH);
    assert(s.phase==ST_STEP && s.index==2);
    for(int tick=1;tick<=ST_T90_LIMIT;++tick) {
        s.wheel[0].pwm=tick==pulse_tick ? 1 : 0;
        st_tick(&s,tick>=reach_tick ? ST_LOW+1 : ST_LOW+3,ST_LOW);
    }
    assert(s.wheel[0].coast_misses[0]==expected);
    assert(!s.wheel[1].coast_misses[0] && !s.wheel[0].coast_misses[1]);
}
#endif

int main(void) {
#ifdef ST_PID_BACKEND
    test_coast_limit(0,ST_T90_LIMIT+1,1);
    test_coast_limit(1,ST_T90_LIMIT+1,0);
    test_coast_limit(ST_T90_LIMIT,ST_T90_LIMIT+1,0);
    test_coast_limit(0,ST_T90_LIMIT,0);
#endif
    test_key();
    test_confirmations();
    test_stops();
    test_delayed_step();
    test_feed_retry();
    test_three_point_feed();
    puts("ground: steady gates, three-point bidirectional FF, retries, delayed steps, confirmations and guards OK");
    return 0;
}
