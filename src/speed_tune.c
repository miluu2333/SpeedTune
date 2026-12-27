#include "speed_tune.h"
#include <math.h>
#include <string.h>

/* stage 0,1 measures FF forward/reverse; 2,3 validates forward/reverse. */
static int sign_of_leg(const SpeedTune *s) { return s->dir ? -1 : 1; }
static int abs_i(int v) { return v<0 ? -v : v; }
static long abs_l(long v) { return v<0 ? -v : v; }
static long clamp(long v,long lo,long hi) { return v<lo ? lo : (v>hi ? hi : v); }

/* Signed feedforward with positional PI(D). The normalized leg never drives
   through zero. D uses measurement; integral uses conditional anti-windup. */
static int backend_output(StWheel *w,int dir,int ref,int measured) {
    int sign=dir ? -1 : 1;
    StFeed *f=&w->feed[dir];
    int v=measured*sign,e=ref-v;
    long inc=(long)w->gain_i*e;
    long base=128L*f->offset+(long)f->slope_q7*ref+(long)w->gain_p*e
             -(long)w->gain_d*(v-w->prev_y);
    int change=ref-w->last_ref;
    long candidate;
    if(change>=ST_PID_STEP_TRIGGER || change<=-ST_PID_STEP_TRIGGER)
        w->step_left=change;
    w->last_ref=ref;
    if(change<0 && w->decel_enabled)
        base+=w->decel_q7[dir]*change*3/4;
    /* Keep full P on acceleration. Limit only new positive integral during
       the first few ticks, so stored load compensation is preserved. */
    if(w->step_left>0 && e>0)
        inc=inc*3/8;
    /* Drop some forward duty immediately on a lower command, in units of
       this direction's measured feedforward slope. Release near the target. */
    if(w->step_left<0 && e < -1)
        base+=(long)f->slope_q7*w->step_left*3/8;
    w->step_left/=2;
    candidate=base+w->integral+inc;
    if(!((candidate>128L*ST_MAX_PWM && e>0) || (candidate<0 && e<0)))
        w->integral=clamp(w->integral+inc,-128L*ST_MAX_PWM,128L*ST_MAX_PWM);

    w->prev_y=v;
    return sign*(int)((clamp(base+w->integral,0,128L*ST_MAX_PWM)+64)/128);
}
/* All three bins must lack a measurable fundamental in the same direction.
   Compare each one-axis trial against its starting gains. A wheel sensor,
   the load and the actuator can all cause this symptom. */
static int try_weak_sweep(StWheel *w,int round) {
    int dir,k,largest;
    if(w->issue & ST_FREQ_LOW) for(dir=0;dir<2;++dir) {
        largest=0;
        for(k=0;k<ST_BINS;++k)
            if(w->bins[dir][k].gain_pct>largest) largest=w->bins[dir][k].gain_pct;
        if(largest>ST_SWEEP_WEAK_PCT) continue;
        if(!w->weak_stage || dir!=w->weak_dir || round!=w->weak_round+1 ||
           largest>=w->weak_baseline+ST_SWEEP_PROGRESS_PCT) {
            w->weak_stage=1; w->weak_dir=dir; w->weak_baseline=largest;
            w->weak_p=w->gain_p; w->weak_i=w->gain_i;
            w->gain_p=(int)clamp(5L*w->weak_p/4,1,32000);
        } else {
            w->gain_p=w->weak_p;
            w->gain_i=w->weak_i;
            if(++w->weak_stage==2)
                w->gain_i=(int)clamp(3L*w->weak_i/2,1,32000);
        }
        w->weak_round=round; w->weak_gain=largest;
        return 1;
    }
    w->weak_stage=0;
    return 0;
}
static int adjust_from_step(StWheel *w,int round) {
    int d,k,c,excess,best=0,cause=0,dir=0,step=0;
    int p=100,i=100,move,retry,axis=0,sum,limit,index;
    const StRepeat *group;
    /* Prefer recurring ringing over slow tracking: increasing loop gain in
       response to a slow crossing in a ringing trace is ambiguous. */
    for(c=ST_DIAG_RING;c>=ST_DIAG_SLOW;--c) {
        for(d=0;d<2;++d) for(k=0;k<ST_STEPS;++k) {
            const StRepeat *a=&w->stats[d][k];
            if(a->hits[c-1]<=ST_REPEATS/2) continue;
            excess=a->excess[c-1]/a->hits[c-1];
            if(c==ST_DIAG_TAIL && a->hits[ST_DIAG_SLOW-1]>ST_REPEATS/2) continue;
            if(excess>best) { cause=c; dir=d; step=k; best=excess; }
        }
        if(cause) break;
    }
    if(!cause) return 0;
    group=&w->stats[dir][step];
    index=cause-1;
    sum=cause==ST_DIAG_SLOW ? group->t90_sum :
        (cause==ST_DIAG_TAIL ? group->outside_sum+group->runs : group->ring_sum);
    limit=cause==ST_DIAG_SLOW ? ST_T90_LIMIT :
          (cause==ST_DIAG_TAIL ? ST_SETTLE : ST_RING_LIMIT);
    if(w->diag_round==round-1 && w->diag==cause && w->diag_dir==dir && w->diag_step==step &&
       group->runs==ST_REPEATS && group->hi[index]<=ST_WINDOW && w->prior_hi<=ST_WINDOW &&
       group->hi[index]+1<w->prior_lo && sum>group->runs*limit) {
        int dp=w->gain_p!=w->diag_p, di=w->gain_i!=w->diag_i, dd=w->gain_d!=w->diag_d;
        if(dp+di+dd==1) axis=dp ? 1 : (di ? 2 : 3);
    }
    if(axis) {
        int g1=axis==1 ? w->diag_p : (axis==2 ? w->diag_i : w->diag_d);
        int g2=axis==1 ? w->gain_p : (axis==2 ? w->gain_i : w->gain_d);
        long bound=clamp(35L*g2/100,1,32000);
        long step_gain=(long)(g2-g1)*(sum-group->runs*limit)/(w->prior_sum-sum);
        int g3=(int)clamp(g2+clamp(step_gain,-bound,bound),axis==3 ? 0 : 1,32000);
        if(g3!=g2) {
            w->fit_axis=axis; w->fit_g1=g1; w->fit_g2=g2; w->fit_g3=g3;
            w->fit_m1=w->prior_sum; w->fit_m2=sum;
            w->diag_round=round; w->diag_pct=w->diag_base_pct=best; w->diag_retry=0;
            w->diag_p=w->gain_p; w->diag_i=w->gain_i; w->diag_d=w->gain_d;
            w->prior_sum=sum; w->prior_lo=group->lo[index]; w->prior_hi=group->hi[index];
            if(axis==1) w->gain_p=g3;
            else if(axis==2) w->gain_i=g3;
            else w->gain_d=g3;
            return 1;
        }
    }
    w->prior_sum=sum; w->prior_lo=group->lo[index]; w->prior_hi=group->hi[index];
    retry=w->diag==cause && w->diag_dir==dir && w->diag_step==step &&
          w->diag_round==round-1 && best>=w->diag_base_pct;
    if(retry) {
        w->gain_p=w->diag_p; w->gain_i=w->diag_i; w->gain_d=w->diag_d;
        if(w->diag_retry) {
            w->diag_round=round; w->diag_pct=best;
            return -1;
        }
    }
    w->diag=cause; w->diag_dir=dir; w->diag_step=step; w->diag_pct=best;
    w->diag_round=round; w->diag_retry=retry;
    if(!retry) w->diag_base_pct=best;
    w->diag_p=w->gain_p; w->diag_i=w->gain_i; w->diag_d=w->gain_d;
    move=(int)clamp(5+best/2,5,35);
    if(cause==ST_DIAG_RING) {
        if(retry) w->gain_d=(int)clamp(w->gain_d+clamp((long)w->gain_p*move/200,1,32000),0,32000);
        else i-=move;
    } else if(cause==ST_DIAG_SLOW) {
        if(retry) i+=move;
        else p+=move;
    } else if(100*w->stats[dir][step].worst_peak >
              ST_OVERSHOOT_PCT*(step ? ST_HIGH-ST_LOW : ST_LOW)) {
        i-=move;
        if(retry) p-=move;
    } else {
        if(retry) p+=move;
        else i+=move;
    }
    w->gain_p=(int)clamp((long)w->gain_p*p/100,1,32000);
    w->gain_i=(int)clamp((long)w->gain_i*i/100,1,32000);
    return 1;
}

static void backend_adjust(StWheel *w) {
    int p=125,i=115,dir;
    /* Try earlier duty reduction if a distorted waveform repeatedly hits
       zero duty above the target. Retest this candidate through both legs. */
    if(!w->decel_enabled && (w->issue & ST_FREQ_RESIDUAL)) {
        for(dir=0;dir<2;++dir) {
            const StBin *b=&w->bins[dir][ST_BINS-1];
            if(b->floor_ticks>=4 && b->residual_mse_x100>
               100*ST_SWEEP_RESIDUAL_RMS*ST_SWEEP_RESIDUAL_RMS) {
                w->decel_enabled=1;
                return;
            }
        }
    }
    if(w->issue & (ST_PEAK|ST_FREQ_PEAK|ST_FREQ_RESIDUAL)) {
        p=75;
        i=65;
        w->gain_d=w->gain_p/10;
        if(w->issue & ST_PEAK) {
            int step,peak=0;
            for(dir=0;dir<2;++dir) for(step=0;step<ST_STEPS;++step) {
                int value=w->stats[dir][step].worst_peak;
                if(value>peak) peak=value;
            }
            /* Size the reduction by the worst measured step. Keep enough I
               for load rejection, even when a large peak calls for less P. */
            if(peak>0) {
                p=(int)clamp((long)ST_OVERSHOOT_PCT*(ST_HIGH-ST_LOW)/peak,45,75);
                i=(int)clamp((long)p*p/100,35,65);
            }
        }
    }
    else if(w->issue & (ST_BIAS|ST_DISTURBANCE)) i=150;
    w->gain_p=(int)clamp((long)w->gain_p*p/100,1,32000);
    w->gain_i=(int)clamp((long)w->gain_i*i/100,1,32000);
}
static void backend_seed(StWheel *w) {
    int dir;
    float slope=(w->feed[0].slope_q7+1.0f*w->feed[1].slope_q7)/256.0f;
    float b=(w->feed[0].input_gain+w->feed[1].input_gain)*0.5f;
    for(dir=0;dir<2;++dir) {
        float inv=128.0f/w->feed[dir].input_gain;
        w->decel_q7[dir]=(long)(inv>128L*ST_MAX_PWM ? 128L*ST_MAX_PWM : inv);
    }
    /* Nominal five-sample tracking time, then validate using real steps. */
    w->gain_p=(int)clamp((long)(128.0f/(5.0f*b)),1,32000);
    w->gain_i=(int)clamp((long)(128.0f*slope/5.0f),1,32000);
}
static void backend_reset(StWheel *w) {
    w->integral=0; w->prev_y=0; w->last_ref=0; w->step_left=0;
}
static void backend_save(StWheel *w) {
    w->best_decel=w->decel_enabled;
    w->best_p=w->gain_p; w->best_i=w->gain_i; w->best_d=w->gain_d;
}
/* Ground mode has one qualifying candidate and no challenger rounds. */
static void restore_candidate(StWheel *w) {
    w->decel_enabled=w->best_decel;
    w->gain_p=w->best_p;
    w->gain_i=w->best_i;
    w->gain_d=w->best_d;
}


static void stop(SpeedTune *s,int phase,int fault) {
    s->phase=phase; s->fault=fault; s->quiet=0; s->age=0;
    s->ground_flags&=~ST_G_STEADY;
    s->wheel[0].pwm=s->wheel[1].pwm=0;
}
void st_start(SpeedTune *s) {
    memset(s,0,sizeof(*s)); stop(s,ST_REST,0);
}
static int guard(SpeedTune *s,const int *y) {
    int i;
    if (++s->total>ST_TIME_LIMIT) return ST_TIMEOUT;
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i];
        if(y[i]<-ST_SPEED_LIMIT || y[i]>ST_SPEED_LIMIT) return ST_FAST;
        w->position+=y[i]; w->path+=abs_i(y[i]);
        if(abs_l(w->position)>=ST_RADIUS-ST_COAST_RESERVE) return ST_DISTANCE;
        if(w->path>=ST_PATH_LIMIT) return ST_PATH;
        w->quiet_drive=(abs_i(w->pwm)>=ST_FF_LOW && abs_i(y[i])<=1) ? w->quiet_drive+1 : 0;
        if(w->quiet_drive>=ST_STALL_TICKS) return ST_NO_RESPONSE;
        w->wrong=(w->pwm && sign_of_leg(s)*y[i]<-1) ? w->wrong+1 : 0;
        if(w->wrong>=3) return ST_REVERSE;
    }
    if(abs_l(s->wheel[0].position-s->wheel[1].position)>=ST_TWIST_LIMIT) return ST_MISMATCH;
    s->mismatch=abs_i(y[0]-y[1])>18 ? s->mismatch+1 : 0;
    return s->mismatch>=4 ? ST_MISMATCH : ST_OK;
}
void st_drive(StWheel *w,int dir,int ref,int measured) {
    int sign=dir ? -1 : 1;
    long magnitude=(long)sign*backend_output(w,dir,ref,measured);
    w->pwm=sign*(int)clamp(magnitude,0,ST_MAX_PWM);
}
static void run_idle(StWheel *w) {
    backend_reset(w);
    w->pwm=0;
}
int st_run_begin(SpeedTune *s) {
    int i;
    if(s->phase!=ST_PASS || s->fault) return ST_RUN_NOT_READY;
    for(i=0;i<ST_WHEELS;++i) {
        run_idle(&s->wheel[i]);
        s->run_quiet[i]=0;
        s->run_dir[i]=0;
    }
    s->run_active=1;
    return ST_RUN_OK;
}
static void run_wheel(SpeedTune *s,int i,int ref,int measured) {
    StWheel *w=&s->wheel[i];
    int dir=ref<0 ? -1 : 1;
    if(!ref || dir!=s->run_dir[i]) {
        /* Count only complete zero-output intervals. A held reverse request
           keeps the wheel coasting until the encoder has stayed quiet. */
        if(w->pwm || measured) s->run_quiet[i]=0;
        else if(s->run_quiet[i]<ST_REST_TICKS) ++s->run_quiet[i];
        run_idle(w);
        s->run_dir[i]=0;
        if(!ref || s->run_quiet[i]<ST_REST_TICKS) return;
        s->run_dir[i]=dir;
    }
    s->run_quiet[i]=0;
    st_drive(w,dir<0,dir*ref,measured);
}
static int run_target_ok(int ref) {
    return !ref || (ref>=ST_LOW && ref<=ST_HIGH) || (ref>=-ST_HIGH && ref<=-ST_LOW);
}
int st_run_tick(SpeedTune *s,int ref_left,int ref_right,int left,int right) {
    int status=ST_RUN_OK;
    if(s->phase!=ST_PASS || !s->run_active) return ST_RUN_NOT_READY;
    if(left < -ST_SPEED_LIMIT || left > ST_SPEED_LIMIT ||
       right < -ST_SPEED_LIMIT || right > ST_SPEED_LIMIT) status=ST_RUN_OVERSPEED;
    else if(!run_target_ok(ref_left) || !run_target_ok(ref_right)) status=ST_RUN_BAD_TARGET;
    if(status!=ST_RUN_OK) {
        run_idle(&s->wheel[0]);
        run_idle(&s->wheel[1]);
        s->run_active=0;
        return status;
    }
    run_wheel(s,0,ref_left,left);
    run_wheel(s,1,ref_right,right);
    return ST_RUN_OK;
}
static void command(SpeedTune *s,int ref,const int *y) {
    int i;
    s->ref=ref;
    for(i=0;i<ST_WHEELS;++i) st_drive(&s->wheel[i],s->dir,ref,y[i]);
}
static const int targets[3]={ST_LOW,ST_HIGH,ST_LOW};
static void begin_step(SpeedTune *s,int index,const int *y) {
    int i; s->phase=ST_STEP; s->age=0; s->index=index;
    s->ground_flags&=~ST_G_STEADY;
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i];
        memset(&w->metric[s->dir][index],0,sizeof(StMetric));
        w->coast_ticks=0;
        if(index==0) backend_reset(w);
    }
    command(s,targets[index],y);
}
/* 64/32/16 samples per period, fixed sample time 8 ms. Q7 sine lookup. */
static const int sine_quarter[17]={0,13,25,37,49,60,71,81,91,99,106,113,118,122,126,127,128};
static int sine64(int p) {
    int i=p&31; int a=sine_quarter[i>16 ? 32-i : i]; return (p&32) ? -a : a;
}
static int stimulus(int p) {
    int a=sine64(p)*ST_AMPLITUDE;
    return ST_CENTER+(a>=0 ? (a+64)/128 : -((-a+64)/128));
}
static void begin_bin(SpeedTune *s,int bin,const int *y) {
    int i; s->phase=ST_SWEEP; s->age=0; s->index=bin; s->rs=s->rc=0;
    for(i=0;i<ST_WHEELS;++i) {
        s->wheel[i].ys=s->wheel[i].yc=s->wheel[i].y_energy=0;
        s->wheel[i].bins[s->dir][bin].floor_ticks=0;
    }
    command(s,stimulus(0),y);
}
static void disturbance_command(SpeedTune *s,const int *y) {
    int i,sign=sign_of_leg(s);
    /* Emulate an unknown plant-side disturbance. Normal drive limits and
       external board overrides remain visible. Undo ONLY our own injected
       offset for the controller's input history, then inject the new sample. */
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i];
        w->pwm+=sign*w->injected_loss;
        w->injected_loss=0;
    }
    command(s,ST_LOW,y);
    if(s->age>=ST_DIST_WINDOW) return;
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i];
        int magnitude=sign*w->pwm;
        w->injected_loss=magnitude<ST_DIST_PWM ? magnitude : ST_DIST_PWM;
        w->pwm-=sign*w->injected_loss;
    }
}
static void observe_disturbance(SpeedTune *s,const int *y) {
    int i,d=s->dir,n=s->age;
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i]; int error=ST_LOW-sign_of_leg(s)*y[i];
        if(n<=ST_DIST_WINDOW) {
            if(error>w->drop[d]) w->drop[d]=error;
            if(abs_i(error)>ST_BAND) w->recovery[d]=n;
        } else if(abs_i(error)>ST_BAND) w->restore[d]=n-ST_DIST_WINDOW;
        if(n==2*ST_DIST_WINDOW && (w->recovery[d]>=ST_RECOVER_LIMIT || w->restore[d]>=ST_RECOVER_LIMIT))
            w->issue|=ST_DISTURBANCE;
    }
    if(n==2*ST_DIST_WINDOW) begin_bin(s,0,y);
    else disturbance_command(s,y);
}
int st_mean_mae_x100(const StRepeat *a) {
    int samples=a->runs*ST_WINDOW;
    return samples ? (int)((100L*a->total_abs+samples/2)/samples) : 0;
}
int st_run_mae_x100(int abs_sum) {
    return (int)((100L*abs_sum+ST_WINDOW/2)/ST_WINDOW);
}
/* Equal length runs: pool unrounded sums. Preserve worst transient gates. */
static void record_excess(StRepeat *a,int cause,int ticks,int limit) {
    if(ticks>limit) {
        ++a->hits[cause-1];
        a->excess[cause-1]+=(ticks-limit)*100/limit;
    }
}
static void record_run(StWheel *w,int dir,int step,int ticks) {
    const StMetric *m=&w->metric[dir][step];
    StRepeat *a=&w->stats[dir][step];
    int v=(int)m->abs_sum;
    int t90=m->t90 ? m->t90 : ticks+1;
    int j,times[3];
    times[0]=t90; times[1]=m->last_outside+1; times[2]=m->ring_ticks;
    for(j=0;j<3;++j) {
        if(!a->runs || times[j]<a->lo[j]) a->lo[j]=(unsigned char)times[j];
        if(times[j]>a->hi[j]) a->hi[j]=(unsigned char)times[j];
    }
    a->ring_sum+=m->ring_ticks;
    record_excess(a,ST_DIAG_SLOW,t90,ST_T90_LIMIT);
    record_excess(a,ST_DIAG_TAIL,m->last_outside+1,ST_SETTLE);
    record_excess(a,ST_DIAG_RING,m->ring_ticks,ST_RING_LIMIT);
    if(a->hits[ST_DIAG_RING-1]>ST_REPEATS/2) w->issue|=ST_RING;
    if(!a->runs || v<a->min_abs) a->min_abs=v;
    if(v>a->max_abs) a->max_abs=v;
    a->total_abs+=v;
    a->t90_sum+=m->t90;
    a->outside_sum+=m->last_outside;
    if(m->overshoot>a->worst_peak) a->worst_peak=m->overshoot;
    ++a->runs;
    if(a->runs==ST_REPEATS) {
        if(100L*a->total_abs>(long)ST_MAE_LIMIT_X100*ST_WINDOW*a->runs) w->issue|=ST_ERROR_MEAN;
        if(100L*(a->max_abs-a->min_abs)>(long)ST_MAE_RANGE_X100*ST_WINDOW) w->issue|=ST_REPEAT_SPREAD;
    }
}
static int ground_reserve(SpeedTune *s,long travel);
static void next_leg(SpeedTune *s);
static void observe_step(SpeedTune *s,const int *y) {
    int i,k=s->index,start=k ? targets[k-1] : 0, delta=targets[k]-start;
    int sign=delta>0 ? 1 : -1, amplitude=abs_i(delta);
    int settling=0;
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i]; StMetric *m=&w->metric[s->dir][k];
        int actual=sign_of_leg(s)*y[i], progress=sign*(actual-start), e=s->ref-actual;
        int side=e>ST_BAND ? 1 : (e < -ST_BAND ? -1 : 0);
        if(side) {
            if(m->side && side!=m->side) {
                if(!m->first_cross) m->first_cross=s->age;
                m->ring_ticks=s->age-m->first_cross;
            }
            m->side=side;
        }
        if(s->age<=ST_WINDOW) m->abs_sum+=abs_i(e);
        if(!m->t10 && 10*progress>=amplitude) m->t10=s->age;
        if(!m->t50 && 2*progress>=amplitude) m->t50=s->age;
        if(!m->t63 && 1000L*progress>=632L*amplitude) m->t63=s->age;
        if(!m->first_peak_tick && progress>amplitude && progress>m->peak_progress) {
            m->peak_progress=progress; m->peak_candidate_tick=s->age;
        } else if(!m->first_peak_tick && m->peak_candidate_tick && progress<m->peak_progress)
            m->first_peak_tick=m->peak_candidate_tick;
        if(!m->t90 && 10*progress>=9*amplitude) m->t90=s->age;
        /* Count only a continuous zero-duty interval starting at the downstep.
           The sampled PWM belongs to the interval just observed. */
        if(delta<0 && s->age<=ST_T90_LIMIT && !w->pwm && w->coast_ticks==s->age-1) {
            ++w->coast_ticks;
            if(s->age==ST_T90_LIMIT && !m->t90)
                ++w->coast_misses[s->dir];
        }
        if(progress-amplitude>m->overshoot) m->overshoot=progress-amplitude;
        if(abs_i(e)>ST_BAND) m->last_outside=s->age;
        if(s->age>ST_SETTLE && s->age<=ST_WINDOW) m->tail_error+=e;
        if(s->age-m->last_outside<ST_HOLD) settling=1;
    }
    if(s->age>=ST_WINDOW && !settling) {
        s->ground_flags|=ST_G_STEADY;
        s->ground_sample_steady=1;
    }
    if(!(s->ground_flags&ST_G_STEADY) && s->age<ST_GROUND_STEP_MAX) {
        if(s->age==ST_WINDOW) {
            long remaining=ST_GROUND_STEP_MAX-ST_WINDOW+(ST_STEPS-1-k)*ST_WINDOW;
            if(s->repeat+1==ST_REPEATS) remaining+=2*ST_DIST_WINDOW+224;
            if(!ground_reserve(s,ST_SPEED_LIMIT*remaining+ST_GROUND_BRAKE_DISTANCE)) return;
        }
        command(s,s->ref,y);
        return;
    }
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i];
        StMetric *m=&w->metric[s->dir][k];
        record_run(w,s->dir,k,s->age);
        if(!m->t90 || m->t90>ST_T90_LIMIT || m->t90-m->t10>ST_RISE_LIMIT) w->issue|=ST_SLOW;
        if(100*m->overshoot>amplitude*ST_OVERSHOOT_PCT) w->issue|=ST_PEAK;
        if(m->last_outside>=ST_SETTLE) w->issue|=ST_LATE;
        if(100L*abs_l(m->tail_error)>ST_BIAS_X100*ST_HOLD) w->issue|=ST_BIAS;
    }
    /* Leave the remaining targets and sweep unmeasured if the current step
       still cannot hold its band. Retake this direction as usual from rest. */
    if(!(s->ground_flags&ST_G_STEADY) && s->repeat+1==ST_REPEATS) {
        next_leg(s);
        return;
    }
    if((s->ground_flags&ST_G_STEADY) && k+1<ST_STEPS) {
        begin_step(s,k+1,y);
    } else if(s->repeat+1<ST_REPEATS) {
        if(s->dir) ++s->repeat;
        s->stage=s->dir ? 2 : 3;
        stop(s,ST_REST,0);
    } else {
        s->phase=ST_DISTURB; s->age=0;
        s->ground_flags&=~ST_G_STEADY;
        for(i=0;i<ST_WHEELS;++i) {
            StWheel *w=&s->wheel[i];
            w->drop[s->dir]=w->restore[s->dir]=w->recovery[s->dir]=0;
        }
        disturbance_command(s,y);
    }
}
/* lock-in ratio Y/R formed from the actual integer setpoint. Pair observed y
   with the command issued one tick earlier. Lag is positive for a lagging y. */
static const int min_gain[ST_BINS]={80,70,50};
static const int max_lag[ST_BINS]={50,70,85};
/* Sum of squared Q7 sine samples over each complete 64/32/16-tick period.
   The quadrature vector has equal energy and zero dot product with sine. */
static const long basis_energy[ST_BINS]={523432L,262304L,131192L};
static void finish_bin(SpeedTune *s) {
    int i,k=s->index;
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i]; StBin *b=&w->bins[s->dir][k];
        float rs=(float)s->rs,rc=(float)s->rc,ys=(float)w->ys,yc=(float)w->yc;
        float dot=ys*rs+yc*rc,cross=ys*rc-yc*rs;
        float residual=(w->y_energy-(ys*ys+yc*yc)/basis_energy[k])/(64>>k);
        b->residual_mse_x100=(int)clamp((long)(100.0f*residual+0.5f),0,32767);
        if(residual>ST_SWEEP_RESIDUAL_RMS*ST_SWEEP_RESIDUAL_RMS+0.0001f)
            w->issue|=ST_FREQ_RESIDUAL;
        b->gain_pct=(int)(100.0*sqrt((ys*ys+yc*yc)/(rs*rs+rc*rc))+0.5);
        b->lag_deg=(!w->ys && !w->yc) ? 180 : (int)(atan2(cross,dot)*57.29578);
        if(b->gain_pct<min_gain[k]) w->issue|=ST_FREQ_LOW;
        if(b->gain_pct>135) w->issue|=ST_FREQ_PEAK;
        if(abs_i(b->lag_deg)>max_lag[k]) w->issue|=ST_PHASE_LAG;
    }
}
/* Rank feasible pairs by their worst direction and wheel. Weight the slower
   of acceleration and deceleration, sustained recovery and high-bin lag. */
static int score_pair(const SpeedTune *s) {
    int i,d,k,worst=0;
    for(i=0;i<ST_WHEELS;++i) for(d=0;d<2;++d) {
        const StWheel *w=&s->wheel[i];
        int slow=0,settle=0,peak=0,score,mae=0;
        for(k=0;k<ST_STEPS;++k) {
            const StRepeat *a=&w->stats[d][k];
            int mean90=(a->t90_sum+a->runs/2)/a->runs;
            int mean_outside=(a->outside_sum+a->runs/2)/a->runs;
            int mean_mae=st_mean_mae_x100(a);
            if(mean90>slow) slow=mean90;
            if(mean_outside>settle) settle=mean_outside;
            if(a->worst_peak>peak) peak=a->worst_peak;
            if(mean_mae>mae) mae=mean_mae;
        }
        score=mae/5+6*slow+2*settle+4*peak+2*(w->recovery[d]+w->restore[d])+3*w->drop[d]
              +abs_i(w->bins[d][ST_BINS-1].lag_deg)/5;
        if(score>worst) worst=score;
    }
    return worst;
}
static void next_leg(SpeedTune *s) {
    int i,failed,score;
    if(s->stage==2) { s->stage=3; stop(s,ST_REST,0); return; }
    failed=s->wheel[0].issue || s->wheel[1].issue;
    if(s->confirming) {
        s->streak=failed ? 0 : s->streak+1;
        s->confirm_failures=failed ? s->confirm_failures+1 : 0;
        if(s->streak>=ST_GOOD_ROUNDS) { s->stage=4; stop(s,ST_REST,0); return; }
        if(s->confirm_failures>=ST_CONFIRM_FAILURE_LIMIT) {
            /* Requalify both wheels after two failed confirmations. */
            s->confirming=0; s->has_best=0; s->best_score=0;
            s->confirm_failures=0; ++s->retunes;
        }
    } else if(!failed) {
        score=score_pair(s);
        if(!s->has_best || score+2<s->best_score) {
            s->has_best=1; s->best_score=score;
            for(i=0;i<ST_WHEELS;++i) {
                StWheel *w=&s->wheel[i];
                backend_save(w);
            }
        }
    }
    if(s->round>=ST_MAX_ROUNDS) { stop(s,ST_FAIL,ST_CRITERIA); return; }
    if(!s->confirming) {
        if(!s->has_best) {
            for(i=0;i<ST_WHEELS;++i) if(s->wheel[i].issue) {
                StWheel *w=&s->wheel[i];
                if(w->coast_misses[0]>ST_REPEATS/2 || w->coast_misses[1]>ST_REPEATS/2) {
                    stop(s,ST_FAIL,ST_G_COAST_SLOW);
                    return;
                }
                if(s->ground_swept!=3) w->weak_stage=0;
                else
                if(try_weak_sweep(w,s->round)) {
                    if(w->weak_stage>=3) { stop(s,ST_FAIL,ST_SWEEP_UNRESPONSIVE); return; }
                    continue;
                }
                {
                    int changed=adjust_from_step(w,s->round);
                    if(changed<0) { stop(s,ST_FAIL,ST_STEP_NO_PROGRESS); return; }
                    if(changed) continue;
                }
                backend_adjust(w);
            }
            ++s->adjustments;
        } else {
            for(i=0;i<ST_WHEELS;++i) restore_candidate(&s->wheel[i]);
            s->confirming=1;
        }
    }
    s->repeat=0; ++s->round; s->stage=2; stop(s,ST_REST,0);
}
/* The caller applies zero PWM with the bridge awake during normal braking.
   Every sample still passes the core guard before advancing this sequence. */
static const int ground_targets[ST_GROUND_LEVELS]={ST_LOW,(ST_LOW+ST_HIGH)/2,
    ST_HIGH,(ST_LOW+ST_HIGH)/2,ST_LOW};

static int ground_reserve(SpeedTune *s,long travel) {
    int i,sign=sign_of_leg(s);
    for(i=0;i<ST_WHEELS;++i) {
        long projected=sign*s->wheel[i].position+travel;
        if(projected>=ST_RADIUS-ST_COAST_RESERVE) {
            stop(s,ST_FAIL,ST_G_SPACE);
            return 0;
        }
    }
    return 1;
}

static const int ground_duties[ST_GROUND_FF_POINTS]={
    ST_GROUND_FF_FIRST,ST_GROUND_FF_MIDDLE,ST_GROUND_FF_LAST};

static int ground_retry_ff(SpeedTune *s,int point,int duty) {
    if(s->ground_ff_retries[s->dir]>=ST_GROUND_FF_RETRIES) return 0;
    ++s->ground_ff_retries[s->dir];
    s->ground_ff_cap[point]=duty;
    s->ground_ff_resume=point;
    stop(s,ST_REST,0);
    return 1;
}

static void ground_start_ff(SpeedTune *s,int index) {
    int i,d=s->dir,duty=ground_duties[index],prev=0;
    if(index) prev=s->ground_ff[d][0][index-1].duty;
    if(!index && s->ground_probe_retries[d])
        duty=ST_FF_LOW+s->ground_probe_retries[d]*ST_GROUND_PROBE_INCREMENT;
    if(!index && duty<ST_GROUND_FF_FIRST) duty=ST_GROUND_FF_FIRST;
    if(s->ground_ff_cap[index]) duty=s->ground_ff_cap[index];
    if(index==1) for(i=0;i<ST_WHEELS;++i) {
        int v=s->ground_ff[d][i][0].speed16;
        if((long)duty*v>(long)prev*16*(ST_GROUND_FF_SOFT_LIMIT-2)) {
            long cap=(long)prev*(v+16*(ST_GROUND_FF_SOFT_LIMIT-3))/(2*v);
            if(cap<duty) duty=(int)cap;
        }
    }
    /* Once two points are known, keep the next commanded point below the
       soft limit using the faster wheel. This is only a prediction. */
    if(index==2) for(i=0;i<ST_WHEELS;++i) {
        const StGroundPoint *a=s->ground_ff[d][i],*b=a+1;
        int span=b->speed16-a->speed16;
        if(span>0) {
            long cap=prev+(long)(16*(ST_GROUND_FF_SOFT_LIMIT-2)-b->speed16)
                            *(prev-a->duty)/span;
            if(cap<duty) duty=(int)cap;
        }
    }
    if(duty<prev+ST_GROUND_FF_GAP) {
        int first=s->ground_ff[d][0][0].duty;
        if(index && first*4/5>=ST_GROUND_FF_GAP && ground_retry_ff(s,0,first*4/5)) {
            s->ground_ff_cap[1]=s->ground_ff_cap[2]=0;
            return;
        }
        stop(s,ST_FAIL,ST_BAD_PROBE);
        return;
    }
    if(!ground_reserve(s,(long)ST_SPEED_LIMIT*ST_GROUND_FF_INITIAL+ST_GROUND_BRAKE_DISTANCE))
        return;
    s->phase=ST_FF; s->index=index; s->age=0; s->ref=0;
    s->ground_flags&=~ST_G_STEADY;
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i];
        StGroundPoint *p=&s->ground_ff[d][i][index];
        p->duty=duty; p->speed16=0; p->ticks=0; p->pulses=0;
        w->tail1=w->tail2=w->step_area=0;
        s->ground_ff_min[i]=ST_SPEED_LIMIT; s->ground_ff_max[i]=0;
        s->ground_ff_quiet[i]=0;
        w->pwm=sign_of_leg(s)*duty;
    }
}

static int ground_fit_ff(SpeedTune *s,int i) {
    const StGroundPoint *p=s->ground_ff[s->dir][i];
    StFeed *f=&s->wheel[i].feed[s->dir];
    long xx=0,xy=0,offset,slope;
    int sum_x=0,sum_u=0;
    int j;
    for(j=0;j<ST_GROUND_FF_POINTS;++j) {
        if(!p[j].ticks || (j && p[j].speed16-p[j-1].speed16<12)) return 0;
        sum_x+=p[j].speed16; sum_u+=p[j].duty;
        xx+=(long)p[j].speed16*p[j].speed16;
        xy+=(long)p[j].speed16*p[j].duty;
    }
    if(p[2].speed16-p[0].speed16<4*16) return 0;
    slope=(long)(2048.0f*(3*xy-(long)sum_x*sum_u)/(3*xx-(long)sum_x*sum_x));
    if(slope<=0 || slope>32000) return 0;
    offset=(sum_u-slope*sum_x/2048L)/3;
    if(offset < -40 || offset>=p[0].duty) return 0;
    for(j=0;j<ST_GROUND_FF_POINTS;++j)
        if(abs_l(offset+slope*p[j].speed16/2048L-p[j].duty)>100) return 0;
    f->slope_q7=(int)slope;
    f->offset=(int)clamp(offset,0,p[0].duty);
    f->input_gain=128.0f/(slope*s->ground_ff_lag[i]);
    return 1;
}

static void ground_observe_ff(SpeedTune *s,const int *y) {
    int i,d=s->dir,k=s->index,sign=sign_of_leg(s),stable=1;
    int warmup=ST_GROUND_FF_MIN%ST_GROUND_FF_HALF;
    int window=s->age>warmup ? (s->age-warmup)%ST_GROUND_FF_HALF : -1;
    for(i=0;i<ST_WHEELS;++i) if(sign*y[i]>=ST_GROUND_FF_SOFT_LIMIT) {
        StGroundPoint *p=s->ground_ff[d][0];
        int base=k ? p[k-1].duty : 0;
        int gap=p[k].duty-base;
        int next=base+gap/2;
        /* Reserve room for a third point after a soft-limit hit on point 2. */
        if(k==1) next=base+(long)gap*2/5;
        if(next<base+ST_GROUND_FF_GAP || !ground_retry_ff(s,k,next))
            stop(s,ST_FAIL,ST_BAD_PROBE);
        return;
    }
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i];
        StGroundPoint *p=&s->ground_ff[d][i][k];
        int v=sign*y[i];
        p->pulses+=v;
        if(s->age<=ST_FF_TICKS) w->step_area+=v;
        if(s->age<=warmup) continue;
        if(v<s->ground_ff_min[i]) s->ground_ff_min[i]=v;
        if(v>s->ground_ff_max[i]) s->ground_ff_max[i]=v;
        w->tail2+=v;
        if(!s->ground_ff_quiet[i] || w->tail2<3*ST_GROUND_FF_HALF || abs_l(w->tail2-w->tail1)>6 ||
           s->ground_ff_max[i]-s->ground_ff_min[i]>3) stable=0;
    }
    if(!window) {
        if(s->age>=ST_GROUND_FF_MIN && stable) {
            s->ground_flags|=ST_G_STEADY;
            s->ground_sample_steady=1;
            for(i=0;i<ST_WHEELS;++i) {
                StWheel *w=&s->wheel[i];
                StGroundPoint *p=&s->ground_ff[d][i][k];
                p->ticks=s->age;
                p->speed16=(int)((w->tail1+w->tail2+1)/2);
                if(k==1) {
                    int start=s->ground_ff_resume==1 ? 0 : s->ground_ff[d][i][0].speed16;
                    /* Limit the dynamic estimator to the initial transient;
                       the longer run still provides the steady speed. */
                    float lag=1.0f+((float)ST_FF_TICKS*p->speed16-16.0f*w->step_area)/
                                      clamp(p->speed16-start,12,16*ST_SPEED_LIMIT);
                    s->ground_ff_lag[i]=lag>1.0f ? lag : 1.0f;
                }
            }
        }
        for(i=0;i<ST_WHEELS;++i) {
            StWheel *w=&s->wheel[i];
            s->ground_ff_quiet[i]=w->tail2>=3*ST_GROUND_FF_HALF &&
                s->ground_ff_max[i]-s->ground_ff_min[i]<=3;
            w->tail1=w->tail2; w->tail2=0;
            s->ground_ff_min[i]=ST_SPEED_LIMIT; s->ground_ff_max[i]=0;
        }
    }
    if(!(s->ground_flags&ST_G_STEADY)) {
        if(s->age>=ST_GROUND_FF_MAX) {
            long vmax=s->wheel[0].tail1>s->wheel[1].tail1 ? s->wheel[0].tail1 : s->wheel[1].tail1;
            int duty=s->ground_ff[d][0][0].duty;
            if(k || vmax<12*ST_GROUND_FF_HALF || !ground_retry_ff(s,0,duty*4/5))
                stop(s,ST_FAIL,ST_BAD_PROBE);
        } else if(!window && s->age>=ST_GROUND_FF_INITIAL) {
            /* Reserve each extra window before driving into it. */
            ground_reserve(s,(long)ST_SPEED_LIMIT*ST_GROUND_FF_HALF+ST_GROUND_BRAKE_DISTANCE);
        }
        return;
    }
    if(!k && (s->ground_ff[d][0][0].speed16>21*16 ||
              s->ground_ff[d][1][0].speed16>21*16) &&
       ground_retry_ff(s,0,s->ground_ff[d][0][0].duty*4/5)) return;
    if(k+1<ST_GROUND_FF_POINTS) {
        ground_start_ff(s,k+1);
        return;
    }
    for(i=0;i<ST_WHEELS;++i)
        if(!ground_fit_ff(s,i)) { stop(s,ST_FAIL,ST_BAD_PROBE); return; }
    s->ground_flags|=d ? ST_G_FF_REVERSE : ST_G_FF_FORWARD;
    s->ground_ff_resume=0;
    memset(s->ground_ff_cap,0,sizeof(s->ground_ff_cap));
    if(++s->stage==2) {
        s->round=1;
        for(i=0;i<ST_WHEELS;++i) backend_seed(&s->wheel[i]);
    }
    stop(s,ST_REST,0);
}

static void ground_start_level(SpeedTune *s,int index,const int *y) {
    int i,ref=s->ground_high_stop==2 ? ST_HIGH : ground_targets[index];
    s->index=index;
    if(!ground_reserve(s,(long)ST_SPEED_LIMIT*ST_GROUND_DWELL_MAX+
                        ST_GROUND_BRAKE_DISTANCE)) return;
    s->phase=ST_G_LEVEL;
    s->age=0;
    s->ground_hold=0;
    s->ground_flags&=~ST_G_STEADY;
    for(i=0;i<ST_WHEELS;++i) {
        s->ground_t90[i]=0;
        s->ground_peak[i]=0;
        if(!index) backend_reset(&s->wheel[i]);
    }
    command(s,ref,y);
}

static int ground_start_from_rest(SpeedTune *s,const int *y) {
    int i;
    long return_trigger=ST_GROUND_RETURN_TRIGGER;
    if(s->ground_probes<2) {
        s->dir=s->ground_probes;
        if(!ground_reserve(s,ST_GROUND_PROBE_DISTANCE+ST_GROUND_BRAKE_DISTANCE)) return 1;
        s->phase=ST_G_PROBE;
        s->index=s->dir;
        s->age=0;
        for(i=0;i<ST_WHEELS;++i) {
            s->ground_origin[i]=s->wheel[i].position;
            s->ground_motion[i]=0;
            s->wheel[i].pwm=sign_of_leg(s)*
                (ST_FF_LOW+s->ground_probe_retries[s->dir]*ST_GROUND_PROBE_INCREMENT);
        }
        return 1;
    }
    /* The separate high stop only needs one bounded plateau. Use remaining
       travel in the same direction before moving the car back to center. */
    if(s->ground_high_stop==2)
        return_trigger=ST_RADIUS-ST_COAST_RESERVE-ST_GROUND_BRAKE_DISTANCE-
                       (long)ST_SPEED_LIMIT*ST_GROUND_DWELL_MAX-ST_TWIST_LIMIT;
    if(s->stage>=2 && sign_of_leg(s)*s->wheel[0].position>=return_trigger &&
                      sign_of_leg(s)*s->wheel[1].position>=return_trigger) {
        /* Reposition before another outward test. Keep the original origin. */
        s->dir^=1;
        s->phase=ST_G_RETURN;
        s->age=0;
        for(i=0;i<ST_WHEELS;++i) backend_reset(&s->wheel[i]);
        command(s,ST_LOW,y);
        return 1;
    }
    if(s->ground_high_stop) {
        ground_start_level(s,0,y);
        return 1;
    }
    if(s->stage<2) return 0; /* each FF point checks its own full travel budget */
    /* A short search leg can include all short steps, disturbance and sweep. */
    return !ground_reserve(s,(long)ST_SPEED_LIMIT*(
                                 3*ST_WINDOW+(s->repeat+1<ST_REPEATS ? 0 : 2*ST_DIST_WINDOW+224))+
                                 ST_GROUND_BRAKE_DISTANCE);
}

static void ground_observe_return(SpeedTune *s,const int *y) {
    int outward=-sign_of_leg(s);
    long left=outward*s->wheel[0].position,right=outward*s->wheel[1].position;
    if(s->age>ST_GROUND_RETURN_TICKS) stop(s,ST_FAIL,ST_G_RETURN_LIMIT);
    else if(left<=ST_GROUND_RETURN_NEAR && right<=ST_GROUND_RETURN_NEAR)
        stop(s,ST_REST,0);
    else command(s,ST_LOW,y);
}

static void ground_observe_probe(SpeedTune *s,const int *y) {
    int i,sign=sign_of_leg(s),enough=1,limit=0,stalled=0;
    for(i=0;i<ST_WHEELS;++i) {
        if(sign*y[i]>1) ++s->ground_motion[i];
        if(s->ground_motion[i]<3) enough=0;
        if(s->wheel[i].quiet_drive>=ST_STALL_TICKS-1) stalled=1;
        if(abs_l(s->wheel[i].position-s->ground_origin[i])>=ST_GROUND_PROBE_DISTANCE) limit=1;
    }
    if(!enough && !limit && s->age<ST_GROUND_PROBE_TICKS && !stalled) return;
    if(!enough && !limit && !s->ground_motion[0] && !s->ground_motion[1] &&
       s->ground_probe_retries[s->dir]<ST_GROUND_PROBE_RETRIES) {
        ++s->ground_probe_retries[s->dir];
        stop(s,ST_REST,0);
        return;
    }
    if(!enough) { stop(s,ST_FAIL,ST_NO_RESPONSE); return; }
    ++s->ground_probes;
    stop(s,ST_REST,0);
}

static void ground_start_brake(SpeedTune *s) {
    int i;
    for(i=0;i<ST_WHEELS;++i) s->ground_origin[i]=s->wheel[i].position;
    stop(s,ST_G_BRAKE,0);
    s->ref=0;
}

static void ground_observe_level(SpeedTune *s,const int *y) {
    int i,sign=sign_of_leg(s),in_band=1,failed=0;
    int initial=s->index ? ground_targets[s->index-1] : 0;
    int step=s->ref-initial,amplitude=abs_i(step),direction=step<0 ? -1 : 1;
    for(i=0;i<ST_WHEELS;++i) {
        int speed=sign*y[i],peak=direction*(speed-s->ref);
        if(abs_i(speed-s->ref)>ST_BAND) in_band=0;
        if(!s->ground_t90[i] && 10*(direction*(speed-initial))>=9*amplitude)
            s->ground_t90[i]=s->age;
        if(peak>s->ground_peak[i]) s->ground_peak[i]=peak;
    }
    s->ground_hold=in_band ? s->ground_hold+1 : 0;
    if(s->ground_hold>=ST_GROUND_HOLD) {
        s->ground_flags|=ST_G_STEADY;
        s->ground_sample_steady=1;
    }
    if(!(s->ground_flags&ST_G_STEADY) && s->age<ST_GROUND_DWELL_MAX) {
        command(s,s->ref,y);
        return;
    }
    for(i=0;i<ST_WHEELS;++i) {
        StWheel *w=&s->wheel[i];
        int issue=0;
        if(!s->ground_t90[i] || s->ground_t90[i]>ST_T90_LIMIT) issue|=ST_SLOW;
        /* Five-count steps have coarse encoder quantization. Accept the
           existing two-count tolerance as the minimum overshoot limit. */
        if(s->ground_peak[i]>ST_BAND &&
           100*s->ground_peak[i]>ST_OVERSHOOT_PCT*amplitude) issue|=ST_PEAK;
        /* Attribute failure to a wheel that did not sustain the shared dwell.
           A failed shared window can also come from alternating excursions. */
        if(!(s->ground_flags&ST_G_STEADY)) issue|=ST_LATE;
        if(s->ground_t90[i]>s->ground_worst90[s->dir])
            s->ground_worst90[s->dir]=s->ground_t90[i];
        if(s->ground_peak[i]>s->ground_worst_peak[s->dir])
            s->ground_worst_peak[s->dir]=s->ground_peak[i];
        w->issue|=issue;
        failed|=issue;
    }
    if(failed) {
        s->ground_failed_test=s->ground_high_stop;
        s->ground_failed_dir=s->dir;
        s->ground_failed_level=s->ref;
        s->ground_failed_round=s->round;
    }
    if(failed || s->ground_high_stop==2 || s->index+1==ST_GROUND_LEVELS) ground_start_brake(s);
    else ground_start_level(s,s->index+1,y);
}

static void ground_observe_brake(SpeedTune *s,const int *y) {
    int i;
    long worst=0;
    for(i=0;i<ST_WHEELS;++i) {
        long travel=abs_l(s->wheel[i].position-s->ground_origin[i]);
        if(travel>worst) worst=travel;
    }
    if(worst>=ST_GROUND_BRAKE_DISTANCE || s->age>=ST_GROUND_BRAKE_MAX) {
        stop(s,ST_FAIL,ST_G_BRAKE_LIMIT);
        return;
    }
    s->quiet=(y[0] || y[1]) ? 0 : s->quiet+1;
    if(s->quiet<ST_REST_TICKS) return;
    if(worst>s->ground_brake_distance[s->dir]) s->ground_brake_distance[s->dir]=worst;
    if(s->age-ST_REST_TICKS>s->ground_brake_ticks[s->dir])
        s->ground_brake_ticks[s->dir]=s->age-ST_REST_TICKS;
    if(s->ground_high_stop==1 && !s->wheel[0].issue && !s->wheel[1].issue) {
        s->ground_high_stop=2;
        stop(s,ST_REST,0);
    } else {
        s->ground_high_stop=0;
        next_leg(s);
    }
}

static void observe_bin(SpeedTune *s,const int *y) {
    int i,period=64>>s->index, phase=((s->age-1)%period)*(64/period);
    if(s->age>period) {
        int sn=sine64(phase),cs=sine64(phase+16);
        s->rs+=(long)(s->ref-ST_CENTER)*sn; s->rc+=(long)(s->ref-ST_CENTER)*cs;
        for(i=0;i<ST_WHEELS;++i) {
            int v=sign_of_leg(s)*y[i]-ST_CENTER;
            s->wheel[i].ys+=(long)v*sn; s->wheel[i].yc+=(long)v*cs;
            s->wheel[i].y_energy+=(long)v*v;
            if(!s->wheel[i].pwm && v+ST_CENTER>s->ref)
                ++s->wheel[i].bins[s->dir][s->index].floor_ticks;
        }
    }
    if(s->age<2*period) command(s,stimulus(phase+64/period),y);
    else {
        finish_bin(s);
        if(s->index+1<ST_BINS) {
            begin_bin(s,s->index+1,y);
            return;
        }
        s->ground_swept|=1<<s->dir;
        if(s->confirming && !s->wheel[0].issue && !s->wheel[1].issue) {
            /* Stop first so the staircase starts from rest in this direction. */
            s->ground_high_stop=1; stop(s,ST_REST,0);
            return;
        }
        next_leg(s);
    }
}
void st_tick(SpeedTune *s,int left,int right) {
    int y[2],i,err;
    if(s->phase==ST_PASS || s->phase==ST_FAIL) return;
    s->sample_phase=s->phase;
    s->sample_stage=s->stage;
    s->sample_dir=s->dir;
    s->sample_index=s->index;
    s->sample_tick=s->age+1;
    s->sample_repeat=s->repeat;
    s->ground_sample_steady=0;
    s->ground_sample_ref=s->phase==ST_STEP || s->phase==ST_SWEEP ||
        s->phase==ST_DISTURB || s->phase==ST_G_LEVEL || s->phase==ST_G_RETURN ? s->ref : 0;
    s->sample_y[0]=left;
    s->sample_y[1]=right;
    for(i=0;i<ST_WHEELS;++i) s->sample_pwm[i]=s->wheel[i].pwm;
    y[0]=left; y[1]=right; err=guard(s,y);
    if(err) { stop(s,ST_FAIL,err); return; }
    ++s->age;
    switch(s->phase) {
    case ST_REST:
        s->quiet=(left==0 && right==0) ? s->quiet+1 : 0;
        if(s->age>120) { stop(s,ST_FAIL,ST_MOVING); return; }
        if(s->quiet<ST_REST_TICKS) return;
        if(s->stage==4) { stop(s,ST_PASS,0); return; }
        s->dir=s->stage&1;
        if (ground_start_from_rest(s,y)) return;
        if(s->stage<2) {
            ground_start_ff(s,s->ground_ff_resume);
        } else {
            if(!s->dir && !s->repeat) {
                s->ground_swept=0;
                memset(s->ground_worst90,0,sizeof(s->ground_worst90));
                memset(s->ground_worst_peak,0,sizeof(s->ground_worst_peak));
                memset(s->ground_brake_ticks,0,sizeof(s->ground_brake_ticks));
                memset(s->ground_brake_distance,0,sizeof(s->ground_brake_distance));
                for(i=0;i<ST_WHEELS;++i) {
                    StWheel *w=&s->wheel[i];
                    w->issue=0;
                    w->coast_misses[0]=w->coast_misses[1]=0;
                    memset(w->stats,0,sizeof(w->stats));
                }
            }
            begin_step(s,0,y);
        }
        return;
    case ST_FF:
        ground_observe_ff(s,y); return;
    case ST_STEP: observe_step(s,y); return;
    case ST_DISTURB: observe_disturbance(s,y); return;
    case ST_SWEEP: observe_bin(s,y); return;
    case ST_G_PROBE: ground_observe_probe(s,y); return;
    case ST_G_LEVEL: ground_observe_level(s,y); return;
    case ST_G_BRAKE: ground_observe_brake(s,y); return;
    case ST_G_RETURN: ground_observe_return(s,y); return;
    }
}
