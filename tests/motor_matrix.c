/* Synthetic SI-unit motor/load sweep. Reference encoder is on the output shaft,
   1920 counts/rev for all sets, so target linear speeds are comparable. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "speed_tune.h"

typedef struct { const char *name; double k,R,gear,Jmotor; } Motor;
typedef struct { const char *name; double volts,Jload,drag,extra; int delay; } Environment;
typedef struct { double omega,frac; int fifo[4],pos; } Plant;
static const Motor motors[]={
    {"fast_weak",.008,2.2,5,.00000055},
    {"medium",.018,1.1,6,.000001},
    {"high_ratio",.011,1.3,24,.0000006}};
static const Environment envs[]={
    {"light",16,.00012,.001,.014,0},
    {"laden",16,.00035,.004,.020,1},
    {"lowV_laden",13.4,.00035,.004,.020,1},
    {"heavy_delay",14,.0007,.009,.035,2}};
static int sample(Plant *p,const Motor *m,const Environment *e,int pwm,double extra) {
    const double inertia=e->Jload+m->gear*m->gear*m->Jmotor;
    const double dt=.00025,eta=.82;
    int j,count,u;
    double drag=e->drag+extra;
    p->fifo[p->pos]=pwm;
    u=p->fifo[(p->pos+4-e->delay)%4]; p->pos=(p->pos+1)%4;
    for(j=0;j<32;++j) {
        double old=p->omega;
        double current=(e->volts*u/10000.0-m->k*m->gear*old)/m->R;
        double torque=eta*m->gear*m->k*fmax(-1.8,fmin(1.8,current))-.00010*old;
        if(!old && fabs(torque)<=drag) p->omega=0;
        else {
            double acc=torque-copysign(drag,old ? old : torque);
            p->omega=old+dt*acc/inertia;
            if(old*p->omega<0 && fabs(torque)<=drag) p->omega=0;
        }
        p->frac+=(old+p->omega)*.5*dt*(1920.0/6.283185307179586);
    }
    count=(int)p->frac; p->frac-=count; return count;
}
/* Fresh plant on every held-out run. The load torque stays on for 800 ms.
   Recovery must hold within +/-2 until the disturbance ends. */
static void replay(StWheel w,const Motor *m,const Environment *e,int dir,
                   int *up,int *down,int *rec,int *loss,int *peak,int *dip) {
    Plant p={0}; int i,y=0,last=-1,sign=dir ? -1 : 1;
    #ifdef ST_PID_BACKEND
    w.integral=0; w.prev_y=0;
#ifdef ST_PID_STEP_TRIGGER
    w.last_ref=0; w.step_left=0;
#endif
#else
    w.z1=0; w.z2=0;
#ifdef ST_GROUND_TUNE
    w.prev_ff=0;
#endif
#endif
    w.pwm=0; *up=*down=-1; *loss=*peak=*dip=0;
    for(i=0;i<400;++i) {
        int ref=(i<75 || i>=175) ? ST_LOW : ST_HIGH;
        st_drive(&w,dir,ref,sign*y);
        y=sign*sample(&p,m,e,w.pwm,(i>=275 && i<375)?e->extra:0);
        if(i>=75 && i<175) {
            if(*up<0 && y>=19) *up=(i-74)*8;
            if(y-ST_HIGH>*peak) *peak=y-ST_HIGH;
        }
        if(i>=175 && i<275) {
            if(*down<0 && y<=11) *down=(i-174)*8;
            if(ST_LOW-y>*dip) *dip=ST_LOW-y;
        }
        if(i>=275 && i<375) {
            if(ST_LOW-y>*loss) *loss=ST_LOW-y;
            if(abs(ST_LOW-y)>ST_BAND) last=i-275;
        }
    }
    *rec=last<0 ? 0 : (last==99 ? -1 : (last+2)*8);
}
int main(void) {
    unsigned i,j; StWheel light[3]; int has_light[3]={0};
    puts("motor,environment,result,fault,rounds,time_ms,up90_ms,down90_ms,load_drop,load_recover_ms,first_up_ms,first_down_ms,first_drop,first_recover_ms,first_score,best_score,light_gains_up_ms,light_gains_down_ms,light_gains_drop,light_gains_recover_ms,step_reps,left_forward_up_mean_x100,min_x100,max_x100,up_peak,down_dip,reverse_up90_ms,reverse_down90_ms,reverse_up_peak,reverse_down_dip");
    for(i=0;i<sizeof(motors)/sizeof(*motors);++i) for(j=0;j<sizeof(envs)/sizeof(*envs);++j) {
        const Motor *m=&motors[i]; const Environment *e=&envs[j];
        SpeedTune s; Plant p[2]={{0}}; int t,up=-1,down=-1,rec=-1,loss=-1,first=-1,fu=-1,fd=-1,fr=-1,fl=-1;
        int lu=-1,ld=-1,lr=-1,ll=-1;
        int peak=-1,dip=-1,ru=-1,rd=-1,rpeak=-1,rdip=-1,unused1,unused2;
        st_start(&s);
        for(t=0;t<=ST_TIME_LIMIT+1 && s.phase!=ST_FAIL && s.phase!=ST_PASS;++t) {
            int l=sample(p,m,e,s.wheel[0].pwm,0);
            int r=sample(p+1,m,e,s.wheel[1].pwm,0);
            st_tick(&s,l,r); if(s.has_best && first<0) {
                StWheel w=s.wheel[0]; first=s.best_score;
#ifdef ST_PID_BACKEND
                w.gain_p=w.best_p; w.gain_i=w.best_i; w.gain_d=w.best_d;
                w.decel_enabled=w.best_decel;
#else
                w.wc=w.best_wc; w.wo=w.best_wo;
#endif
                replay(w,m,e,0,&fu,&fd,&fr,&fl,&unused1,&unused2);
            }
        }
        if(s.phase==ST_PASS) {
            replay(s.wheel[0],m,e,0,&up,&down,&rec,&loss,&peak,&dip);
            replay(s.wheel[0],m,e,1,&ru,&rd,&unused1,&unused2,&rpeak,&rdip);
        }
        if(!j && s.phase==ST_PASS) { light[i]=s.wheel[0]; has_light[i]=1; }
        if(has_light[i]) replay(light[i],m,e,0,&lu,&ld,&lr,&ll,&unused1,&unused2);
        { const StRepeat *a=&s.wheel[0].stats[0][1];
        printf("%s,%s,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",m->name,e->name,s.phase==ST_PASS?"PASS":"FAIL",s.fault,s.round,t*8,up,down,loss,rec,fu,fd,fl,fr,first,s.has_best?s.best_score:-1,lu,ld,ll,lr,a->runs,a->runs?st_mean_mae_x100(a):-1,a->runs?st_run_mae_x100(a->min_abs):-1,a->runs?st_run_mae_x100(a->max_abs):-1);
        printf(",%d,%d,%d,%d,%d,%d\n",peak,dip,ru,rd,rpeak,rdip); }
    }
    return 0;
}
