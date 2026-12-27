/* Separate scenarios: no gain or threshold selection is done here. */
#define main ground_standard_matrix_main
#include "motor_matrix.c"
#undef main

int main(void) {
    static const Environment cases[]={
        {"mid_load",15.2,.00024,.0025,.018,1},
        {"low_voltage",13.8,.00044,.0050,.026,1},
        {"asymmetric",15.6,.00029,.0034,.022,0}
    };
    unsigned i,j;
    puts("motor,environment,result,fault,rounds,time_ms,path_counts,peak_counts,ff_ok");
    for(i=0;i<sizeof(motors)/sizeof(*motors);++i)
        for(j=0;j<sizeof(cases)/sizeof(*cases);++j) {
            const Environment *left=cases+j;
            Environment right=*left;
            SpeedTune s;
            Plant plants[2]={{0}};
            long peak=0,path=0,pos[2]={0,0},travel[2]={0,0};
            int t;
            if(j==2) { right.Jload*=1.08; right.drag+=.0002; }
            st_start(&s);
            for(t=0;t<=ST_TIME_LIMIT+1 && s.phase!=ST_FAIL && s.phase!=ST_PASS;++t) {
                int y[2],k;
                y[0]=sample(plants,&motors[i],left,s.wheel[0].pwm,0);
                y[1]=sample(plants+1,&motors[i],&right,s.wheel[1].pwm,0);
                for(k=0;k<2;++k) {
                    pos[k]+=y[k]; travel[k]+=abs(y[k]);
                    if(labs(pos[k])>peak) peak=labs(pos[k]);
                    if(travel[k]>path) path=travel[k];
                }
                st_tick(&s,y[0],y[1]);
            }
            if(s.phase!=ST_PASS && s.phase!=ST_FAIL) return 1;
            if(s.wheel[0].pwm || s.wheel[1].pwm) return 2;
            if(s.phase==ST_PASS && (s.streak!=ST_GOOD_ROUNDS || s.fault ||
               peak>=ST_RADIUS-ST_COAST_RESERVE || path>=ST_PATH_LIMIT)) return 3;
            printf("%s,%s,%s,%d,%d,%ld,%ld,%ld,%d\n",motors[i].name,left->name,
                s.phase==ST_PASS?"PASS":"FAIL",s.fault,s.round,8L*t,path,peak,
                (s.ground_flags&(ST_G_FF_FORWARD|ST_G_FF_REVERSE))==
                    (ST_G_FF_FORWARD|ST_G_FF_REVERSE));
        }
    return 0;
}
