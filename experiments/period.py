"""Compare loop periods with fixed 8 ms gains, unchanged physical delays and
a common scoring clock. This is a host replay, not a change to the firmware."""
from collections import deque
from csv import DictReader, DictWriter
from math import copysign, pi
from pathlib import Path
from statistics import mean, median

DATA = Path(__file__).resolve().parents[1] / 'data'
SCALE = 1920 / (2*pi)
LIMIT = 1600 * 128

def clamp(x, lo, hi):
    return min(hi, max(lo, x))

def replay(row, ms, window):
    # All controller speeds are expressed in counts per 8 ms.
    k, r, gear, jm, v, j, drag, extra = map(float, (
        row['k'], row['R_ohm'], row['gear'], row['J_motor'], row['volts'],
        row['J_L'], row['drag_L'], row['load_Nm']))
    p, i, d, offset, slope, decel, kick = map(int, (
        row['gain_P_Q7'], row['gain_I_Q7'], row['gain_D_Q7'], row['ff_offset'],
        row['ff_slope_Q7'], row['decel_enabled'], row['decel_Q7']))
    delay = int(row['delay_ticks'])*8//ms
    duties = deque([0]*delay)
    samples = deque(maxlen=window//ms)
    inertia = j + gear*gear*jm
    omega = frac = integral = y = prev_y = last_ref = step = 0
    up = down = -1
    drop, last, scored_counts, delta_pwm = 0, 0, 0, 0
    step_error = load_error = 0.0
    previous_pwm = 0
    for t in range(0, 3200, ms):
        ref = 20 if 600 <= t < 1400 else 10
        change = ref-last_ref
        if abs(change)>=4:
            step = change
        last_ref = ref
        error = ref-y
        inc = int(i*error*ms/8)
        base = 128*offset + slope*ref + p*error - int(d*(y-prev_y)*8/ms)
        if change<0 and decel:
            base += int(kick*change*3/4)
        if step>0 and error>0:
            inc = int(inc*3/8)
        if step<0 and error < -1:
            base += int(slope*step*3/8)
        if (t+ms)%8==0:
            step = int(step/2)
        candidate = base+integral+inc
        if not ((candidate>LIMIT and error>0) or (candidate<0 and error<0)):
            integral = clamp(integral+inc,-LIMIT,LIMIT)
        prev_y = y
        pwm = (clamp(base+integral,0,LIMIT)+64)//128
        if 900 <= t < 1300 or 1750 <= t < 2150:
            delta_pwm += abs(pwm-previous_pwm)
        previous_pwm = pwm
        duties.append(pwm)
        voltage = v*duties.popleft()/10000
        load = drag + (extra if 2200 <= t < 3000 else 0)
        for _ in range(4*ms):
            old = omega
            current = (voltage-k*gear*old)/r
            torque = .82*gear*k*clamp(current,-1.8,1.8)-.00010*old
            if not old and abs(torque)<=load:
                omega = 0
            else:
                omega = old+.00025*(torque-copysign(load,old or torque))/inertia
                if old*omega<0 and abs(torque)<=load:
                    omega = 0
            frac += (old+omega)*.5*.00025*SCALE
            # Score on physical speed, independent of the controller's window.
            actual = (old+omega)*.5*.008*SCALE
            if 600<=t<2200:
                step_error += abs(actual-ref)
            if 2200<=t<3000:
                load_error += abs(actual-ref)
        counts = int(frac)
        frac -= counts
        samples.append(counts)
        y = sum(samples)*8//window
        scored_counts += counts
        if (t+ms)%8==0:
            end = t+ms
            if 600<end<=1400 and up<0 and scored_counts>=19:
                up = end-600
            if 1400<end<=2200 and down<0 and scored_counts<=11:
                down = end-1400
            if 2200<end<=3000:
                drop = max(drop,10-scored_counts)
                if abs(scored_counts-10)>2:
                    last = end-2200
            scored_counts = 0
    recovery = 0 if not last else (-1 if last==800 else last+8)
    return dict(motor=row['motor'],condition=row['condition'],direction=row['direction'],
                period_ms=ms,window_ms=window,delay_ms=delay*ms,
                up90_ms=up,down90_ms=down,recover_ms=recovery,load_drop=drop,
                step_mae=round(step_error/6400,6),load_mae=round(load_error/3200,6),
                pwm_variation_per_s=round(delta_pwm/.8,2))

def write(name, rows):
    with (DATA/name).open('w',newline='',encoding='utf-8-sig') as f:
        out=DictWriter(f,fieldnames=rows[0].keys(),lineterminator='\n')
        out.writeheader()
        out.writerows(rows)

def main():
    with (DATA/'calibration.csv').open(newline='') as f:
        inputs=list(DictReader(f))
    rows, summaries = [], []
    for ms in (8,4,2,1):
        for window in sorted({ms,8}):
            results = [replay(row,ms,window) for row in inputs]
            rows.extend(results)
            if ms==8:
                # Cross-check the original C replay at the reference period.
                for row,test in zip(inputs,results):
                    for key in ('up90_ms','down90_ms','recover_ms','load_drop'):
                        assert int(row[key])==test[key], (row['motor'],row['condition'],key,test[key])
            summary=dict(period_ms=ms,window_ms=window,count=len(results),
                         step_mae=round(mean(x['step_mae'] for x in results),4),
                         load_mae=round(mean(x['load_mae'] for x in results),4),
                         pwm_variation_per_s=round(mean(x['pwm_variation_per_s'] for x in results),1),
                         median_up90_ms=median(x['up90_ms'] for x in results),
                         median_down90_ms=median(x['down90_ms'] for x in results),
                         unrecovered=sum(x['recover_ms']<0 for x in results))
            summaries.append(summary)
            print(summary)
    write('period_replay.csv',rows)
    write('period_summary.csv',summaries)

if __name__=='__main__':
    main()
