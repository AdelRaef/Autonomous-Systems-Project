"""Generate the robustness report from recorded Gazebo ground truth."""
import csv, math, re, sys
from pathlib import Path
P=Path(__file__).resolve().parent
def number(r,k): return float(r[k])
prefix=sys.argv[1] if len(sys.argv)>1 else 'robust'
results=[]
for f in sorted(P.glob(f'task*_{prefix}_*.csv')):
    task=int(f.name[4])
    scenario=f.stem.split(f'_{prefix}_')[1]
    rows=list(csv.DictReader(f.open()))
    outer=[]; center=[]; gap=[]
    for r in rows:
        x,y,a=(number(r,k) for k in ('true_x_m','true_y_m','true_yaw_rad'))
        if not all(map(math.isfinite,(x,y,a))): continue
        c,s=math.cos(a),math.sin(a)
        extent=.0135*abs(c)+.034*abs(s)
        yc=(y-.104245*c,y+.104245*c)
        if -.035 <= x <=10.035:
            outer.append((.2 if task==1 else .4)-.009-max(map(abs,yc))-extent)
            if task==2 and r['mode'] in ('cruise','finish','finished'):
                center.append(min(map(abs,yc))-extent-.009)
        if task==2:
            robot=[(x+u*c-v*s,y+u*s+v*c) for u in (-.05247,.32053) for v in (-.125,.125)]
            for ox,oy in ((4.,-.2),(8.,.2)):
                box=[(ox+u,oy+v) for u in (-.09,.09) for v in (-.09,.09)]
                sep=[]
                for ax,ay in ((1.,0.),(0.,1.),(c,s),(-s,c)):
                    p=[px*ax+py*ay for px,py in robot]
                    q=[px*ax+py*ay for px,py in box]
                    sep.append(max(min(p)-max(q),min(q)-max(p)))
                gap.append(max(sep))
    last=rows[-1]; mode=last['mode']; switches=int(last['switches'])
    x,y,a=(number(last,k) for k in ('true_x_m','true_y_m','true_yaw_rad'))
    rear=x+min(u*math.cos(a)-v*math.sin(a) for u in (-.05247,.32053) for v in (-.125,.125))
    outside=min(outer,default=math.nan); mid=min(center,default=math.nan); obs=min(gap,default=math.nan)
    reasons=[]
    if mode!='finished': reasons.append(mode)
    if outside<0: reasons.append('outer_tape_contact')
    if mid<0: reasons.append('unexpected_center_tape_contact')
    if obs<=0: reasons.append('possible_obstacle_overlap')
    if mode=='finished' and rear<9.995: reasons.append('rear_not_clear')
    log=f.with_name(f.stem+'_controller.log').read_text(errors='replace')
    t=re.findall(r'(?:Total completion time|Elapsed time): ([0-9.]+) s',log)
    elapsed=float(t[-1]) if t else number(last,'sim_time_s')
    rpm=max((number(r,'measured_peak_rpm') for r in rows if math.isfinite(number(r,'measured_peak_rpm'))),default=math.nan)
    if rpm>220.1: reasons.append('wheel_speed_limit')
    results.append(dict(task=task,scenario=scenario,result='PASS' if not reasons else 'FAIL',reasons=';'.join(reasons),controller_mode=mode,time_s=elapsed,switches=switches,outer_tape_min_cm=round(outside*100,2),center_tape_min_cm=round(mid*100,2),obstacle_separation_cm=round(obs*100,2),final_axle_x_m=round(x,4),final_y_m=round(y,4),finish_rear_overrun_cm=round((rear-10)*100,2),peak_wheel_rpm=round(rpm,2)))
with (P/('robustness_results.csv' if prefix=='robust' else f'{prefix}_results.csv')).open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(results[0]));w.writeheader();w.writerows(results)
for r in results: print(r['task'],r['scenario'],r['result'],r['time_s'],r['outer_tape_min_cm'],r['center_tape_min_cm'],r['obstacle_separation_cm'],r['finish_rear_overrun_cm'],r['reasons'])
for task in (1,2):
    rr=[r for r in results if r['task']==task]
    print(f'Task {task}: {sum(r["result"]=="PASS" for r in rr)}/{len(rr)} pass')
