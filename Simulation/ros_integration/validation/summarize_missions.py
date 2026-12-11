"""Summarize mission traces against conservative CAD and lane envelopes."""
import csv
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
for path in sorted(ROOT.glob('task*_adaptive_*.csv')):
    rows = list(csv.DictReader(path.open()))
    if not rows:
        continue
    task = int(path.name[4])
    margins, gaps = [], []
    for row in rows:
        x, y, a = [float(row[k]) for k in ('true_x_m','true_y_m','true_yaw_rad')]
        if not all(map(math.isfinite, (x,y,a))):
            continue
        c, s = math.cos(a), math.sin(a)
        margins.append((.2 if task == 1 else .4)-.009-abs(y)-.117745*abs(c)-.034*abs(s))
        r = [(x+u*c-v*s,y+u*s+v*c) for u in (-.05247,.32053) for v in (-.125,.125)]
        if task == 2:
            for ox,oy in ((4.,-.2),(8.,.2)):
                b = [(ox+u,oy+v) for u in (-.09,.09) for v in (-.09,.09)]
                axis_gaps=[]
                for ax,ay in ((1.,0.),(0.,1.),(c,s),(-s,c)):
                    p=[px*ax+py*ay for px,py in r]
                    q=[px*ax+py*ay for px,py in b]
                    axis_gaps.append(max(min(p)-max(q),min(q)-max(p)))
                gaps.append(max(axis_gaps))
    final = next((r for r in rows if r['mode'] in ('finished','blocked','incomplete')), rows[-1])
    peak = max(float(r['measured_speed_m_s']) for r in rows)
    print(path.stem, f'{final["mode"]} t={float(final["sim_time_s"]):.2f}s switches={final["switches"]} peak={peak:.3f}m/s tire_margin={min(margins)*100:.2f}cm',
          f'box_separation={min(gaps)*100:.2f}cm' if gaps else '',
          f'final_x={float(rows[-1]["true_x_m"]):.3f}')
