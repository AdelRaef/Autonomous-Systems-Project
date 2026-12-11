"""Run the full robustness matrix sequentially; each child isolates its own simulation."""
import subprocess
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
prefix=sys.argv[1] if len(sys.argv)>1 else 'robust'
config=Path(sys.argv[2]).resolve() if len(sys.argv)>2 else ROOT/'driving_settings_real_car.yaml'
cases=['nominal_1','nominal_2','nominal_3','offset_positive','offset_negative',
       'heading_positive','heading_negative','camera_noise','dim_light',
       'imu_noise_drift','tof_noise','tof_dropout','unequal_motors',
       'medium_friction','low_friction','combined']
for case in cases:
    scenario='nominal' if case.startswith('nominal') else case
    for task in (1,2):
        tag=f'task{task}_adaptive_0.77_trigger_1.10_{prefix}_{case}'
        if (ROOT/'validation'/f'{tag}.csv').exists():
            print('SKIP existing:',tag,flush=True)
            continue
        print(f'=== TASK {task}: {case} ===',flush=True)
        result=subprocess.run([sys.executable,'-u',str(ROOT/'validation'/'robust_test.py'),
                               str(task),'.77','1.10',str(config),
                               prefix+'_'+case,scenario,'42'])
        if result.returncode:
            print(f'TEST_PROCESS_ERROR {task} {case} exit={result.returncode}',flush=True)
