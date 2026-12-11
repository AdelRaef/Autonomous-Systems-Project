"""Exercise two in-place restarts using an isolated actual Fortress instance."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from reset_task import reset_task, run

os.environ['ROS_DOMAIN_ID'] = '183'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['IGN_PARTITION'] = f'reset_test_{os.getpid()}'
with (Path(__file__).parent/'reset_test_gazebo.log').open('w') as log:
    proc = subprocess.Popen(['ros2','launch','amr_gazebo','simulation.launch.py',
                             'task:=2','model:=cad','headless:=true'],
                            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        deadline=time.monotonic()+60
        while time.monotonic()<deadline:
            out = run(['ign','service','-l'])
            if '/world/task2/create' in out:
                try:
                    listing = run(['ign','model','--list'])
                    if 'amr' in listing:
                        print('Initial model list:',listing,flush=True)
                        break
                except RuntimeError: pass
            time.sleep(.5)
        else: raise RuntimeError('Gazebo did not start')
        for trial in range(2):
            # Move from the start, then try the same operation that the button performs.
            print(run(['ign','service','-s','/world/task2/set_pose','--reqtype','ignition.msgs.Pose',
                       '--reptype','ignition.msgs.Boolean','--timeout','8000','--req',
                       'name:"amr" position:{x:3.2 y:0.2 z:0.01} orientation:{w:1}']),flush=True)
            print('Before reset:',run(['ign','model','-m','amr','-p']),flush=True)
            reset_task(2)
            print('After reset:',run(['ign','model','-m','amr','-p']),flush=True)
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            try: proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGTERM)
                proc.wait(timeout=8)
