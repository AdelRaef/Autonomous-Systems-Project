"""Return the existing AMR to its start pose without reloading the world."""
import re
import subprocess
import time


def run(args, timeout=20):
    result = subprocess.run(args, text=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, timeout=timeout)
    if result.returncode:
        raise RuntimeError(result.stdout.strip() or f'Command failed: {args[0]}')
    return result.stdout


def request(world, service, reqtype, payload):
    output = run(['ign', 'service', '-s', f'/world/{world}/{service}',
                  '--reqtype', f'ignition.msgs.{reqtype}',
                  '--reptype', 'ignition.msgs.Boolean', '--timeout', '8000',
                  '--req', payload], timeout=12)
    if not re.search(r'\bdata:\s*true\b', output):
        raise RuntimeError(f'Gazebo {service} request failed: {output.strip()}')


def pause_world(task, pause):
    request(f'task{task}', 'control', 'WorldControl', f'pause: {str(pause).lower()}')


def stop_wheels():
    # Directly zero the simulated DiffDrive input (the old ROS controller
    # has already been stopped by the panel). No physical ROS command here.
    for _ in range(3):
        run(['ign','topic','-t','/cmd_vel','-m','ignition.msgs.Twist','-p',
             'linear: {x: 0} angular: {z: 0}'])
        time.sleep(.15)


def reset_task(task):
    if task not in (1, 2):
        raise ValueError('Task must be 1 or 2')
    world = f'task{task}'
    services = run(['ign', 'service', '-l']).splitlines()
    for service in ('control', 'set_pose'):
        if f'/world/{world}/{service}' not in services:
            raise RuntimeError(f'Gazebo {world} is not ready; launch the matching task first.')
    # Refuse ambiguous world selections rather than affecting another run.
    if any(f'/world/task{other}/control' in services for other in (1,2) if other != task):
        raise RuntimeError('Both task worlds are running; close the other simulation first.')
    listing = run(['ign', 'model', '--list'])
    if not re.search(r'^\s*-\s+amr\s*$', listing, re.MULTILINE):
        raise RuntimeError('AMR is not present in the running Gazebo world.')
    # Leave the sensors/rendering entities alive. Deleting and respawning an
    # Ogre2 GPU lidar can crash Fortress, even though creation reports success.
    pause_world(task, False)
    stop_wheels()
    time.sleep(.5)
    pause_world(task, True)
    y = 0.0 if task == 1 else -.2
    request(world, 'set_pose', 'Pose',
            f'name: "amr" position: {{x: 0.2 y: {y} z: 0.01}} orientation: {{w: 1}}')
    pause_world(task, False)
    stop_wheels()
    time.sleep(1.)
    # Check the actual simulation pose before starting a new controller.
    output = run(['ign','model','-m','amr','-p'])
    pos = re.search(r'\[\s*([-+\d.eE]+)\s+([-+\d.eE]+)\s+([-+\d.eE]+)\s*\]', output)
    if not pos or abs(float(pos[1])-.2) > .03 or abs(float(pos[2])-y) > .03:
        pause_world(task, True)
        raise RuntimeError(f'Could not confirm reset position; simulation paused. {output.strip()}')
