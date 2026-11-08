"""Running one mission: the bringup and the recorder in their own Gazebo partition and ROS domain,
a CPU sampler, the stop conditions, and cleaning up every process of the run."""
import csv
import os
import signal
import subprocess
import threading
import time

import psutil
import yaml

from .data import log_transitions, read_table


def partition_procs(part):
    """This user's processes started for a run (GZ_PARTITION in their environment)."""
    out = []
    for p in psutil.process_iter(['pid', 'username']):
        try:
            if p.info['username'] != psutil.Process().username():
                continue
            if p.environ().get('GZ_PARTITION') == part:
                out.append(p)
        except (psutil.AccessDenied, psutil.NoSuchProcess, psutil.ZombieProcess):
            continue
    return out


def kill_partition(part):
    """SIGKILLs every process of a run: `gz sim -s` ignores SIGINT and SIGTERM, and stray servers
    slow every later run."""
    procs = partition_procs(part)
    for p in procs:
        try:
            p.kill()
        except psutil.NoSuchProcess:
            pass
    psutil.wait_procs(procs, timeout=10)
    return len(procs)


class CpuSampler(threading.Thread):
    """Every 5 s: the whole machine's CPU use, and that of the run's perception node and Gazebo
    server (100 % = one core), into cpu.csv."""

    def __init__(self, path, part):
        super().__init__(daemon=True)
        self.path, self.part, self.stop = path, part, threading.Event()
        self.procs = {}

    def _group(self, p):
        cmd = ' '.join(p.cmdline())
        if 'perception_node' in cmd:
            return 'perception'
        if 'gz sim' in cmd or 'gz-sim' in cmd:
            return 'gazebo'
        return None

    def run(self):
        psutil.cpu_percent()
        with open(self.path, 'w', newline='', buffering=1) as f:
            w = csv.writer(f)
            w.writerow(['wall', 'total', 'perception', 'gazebo'])
            while not self.stop.wait(5.0):
                use = {'perception': 0.0, 'gazebo': 0.0}
                for p in partition_procs(self.part):
                    try:
                        g = self._group(p)
                        if g is None:
                            continue
                        if p.pid not in self.procs:
                            self.procs[p.pid] = p
                            p.cpu_percent()
                            continue
                        use[g] += self.procs[p.pid].cpu_percent()
                    except (psutil.NoSuchProcess, psutil.AccessDenied):
                        continue
                w.writerow([f'{time.time():.1f}', f'{psutil.cpu_percent():.1f}', f"{use['perception']:.1f}",
                            f"{use['gazebo']:.1f}"])


def _last_line(path):
    try:
        with open(path, 'rb') as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - 4096))
            lines = f.read().decode(errors='replace').strip().splitlines()
        return lines[-1] if len(lines) > 1 else None
    except FileNotFoundError:
        return None


def _transitions(run_dir):
    """The FSM's state changes so far, from the mission node's log messages."""
    return log_transitions(read_table(os.path.join(run_dir, 'log.csv')))


def run_mission(run_dir, world, world_file, map_file, run, domain, cfg, log=print):
    """Runs the mission once in a world; writes the recordings and meta.yaml into run_dir (whose
    files from an earlier, unfinished attempt are removed first)."""
    os.makedirs(run_dir, exist_ok=True)
    for name in os.listdir(run_dir):
        if os.path.isfile(os.path.join(run_dir, name)):
            os.remove(os.path.join(run_dir, name))
    lim = cfg['limits']
    part = f'mission_{world}_{run}_{os.getpid()}'
    env = dict(os.environ, GZ_PARTITION=part, GZ_IP='127.0.0.1', ROS_DOMAIN_ID=str(domain), PYTHONUNBUFFERED='1')
    meta = {'world': world, 'run': run, 'world_file': world_file, 'map': map_file, 'partition': part,
            'ros_domain_id': domain, 'started': time.strftime('%Y-%m-%d %H:%M:%S')}
    t_wall0 = time.time()
    launch_log = open(os.path.join(run_dir, 'launch.log'), 'w')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'guide_dog_bringup', 'bringup.launch.py', 'headless:=true', 'viewer:=false',
         'auto_start:=true', f'world:={world_file}', f'map:={map_file}'],
        env=env, stdout=launch_log, stderr=subprocess.STDOUT, cwd=run_dir)
    rec = subprocess.Popen(
        ['ros2', 'run', 'guide_dog_mission_eval', 'mission_recorder', '--ros-args', '-p', f'out_dir:={run_dir}',
         '-p', 'use_sim_time:=true', '-p', f"fall_deg:={float(lim['fall_deg'])}",
         '-p', f"fall_hold_s:={float(lim['fall_hold_s'])}"],
        env=env, stdout=open(os.path.join(run_dir, 'recorder.log'), 'w'), stderr=subprocess.STDOUT, cwd=run_dir)
    cpu = CpuSampler(os.path.join(run_dir, 'cpu.csv'), part)
    cpu.start()
    reason, arrive_wall = None, None
    try:
        while reason is None:
            time.sleep(2.0)
            tr = _transitions(run_dir)
            names = [s for _, s in tr]
            last = _last_line(os.path.join(run_dir, 'clock.csv'))
            sim_now = float(last.split(',')[1]) if last else 0.0
            k0 = next((k for k, s in enumerate(names) if s == 'PATROL'), None)
            t0 = tr[k0][0] if k0 is not None else None
            ended = k0 is not None and 'IDLE' in names[k0:]      # the FSM went back to IDLE
            if 'ARRIVE' in names:
                arrive_wall = arrive_wall or time.time()
                if time.time() - arrive_wall >= lim['after_arrive_s']:
                    reason = 'arrived'
            elif ended:
                time.sleep(3.0)
                reason = 'mission_ended'
            elif os.path.exists(os.path.join(run_dir, 'fell')):
                time.sleep(3.0)
                reason = 'fell'
            elif t0 is not None and sim_now - t0 > lim['mission_sim_s']:
                reason = 'mission_timeout'
            elif time.time() - t_wall0 > lim['wall_s']:
                reason = 'wall_timeout'
            elif launch.poll() is not None:
                reason = 'launch_exited'
    except KeyboardInterrupt:
        reason = 'interrupted'
        raise
    finally:
        reason = reason or 'interrupted'
        meta['stop_wall'] = round(time.time(), 3)
        log(f'  {world} run {run}: {reason} after {time.time() - t_wall0:.0f} s; stopping')
        launch.send_signal(signal.SIGINT)
        try:
            launch.wait(timeout=20)
        except subprocess.TimeoutExpired:
            pass
        rec.send_signal(signal.SIGINT)
        try:
            rec.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass
        cpu.stop.set()
        cpu.join(timeout=10)
        killed = kill_partition(part)
        launch_log.close()
        meta.update({'end_reason': reason, 'wall_s': round(time.time() - t_wall0, 1), 'killed_at_end': killed})
        with open(os.path.join(run_dir, 'meta.yaml'), 'w') as f:
            yaml.safe_dump(meta, f, sort_keys=False)
    return reason
