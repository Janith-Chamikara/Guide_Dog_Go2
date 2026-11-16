"""
System monitor for the robot: one log directory per run.

Every period_sec it samples the Jetson (uptime, load, CPU, memory, disk, GPU,
temperatures, network), the Go2 (battery and motor temperatures from
/lf/lowstate) and the CPU and memory of every process of this launch. Files go
to $ROS_LOG_DIR or ~/.ros/log, in system_monitor_<date>-<time>/:

  info.txt       the machine and the run at start (model, power mode, RAM,
                 disk, boot time, code version, launch command)
  system.csv     one row per sample
  processes.csv  one row per process per sample: this launch's processes
                 (group "stack") and the busiest others ("other"); cpu_pct is
                 % of one core, like top
  events.log     warnings (high load, low memory, hot, low battery, no robot
                 state, ...) and nodes that start or exit
  summary.txt    written on shutdown: averages, peaks, battery used and the
                 CPU and memory of each process

A one-line status also goes to the console every summary_sec. Off by default:
base.launch.py starts it with monitor:=true.
"""

import csv
from datetime import datetime
import glob
import os
import shutil
import signal
import socket
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import psutil
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from unitree_go.msg import LowState

MIB = 1024 * 1024
GIB = 1024 * MIB
ROBOT_STATE_TIMEOUT_SEC = 3.0


class Stat:
    """Running count, mean, min, max, first and last of one value."""

    def __init__(self):
        self.n = 0
        self.total = 0.0
        self.min = None
        self.max = None
        self.first = None
        self.last = None

    def add(self, value):
        self.n += 1
        self.total += value
        self.min = value if self.min is None else min(self.min, value)
        self.max = value if self.max is None else max(self.max, value)
        if self.first is None:
            self.first = value
        self.last = value

    @property
    def mean(self):
        return self.total / self.n if self.n else None


def fmt(value, spec='.1f'):
    return '-' if value is None else format(value, spec)


def fmt_duration(sec):
    minutes, s = divmod(int(sec), 60)
    h, m = divmod(minutes, 60)
    if h:
        return f'{h} h {m:02d} min'
    if m:
        return f'{m} min {s:02d} s'
    return f'{s} s'


def read_text(path):
    try:
        with open(path) as f:
            return f.read().strip().strip('\x00')
    except OSError:
        return None


def run(cmd):
    """Stdout of a short command, stripped, or None."""
    try:
        out = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                             universal_newlines=True, timeout=3, check=False).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    return out.strip() or None


def describe(proc):
    """
    Return (name, is a ROS node) of a process.

    The name is the ROS node name (__node:=) when set, else the script of a
    Python process ("ros2 launch" for ros2 itself) or the executable.
    """
    try:
        cmd = proc.cmdline()
    except psutil.Error:
        cmd = []
    is_node = '--ros-args' in cmd
    for arg in cmd:
        if arg.startswith('__node:='):
            return arg[len('__node:='):], is_node
    if not cmd:
        try:
            return proc.name(), is_node
        except psutil.Error:
            return str(proc.pid), is_node
    exe = os.path.basename(cmd[0])
    args = [a for a in cmd[1:] if not a.startswith('-')]
    if exe.startswith('python') and args:
        script = os.path.basename(args[0])
        if script == 'ros2' and len(args) > 1:
            return 'ros2 ' + args[1], is_node
        return script, is_node
    return exe, is_node


def memory_and_threads(proc):
    """(RSS in MiB, thread count) of a process, (0.0, None) if it is gone."""
    try:
        with proc.oneshot():
            return proc.memory_info().rss / MIB, proc.num_threads()
    except psutil.Error:
        return 0.0, None


def thermal_zones():
    """(name, temp file) of each thermal zone, e.g. ('cpu', .../temp)."""
    zones = []
    for zone in sorted(glob.glob('/sys/class/thermal/thermal_zone*')):
        kind = read_text(os.path.join(zone, 'type'))
        if kind:
            zones.append((kind.replace('-therm', '').lower(), os.path.join(zone, 'temp')))
    return zones


class SystemMonitor(Node):

    def __init__(self):
        super().__init__('system_monitor')
        self.period = float(self.declare_parameter('period_sec', 5.0).value)
        self.summary_sec = float(self.declare_parameter('summary_sec', 60.0).value)
        interfaces = list(self.declare_parameter('net_interfaces', ['eth0']).value)
        self.top_other = int(self.declare_parameter('top_other_processes', 5).value)
        self.robot_topic = self.declare_parameter('robot_state_topic', '/lf/lowstate').value
        # Warnings go to events.log when a value crosses these and again when
        # it is back to normal
        self.warn_load = float(self.declare_parameter('warn_load_per_core', 1.0).value)
        self.warn_mem_mb = float(self.declare_parameter('warn_mem_available_mb', 1024.0).value)
        self.warn_temp = float(self.declare_parameter('warn_temp_c', 85.0).value)
        self.warn_disk_gb = float(self.declare_parameter('warn_disk_free_gb', 5.0).value)
        self.warn_battery = float(self.declare_parameter('warn_battery_pct', 20.0).value)
        self.warn_motor_temp = float(self.declare_parameter('warn_motor_temp_c', 70.0).value)

        self.start_wall = datetime.now()
        self.start_mono = time.monotonic()
        log_root = os.environ.get('ROS_LOG_DIR') or os.path.join(
            os.environ.get('ROS_HOME') or os.path.expanduser('~/.ros'), 'log')
        self.log_dir = os.path.join(
            log_root, 'system_monitor_' + self.start_wall.strftime('%Y-%m-%d-%H-%M-%S'))
        os.makedirs(self.log_dir, exist_ok=True)

        # Under ros2 launch the parent is the launch process, and its
        # descendants are this system. Otherwise watch every process started
        # with --ros-args (all ROS nodes on the machine).
        self.cores = psutil.cpu_count()
        self.root_pid = None
        self.launch_cmd = None
        try:
            parent = psutil.Process(os.getppid())
            if describe(parent)[0] == 'ros2 launch':
                self.root_pid = parent.pid
                cmd = parent.cmdline()
                self.launch_cmd = ' '.join(['ros2'] + cmd[cmd.index('launch'):])
        except (psutil.Error, ValueError):
            pass

        self.zones = thermal_zones()
        gpu_paths = (glob.glob('/sys/devices/platform/*.ga10b/load')
                     + glob.glob('/sys/devices/platform/*.gv11b/load')
                     + ['/sys/devices/gpu.0/load'])
        self.gpu_load_path = next((p for p in gpu_paths if os.path.exists(p)), None)

        # cpu_percent() and the network rates are deltas since the last call
        psutil.cpu_percent(percpu=True)
        for _ in psutil.process_iter(attrs=['cpu_percent']):
            pass
        self.net_prev = psutil.net_io_counters(pernic=True)
        self.net_prev_time = time.monotonic()
        self.interfaces = [i for i in interfaces if i in self.net_prev]
        for i in set(interfaces) - set(self.interfaces):
            self.get_logger().warn(f'No network interface {i}')

        self.names = {}         # pid -> (psutil.Process, name, is ROS node)
        self.nodes = None       # pid -> name of the processes started by the launch
        self.stats = {}         # system.csv column -> Stat
        self.proc_stats = {}    # name -> (Stat cpu_pct, Stat rss_mb), this launch
        self.other_max = {}     # name -> max cpu_pct, other processes
        self.alerts = set()
        self.warnings = 0
        self.last_summary = None
        self.robot_msg = None   # serialized LowState
        self.robot_msg_time = None
        self.robot_reported = False
        self.closed = False

        columns = ['time', 'elapsed_s', 'uptime_s', 'load1', 'load5', 'load15', 'cpu_pct',
                   'cpu_max_core_pct', 'cpu_mhz', 'mem_used_mb', 'mem_available_mb',
                   'swap_used_mb', 'disk_free_gb', 'gpu_pct']
        columns += [f'temp_{name}_c' for name, _ in self.zones]
        for i in self.interfaces:
            columns += [f'{i}_rx_mbps', f'{i}_tx_mbps', f'{i}_rx_drops']
        columns += ['processes', 'stack_processes', 'stack_cpu_cores', 'stack_rss_mb']
        if self.robot_topic:
            columns += ['battery_pct', 'battery_v', 'battery_current_a', 'battery_temp_c',
                        'cell_min_v', 'motor_temp_max_c', 'robot_state_age_s']
        self.system_file = open(os.path.join(self.log_dir, 'system.csv'), 'w', newline='')
        self.system_csv = csv.DictWriter(self.system_file, fieldnames=columns)
        self.system_csv.writeheader()
        self.proc_file = open(os.path.join(self.log_dir, 'processes.csv'), 'w', newline='')
        self.proc_csv = csv.writer(self.proc_file)
        self.proc_csv.writerow(
            ['time', 'elapsed_s', 'group', 'pid', 'name', 'cpu_pct', 'rss_mb', 'threads'])
        self.events_file = open(os.path.join(self.log_dir, 'events.log'), 'a')

        self.write_info()

        # The Go2 sends 20 messages/s, but one per sample is enough. They go
        # to a second node that nothing spins, with queue depth 1, and
        # sample_robot() takes the newest. Decoding all of them cost ~7 % of a
        # core, and only waking the executor for them ~4 %.
        self.robot_node = None
        if self.robot_topic:
            # use_global_arguments=False: the launch's __node:= remap would
            # otherwise give it this node's name too
            self.robot_node = Node('system_monitor_robot_state', use_global_arguments=False,
                                   enable_rosout=False, start_parameter_services=False)
            self.robot_node.create_subscription(
                LowState, self.robot_topic, self.on_robot_state,
                QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                           reliability=ReliabilityPolicy.BEST_EFFORT),
                raw=True)
        self.timer = self.create_timer(self.period, self.sample)

    def write_info(self):
        mem = psutil.virtual_memory()
        swap = psutil.swap_memory()
        disk = shutil.disk_usage(self.log_dir)
        boot = psutil.boot_time()
        freq = psutil.cpu_freq()
        model = read_text('/proc/device-tree/model')
        l4t = read_text('/etc/nv_tegra_release')  # "# R35 (release), REVISION: 3.1, GCID: ..."
        l4t = 'L4T ' + l4t.splitlines()[0].lstrip('# ').split(', GCID')[0] if l4t else None
        power = run(['nvpmodel', '-q'])
        power = power.splitlines()[0].replace('NV Power Mode: ', '') if power else None
        code = None
        src = os.path.join(
            os.path.dirname(os.path.dirname(get_package_prefix('guide_dog_monitor'))), 'src')
        if os.path.isdir(os.path.join(src, '.git')):
            code = run(['git', '-C', src, 'log', '-1', '--format=%h %ad %s', '--date=short'])
            if code and run(['git', '-C', src, 'status', '--porcelain', '-uno']):
                code += ' (+ uncommitted changes)'
        lines = [
            f'Started: {self.start_wall:%Y-%m-%d %H:%M:%S}',
            f'Host: {socket.gethostname()}' + (f', {model}' if model else ''),
            'System: ' + (f'{l4t}, ' if l4t else '') + f'kernel {os.uname().release}',
            f'Power mode: {power}' if power else None,
            f'CPU: {self.cores} cores' + (f', max {freq.max:.0f} MHz' if freq else ''),
            f'Memory: {mem.total / GIB:.1f} GiB, {mem.available / GIB:.1f} GiB available; '
            f'swap {swap.total / GIB:.1f} GiB, {swap.used / MIB:.0f} MiB used',
            f'Disk: {disk.free / GIB:.1f} GiB free of {disk.total / GIB:.1f} GiB',
            f'Booted: {datetime.fromtimestamp(boot):%Y-%m-%d %H:%M:%S} '
            f'(up {fmt_duration(time.time() - boot)})',
            'Load average: {:.2f} {:.2f} {:.2f}'.format(*os.getloadavg()),
            f'ROS: {os.environ.get("ROS_DISTRO", "?")}, '
            f'{os.environ.get("RMW_IMPLEMENTATION", "default RMW")}',
            f'Code: {code}' if code else None,
            f'Launch: {self.launch_cmd}' if self.launch_cmd
            else 'Launch: not under ros2 launch, watching every --ros-args process',
            f'NAV2_CONTROLLER: {os.environ["NAV2_CONTROLLER"]}'
            if os.environ.get('NAV2_CONTROLLER') else None,
            f'Sampling every {self.period:g} s'
            + (f'; Go2 state from {self.robot_topic}' if self.robot_topic else ''),
        ]
        with open(os.path.join(self.log_dir, 'info.txt'), 'w') as f:
            f.write('\n'.join(line for line in lines if line) + '\n')
        self.get_logger().info(
            f'Logging to {self.log_dir} every {self.period:g} s: '
            f'{model or socket.gethostname()}, {power or "?"} power mode, {self.cores} cores, '
            f'{mem.available / GIB:.1f}/{mem.total / GIB:.1f} GiB RAM free, '
            f'{disk.free / GIB:.0f} GiB disk free, up {fmt_duration(time.time() - boot)}')

    def on_robot_state(self, msg):
        self.robot_msg = msg
        self.robot_msg_time = time.monotonic()

    def event(self, level, text):
        stamp = datetime.now().isoformat(sep=' ', timespec='seconds')
        self.events_file.write(f'{stamp} {level.upper():<5} {text}\n')
        self.events_file.flush()
        if level == 'warn':
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    def sample(self):
        now = time.monotonic()
        elapsed = now - self.start_mono
        stamp = datetime.now().isoformat(sep=' ', timespec='seconds')
        row = {'time': stamp, 'elapsed_s': round(elapsed, 1),
               'uptime_s': round(time.time() - psutil.boot_time())}
        row['load1'], row['load5'], row['load15'] = (round(x, 2) for x in os.getloadavg())
        per_core = psutil.cpu_percent(percpu=True)
        row['cpu_pct'] = round(sum(per_core) / len(per_core), 1)
        row['cpu_max_core_pct'] = max(per_core)
        freqs = psutil.cpu_freq(percpu=True)
        if freqs:
            row['cpu_mhz'] = round(sum(f.current for f in freqs) / len(freqs))
        mem = psutil.virtual_memory()
        row['mem_used_mb'] = round((mem.total - mem.available) / MIB)
        row['mem_available_mb'] = round(mem.available / MIB)
        row['swap_used_mb'] = round(psutil.swap_memory().used / MIB)
        row['disk_free_gb'] = round(shutil.disk_usage(self.log_dir).free / GIB, 2)
        load = read_text(self.gpu_load_path) if self.gpu_load_path else None
        if load and load.isdigit():
            row['gpu_pct'] = int(load) / 10  # per mille
        for name, path in self.zones:
            temp = read_text(path)
            if temp and temp.lstrip('-').isdigit():
                row[f'temp_{name}_c'] = round(int(temp) / 1000, 1)

        counters = psutil.net_io_counters(pernic=True)
        dt = now - self.net_prev_time
        for i in self.interfaces:
            cur, prev = counters.get(i), self.net_prev.get(i)
            if cur and prev and dt > 0:
                row[f'{i}_rx_mbps'] = round((cur.bytes_recv - prev.bytes_recv) * 8e-6 / dt, 2)
                row[f'{i}_tx_mbps'] = round((cur.bytes_sent - prev.bytes_sent) * 8e-6 / dt, 2)
                row[f'{i}_rx_drops'] = cur.dropin - prev.dropin
        self.net_prev, self.net_prev_time = counters, now

        per_name = self.sample_processes(row, stamp, round(elapsed, 1))
        if self.robot_topic:
            self.sample_robot(row)

        self.system_csv.writerow(row)
        self.system_file.flush()
        self.proc_file.flush()
        for key, value in row.items():
            if key != 'time' and value is not None:
                self.stats.setdefault(key, Stat()).add(value)
        self.check_alerts(row, elapsed)

        if self.summary_sec > 0 and (self.last_summary is None
                                     or now - self.last_summary
                                     >= self.summary_sec - self.period / 2):
            self.last_summary = now
            self.log_status(row, per_name, elapsed)

    def name_of(self, proc):
        """describe(proc), cached per process (a reused pid is a new Process)."""
        cached = self.names.get(proc.pid)
        if cached is None or cached[0] is not proc:
            cached = (proc,) + describe(proc)
            self.names[proc.pid] = cached
        return cached[1], cached[2]

    def sample_processes(self, row, stamp, elapsed):
        procs = {}
        children = {}
        for p in psutil.process_iter(attrs=['ppid', 'cpu_percent']):
            procs[p.pid] = p
            children.setdefault(p.info['ppid'], []).append(p.pid)
        for pid in [pid for pid in self.names if pid not in procs]:
            del self.names[pid]

        if self.root_pid is not None:
            stack = set()
            todo = [self.root_pid]
            while todo:
                pid = todo.pop()
                if pid in procs and pid not in stack:
                    stack.add(pid)
                    todo.extend(children.get(pid, []))
            nodes = {pid: self.name_of(procs[pid])[0]
                     for pid in children.get(self.root_pid, []) if pid in procs}
        else:
            stack = {pid for pid, p in procs.items() if self.name_of(p)[1]}
            nodes = {pid: self.name_of(procs[pid])[0] for pid in stack}

        if self.nodes is None:
            self.event('info', f'{len(nodes)} processes running: '
                       + ', '.join(sorted(set(nodes.values()))))
        else:
            for pid, name in nodes.items():
                if pid not in self.nodes:
                    self.event('info', f'Started: {name} (pid {pid})')
            for pid, name in self.nodes.items():
                if pid not in nodes:
                    self.event('warn', f'Exited: {name} (pid {pid})')
        self.nodes = nodes

        per_name = {}  # name -> [cpu_pct, rss_mb], same-name processes summed
        for pid in stack:
            name = self.name_of(procs[pid])[0]
            cpu = procs[pid].info['cpu_percent'] or 0.0
            rss, threads = memory_and_threads(procs[pid])
            self.proc_csv.writerow(
                [stamp, elapsed, 'stack', pid, name, round(cpu, 1), round(rss, 1), threads])
            total = per_name.setdefault(name, [0.0, 0.0])
            total[0] += cpu
            total[1] += rss
        for name, (cpu, rss) in per_name.items():
            cpu_stat, rss_stat = self.proc_stats.setdefault(name, (Stat(), Stat()))
            cpu_stat.add(cpu)
            rss_stat.add(rss)

        others = sorted((p for pid, p in procs.items() if pid not in stack),
                        key=lambda p: p.info['cpu_percent'] or 0.0, reverse=True)
        for p in others[:self.top_other]:
            cpu = p.info['cpu_percent'] or 0.0
            if cpu < 1.0:
                break
            name = self.name_of(p)[0]
            rss, threads = memory_and_threads(p)
            self.proc_csv.writerow(
                [stamp, elapsed, 'other', p.pid, name, round(cpu, 1), round(rss, 1), threads])
            self.other_max[name] = max(self.other_max.get(name, 0.0), cpu)

        row['processes'] = len(procs)
        row['stack_processes'] = len(stack)
        row['stack_cpu_cores'] = round(sum(c for c, _ in per_name.values()) / 100, 2)
        row['stack_rss_mb'] = round(sum(r for _, r in per_name.values()))
        return per_name

    def sample_robot(self, row):
        # A new executor each time: Foxy's spin_once(timeout_sec=0) on a
        # reused one only finishes the previous wait on every other call
        executor = SingleThreadedExecutor()
        try:
            rclpy.spin_once(self.robot_node, executor=executor, timeout_sec=0.0)
        finally:
            executor.shutdown()
        if self.robot_msg is None:
            return
        # Time since a new message was last taken, so a robot that went quiet
        # shows after one or two samples
        age = time.monotonic() - self.robot_msg_time
        row['robot_state_age_s'] = round(age, 1)
        if age > ROBOT_STATE_TIMEOUT_SEC:
            return
        msg = deserialize_message(self.robot_msg, LowState)
        bms = msg.bms_state
        cells = [int(v) for v in bms.cell_vol if v > 0]  # mV, unused slots are 0
        row['battery_pct'] = int(bms.soc)
        row['battery_current_a'] = round(int(bms.current) / 1000, 2)  # mA
        row['battery_temp_c'] = int(max(bms.bq_ntc))
        if cells:
            row['battery_v'] = round(sum(cells) / 1000, 2)
            row['cell_min_v'] = round(min(cells) / 1000, 3)
        row['motor_temp_max_c'] = max(int(m.temperature) for m in msg.motor_state[:12])
        if not self.robot_reported:
            self.robot_reported = True
            self.event('info', f'Go2: battery {row["battery_pct"]} % '
                       f'({int(bms.cycle)} cycles), {fmt(row.get("battery_v"), ".1f")} V, '
                       f'motors max {row["motor_temp_max_c"]} C')

    def alert(self, key, bad, ok, text):
        """Warn once when bad becomes true, and note when ok again."""
        if bad and key not in self.alerts:
            self.alerts.add(key)
            self.warnings += 1
            self.event('warn', f'{key}: {text}')
        elif ok and key in self.alerts:
            self.alerts.remove(key)
            self.event('info', f'{key} back to normal: {text}')

    def check_alerts(self, row, elapsed):
        load, limit = row['load1'], self.warn_load * self.cores
        self.alert('High load', load > limit, load < 0.9 * limit,
                   f'load {load:.2f} on {self.cores} cores')
        avail = row['mem_available_mb']
        self.alert('Low memory', avail < self.warn_mem_mb, avail > 1.2 * self.warn_mem_mb,
                   f'{avail} MiB available')
        temps = {k[5:-2]: v for k, v in row.items() if k.startswith('temp_')}
        if temps:
            hottest = max(temps, key=temps.get)
            temp = temps[hottest]
            self.alert('High temperature', temp > self.warn_temp, temp < self.warn_temp - 5,
                       f'{hottest} {temp:.1f} C')
        disk = row['disk_free_gb']
        self.alert('Low disk space', disk < self.warn_disk_gb, disk > 1.1 * self.warn_disk_gb,
                   f'{disk:.1f} GiB free')
        if not self.robot_topic:
            return
        age = row.get('robot_state_age_s')
        if age is None:
            lost = elapsed > 30.0
            text = f'nothing on {self.robot_topic} yet (robot connected?)'
        else:
            lost = age > ROBOT_STATE_TIMEOUT_SEC
            text = f'last {self.robot_topic} {age:.1f} s ago'
        self.alert('No robot state', lost, not lost, text)
        soc = row.get('battery_pct')
        if soc is not None:
            self.alert('Low battery', soc < self.warn_battery, soc >= self.warn_battery + 2,
                       f'{soc} %')
        motor = row.get('motor_temp_max_c')
        if motor is not None:
            self.alert('Hot motors', motor > self.warn_motor_temp,
                       motor < self.warn_motor_temp - 5, f'max {motor} C')

    def log_status(self, row, per_name, elapsed):
        parts = [
            f'up {fmt_duration(elapsed)} (Jetson {fmt_duration(row["uptime_s"])})',
            f'load {row["load1"]:.2f} {row["load5"]:.2f} {row["load15"]:.2f}',
            f'CPU {row["cpu_pct"]:.0f}%',
            f'mem {row["mem_available_mb"] / 1024:.1f} GiB free',
        ]
        temps = [v for k, v in row.items() if k.startswith('temp_')]
        if temps:
            parts.append(f'max {max(temps):.0f} C')
        if 'gpu_pct' in row:
            parts.append(f'GPU {row["gpu_pct"]:.0f}%')
        for i in self.interfaces:
            if f'{i}_rx_mbps' in row:
                parts.append(f'{i} rx {row[f"{i}_rx_mbps"]:.1f} tx {row[f"{i}_tx_mbps"]:.1f} '
                             'Mbit/s')
        if 'battery_pct' in row:
            parts.append(f'battery {row["battery_pct"]}% {row["battery_current_a"]:+.1f} A, '
                         f'motors {row["motor_temp_max_c"]} C')
        top = sorted(per_name.items(), key=lambda kv: kv[1][0], reverse=True)[:3]
        if top:
            parts.append('top ' + ', '.join(f'{n} {c:.0f}%' for n, (c, _) in top))
        self.get_logger().info(' | '.join(parts))

    def summary_lines(self, max_processes=None):
        def stat(key):
            return self.stats.get(key, Stat())

        end = datetime.now()
        lines = [
            f'Run {self.start_wall:%Y-%m-%d %H:%M:%S} to {end:%H:%M:%S} '
            f'({fmt_duration((end - self.start_wall).total_seconds())}), '
            f'{stat("elapsed_s").n} samples every {self.period:g} s',
            f'Load (1 min): avg {fmt(stat("load1").mean, ".2f")}, '
            f'max {fmt(stat("load1").max, ".2f")} on {self.cores} cores',
            f'CPU: avg {fmt(stat("cpu_pct").mean, ".0f")} %, '
            f'max {fmt(stat("cpu_pct").max, ".0f")} %, '
            f'lowest average clock {fmt(stat("cpu_mhz").min, ".0f")} MHz',
            f'Memory available: min {fmt(stat("mem_available_mb").min, ".0f")} MiB of '
            f'{psutil.virtual_memory().total / MIB:.0f} MiB; '
            f'swap used max {fmt(stat("swap_used_mb").max, ".0f")} MiB',
        ]
        if stat('gpu_pct').n:
            lines.append(f'GPU: avg {fmt(stat("gpu_pct").mean, ".0f")} %, '
                         f'max {fmt(stat("gpu_pct").max, ".0f")} %')
        if self.zones:
            lines.append('Temperature max (C): ' + ', '.join(
                f'{name} {fmt(stat(f"temp_{name}_c").max)}' for name, _ in self.zones))
        for i in self.interfaces:
            rx, tx = stat(f'{i}_rx_mbps'), stat(f'{i}_tx_mbps')
            lines.append(f'{i}: rx avg {fmt(rx.mean)} / max {fmt(rx.max)} Mbit/s, '
                         f'tx avg {fmt(tx.mean)} / max {fmt(tx.max)} Mbit/s, '
                         f'{stat(f"{i}_rx_drops").total:.0f} rx drops')
        disk = stat('disk_free_gb')
        lines.append(f'Disk free: {fmt(disk.first)} -> {fmt(disk.last)} GiB')
        if self.robot_topic:
            battery = stat('battery_pct')
            if battery.n:
                lines.append(
                    f'Battery: {battery.first:.0f} % -> {battery.last:.0f} %, '
                    f'current avg {fmt(stat("battery_current_a").mean, "+.2f")} A, '
                    f'lowest cell {fmt(stat("cell_min_v").min, ".3f")} V, '
                    f'max {fmt(stat("battery_temp_c").max, ".0f")} C')
                lines.append(f'Motors: max {fmt(stat("motor_temp_max_c").max, ".0f")} C')
            else:
                lines.append(f'Battery: nothing received on {self.robot_topic}')
        lines.append(f'This launch: avg {fmt(stat("stack_cpu_cores").mean, ".2f")} cores, '
                     f'max {fmt(stat("stack_cpu_cores").max, ".2f")}; '
                     f'memory max {fmt(stat("stack_rss_mb").max, ".0f")} MiB')
        procs = sorted(self.proc_stats.items(), key=lambda kv: kv[1][0].mean, reverse=True)
        if procs:
            lines.append('Processes: CPU % of one core avg / max, memory MiB max')
            for name, (cpu, rss) in procs[:max_processes]:
                lines.append(f'  {name:<36} {cpu.mean:6.1f} {cpu.max:6.1f} {rss.max:7.0f}')
            if max_processes is not None and len(procs) > max_processes:
                lines.append(f'  ... {len(procs) - max_processes} more in summary.txt')
        if self.other_max:
            top = sorted(self.other_max.items(), key=lambda kv: kv[1], reverse=True)[:5]
            lines.append('Busiest other processes, max CPU %: '
                         + ', '.join(f'{n} {c:.0f}' for n, c in top))
        lines.append(f'Warnings: {self.warnings}' + (' (events.log)' if self.warnings else ''))
        return lines

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            with open(os.path.join(self.log_dir, 'summary.txt'), 'w') as f:
                f.write('\n'.join(self.summary_lines()) + '\n')
        except OSError as e:
            self.get_logger().error(f'Could not write summary.txt: {e}')
        self.get_logger().info(
            f'Run summary ({self.log_dir}/summary.txt):\n'
            + '\n'.join(self.summary_lines(max_processes=10)))
        for f in (self.system_file, self.proc_file, self.events_file):
            f.close()

    def destroy_node(self):
        if self.robot_node is not None:
            self.robot_node.destroy_node()
        return super().destroy_node()


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    rclpy.init()
    node = SystemMonitor()
    # ros2 launch sends SIGTERM if SIGINT was not enough: still write the summary
    signal.signal(signal.SIGTERM, _interrupt)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # A second Ctrl-C (ros2 launch forwards it) must not cut the summary short
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
