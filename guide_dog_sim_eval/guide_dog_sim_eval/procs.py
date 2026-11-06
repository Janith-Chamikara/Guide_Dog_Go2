"""Child processes of a simulated run, each in its own process group."""

import os
import signal
import subprocess
import time


class Procs:
    def __init__(self, env, log_dir):
        self.env = env
        self.log_dir = log_dir
        self.procs = {}

    def start(self, name, cmd, cwd=None):
        log = open(os.path.join(self.log_dir, f'{name}.log'), 'w')
        self.procs[name] = subprocess.Popen(cmd, env=self.env, cwd=cwd, stdout=log, stderr=subprocess.STDOUT,
                                            start_new_session=True)
        return self.procs[name]

    def stop(self):
        alive = {n: p for n, p in self.procs.items() if p.poll() is None}
        for sig, wait in ((signal.SIGINT, 6.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
            for p in alive.values():
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    pass
            end = time.monotonic() + wait
            while time.monotonic() < end and any(p.poll() is None for p in alive.values()):
                time.sleep(0.1)
            alive = {n: p for n, p in alive.items() if p.poll() is None}
            if not alive:
                break
