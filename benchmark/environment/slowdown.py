"""How much other programs on a machine slow down one container.

Linux counts, for every thread, the time it was ready to run but had no CPU. The
meter adds up that time for the container's threads, but only while the machine's
CPUs were busy and other programs used part of them; otherwise the container
waited for itself.

Two CPUs of these machines are the halves of one core. A program is slower while
another uses the other half, and no counter shows it, so the meter estimates it
from the number of busy CPUs. SHARING was measured on such machines:
GCC takes 1.4 times as long beside another GCC, and 1.2 times when half of its
cores are shared. The yardstick (lab.py) shows the whole effect on Vivado.
run.py uses it on this machine and container/job.py on the cloud machines.
"""
import os
import time
from pathlib import Path

SHARING = 1.4
# Share of CPUs in use, and CPUs used by other programs, from which waiting is attributed to others.
FULL, OTHERS = 0.9, 0.5


def cores():
    """The machine's number of physical cores."""
    folders = Path('/sys/devices/system/cpu').glob('cpu[0-9]*/topology/thread_siblings_list')
    return len({path.read_text() for path in folders}) or os.cpu_count() or 1


def slowed(seconds, used, waited, others, cpus, cores):
    """The clock time that a container lost to other programs in one interval.

    used and others are the CPUs that it and they had on average. When several of
    its threads are ready, it loses the share of their time that they waited.
    """
    if others < OTHERS or used <= 0:
        return 0.0
    waiting = min(seconds, waited / max(1.0, used + waited / seconds)) if used + others >= FULL * cpus else 0.0
    shared = max(0.0, min(used + others, cpus) - cores) - max(0.0, used - cores)  # cores that others share with it
    busy = min(1.0, used) * (seconds - waiting)
    return waiting + busy * min(1.0, max(0.0, shared) / max(1.0, used)) * (1 - 1 / SHARING)


class Meter:
    """Periodically samples Linux cgroup and schedstat counters to estimate slowdown from other work."""

    def __init__(self, cgroup):
        self.cgroup, self.cpus = Path(cgroup), os.cpu_count() or 1
        self.cores = cores()
        self.totals = {'seconds': 0.0, 'slowed_seconds': 0.0, 'others_cpu_seconds': 0.0}
        self.before = self.read()

    def read(self):
        fields = [int(field) for field in Path('/proc/stat').read_text().split('\n', 1)[0].split()[1:9]]
        machine = (sum(fields) - fields[3] - fields[4]) / os.sysconf('SC_CLK_TCK')  # without idle and waiting for a disk
        usage = dict(line.split() for line in (self.cgroup / 'cpu.stat').read_text().splitlines())
        waits = {}
        for pid in (self.cgroup / 'cgroup.procs').read_text().split():
            try:
                for thread in Path(f'/proc/{pid}/task').iterdir():
                    waits[thread.name] = int((thread / 'schedstat').read_text().split()[1]) / 1e9
            except (OSError, IndexError):
                continue  # it ended meanwhile
        return time.monotonic(), machine, int(usage['usage_usec']) / 1e6, waits

    def sample(self):
        """Add what happened since the last call. Threads that started since then count from their start."""
        (then, machine, own, old), self.before = self.before, self.read()
        now, machine_now, own_now, waits = self.before
        if (seconds := now - then) <= 0:
            return
        used = (own_now - own) / seconds
        others = max(0.0, (machine_now - machine) / seconds - used)
        waited = sum(max(0.0, value - old.get(thread, 0.0)) for thread, value in waits.items())
        self.totals['seconds'] += seconds
        self.totals['slowed_seconds'] += slowed(seconds, used, waited, others, self.cpus, self.cores)
        self.totals['others_cpu_seconds'] += others * seconds

    def result(self):
        return {key: round(value, 2) for key, value in self.totals.items()} | {'machine_cpus': self.cpus}
