"""Machine load during a run, for the run record: a number measured in a game that shares the machine with compile jobs is
not comparable with one measured on a quiet machine (frame budget lines such as "feedP95us=371.5 budget=250").

LoadSampler runs in a background thread from start() to stop(): total CPU load every `period` s and, every `proc_every`
samples, the compiler / build processes that are running (names in COMPILER_NAMES). Method: psutil when it can be imported, else
the Windows system times (GetSystemTimes, independent of the display language) for the CPU load, with `typeperf` (English counter
names only) where those are not available, and `tasklist` for the processes. Report only: HIGH_CPU_PERCENT is the mean load above which the
record carries a warning, it is printed with the result and never changes a verdict.
"""
from __future__ import annotations

import os
import subprocess
import threading
import time

COMPILER_NAMES = ('cl.exe', 'clang-cl.exe', 'clang.exe', 'clang++.exe', 'link.exe', 'lld-link.exe', 'ninja.exe', 'msbuild.exe',
                  'cc1plus.exe', 'c1xx.exe', 'rustc.exe', 'cmake.exe', 'ld.exe')
HIGH_CPU_PERCENT = 60.0          # mean total CPU load over the scenario phase above which the run record warns
PERIOD_S = 2.0
PROC_EVERY = 5                   # process list every 5th sample (10 s)


def _have_psutil():
    try:
        import psutil  # noqa: F401
        return True
    except Exception:  # noqa: BLE001
        return False


def system_times() -> tuple[int, int, int] | None:
    """(idle, kernel, user) processor time of the whole machine since start-up from GetSystemTimes (100 ns units, summed over
    the processors; kernel includes idle). None where the call is not available or fails."""
    try:
        import ctypes
        from ctypes import wintypes
        idle, kernel, user = wintypes.FILETIME(), wintypes.FILETIME(), wintypes.FILETIME()
        if not ctypes.windll.kernel32.GetSystemTimes(ctypes.byref(idle), ctypes.byref(kernel), ctypes.byref(user)):
            return None
        return tuple((t.dwHighDateTime << 32) | t.dwLowDateTime for t in (idle, kernel, user))
    except Exception:  # noqa: BLE001
        return None


def busy_percent(before, after) -> float | None:
    """Total CPU load between two system_times() readings; None when either is missing or no time has passed."""
    if before is None or after is None:
        return None
    idle, kernel, user = (b - a for a, b in zip(before, after))
    total = kernel + user
    if total <= 0:
        return None
    return max(0.0, min(100.0, 100.0 * (total - idle) / total))


class SystemCpu:
    """CPU load since the previous call (the first reading is taken when the object is made)."""

    def __init__(self, reader=system_times):
        self.reader = reader
        self.last = reader()

    @property
    def available(self) -> bool:
        return self.last is not None

    def __call__(self) -> float | None:
        now = self.reader()
        pct = busy_percent(self.last, now)
        if pct is not None or self.last is None:       # no time passed yet: keep the older reading for a longer interval
            self.last = now
        return pct


def cpu_percent_system(sample_s: float = 0.5, reader=system_times) -> float | None:
    """Total CPU load over the next `sample_s` seconds from the system times."""
    cpu = SystemCpu(reader)
    if not cpu.available:
        return None
    time.sleep(sample_s)
    return cpu()


def cpu_percent_typeperf(runner=subprocess.run) -> float | None:
    """Total CPU load through `typeperf` (one sample): the last fallback. The counter name is the English one, so this gives
    nothing on a Windows with another display language."""
    try:
        out = runner(['typeperf', r'\Processor(_Total)\% Processor Time', '-sc', '1'], capture_output=True, text=True, timeout=15)
        for line in (out.stdout or '').splitlines():
            parts = [p.strip().strip('"') for p in line.split('","')]
            if len(parts) >= 2:
                try:
                    return float(parts[-1].strip('"'))
                except ValueError:
                    continue
    except Exception:  # noqa: BLE001
        pass
    return None


def compilers_tasklist(runner=subprocess.run) -> list[str] | None:
    """Compiler / build processes that are running; None when the process list could not be read."""
    try:
        out = runner(['tasklist', '/FO', 'CSV', '/NH'], capture_output=True, text=True, errors='replace', timeout=20)
    except Exception:  # noqa: BLE001
        return None
    if getattr(out, 'returncode', 0) != 0:
        return None
    names = []
    for line in (out.stdout or '').splitlines():
        n = line.split('","')[0].strip('"').lower()
        if n in COMPILER_NAMES:
            names.append(n)
    return names


class LoadSampler:
    def __init__(self, period: float = PERIOD_S, proc_every: int = PROC_EVERY, high_cpu: float = HIGH_CPU_PERCENT,
                 use_psutil: bool | None = None, cpu_probe=None, proc_probe=None):
        """cpu_probe() -> percent | None and proc_probe() -> [process names] replace the real probes (tests)."""
        self.period = period
        self.proc_every = max(1, proc_every)
        self.high_cpu = high_cpu
        self.use_psutil = _have_psutil() if use_psutil is None else use_psutil
        self.cpu_probe = cpu_probe
        self.proc_probe = proc_probe
        self.cpu: list[float] = []
        self.compilers_max = 0
        self.compiler_names: set[str] = set()
        self.cores = None
        self.process_lists_failed = 0
        self._system: SystemCpu | None = None
        if not cpu_probe and not self.use_psutil:
            self._system = SystemCpu()
            self.cores = os.cpu_count()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.t0 = self.t1 = None

    # ---- probes
    def _cpu(self) -> float | None:
        if self.cpu_probe:
            return self.cpu_probe()
        if self.use_psutil:
            import psutil
            return float(psutil.cpu_percent(interval=None))
        if self._system is not None and self._system.available:
            return self._system()
        return cpu_percent_typeperf()

    def _procs(self) -> list[str] | None:
        if self.proc_probe:
            return list(self.proc_probe())
        if self.use_psutil:
            import psutil
            return [p.info['name'].lower() for p in psutil.process_iter(['name']) if p.info.get('name')
                    and p.info['name'].lower() in COMPILER_NAMES]
        return compilers_tasklist()

    def sample(self, n: int) -> None:
        v = self._cpu()
        if v is not None:
            self.cpu.append(v)
        if n % self.proc_every == 0:
            names = self._procs()
            if names is None:
                self.process_lists_failed += 1
                return
            self.compilers_max = max(self.compilers_max, len(names))
            self.compiler_names.update(names)

    # ---- thread
    def start(self) -> 'LoadSampler':
        if self.use_psutil and not self.cpu_probe:
            import psutil
            psutil.cpu_percent(interval=None)     # primes the counter
            self.cores = psutil.cpu_count()
        if self._system is not None:
            self._system = SystemCpu(self._system.reader)    # the first interval starts now
        self.t0 = time.time()
        self._stop.clear()

        def loop():
            n = 0
            while not self._stop.wait(self.period):      # the first reading comes after one period (psutil needs an interval)
                try:
                    self.sample(n)
                except Exception:  # noqa: BLE001 - a probe problem never touches the run
                    pass
                n += 1
        self._thread = threading.Thread(target=loop, name='load-sampler', daemon=True)
        self._thread.start()
        return self

    def stop(self) -> dict:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=5.0)
        self.t1 = time.time()
        return self.result()

    def result(self) -> dict:
        cpu = sorted(self.cpu)
        mean = sum(cpu) / len(cpu) if cpu else None
        if self.cpu_probe:
            method = 'probe'
        elif self.use_psutil:
            method = 'psutil'
        else:
            method = ('GetSystemTimes' if self._system is not None and self._system.available else 'typeperf') + '/tasklist'
        res = {'method': method,
               'samples': len(cpu), 'cpu_mean_pct': None if mean is None else round(mean, 1),
               'cpu_p95_pct': None if not cpu else round(cpu[min(len(cpu) - 1, int(0.95 * len(cpu)))], 1),
               'cpu_max_pct': None if not cpu else round(cpu[-1], 1), 'cores': self.cores,
               'compiler_processes_max': self.compilers_max, 'compiler_names': sorted(self.compiler_names),
               'process_lists_failed': self.process_lists_failed,
               'high_cpu_threshold_pct': self.high_cpu,
               'seconds': None if self.t0 is None or self.t1 is None else round(self.t1 - self.t0, 1)}
        res['high'] = bool((mean is not None and mean >= self.high_cpu) or self.compilers_max > 0)
        return res


# --idle-others: build, test and tool processes that do not belong to the run
OTHER_WORK_NAMES = COMPILER_NAMES + ('ctest.exe', 'lib.exe', 'mspdbsrv.exe', 'python.exe', 'pythonw.exe', 'blender.exe', 'ffmpeg.exe')
OTHER_WORK_PREFIXES = ('utpp_',)     # the project's test executables
OWN_TOOLS_DIR = os.path.dirname(os.path.abspath(__file__)).lower()   # Python scripts of this folder are the run's own helpers


def process_tree(ps, roots) -> set:
    """Process ids of `roots` and of all their descendants (ps = the psutil module or a stand-in). A root that ended is skipped."""
    out = set()
    for r in roots:
        try:
            p = ps.Process(r)
            out.add(p.pid)
            out.update(c.pid for c in p.children(recursive=True))
        except Exception:  # noqa: BLE001
            continue
    return out


def idle_others(ps, own: set) -> int:
    """Sets build, test and tool processes outside the run's own process tree to idle priority, so they take no processor time
    from the game under test (Windows priority class; a process that ended or cannot be changed is skipped). -> number changed."""
    idle = getattr(ps, 'IDLE_PRIORITY_CLASS', None)
    if idle is None:
        return 0
    n = 0
    for p in ps.process_iter(['pid', 'name']):
        try:
            name = (p.info.get('name') or '').lower()
            if p.info['pid'] in own or not (name in OTHER_WORK_NAMES or name.startswith(OTHER_WORK_PREFIXES)):
                continue
            # a helper of the test tools that outlived its parent (the pad daemon stays up between runs) is never touched
            if name.startswith('python') and OWN_TOOLS_DIR in ' '.join(p.cmdline()).lower().replace('/', '\\'):
                continue
            if p.nice() != idle:
                p.nice(idle)
                n += 1
        except Exception:  # noqa: BLE001
            continue
    return n


class OthersIdler:
    """--idle-others: from start() to stop(), every `period` s, the build / test / tool processes outside the run's process tree
    are set to idle priority. own_roots() -> process ids whose trees belong to the run (the runner, the game). The priority is not
    restored: such processes are short-lived, and a parent at idle priority hands it to the children it starts."""

    def __init__(self, own_roots, period: float = PERIOD_S, ps=None):
        self.own_roots = own_roots
        self.period = period
        if ps is None and _have_psutil():
            import psutil
            ps = psutil
        self.ps = ps
        self.changed = 0
        self.ticks = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def tick(self) -> int:
        if self.ps is None:
            return 0
        n = idle_others(self.ps, process_tree(self.ps, list(self.own_roots())))
        self.changed += n
        self.ticks += 1
        return n

    def start(self) -> 'OthersIdler':
        self._stop.clear()

        def loop():
            while True:
                try:
                    self.tick()
                except Exception:  # noqa: BLE001 - never touches the run
                    pass
                if self._stop.wait(self.period):
                    return
        self._thread = threading.Thread(target=loop, name='others-idler', daemon=True)
        self._thread.start()
        return self

    def stop(self) -> dict:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=5.0)
        return {'available': self.ps is not None, 'ticks': self.ticks, 'processes_set_idle': self.changed}


def format_load(res: dict) -> str:
    if not res or not res.get('samples'):
        return 'machine load: no samples (the load of this run is unknown: do not read its timing numbers as from a quiet machine)'
    s = (f'machine load over the scenarios: CPU mean {res["cpu_mean_pct"]} % (p95 {res["cpu_p95_pct"]}, max {res["cpu_max_pct"]}; '
         f'{res["samples"]} samples, {res["method"]}), compiler processes seen: max {res["compiler_processes_max"]}'
         + (f' ({", ".join(res["compiler_names"])})' if res['compiler_names'] else ''))
    if res.get('process_lists_failed'):
        s += f', {res["process_lists_failed"]} process lists could not be read'
    if res.get('high'):
        s += (f' - WARNING: busy machine (CPU mean >= {res["high_cpu_threshold_pct"]:.0f} % or a compiler running): '
              'frame budget and timing numbers of this run are not comparable with a quiet machine')
    return s
