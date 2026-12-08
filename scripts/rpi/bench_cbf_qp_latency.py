#!/usr/bin/env python3
"""Per-call latency of the 2-Circle Soft CBF-QP shield (DiscreteSoftCBFShield.filter) on fixed scenes.

What is timed: ``CBFResult.solve_time_ms``, the shield's own ``time.perf_counter()`` span from the start of
``filter()`` to the end of ``_filter_solve`` (input checks, scan -> constraint rows, PDAS QP). It is the same
quantity the controller averages into ``cbf_mean`` / ``cbf_max`` (e.g. the Phase 4 100-trial ``0.424 ms`` measured
on the i9-10900X simulation host). The wall time of the whole call is recorded next to it.

This is a microbenchmark on fixed inputs, run unchanged on the RPi 4 and on the host so the two machines can be
compared call for call. It is not the in-loop distribution of a Gazebo or field run.

Scenes (the shield uses its constructor defaults; voxel 0.10 m and 16 LiDAR points equal recovery_params.yaml and
recovery_params_real.yaml):
  stress_corridor  the inputs of test_cbf_safety_shield.py::test_qp_latency_under_025ms: 0.22 m corridor walls,
                   two close front rays, 2 confirmed dynamic tracks, 1 Ch1 obstacle, 1 Ch2 zone. Keep in sync.
  open_field       360 rays at 3.5 m, nothing else (lower bound).

The shield imports only numpy, so no ROS is needed. Run from the workspace root::

    python3 scripts/rpi/bench_cbf_qp_latency.py --pkg-root src/disaster_recovery \\
        --iterations 1000 --warmup 50 --code-commit "$(git rev-parse --short HEAD)" --out /tmp/cbf_bench.json
"""
import argparse
import datetime
import hashlib
import json
import math
import os
import platform
import shutil
import subprocess
import sys
import time
from typing import Any, Callable, Dict, Final, List, Optional, Tuple

import numpy as np

CONTROL_PERIOD_MS = 100.0  # 10 Hz CBF inner loop (cbf_inner_loop_hz: 10.0 in both recovery_params*.yaml)
PERCENTILE_METHOD: Final = 'linear'


def _read_text(path: str) -> Optional[str]:
    """Environment metadata only: a missing sysfs/procfs file is recorded as None."""
    if not os.path.isfile(path):
        return None
    with open(path, 'rb') as fh:
        return fh.read().decode('utf-8', 'replace').replace('\x00', '').strip()


def _vcgencmd(arg: str) -> Optional[str]:
    """RPi firmware reading (temperature, throttle flags); None on machines without vcgencmd."""
    if shutil.which('vcgencmd') is None:
        return None
    out = subprocess.run(['vcgencmd', arg], capture_output=True, text=True, check=True)
    return out.stdout.strip()


def _cpu_model() -> str:
    model = _read_text('/proc/device-tree/model')
    if model:
        return model
    cpuinfo = _read_text('/proc/cpuinfo') or ''
    for line in cpuinfo.splitlines():
        if line.lower().startswith('model name'):
            return line.split(':', 1)[1].strip()
    raise RuntimeError('cannot identify the CPU model from /proc/device-tree/model or /proc/cpuinfo')


def _machine_state() -> Dict[str, Any]:
    cpufreq = '/sys/devices/system/cpu/cpu0/cpufreq'
    return {
        'loadavg_1_5_15': list(os.getloadavg()),
        'cpu0_governor': _read_text(os.path.join(cpufreq, 'scaling_governor')),
        'cpu0_cur_freq_khz': _read_text(os.path.join(cpufreq, 'scaling_cur_freq')),
        'cpu0_max_freq_khz': _read_text(os.path.join(cpufreq, 'scaling_max_freq')),
        'vcgencmd_measure_temp': _vcgencmd('measure_temp'),
        'vcgencmd_get_throttled': _vcgencmd('get_throttled'),
    }


def _file_sha256(path: str) -> str:
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def _scene_stress_corridor(tracked_obstacle: Callable[..., Any]) -> Dict[str, Any]:
    """Inputs of test_cbf_safety_shield.py::test_qp_latency_under_025ms (keep in sync)."""
    scan = np.full(360, 0.65, dtype=np.float64)
    for deg in range(360):
        s = math.sin(math.radians(deg))
        scan[deg] = min(3.5, 0.22 / max(abs(s), 1e-4))
    scan[10] = 0.22
    scan[350] = 0.24
    dyns = [
        tracked_obstacle(
            track_id=1, x=0.55, y=0.12, vx=-0.32, vy=-0.10, radius=0.20,
            P_4x4=np.diag([0.002, 0.002, 0.02, 0.02]),
            last_update_stamp=1.0, age=6, hits=6, is_confirmed=True,
        ),
        tracked_obstacle(
            track_id=2, x=0.85, y=-0.20, vx=-0.25, vy=0.15, radius=0.18,
            P_4x4=np.diag([0.002, 0.002, 0.02, 0.02]),
            last_update_stamp=1.0, age=6, hits=6, is_confirmed=True,
        ),
    ]
    return {
        'v_nom': 0.20, 'w_nom': 0.10, 'rx': 0.0, 'ry': 0.0, 'rth': 0.0,
        'scan_ranges': scan, 'dynamic_obstacles': dyns,
        'ch1_obstacles': [(0.70, 0.25, 0.18)], 'ch2_hazards': [(0.90, -0.35, 0.45)],
    }


def _scene_open_field(tracked_obstacle: Callable[..., Any]) -> Dict[str, Any]:
    del tracked_obstacle  # no dynamic obstacles in this scene
    return {
        'v_nom': 0.20, 'w_nom': 0.10, 'rx': 0.0, 'ry': 0.0, 'rth': 0.0,
        'scan_ranges': np.full(360, 3.5, dtype=np.float64), 'dynamic_obstacles': [],
        'ch1_obstacles': [], 'ch2_hazards': [],
    }


SCENES: Dict[str, Callable[[Callable[..., Any]], Dict[str, Any]]] = {
    'stress_corridor': _scene_stress_corridor,
    'open_field': _scene_open_field,
}


def _stats_ms(samples_ms: np.ndarray) -> Dict[str, float]:
    assert samples_ms.ndim == 1 and samples_ms.size > 0
    assert bool(np.all(np.isfinite(samples_ms))) and bool(np.all(samples_ms > 0.0))
    p50, p95, p99 = np.percentile(samples_ms, [50.0, 95.0, 99.0], method=PERCENTILE_METHOD)
    mean = float(samples_ms.mean())
    return {
        'mean_ms': round(mean, 4),
        'p50_ms': round(float(p50), 4),
        'p95_ms': round(float(p95), 4),
        'p99_ms': round(float(p99), 4),
        'max_ms': round(float(samples_ms.max()), 4),
        'min_ms': round(float(samples_ms.min()), 4),
        'budget_10hz_pct_mean': round(100.0 * mean / CONTROL_PERIOD_MS, 4),
    }


def run_scene(shield_cls: Any, tracked_obstacle: Callable[..., Any], scene: str,
              iterations: int, warmup: int) -> Dict[str, Any]:
    kwargs = SCENES[scene](tracked_obstacle)
    shield = shield_cls()
    for _ in range(warmup):
        shield.filter(**kwargs, update_stats=False)
    solve_ms = np.empty(iterations, dtype=np.float64)
    wall_ms = np.empty(iterations, dtype=np.float64)
    outputs: List[Tuple[float, float]] = []
    res = None
    for i in range(iterations):
        t0 = time.perf_counter()
        res = shield.filter(**kwargs, update_stats=False)
        wall_ms[i] = (time.perf_counter() - t0) * 1000.0
        solve_ms[i] = float(res.solve_time_ms)
        if res.nonfinite_input or not (math.isfinite(res.v) and math.isfinite(res.w)):
            raise RuntimeError(f'{scene}: shield returned a fail-safe/non-finite result at call {i}: {res}')
        outputs.append((float(res.v), float(res.w)))
    assert res is not None
    distinct = sorted(set(outputs))
    return {
        'iterations': iterations,
        'warmup': warmup,
        'solve_time_ms': _stats_ms(solve_ms),
        'wall_call_ms': _stats_ms(wall_ms),
        'output_v_w_last': [outputs[-1][0], outputs[-1][1]],
        'distinct_outputs': len(distinct),
        'intervened_last': bool(res.intervened),
        'max_slack_last': float(res.max_slack),
    }


def main(argv: Optional[List[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--pkg-root', required=True,
                   help='folder holding the disaster_recovery package (src/disaster_recovery)')
    p.add_argument('--iterations', type=int, required=True)
    p.add_argument('--warmup', type=int, required=True)
    p.add_argument('--code-commit', required=True, help='git commit of the benchmarked shield code (recorded only)')
    p.add_argument('--out', required=True, help='JSON output path')
    args = p.parse_args(argv)
    if args.iterations <= 0 or args.warmup < 0:
        raise SystemExit('--iterations must be > 0 and --warmup >= 0')

    sys.path.insert(0, os.path.abspath(args.pkg_root))
    from disaster_recovery import cbf_safety_shield
    from disaster_recovery.dynamic_tracker import TrackedObstacle

    shield_file = os.path.abspath(cbf_safety_shield.__file__)
    if not shield_file.startswith(os.path.abspath(args.pkg_root) + os.sep):
        raise SystemExit(f'imported {shield_file}, not the shield under --pkg-root {args.pkg_root}')

    state_before = _machine_state()
    results = {
        scene: run_scene(cbf_safety_shield.DiscreteSoftCBFShield, TrackedObstacle, scene,
                         args.iterations, args.warmup)
        for scene in SCENES
    }
    state_after = _machine_state()

    report = {
        'timestamp_utc': datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ'),
        'hardware_model': _cpu_model(),
        'arch': platform.machine(),
        'python_version': platform.python_version(),
        'numpy_version': np.__version__,
        'cpu_affinity': sorted(os.sched_getaffinity(0)),
        'thread_env': {k: os.environ.get(k) for k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS')},
        'code_commit': args.code_commit,
        'shield_file_sha256': _file_sha256(shield_file),
        'measured_quantity': 'CBFResult.solve_time_ms (same span as the controller cbf_mean/cbf_max)',
        'percentile_method': PERCENTILE_METHOD,
        'control_period_ms': CONTROL_PERIOD_MS,
        'machine_state_before': state_before,
        'machine_state_after': state_after,
        'results': results,
    }
    out_dir = os.path.dirname(os.path.abspath(args.out))
    os.makedirs(out_dir, exist_ok=True)
    with open(args.out, 'w') as fh:
        json.dump(report, fh, indent=2)
        fh.write('\n')
    print(json.dumps({s: r['solve_time_ms'] for s, r in results.items()}, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
