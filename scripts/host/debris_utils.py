#!/usr/bin/env python3
"""
Shared utilities for dynamically spawning and cleaning up random debris/rock
obstacles in Gazebo Classic simulations.
"""

import math
import os
import random
import re
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
DEBRIS_SDF_PATH = os.path.join(
    WS_ROOT, "src", "disaster_recovery", "config", "debris_obstacle.sdf"
)
TUNNEL_WORLD = os.path.join(WS_ROOT, "src", "disaster_recovery", "worlds", "disaster_tunnel_world.world")

DEBRIS_RADIUS_M = 0.18  # debris_obstacle.sdf
# A rock appears at once. Inside a thing that is not fixed to the ground it throws that thing away: a pallet of the
# tunnel hit the robot, which flew off at 43 m/s (#160). The room is kept to where the world was saved: on six
# recorded drives the things lay up to 0.11 m from there when the link was cut.
LOOSE_ROOM_M = 0.20
# Half length and half width (m) of the things that lie loose in the worlds, by their name. A copy ends in _<number>
LOOSE_SIZES = (
    (r"euro_pallet(_\d+)?", 0.3975, 0.6),
    (r"grey_tote(_\d+)?", 0.339, 0.207),
    (r"cinder_block_2_\d+", 0.097, 0.199),     # another block than cinder_block_2, which is a copy of cinder_block
    (r"cinder_block(_\d+)?", 0.2175, 0.1016),
    (r"first_2015_trash_can(_\d+)?", 0.285, 0.32),
)
LooseThing = Tuple[float, float, float, float, float]  # x, y, yaw, half length, half width


def loose_things(world_file: str) -> List[LooseThing]:
    """Where the things lie that a rock could throw away. Not those that a plugin moves: they do not stay there."""
    world = ET.parse(world_file).getroot().find("world")
    if world is None:
        raise ValueError(f"{world_file} has no <world>")
    settled = {m.get("name"): m.findtext("pose") for m in world.findall("state/model")}
    things: List[LooseThing] = []
    for model in world.findall("model"):
        name = model.get("name") or ""
        if (model.findtext("static") or "").strip() in ("1", "true") or model.find(".//plugin") is not None:
            continue
        size = next(((a, b) for pattern, a, b in LOOSE_SIZES if re.fullmatch(pattern, name)), None)
        if size is None:
            raise ValueError(f"{world_file}: the size of {name} is not in LOOSE_SIZES")
        x, y, _z, roll, pitch, yaw = map(float, (settled.get(name) or model.findtext("pose") or "0 0 0 0 0 0").split())
        if max(abs(roll), abs(pitch)) > 0.1:  # it leans on another one: this square holds the two of the tunnel
            size = (math.hypot(*size),) * 2
        things.append((x, y, yaw, size[0], size[1]))
    return things


def room_beside(x: float, y: float, thing: LooseThing) -> float:
    """Free room (m) between a rock at (x, y) and the thing, below 0 where the rock would stand in it."""
    tx, ty, yaw, half_length, half_width = thing
    c, s = math.cos(yaw), math.sin(yaw)
    along, across = c * (x - tx) + s * (y - ty), -s * (x - tx) + c * (y - ty)
    return math.hypot(max(abs(along) - half_length, 0.0), max(abs(across) - half_width, 0.0)) - DEBRIS_RADIUS_M


def select_random_debris_positions(
    path_pts: Sequence[Sequence[float]],
    min_count: int = 3,
    max_count: int = 6,
    min_spacing: float = 1.2,
    end_margin: float = 1.2,
    jitter_std: float = 0.22,
    fallback_pose: Optional[Tuple[float, float, float]] = None,
    rng: Optional[random.Random] = None,
    things: Sequence[LooseThing] = (),
    more_draws: bool = True,
) -> List[Tuple[float, float]]:
    """
    Pick `N` (random in [min_count, max_count]) rock drop coordinates along a
    traversed path while avoiding the base camp, the robot's current pose and
    the loose `things` of the world. Without `things` the same seed gives the
    same rocks as before #160.
    """
    rand: Any = rng if rng is not None else random
    target_count = rand.randint(min_count, max_count)

    candidates: List[Tuple[float, float]] = []
    if len(path_pts) >= 2:
        start_x, start_y = float(path_pts[0][0]), float(path_pts[0][1])
        end_x, end_y = float(path_pts[-1][0]), float(path_pts[-1][1])
        for pt in path_pts:
            px, py = float(pt[0]), float(pt[1])
            if (
                math.hypot(px - start_x, py - start_y) >= end_margin
                and math.hypot(px - end_x, py - end_y) >= end_margin
            ):
                candidates.append((px, py))

    # Fallback if path is too short (e.g., manual '[O]' right after startup)
    if not candidates:
        rx, ry, ryaw = fallback_pose if fallback_pose is not None else (0.0, -4.0, 1.5708)
        for _ in range(target_count * 4):
            dist = rand.uniform(1.0, 4.5)
            ang = ryaw + rand.uniform(-0.85, 0.85)
            candidates.append((rx + dist * math.cos(ang), ry + dist * math.sin(ang)))

    shuffled = list(candidates)
    rand.shuffle(shuffled)

    selected: List[Tuple[float, float]] = []
    spacings = [min_spacing, min_spacing * 0.55, 0.35]
    if things and more_draws:
        # beside loose things many places are refused: draw nine times more before too few rocks are handed out.
        # These rocks do not lie in one another; 1 mm is for the rounding
        spacings += [2 * DEBRIS_RADIUS_M + 0.001] * 9
    for spacing in spacings:
        for cx, cy in shuffled:
            if len(selected) >= target_count:
                break
            jx = cx + rand.uniform(-jitter_std, jitter_std)
            jy = cy + rand.uniform(-jitter_std, jitter_std)
            if any(room_beside(round(jx, 3), round(jy, 3), thing) < LOOSE_ROOM_M for thing in things):
                continue
            if all(math.hypot(jx - sx, jy - sy) >= spacing for sx, sy in selected):
                selected.append((round(jx, 3), round(jy, 3)))
        if len(selected) >= min_count:
            break

    return selected[:target_count]


def draw_rocks_apart(
    path_pts: Sequence[Sequence[float]],
    min_count: int,
    max_count: int,
    spacing: float,
    jitter_std: float,
    rng: random.Random,
    seed: int,
    keepouts: Sequence[Tuple[float, float, float]] = (),
    things: Sequence[LooseThing] = (),
    tick_fn: Optional[Callable[[], None]] = None,
) -> List[Tuple[float, float]]:
    """
    The rocks of one trial of the benchmark: never closer than `spacing`, none inside a keepout (x, y, radius).
    `tick_fn` runs between the further tries: all 40 can take longer than the robot waits for a heartbeat.
    """
    best: List[Tuple[float, float]] = []
    kept: List[Tuple[float, float]] = []
    # Keep the original four tries with the clearance check so trials that met the minimum keep their rocks.
    for attempt in range(40 if things else 4):
        if attempt % 4 == 0:
            kept = []
        if attempt >= 4 and tick_fn is not None:
            tick_fn()
        for x, y in select_random_debris_positions(
                path_pts, min_count, max_count, spacing, jitter_std=jitter_std,
                rng=random.Random(seed + 7919 * attempt) if attempt > 0 else rng, things=things,
                more_draws=attempt >= 4):
            if any(math.hypot(x - kx, y - ky) < radius for kx, ky, radius in keepouts):
                continue
            if all(math.hypot(x - qx, y - qy) >= spacing for qx, qy in kept):
                kept.append((x, y))
        if len(kept) > len(best):
            best = list(kept)
        if len(kept) >= min_count:
            break
    return best[:max_count]


def rocks_of_trial(
    cfg: Any,
    spec: Dict[str, Any],
    path_pts: Sequence[Sequence[float]],
    rng: random.Random,
    draw_anew: bool,
    tick_fn: Optional[Callable[[], None]] = None,
) -> List[Tuple[float, float]]:
    """The rocks for one strategy of the benchmark. The first one of a pair draws them, the other gets the same."""
    if draw_anew or spec["debris_positions"] is None:
        spec["debris_positions"] = [[x, y] for x, y in draw_rocks_apart(
            path_pts, cfg.debris_min, cfg.debris_max, cfg.min_spacing, 0.14 if cfg.use_guided_outbound else 0.22,
            rng, spec["seed"], cfg.doorway_keepouts, loose_things(cfg.world_file), tick_fn)]
    return [(x, y) for x, y in spec["debris_positions"]]


def few_rocks_warning(count: int, min_count: int) -> str:
    """Report the shortfall even when the layout was replayed or the draw was skipped."""
    if count >= min_count:
        return ""
    return f"⚠ 잔해 최소 {min_count}개 중 이번 배치는 {count}개입니다. 이대로 진행합니다."


def _kill_proc_group(proc: subprocess.Popen) -> None:
    """Terminate a spawned subprocess together with its entire process group."""
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGKILL)
    except Exception:
        try:
            proc.kill()
        except Exception:
            pass


def spawn_random_debris_cluster(
    positions: Sequence[Tuple[float, float]],
    prefix: str = "disaster_debris",
    z: float = 0.225,
    wait: bool = True,
    sdf_path: str = DEBRIS_SDF_PATH,
    tick_fn: Optional[Callable[[], None]] = None,
) -> List[str]:
    """Spawn multiple rock/debris entities in Gazebo in parallel."""
    procs = []
    names: List[str] = []
    env = os.environ.copy()
    env.setdefault("ROS_LOCALHOST_ONLY", "1")
    for idx, (x, y) in enumerate(positions, start=1):
        name = f"{prefix}_{idx}"
        names.append(name)
        cmd = (
            "source /opt/ros/humble/setup.bash && "
            f"timeout -k 1 8 ros2 run gazebo_ros spawn_entity.py -entity {name} "
            f"-file {sdf_path} -x {x:.3f} -y {y:.3f} -z {z:.3f} -timeout 6.0"
        )
        p = subprocess.Popen(
            ["bash", "-c", cmd],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid,
        )
        procs.append(p)

    if wait:
        if tick_fn is not None:
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline and any(p.poll() is None for p in procs):
                tick_fn()
                time.sleep(0.02)
            for p in procs:
                if p.poll() is None:
                    _kill_proc_group(p)
                    p.wait()
        else:
            for p in procs:
                try:
                    p.wait(timeout=10.0)
                except subprocess.TimeoutExpired:
                    _kill_proc_group(p)
                    p.wait()

    return names


def delete_debris_entities(
    entity_names: Optional[Sequence[str]] = None,
    prefix: str = "disaster_debris",
    max_count: int = 8,
    wait: bool = True,
) -> None:
    """Delete spawned rock/debris entities from Gazebo."""
    if entity_names is not None:
        targets = list(entity_names)
    else:
        targets = ["disaster_debris"] + [f"{prefix}_{i}" for i in range(1, max_count + 1)]

    env = os.environ.copy()
    env.setdefault("ROS_LOCALHOST_ONLY", "1")
    batch_size = 3 if wait else len(targets)
    for idx in range(0, len(targets), max(1, batch_size)):
        procs = []
        for name in targets[idx : idx + max(1, batch_size)]:
            cmd = (
                "source /opt/ros/humble/setup.bash && "
                f"timeout -k 1 3 ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity \"{{name: '{name}'}}\""
            )
            p = subprocess.Popen(
                ["bash", "-c", cmd],
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                preexec_fn=os.setsid,
            )
            procs.append(p)

        if wait:
            for p in procs:
                try:
                    p.wait(timeout=4.0)
                except subprocess.TimeoutExpired:
                    _kill_proc_group(p)
                    p.wait()
