"""The rocks that fall when the link is lost must not appear in a pallet: it was thrown at the robot (#160)."""

import importlib.util
import itertools
import json
import math
import os
import random
import re
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable, Dict, List, Optional, Tuple
from unittest.mock import MagicMock, Mock, call

import pytest

REPO = Path(__file__).resolve().parents[3]
HOST = REPO / "scripts" / "host"
sys.path.insert(0, str(HOST))
import debris_utils as d  # noqa: E402

WORLDS = sorted((REPO / "src" / "disaster_recovery" / "worlds").glob("*.world"))
# past both pallets on the left, the bricks and the third pallet on the right, as a drive through the tunnel goes
WAY = [(-0.5 - 0.7 * min(1.0, k / 40), -3.0 + 0.1 * k) for k in range(130)] + [
    (-1.2 + 0.1 * k, 10.0 - 0.055 * k) for k in range(60)]

# from the code before #160
GOLDEN = [(4.537, -0.111), (8.615, -0.022), (7.422, 0.169), (1.64, 0.16), (12.338, 0.169)]


def rock_stands_in(x: float, y: float, thing: d.LooseThing, radius: float = 0.18) -> bool:
    """Not with the code under test: does a point of the rock, taken every 1.5 to 3 cm, lie on the thing?"""
    tx, ty, yaw, a, b = thing
    if math.hypot(x - tx, y - ty) > math.hypot(a, b) + radius:
        return False
    for ring in range(13):
        r = radius * ring / 12
        for k in range(72):
            px, py = x + r * math.cos(k * math.pi / 36) - tx, y + r * math.sin(k * math.pi / 36) - ty
            if abs(px * math.cos(yaw) + py * math.sin(yaw)) <= a and abs(py * math.cos(yaw) - px * math.sin(yaw)) <= b:
                return True
    return False


def size_of(name: str) -> Optional[Tuple[float, float]]:
    return next(((a, b) for pattern, a, b in d.LOOSE_SIZES if re.fullmatch(pattern, name)), None)


def test_the_room_beside_a_turned_thing() -> None:
    """Against the nearest of many points of the thing."""
    rng = random.Random(1)
    for _ in range(40):
        yaw, a, b = rng.uniform(-3.1, 3.1), rng.uniform(0.1, 0.7), rng.uniform(0.1, 0.7)
        x, y = rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5)
        points = [(u * a / 40, v * b / 40) for u in range(-40, 41) for v in range(-40, 41)]
        c, s = math.cos(yaw), math.sin(yaw)
        near = min(math.hypot(3 + u * c - v * s - x, u * s + v * c - 2 - y) for u, v in points)
        assert d.room_beside(x, y, (3.0, -2.0, yaw, a, b)) == pytest.approx(near - 0.18, abs=0.02)


def test_the_long_side_of_a_pallet() -> None:
    """meshes/pallet.dae, 1/10 of its size: x from -7.95 to 0 and y from 0 to 12, moved by 3.975 and -6."""
    assert size_of("euro_pallet") == size_of("euro_pallet_1") == (0.3975, 0.6)


def rocks(seed: int, things: List[d.LooseThing]) -> List[Tuple[float, float]]:
    return d.select_random_debris_positions(WAY, 5, 8, min_spacing=0.8, rng=random.Random(seed), things=things)


def test_no_rock_appears_in_a_loose_thing_of_the_tunnel() -> None:
    things = d.loose_things(d.TUNNEL_WORLD)
    before = sum(any(rock_stands_in(x, y, t) for x, y in rocks(s, []) for t in things) for s in range(120))
    after = [rocks(s, things) for s in range(120)]
    assert before > 30                                          # the way leads past them: without the rule it happens
    assert not any(rock_stands_in(x, y, t) for r in after for x, y in r for t in things)
    assert min(d.room_beside(x, y, t) for r in after for x, y in r for t in things) >= 0.20
    assert not any(rock_stands_in(x, y, t, 0.18 + 0.195) for r in after[:40] for x, y in r for t in things)
    assert all(5 <= len(r) <= 8 for r in after)


def test_the_same_seed_gives_the_same_rocks_where_nothing_lies_loose() -> None:
    way = [(0.1 * k, 0.0) for k in range(150)]
    assert d.select_random_debris_positions(way, 3, 6, rng=random.Random(7)) == GOLDEN
    far = [(100.0, 100.0, 0.3, 0.4, 0.6)]
    assert d.select_random_debris_positions(way, 3, 6, rng=random.Random(7), things=far) == GOLDEN
    assert d.draw_rocks_apart(way, 3, 6, 1.2, 0.22, random.Random(7), 7) == GOLDEN
    assert d.draw_rocks_apart(way, 3, 6, 1.2, 0.22, random.Random(7), 7, [(8.0, 0.0, 1.0)]) == [
        rock for rock in GOLDEN if not 7.0 < rock[0] < 9.0]


@pytest.mark.parametrize("seed, expected, following", [
    (39, [(-1.272, 3.264), (-1.864, 6.06), (-0.746, 6.153)], 0.045490583),
    (8, [(-1.841, 6.148), (-1.425, 3.227), (-0.754, 6.15)], 0.107728918),
    (0, [(-1.094, 3.138), (-1.459, 6.121)], 0.640423402),
])
def test_the_benchmark_keeps_the_order_before_and_after_retries(
        seed: int, expected: List[Tuple[float, float]], following: float) -> None:
    way = [(-1.30, 1.60), (-1.30, 3.20), (-1.65, 6.28), (-1.30, 6.28), (-0.95, 6.28), (0.50, 6.28)]
    things = d.loose_things(d.TUNNEL_WORLD)
    rng = random.Random(seed)
    assert d.draw_rocks_apart(way, 3, 6, 1.05, 0.22, rng, seed, (), things) == expected
    assert rng.random() == pytest.approx(following, abs=1e-9)


# from the benchmark before #160: seed, rocks after 1, 2, 4 and 4 tries, the next random number of the trial
SHORT_WAY = [(12, [(1.329, -0.127), (2.534, -0.132), (3.571, 0.207)], 0.204405254),
             (0, [(1.436, -0.081), (2.662, -0.13), (3.708, -0.002)], 0.727155229),
             (10, [(2.081, 0.082), (3.818, 0.212), (1.014, 0.13)], 0.520109694),
             (1, [(3.29, 0.066), (1.323, -0.068)], 0.86807809)]


@pytest.mark.parametrize("seed, expected, following", SHORT_WAY)
def test_a_short_way_without_loose_things_gets_the_same_rocks_as_before(
        seed: int, expected: List[Tuple[float, float]], following: float) -> None:
    rng = random.Random(seed)
    assert d.draw_rocks_apart([(0.1 * k, 0.0) for k in range(51)], 3, 6, 1.05, 0.22, rng, seed) == expected
    assert rng.random() == pytest.approx(following, abs=1e-9)


def test_never_more_rocks_than_the_maximum() -> None:
    way = [(0.1 * k, 0.0) for k in range(121)]
    assert len(d.draw_rocks_apart(way, 3, 3, 1.05, 0.22, random.Random(3), 3, [(5.0, 0.0, 0.8)])) == 3


def test_more_draws_do_not_put_a_rock_into_another() -> None:
    """On this straight path seed 472 needs the extra millimetre to stay clear after rounding."""
    way = [(-1.3, 7.0 + 0.1 * k) for k in range(45)]
    things, more = d.loose_things(d.TUNNEL_WORLD), 0
    for s in (*range(150), 472):
        few, enough = (d.select_random_debris_positions(way, 3, 6, 1.2, rng=random.Random(s), things=things,
                                                        more_draws=again) for again in (False, True))
        assert enough[:len(few)] == few and (len(few) < 3 or enough == few)
        more += len(enough) - len(few)
        for i in range(len(few), len(enough)):
            assert all(math.dist(enough[i], q) >= 0.36 for q in enough[:i])
    assert more > 20


def past_the_pallets(start_y: float) -> List[Tuple[float, float]]:
    return [(-1.3, start_y + 0.1 * k) for k in range(int(115 - 10 * start_y))]


def test_a_short_way_past_the_pallets_still_gets_its_rocks() -> None:
    """Most places on it are refused. The first try left 4 of these 60 ways, and 2 of the benchmark's, with 2 rocks."""
    things = d.loose_things(d.TUNNEL_WORLD)
    for s in range(60):
        one = d.select_random_debris_positions(past_the_pallets(5.0), 3, 6, 1.2, rng=random.Random(s), things=things)
        trial = d.draw_rocks_apart(past_the_pallets(3.0), 3, 6, 1.05, 0.14, random.Random(s), s, (), things)
        assert len(one) >= 3 and len(trial) >= 3
        assert min(math.dist(p, q) for i, p in enumerate(trial) for q in trial[:i]) >= 1.05
        assert min(d.room_beside(x, y, t) for x, y in one + trial for t in things) >= 0.20


def test_the_last_of_the_nine_draws_and_of_the_ten_tries() -> None:
    """Seeds that need the very last one: with one less there were 2 rocks here, and 1 rock below."""
    things = d.loose_things(d.TUNNEL_WORLD)
    way = [(-1.3, 7.4 + 0.1 * k) for k in range(41)]
    assert len(d.select_random_debris_positions(way, 3, 6, 1.2, rng=random.Random(304), things=things)) == 3
    assert len(d.draw_rocks_apart(past_the_pallets(5.8), 3, 6, 1.05, 0.14, random.Random(31), 31, (), things)) == 2


@pytest.mark.parametrize("guided, spread", [(False, 0.22), (True, 0.14)])
def test_both_strategies_of_a_trial_get_the_same_rocks(guided: bool, spread: float) -> None:
    cfg = SimpleNamespace(debris_min=3, debris_max=6, min_spacing=1.05, use_guided_outbound=guided,
                          doorway_keepouts=[(-1.2, 1.0, 0.8)], world_file=d.TUNNEL_WORLD)
    spec: Dict[str, Any] = {"seed": 5, "debris_positions": None}
    way, rng = past_the_pallets(0.0), random.Random(5)
    first = d.rocks_of_trial(cfg, spec, way, rng, True)
    assert first == d.draw_rocks_apart(way, 3, 6, 1.05, spread, random.Random(5), 5, cfg.doorway_keepouts,
                                       d.loose_things(d.TUNNEL_WORLD)) and len(first) >= 3
    assert spec["debris_positions"] == [list(p) for p in first]
    state = rng.getstate()
    for stored in (spec["debris_positions"], [], [[1.0, 2.0]]):
        spec["debris_positions"] = stored
        assert d.rocks_of_trial(cfg, spec, way[40:], rng, False) == [tuple(rock) for rock in stored]
        assert rng.getstate() == state
    assert d.rocks_of_trial(cfg, spec, way, random.Random(5), True) == first


def test_a_run_with_too_few_rocks_says_so() -> None:
    rocks_left = d.draw_rocks_apart(
        past_the_pallets(6.0), 3, 6, 1.05, 0.14, random.Random(4), 4, (), d.loose_things(d.TUNNEL_WORLD))
    assert len(rocks_left) == 2      # the best of the ten tries; the last one gave 1
    assert d.few_rocks_warning(3, 3) == d.few_rocks_warning(0, 0) == ""
    for count in (0, 2):
        assert d.few_rocks_warning(count, 3) == f"⚠ 잔해 최소 3개 중 이번 배치는 {count}개입니다. 이대로 진행합니다."


@pytest.fixture
def host(monkeypatch: pytest.MonkeyPatch) -> Callable[[str], Any]:
    """Run the host code without ROS, a terminal or any external processes."""
    monkeypatch.setattr(sys, "path", sys.path.copy())
    monkeypatch.setattr(os, "environ", os.environ.copy())
    for name in ("rclpy", "rclpy.node", "rclpy.parameter", "rclpy.qos", "geometry_msgs.msg", "nav_msgs.msg",
                 "sensor_msgs.msg", "std_msgs.msg", "std_srvs.srv", "gazebo_msgs.msg", "contact_evaluation",
                 "disaster_recovery.local_grid_planner"):
        monkeypatch.setitem(sys.modules, name, MagicMock())

    def load(name: str) -> Any:
        spec = importlib.util.spec_from_file_location(name, HOST / f"{name}.py")
        assert spec and spec.loader
        tool: Any = importlib.util.module_from_spec(spec)
        if name != "sim":
            monkeypatch.setattr(sys.modules["rclpy.node"], "Node", object)
        monkeypatch.setitem(sys.modules, name, tool)
        spec.loader.exec_module(tool)
        tool.subprocess = Mock()
        tool.delete_debris_entities = Mock()
        tool.spawn_random_debris_cluster = Mock(side_effect=lambda *a, **kw: print("SPAWN"))
        if name == "ab_disaster_benchmark":
            tool.launch_stack = Mock(side_effect=AssertionError("unexpected launch"))
            tool.stop_stack = Mock()
        return tool

    return load


def test_benchmark_draws_only_once_per_pair(
        host: Callable, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture) -> None:
    ab = host("ab_disaster_benchmark")
    cfg = ab.SCENARIOS["tunnel_hard"]
    spec = ab.generate_fixed_scenarios(cfg, 1, 0)[0]
    spec["target_depth"] = 0.0
    node = Mock(cur_x=-0.5, cur_y=-3.0, ctrl_state="NORMAL_TELEOP")
    node.sim_now.side_effect = itertools.count(1)
    ab.SimHarnessNode = Mock(return_value=node)
    ab.launch_stack, ab.run_cmd_bounded = Mock(return_value=([], [])), Mock(return_value=0)
    events: List[Any] = []
    node.drive_raw.side_effect = lambda v, w: events.append((v, w))
    ab.rclpy.spin_once.side_effect = lambda n, timeout_sec: events.append("spin") if timeout_sec == 0.01 else None

    def select(path, low, high, spacing, **kw):
        assert (low, high, spacing, kw["jitter_std"]) == (7, 10, 0.78, 0.22)
        events.append(kw["more_draws"])
        return [(1.0, 2.0)]

    monkeypatch.setattr(d, "select_random_debris_positions", select)
    ab.spawn_random_debris_cluster.side_effect = RuntimeError("spawn requested")
    for expected in ([False] * 4 + [(0.0, 0.0), "spin", True] * 36, []):
        events.clear()
        with pytest.raises(RuntimeError, match="spawn requested"):
            ab.run_strategy_suite(cfg, "proposed", [spec], rtf=4.0, save_debris_into_specs=False)
        assert events == expected
        assert spec["debris_positions"] == [[1.0, 2.0]]
        assert d.few_rocks_warning(1, 7) in capsys.readouterr().out


@pytest.mark.parametrize("enabled, depth, positions", [
    (False, 4.5, []), (True, 0.0, []), (True, 4.5, [[-1.171, 6.066]]),
    (True, 6.5, [[-1.238, 6.12], [-1.277, 9.6], [-1.424, 10.39]]),
])
def test_automatic_drop_and_summary(
        host: Callable, monkeypatch: pytest.MonkeyPatch, tmp_path: Path, capsys: pytest.CaptureFixture,
        enabled: bool, depth: float, positions: List[List[float]]) -> None:
    auto = host("auto_disaster_trials")
    path = tmp_path / "auto.json"
    auto.WORLD_CONFIGS["tunnel"]["json_path"] = path
    auto.time = SimpleNamespace(time=time.monotonic, sleep=Mock())
    node = Mock(odom_ready=True, corr_ready=False, cur_x=-1.3, cur_y=5.0, cur_th=1.5708,
                scan_front_min=1.0, scan_left_min=1.0, scan_right_min=1.0)

    def heartbeat(on: bool) -> None:
        node.system_state = "NORMAL_TELEOP" if on else "MISSION_COMPLETE"

    node.set_heartbeat.side_effect = heartbeat
    auto.AutonomousDisasterBenchmark = Mock(return_value=node)
    auto.rclpy.spin_once.side_effect = lambda n, timeout_sec: setattr(n, "cur_y", n.cur_y + (timeout_sec == 0.03) / 8)
    auto.random = random.Random(0)
    monkeypatch.setattr(d, "random", auto.random)
    auto.run_benchmark(1, "tunnel", min_depth=depth, max_depth=depth, drop_debris=enabled)
    data = json.loads(path.read_text())
    assert data["debris_min"] == (3 if enabled else 0)
    rocks = len(positions)
    assert data["trials"][0]["debris_count"] == rocks and data["trials"][0]["debris_positions"] == positions
    out = capsys.readouterr().out
    assert ("SPAWN" in out) == bool(rocks)
    assert "0/0" not in out
    if enabled and rocks < 3:
        assert "최소 충족 0회" in out and d.few_rocks_warning(rocks, 3) in out.partition("SPAWN")[0]
    else:
        assert "최소 충족 0회" not in out and "잔해 최소" not in out


def test_manual_drop_warns_before_spawn(
        host: Callable, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture) -> None:
    sim = host("sim")

    def subscribe(msg_type, topic, callback, depth):
        if topic == "/odom":
            msg = Mock()
            msg.pose.pose.orientation = SimpleNamespace(x=0, y=0, z=0, w=1)
            for y in (5.2, 6.3, 7.4):
                msg.pose.pose.position = SimpleNamespace(x=-1.3, y=y)
                callback(msg)

    sys.modules["rclpy.node"].Node.return_value.create_subscription.side_effect = subscribe
    monkeypatch.setattr(d, "random", random.Random(393))
    sim.tty, sim.termios, sim.select = Mock(), Mock(), Mock()
    sim.select.select.return_value = ([1], [], [])
    sim.sys = SimpleNamespace(stdin=Mock(), stdout=sys.stdout)
    sim.sys.stdin.read.side_effect = ("o", "q")
    runner = sim.GazeboSimulationRunner("tunnel")
    runner.shutdown = Mock()
    runner._run_interactive_teleop()
    assert sim.spawn_random_debris_cluster.call_args_list == [call([(-1.271, 6.103)], wait=False)]
    before, spawn, _ = capsys.readouterr().out.partition("SPAWN")
    assert spawn and d.few_rocks_warning(1, 3) in before


def test_only_known_sufficient_counts_enter_the_summary(host: Callable) -> None:
    ab = host("ab_disaster_benchmark")
    cases: List[dict] = [{"debris_count": 3}, {"debris_count": 3}, {"debris_count": 2}, {"debris_count": 0},
                         {"debris_positions": [[0, 0], [2, 0], [4, 0]]}, {"debris_positions": []}, {}]
    rows = [dict(row, trial=i, success=i != 2, terminal_error_cm=1, return_duration_s=1, return_path_len_m=1,
                 explored_path_m=1) for i, row in enumerate(cases, 1)]
    summary = ab._summarize_results(ab.SCENARIOS["tunnel"], "proposed", rows)["summary"]
    assert (summary["trials"], summary["passes"]) == (7, 6)
    assert (summary["trials_with_enough_rocks"], summary["passes_with_enough_rocks"]) == (3, 2)


@pytest.mark.parametrize("source, field, value", [
    ("reuse", "seed", 202), ("reuse", "debris_positions", [[3, 4], [1, 2]]),
    ("baseline", "debris_positions", []), ("proposed", "trial", 2), ("done", "seed", 0),
    ("baseline", "seed", None), ("cached", "seed", 202),
    ("proposed", "trial", None), ("orphan", "baseline", None),
])
def test_resume_rejects_other_rocks_before_writing(
        host: Callable, monkeypatch: pytest.MonkeyPatch, tmp_path: Path, source: str, field: str, value: Any) -> None:
    ab = host("ab_disaster_benchmark")
    spec = dict(trial=1, seed=101, debris_positions=[[1, 2], [3, 4]])
    row = dict(spec, success=True, terminal_error_cm=1, return_duration_s=1, return_path_len_m=1, explored_path_m=1)
    wrong = dict(row, **{field: value})
    done = tmp_path / "ab_tunnel_1trials.json"
    part = tmp_path / "ab_tunnel_1trials.partial.json"
    args = ["ab", "--scenario", "tunnel", "--trials", "1", "--resume", "--out-dir", str(tmp_path)]
    if source == "cached":
        with pytest.raises(SystemExit, match=field):
            ab.run_strategy_suite(ab.SCENARIOS["tunnel"], "proposed", [spec], 4.0, False, initial_results=[wrong])
        return
    if source in ("done", "reuse"):
        done.write_text(json.dumps(dict(fixed_specs=[spec], baseline={"trials": [row]},
                                        proposed={"trials": [wrong] if source == "done" else []})))
    if source == "reuse":
        args.append("--reuse-baseline")
    baseline = [wrong if source == "baseline" else row]
    part.write_text(json.dumps(dict(fixed_specs=[wrong if source == "reuse" else spec],
                                    baseline_trials=[] if source == "orphan" else baseline,
                                    proposed_trials=[wrong if source in ("reuse", "proposed") else row])))
    monkeypatch.setattr(sys, "argv", args)
    before = {p: p.read_bytes() for p in tmp_path.iterdir()}
    with pytest.raises(SystemExit, match=field):
        ab.main()
    assert before == {p: p.read_bytes() for p in tmp_path.iterdir()}


def test_resume_matches_by_trial_and_accepts_an_empty_layout(
        host: Callable, monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    ab = host("ab_disaster_benchmark")
    specs = [dict(trial=1, seed=101, debris_positions=[]),
             dict(trial=2, seed=202, debris_positions=[[1, 2], [3, 4], [5, 6]])]
    rows = [dict(s, success=True, terminal_error_cm=1, return_duration_s=1, return_path_len_m=1, explored_path_m=1)
            for s in specs]
    base = tmp_path / "base"
    base.mkdir()
    name = "ab_tunnel_2trials.json"
    (base / name).write_text(json.dumps(dict(fixed_specs=specs, baseline={"trials": rows})))
    partial = tmp_path / "ab_tunnel_2trials.partial.json"
    partial.write_text(json.dumps(dict(fixed_specs=specs, proposed_trials=rows[::-1])))
    monkeypatch.setattr(sys, "argv", ["ab", "--scenario", "tunnel", "--trials", "2", "--out-dir", str(tmp_path),
                                      "--resume", "--reuse-baseline", "--baseline-dir", str(base)])
    ab.main()
    done = json.loads((tmp_path / name).read_text())
    for strategy in ("baseline", "proposed"):
        assert done[strategy]["trials"] == rows
        assert done[strategy]["summary"]["trials_with_enough_rocks"] == 1
    done["proposed"]["summary"]["trials_with_enough_rocks"] = 2
    del done["proposed"]["trials"][0]["return_duration_s"]
    previous = json.dumps(done)
    (tmp_path / name).write_text(previous)
    ab.main()
    assert (tmp_path / name).read_text() == previous
    for name in ("tunnel", "all"):
        summary = json.loads((tmp_path / f"ab_summary_{name}_2trials.json").read_text())["tunnel"]["proposed"]
        assert summary["passes"] == 2 and summary["trials_with_enough_rocks"] == 1


@pytest.mark.parametrize("y, placed", [(0.47995, []), (0.48005, [(2.0, 0.0)])])
def test_the_room_is_20_cm(y: float, placed: List[Tuple[float, float]]) -> None:
    """The edge of the thing is 0.1 m from its middle and that of the rock 0.18 m from its own."""
    assert d.select_random_debris_positions([(0, 0), (2, 0), (4, 0)], 1, 1, jitter_std=0.0, rng=random.Random(0),
                                            things=[(2.0, y, 0.0, 1.0, 0.1)]) == placed


@pytest.mark.parametrize("world", WORLDS, ids=lambda w: w.stem)
def test_every_world_can_be_read(world: Path) -> None:
    assert len(d.loose_things(str(world))) == (18 if "tunnel" in world.name else 0)


def test_the_room_is_kept_for_the_place_that_is_handed_out() -> None:
    """The places are rounded to 1 mm. Looked at before the rounding, a rock ended up 0.1997 m beside the thing."""
    things = [(0.0, 0.6006, 0.0, 30.0, 0.0)]        # a line that leaves room for a rock up to y = 0.2206
    way = [(0.05 * k, 0.22) for k in range(400)]
    draws = [d.select_random_debris_positions(way, 5, 8, jitter_std=0.001, rng=random.Random(s), things=things)
             for s in range(60)]
    assert {y for rocks_of_one in draws for _, y in rocks_of_one} == {0.219, 0.22}


def test_the_pallets_and_the_bin_lie_where_the_world_was_saved() -> None:
    """The first pose of a pallet is where it was dropped in; <state> says where it lies when the run starts."""
    things = d.loose_things(d.TUNNEL_WORLD)
    for x, y, yaw, a, b in ((-1.31645, 7.11078, -0.041746, 0.3975, 0.6), (-1.50669, 8.35933, -1.16025, 0.3975, 0.6),
                            (3.57567, 12.7678, -0.247482, 0.3975, 0.6), (3.83329, 14.2307, -0.005303, 0.285, 0.32)):
        assert sum(t == pytest.approx((x, y, yaw, a, b), abs=1e-5) for t in things) == 1


Matrix = List[List[float]]


def frame(pose: str) -> Tuple[Matrix, List[float]]:
    x, y, z, roll, pitch, yaw = map(float, pose.split())
    cr, sr, cp, sp, cy, sy = (f(v) for v in (roll, pitch, yaw) for f in (math.cos, math.sin))
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]], [x, y, z]


def moved(by: Tuple[Matrix, List[float]], p: List[float]) -> List[float]:
    return [sum(m * v for m, v in zip(row, p)) + o for row, o in zip(*by)]


def test_every_corner_of_the_boxes_lies_on_its_thing() -> None:
    """Turned and tilted as the world was saved, box by box. The flat rectangle may miss a corner by 2 mm, the square
    around the two blocks that lean on another one may not."""
    world = ET.parse(d.TUNNEL_WORLD).getroot().find("world")
    assert world is not None
    settled = {m.get("name"): m.findtext("pose") or "" for m in world.findall("state/model")}
    things, checked = {(t[0], t[1]): t for t in d.loose_things(d.TUNNEL_WORLD)}, 0
    for model in world.findall("model"):
        name = model.get("name") or ""
        if size_of(name) is None:
            continue
        at = frame(settled[name])
        x, y, yaw, a, b = things[at[1][0], at[1][1]]
        miss = 1e-9 if name in ("cinder_block_3", "cinder_block_4") else 2e-3
        for link in model.findall("link"):
            in_model = frame(link.findtext("pose") or "0 0 0 0 0 0")
            for c in link.findall("collision"):
                box = c.findtext("geometry/box/size")
                if box is None:
                    continue
                in_link, half = frame(c.findtext("pose") or "0 0 0 0 0 0"), [float(v) / 2 for v in box.split()]
                for k in range(8):
                    corner = [h if k >> i & 1 else -h for i, h in enumerate(half)]
                    px, py, _ = moved(at, moved(in_model, moved(in_link, corner)))
                    along = (px - x) * math.cos(yaw) + (py - y) * math.sin(yaw)
                    across = (py - y) * math.cos(yaw) - (px - x) * math.sin(yaw)
                    assert abs(along) <= a + miss and abs(across) <= b + miss, name
                    checked += 1
    assert checked == 600


ONE_MODEL = "<sdf version='1.6'><world name='w'><model name='{}'><pose>1 2 0 0 0 0</pose></model></world></sdf>"


@pytest.mark.parametrize("name", ["barrel", "euro_pallet_long"])
def test_a_thing_of_unknown_size_stops_the_run(tmp_path: Path, name: str) -> None:
    w = tmp_path / "w.world"
    w.write_text(ONE_MODEL.format(name))
    with pytest.raises(ValueError, match=name):
        d.loose_things(str(w))
