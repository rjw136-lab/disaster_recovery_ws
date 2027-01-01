import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts" / "host"))
from contact_evaluation import ContactRun, ScanFrames, compare_proxy, measure_trial  # noqa: E402


def step(index, pairs=(), clearance=0.3):
    return {"i": index, "t": index * 1_000_000, "dt": 1_000_000,
            "pose": [index * 0.01, 0, 0, 0], "pairs": pairs, "clearance": clearance}


def pair(part, model, collision="collision", force=10.0):
    return {"robot": part, "other": model, "shape": collision, "force": force}


def measure(frames):
    return measure_trial(frames, 0, 5_000_000, (0, 0), True)


def test_events_duration_impulse_and_ground_exclusion():
    ground = pair("wheel_left_collision", "ground_plane", "collision")
    wall = pair("base_collision", "arena", "wall_e_c")
    debris = pair("wheel_left_collision", "debris_obstacle_1")
    frames = [
        step(1, (ground, wall)), step(2, (ground,)),
        step(3, (wall, debris)), step(4, (ground,)), step(5, (ground,)),
    ]
    result = measure(frames)
    assert result["contact_valid"]
    assert not result["contact_free"] and not result["strict_contact_free_recovery"]
    assert result["event_count"] == 2
    assert result["contact_duration_s"] == pytest.approx(0.002)
    assert result["normal_impulse_ns"] == pytest.approx(0.03)
    assert result["peak_normal_force_n"] == 20
    assert [(e["type"], e["samples"]) for e in result["events"]] == [
        ("wall", 2), ("debris", 1)
    ]


def test_observed_zero_contact_and_near_miss_are_distinct():
    result = measure([step(i, clearance=d) for i, d in enumerate(
        (0.3, 0.03, 0.025, 0.07, 0.06), 1)])
    assert result["strict_contact_free_recovery"]
    assert result["near_miss_count"] == 1
    assert result["minimum_clearance_m"] == 0.025


@pytest.mark.parametrize("frames", [
    [step(1), step(2), step(4), step(5)],
    [step(1), step(2), step(1), step(2), step(3), step(4), step(5)],
    [step(1), step(2), dict(step(3), pose=None), step(4), step(5)],
    [],
])
def test_missing_or_reversed_steps_are_invalid(frames):
    result = measure(frames)
    assert not result["contact_valid"]
    assert result["strict_contact_free_recovery"] is None
    assert result["contact_free"] is None


def test_force_missing_keeps_contact_positive():
    frames = [step(i) for i in range(1, 6)]
    frames[0]["pairs"] = (pair("base_collision", "ground_plane", force=None),)
    result = measure(frames)
    assert result["contact_valid"]
    assert not result["contact_free"]
    assert result["events"][0]["type"] == "body_ground"
    assert result["peak_normal_force_n"] is None


def test_slip_ground_is_support_only_for_wheels_and_caster():
    frames = [step(i) for i in range(1, 6)]
    frames[0]["pairs"] = (pair("wheel_left_collision", "slip_ground_plane"),)
    frames[1]["pairs"] = (pair("base_collision", "slip_ground_plane"),)
    result = measure(frames)
    assert result["event_count"] == 1
    assert result["events"][0]["type"] == "body_ground"
    assert result["contact_duration_s"] == pytest.approx(0.001)


def test_scan_timestamp_and_trial_confusion():
    scans = ScanFrames()
    for t, value in ((10, 0.120), (10, 0.120), (20, 0.122), (30, 0.121)):
        scans.add("base_scan", t, value)
    assert scans.hits(0.121) == 2
    assert scans.duplicates == 1
    comparison = compare_proxy([(True, True), (True, False), (False, False),
                                (False, True), (False, None)])
    assert [comparison[k] for k in ("tp", "fp", "tn", "fn", "invalid")] == [1] * 5
    assert comparison["f1"] == 0.5


def test_capture_window_cannot_cross_physics_epoch(tmp_path):
    import json

    capture = ContactRun(tmp_path, tmp_path / "plugin.so")
    capture.path = tmp_path / "physics.jsonl"
    first = [dict(step(i), epoch=1) for i in (1, 2)]
    capture.path.write_text("".join(json.dumps(row) + "\n" for row in first))
    capture.mark()
    with capture.path.open("a") as out:
        for i in range(1, 6):
            out.write(json.dumps(dict(step(i), epoch=2)) + "\n")
    result = capture.finish(1_000_000, 5_000_000, (0, 0), True, 0.25)
    assert result["invalid_reason"] == "physics_epoch_changed"


@pytest.mark.parametrize("missing", [None, -0.01, float("nan"), float("inf"), False, sys.float_info.max])
def test_incomplete_clearance_cannot_certify_recovery(missing):
    frames = [step(i) for i in range(1, 6)]
    frames[2]["clearance"] = missing
    result = measure(frames)
    assert not result["contact_valid"]
    assert result["invalid_reason"] == "invalid_clearance"
    assert result["contact_free"] is None
    assert result["strict_contact_free_recovery"] is None
    assert result["minimum_clearance_m"] is None
    assert result["near_miss_count"] is None


def test_unknown_clearance_retains_observed_contacts_and_excludes_trial():
    from contact_evaluation import summarize_contacts

    frames = [step(i) for i in range(1, 6)]
    frames[1] = step(2, [pair("base_collision", "wall")], clearance=None)
    result = measure(frames)
    assert result["event_count"] == 1
    assert result["events"][0]["type"] == "wall"
    assert not result["contact_valid"]
    assert result["contact_free"] is False
    assert result["strict_contact_free_recovery"] is False
    old = dict(result, contact_valid=True, invalid_reason=None, contact_free=True,
               strict_contact_free_recovery=True)
    rows = [dict(contact_evaluation=x, collision_free=True, arrival_success=True,
                 debris_collision=False) for x in (result, old)]
    agg = summarize_contacts(rows)
    assert agg["valid_trials"] == 0
    assert agg["strict_contact_free_recovery_rate"] is None
    assert agg["legacy_proxy_vs_contact"]["invalid"] == 2
    assert agg["invalid_reasons"] == {"invalid_clearance": 2}


def test_missing_distance_is_unknown_while_zero_is_valid():
    frames = [step(i, clearance=0.0) for i in range(1, 6)]
    measured = measure(frames)
    assert measured["contact_valid"] and measured["minimum_clearance_m"] == 0.0
    assert measured["event_count"] == 0
    del frames[3]["clearance"]
    missing = measure(frames)
    assert missing["invalid_reason"] == "invalid_clearance"
    assert missing["contact_free"] is None
