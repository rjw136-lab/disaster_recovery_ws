"""Offline evaluation of Gazebo Classic physics-step traces."""

from collections import Counter
import json
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET


VERSION = "gazebo11-contact-v2"
LEGACY_VERSION = "ab-loop-proxy-v1"
SECOND = 1_000_000_000
SUPPORT_PARTS = {"wheel_left_collision", "wheel_right_collision", "caster_back_link::collision"}


def ratio(numerator, denominator):
    return numerator / denominator if denominator > 0 else None


def pair_type(pair):
    model = pair["other"].lower()
    shape = pair["shape"].lower().split("::")[-1]
    part = pair["robot"]
    if model in {"ground_plane", "slip_ground_plane"} and pair["shape"] in {"collision", "link::collision"}:
        return None if part in SUPPORT_PARTS else "body_ground"
    if model.startswith(("survivor", "victim", "person", "human")):
        return "human_victim"
    if model.startswith(("pet", "dog", "cat")):
        return "pet"
    if model.startswith(("dyn_obs", "dynamic_obstacle")):
        return "dynamic"
    if model.startswith(("debris", "fallen_rock")):
        return "debris"
    if model.startswith(("low_", "lowobstacle")):
        return "low"
    if "wall" in model or "wall" in shape:
        return "wall"
    return "static" if pair.get("static") is True else "unknown_external"


def target_key(pair, category):
    return (pair["other"], pair["shape"]) if category == "wall" else (pair["other"],)


def invalid(reason):
    return {"version": VERSION, "contact_valid": False, "invalid_reason": reason,
            "contact_free": None, "strict_contact_free_recovery": None}


def _valid_distance(value):
    # An untouched FCL DistanceResult carries the largest finite double.
    return type(value) in (float, int) and 0 <= value < sys.float_info.max


def measure_trial(frames, start_ns, end_ns, base, arrival_state, max_error=0.25, margin=0.05):
    """Measure a trial on (start, end], using the trailing interval of each step."""
    if end_ns <= start_ns:
        return invalid("invalid_window")
    active = {}
    events = []
    duration_ns = 0
    distance = 0.0
    peak = 0.0
    impulse = 0.0
    force_valid = True
    clearance_valid = True
    minimum = math.inf
    near_active = {}
    near_count = 0
    previous = None
    try:
        for frame in frames:
            stamp, dt, index = frame["t"], frame["dt"], frame["i"]
            begin = stamp - dt
            if dt <= 0:
                return invalid("invalid_physics_step")
            if previous is None:
                if not begin <= start_ns < stamp:
                    return invalid("missing_start")
            elif index != previous["i"] + 1 or begin != previous["t"]:
                return invalid("physics_step_missing_or_reversed")
            pose = frame["pose"]
            if pose is None or len(pose) != 4 or not all(map(math.isfinite, pose)):
                return invalid("physical_pose_missing")
            span = min(end_ns, stamp) - max(start_ns, begin)
            if span <= 0:
                return invalid("non_overlapping_physics_step")
            if previous is not None:
                distance += math.dist(previous["pose"][:2], pose[:2]) * (span / dt)
            clearance = frame.get("clearance")
            clearance_valid &= _valid_distance(clearance)
            if clearance_valid:
                minimum = min(minimum, clearance)

            contacts = {}
            for pair in frame["pairs"]:
                category = pair_type(pair)
                if category is not None:
                    contacts.setdefault((category, target_key(pair, category)), []).append(pair)
            step_forces = []
            if contacts:
                duration_ns += span
            for key, pairs in contacts.items():
                category, target = key
                event = active.get(key)
                if event is None or begin - event["end_ns"] > 2 * dt:
                    event = {"type": category, "target": list(target), "start_ns": max(begin, start_ns),
                             "end_ns": 0, "samples": 0, "duration_s": 0.0, "parts": [],
                             "peak_normal_force_n": 0.0, "normal_impulse_ns": 0.0}
                    events.append(event)
                    active[key] = event
                event["end_ns"] = min(stamp, end_ns)
                event["samples"] += 1
                event["duration_s"] += span / SECOND
                event["parts"] = sorted(set(event["parts"]).union(p["robot"] for p in pairs))
                forces = [p.get("force") for p in pairs]
                if any(f is None or not math.isfinite(f) or f < 0 for f in forces):
                    event["peak_normal_force_n"] = event["normal_impulse_ns"] = None
                    force_valid = False
                else:
                    force = sum(forces)
                    step_forces.append(force)
                    if event["peak_normal_force_n"] is not None:
                        event["peak_normal_force_n"] = max(event["peak_normal_force_n"], force)
                        event["normal_impulse_ns"] += force * span / SECOND
            total_force = sum(step_forces)
            peak = max(peak, total_force)
            impulse += total_force * span / SECOND
            close = {tuple(target) for target in frame.get(
                "near", (("*",),) if _valid_distance(clearance) and clearance < margin else ())}
            touched = {key[1] for key in contacts}
            if ("*",) in close and touched:
                touched.add(("*",))
            for target in near_active.keys() - close - touched:
                near_count += not near_active.pop(target)
            for target in close | touched:
                near_active[target] = near_active.get(target, False) or target in touched
            previous = frame
            if stamp >= end_ns:
                break
    except (KeyError, TypeError, ValueError, OverflowError):
        return invalid("malformed_physics_record")
    if previous is None or previous["t"] < end_ns:
        return invalid("missing_end")
    near_count += sum(not contact for contact in near_active.values())
    error = math.dist(previous["pose"][:2], base)
    arrival = bool(arrival_state and error <= max_error)
    result = {
        "version": VERSION, "contact_valid": clearance_valid,
        "invalid_reason": None if clearance_valid else "invalid_clearance",
        # Retain positive events for diagnosis even if geometry was incomplete.
        "arrival_success": arrival, "contact_free": not events if clearance_valid or events else None,
        "strict_contact_free_recovery": arrival and not events if clearance_valid or events else None,
        "event_count": len(events),
        "contact_duration_s": duration_ns / SECOND,
        "near_miss_count": near_count if clearance_valid else None,
        "minimum_clearance_m": minimum if clearance_valid else None,
        "peak_normal_force_n": peak if force_valid else None,
        "normal_impulse_ns": impulse if force_valid else None,
        "recovery_time_s": (end_ns - start_ns) / SECOND, "travel_distance_m": distance,
        "terminal_error_m": error, "events": events,
    }
    categories = Counter(e["type"] for e in events)
    for category in ("human_victim", "pet", "dynamic", "body_ground"):
        result[f"{category}_event_count"] = categories[category]
    result["contact_events_per_m"] = ratio(len(events), distance)
    result["contact_events_per_min"] = ratio(len(events) * 60, result["recovery_time_s"])
    result["contact_time_ratio"] = ratio(result["contact_duration_s"], result["recovery_time_s"])
    return result


class ScanFrames:
    def __init__(self):
        self.rows = []
        self.duplicates = 0
        self.invalid_stamps = 0
        self.seen = set()
        self.last = {}

    def add(self, frame_id, stamp_ns, value):
        key = (frame_id, stamp_ns)
        if key in self.seen:
            self.duplicates += 1
        elif stamp_ns <= self.last.get(frame_id, 0):
            self.invalid_stamps += 1
        else:
            self.seen.add(key)
            self.last[frame_id] = stamp_ns
            self.rows.append([frame_id, stamp_ns, value])

    def hits(self, threshold):
        return sum(row[2] is not None and row[2] <= threshold for row in self.rows)

    def report(self, start, end):
        rows = [row for row in self.rows if start <= row[1] <= end]
        maximum_gap = max((b[1] - a[1] for a, b in zip(rows, rows[1:])
                           if a[0] == b[0]), default=None)
        return {
            "rows": rows, "duplicates": self.duplicates, "invalid_stamps": self.invalid_stamps,
            "max_interframe_gap_ns": maximum_gap,
            "gap_exceeds_5hz_period": maximum_gap is not None and maximum_gap > 300_000_000,
        }


def compare_proxy(pairs):
    counts = Counter()
    for predicted, observed in pairs:
        counts["invalid" if predicted is None or observed is None else {
            (True, True): "tp", (True, False): "fp", (False, False): "tn", (False, True): "fn",
        }[predicted, observed]] += 1
    tp, fp, tn, fn = (counts[k] for k in ("tp", "fp", "tn", "fn"))
    return {
        "tp": tp, "fp": fp, "tn": tn, "fn": fn, "invalid": counts["invalid"],
        "precision": ratio(tp, tp + fp), "recall": ratio(tp, tp + fn),
        "specificity": ratio(tn, tn + fp), "f1": ratio(2 * tp, 2 * tp + fp + fn),
        "false_positive_rate": ratio(fp, fp + tn), "false_negative_rate": ratio(fn, fn + tp),
    }


def _invalid_reason(row):
    if not row.get("contact_valid"):
        return row.get("invalid_reason") or "missing_contact"
    # Older traces could mark a trial valid even when FCL returned no distance.
    if not _valid_distance(row.get("minimum_clearance_m")):
        return "invalid_clearance"
    return None


def summarize_contacts(trials):
    evaluated = [row["contact_evaluation"] for row in trials if "contact_evaluation" in row]
    valid = [row for row in evaluated if _invalid_reason(row) is None]
    count = len(valid)
    events = sum(row["event_count"] for row in valid)
    duration = sum(row["contact_duration_s"] for row in valid)
    distance = sum(row["travel_distance_m"] for row in valid)
    recovery = sum(row["recovery_time_s"] for row in valid)
    paired = [(not row["collision_free"], (
        not row["contact_evaluation"]["contact_free"]
        if _invalid_reason(row.get("contact_evaluation", {})) is None else None)) for row in trials]
    scan_sensitivity = {}
    for threshold in (0.120, 0.121, 0.125, 0.130, 0.150, 0.200):
        for frame_count in (1, 2, 4, 8):
            comparisons = []
            for row, (_, contact) in zip(trials, paired):
                scan = row.get("contact_evaluation", {}).get("scan_frames", {})
                hits = sum(entry[2] is not None and entry[2] <= threshold
                           for entry in scan.get("rows", []))
                measured = bool(scan.get("rows"))
                positive = row["debris_collision"] or hits >= frame_count
                comparisons.append((positive if measured else None, contact))
            scan_sensitivity[f"{threshold:.3f}m/{frame_count}frames"] = compare_proxy(comparisons)
    aggregate = {
        "version": VERSION, "legacy_proxy_version": LEGACY_VERSION,
        "total_trials": len(trials), "valid_trials": count,
        "invalid_reasons": dict(Counter(reason for reason in map(_invalid_reason, evaluated) if reason)),
        "arrival_success_rate": ratio(sum(row["arrival_success"] for row in valid), count),
        "contact_free_trial_rate": ratio(sum(row["contact_free"] for row in valid), count),
        "strict_contact_free_recovery_rate": ratio(
            sum(row["strict_contact_free_recovery"] for row in valid), count),
        "legacy_strict_pass_rate": ratio(
            sum(row["arrival_success"] and row["collision_free"] for row in trials), len(trials)),
        "collision_proxy_trial_rate": ratio(sum(predicted for predicted, _ in paired), len(trials)),
        "physical_contact_trial_rate": ratio(sum(not row["contact_free"] for row in valid), count),
        "event_count": events, "contact_duration_s": duration if count else None,
        "contact_time_ratio": ratio(duration, recovery), "contact_events_per_m": ratio(events, distance),
        "contact_events_per_min": ratio(events * 60, recovery), "travel_distance_m": distance if count else None,
        "legacy_proxy_vs_contact": compare_proxy(paired), "scan_frame_sensitivity": scan_sensitivity,
    }
    for metric, combine in (
        ("near_miss_count", sum), ("normal_impulse_ns", sum), ("minimum_clearance_m", min),
        ("peak_normal_force_n", max), ("human_victim_event_count", sum),
        ("dynamic_event_count", sum), ("pet_event_count", sum), ("body_ground_event_count", sum),
        ("terminal_error_m", lambda values: sum(values) / len(values)),
        ("recovery_time_s", lambda values: sum(values) / len(values)),
    ):
        values = [row[metric] for row in valid if row[metric] is not None]
        aggregate[metric] = combine(values) if values else None
        aggregate[f"{metric}_trials"] = len(values)
    return aggregate


class PhysicsEpochChanged(RuntimeError):
    pass


class ContactRun:
    def __init__(self, root, plugin):
        self.root = Path(root).resolve()
        self.plugin = Path(plugin).resolve()
        self.path = None
        self.offset = 0
        self.epoch = None

    def prepare_world(self, world_file):
        self.root.mkdir(parents=True, exist_ok=True)
        logs = self.root / f"stack_{len(list(self.root.glob('stack_*'))):03d}"
        logs.mkdir()
        self.path = logs / "physics.jsonl"
        document = ET.parse(world_file)
        plugin = ET.SubElement(document.getroot().find("world"), "plugin",
                               name="contact_evaluation", filename=str(self.plugin))
        ET.SubElement(plugin, "output").text = str(self.path)
        target = logs / "world.sdf"
        document.write(target, encoding="unicode")
        return str(target), str(logs)

    def mark(self):
        # Retain enough pre-roll to cover the most recent delayed ROS clock value.
        self.offset = 0
        self.epoch = None
        try:
            with self.path.open("rb") as stream:
                stream.seek(max(0, self.path.stat().st_size - 1_000_000))
                if stream.tell():
                    stream.readline()
                self.offset = stream.tell()
                last = None
                for line in stream:
                    if line.endswith(b"\n"):
                        last = line
                if last is not None:
                    self.epoch = json.loads(last).get("epoch", 0)
        except (OSError, ValueError, AttributeError):
            pass
        return self.offset

    def rows(self, start_ns):
        with self.path.open("rb") as source:
            source.seek(self.offset)
            for line in source:
                if not line.endswith(b"\n"):
                    break
                frame = json.loads(line)
                epoch = frame.get("epoch", 0)
                if self.epoch is not None and epoch > self.epoch:
                    raise PhysicsEpochChanged
                if self.epoch is not None and epoch < self.epoch:
                    continue
                if frame["t"] > start_ns:
                    yield frame

    def finish(self, start_ns, end_ns, base, arrival_state, max_error):
        if self.epoch is None:
            return invalid("trace_not_ready_at_blackout")
        deadline = time.monotonic() + 1
        while True:
            try:
                result = measure_trial(self.rows(start_ns), start_ns, end_ns, base,
                                       arrival_state, max_error)
            except OSError:
                result = invalid("trace_missing_or_unreadable")
            except PhysicsEpochChanged:
                result = invalid("physics_epoch_changed")
            except (ValueError, TypeError, KeyError):
                result = invalid("malformed_physics_record")
            if result.get("invalid_reason") != "missing_end" or time.monotonic() >= deadline:
                return result
            time.sleep(0.04)
