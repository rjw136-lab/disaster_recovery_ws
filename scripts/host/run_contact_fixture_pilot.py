"""Run controlled Gazebo contacts with the repository's Burger collision geometry."""

import argparse
import copy
import json
import os
from pathlib import Path
import socket
import subprocess
import time
import xml.etree.ElementTree as ET

from contact_evaluation import measure_trial


ROBOT = (Path(__file__).resolve().parents[2] /
         "src/disaster_recovery/models/turtlebot3_burger/model.sdf")

# model, world XYZ, box size or (cylinder radius, height), expected type
FIXTURES = {
    "normal_support": None,
    "normal_slip_support": None,
    "wall_near_miss": ("fixture_wall", (0.099, 0, 0.16), (0.04, 0.7, 0.32), None),
    "front_wall": ("fixture_wall", (0.047, 0, 0.16), (0.04, 0.7, 0.32), "wall"),
    "rear_wall": ("fixture_wall", (-0.113, 0, 0.16), (0.04, 0.7, 0.32), "wall"),
    "low_block": ("low_block", (0.012, 0.0, 0.035), (0.04, 0.05, 0.07), "low"),
    "wheel_debris": ("debris_fixture", (0, 0.100, 0.035), (0.025, 0.07), "debris"),
    "victim_proxy": ("victim_fixture", (0.045, 0, 0.16), (0.04, 0.05, 0.32), "human_victim"),
    "pet_proxy": ("pet_fixture", (0.045, 0, 0.08), (0.04, 0.05, 0.16), "pet"),
    "moving_obstacle": ("dyn_obs_drop", (0.019, 0, 0.245), (0.04, 0.05, 0.05), "dynamic"),
    "mesh_near_miss": ("mesh_wall", (0.078, 0, 0.16), (0.04, 0.7, 0.32), None),
}


def field(element, name, value):
    ET.SubElement(element, name).text = str(value)


def box(size):
    return "<box><size>" + " ".join(map(str, size)) + "</size></box>"


def create_world(plugin, trace, fixture, rtf, case):
    document = ET.Element("sdf", version="1.6")
    world = ET.SubElement(document, "world", name="contact_fixture")
    physics = ET.SubElement(world, "physics", type="ode", name="fixture")
    field(physics, "max_step_size", 0.001)
    field(physics, "real_time_update_rate", 1000 * rtf)
    floor = """
    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="collision"><geometry><plane><normal>0 0 1</normal></plane></geometry></collision>
      <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>4 4</size></plane></geometry></visual>
    </link></model>
    """
    ground = ET.fromstring(floor)
    if case == "normal_slip_support":
        ground.set("name", "slip_ground_plane")
    world.append(ground)
    robot = copy.deepcopy(ET.parse(ROBOT).getroot().find("model"))
    robot.set("name", "burger")
    robot.find("pose").text = "0 0 0.01 0 0 0"
    for parent in robot.iter():
        for child in list(parent):
            if child.tag in ("plugin", "sensor"):
                parent.remove(child)
    world.append(robot)
    if fixture is not None:
        name, xyz, size, _ = fixture
        model = ET.SubElement(world, "model", name=name)
        field(model, "static", "false" if name == "dyn_obs_drop" else "true")
        field(model, "pose", " ".join(map(str, xyz)) + " 0 0 0")
        link = ET.SubElement(model, "link", name="obstacle")
        geometry = box(size) if len(size) == 3 else (
            f"<cylinder><radius>{size[0]}</radius><length>{size[1]}</length></cylinder>"
        )
        if case == "mesh_near_miss":
            mesh = trace.parent / "wall.stl"
            mesh.write_text(
                "solid wall\n"
                "facet normal -1 0 0\nouter loop\n"
                "vertex 0 -0.35 -0.16\nvertex 0 -0.35 0.16\nvertex 0 0.35 0.16\n"
                "endloop\nendfacet\nfacet normal -1 0 0\nouter loop\n"
                "vertex 0 -0.35 -0.16\nvertex 0 0.35 0.16\nvertex 0 0.35 -0.16\n"
                "endloop\nendfacet\nendsolid wall\n"
            )
            geometry = f"<mesh><uri>{mesh.as_uri()}</uri><scale>1 1 1</scale></mesh>"
        for kind in ("collision", "visual"):
            item = ET.SubElement(link, kind, name=kind)
            ET.SubElement(item, "geometry").append(ET.fromstring(geometry))
    recorder = ET.SubElement(world, "plugin", name="contact_evaluation", filename=str(plugin))
    field(recorder, "output", trace)
    return ET.ElementTree(document)


def run_case(root, plugin, port, case, rtf):
    out = root / f"{case}_rtf{rtf}"
    out.mkdir()
    trace = out / "physics.jsonl"
    world = out / "world.sdf"
    fixture = FIXTURES[case]
    create_world(plugin, trace, fixture, rtf, case).write(world, encoding="unicode")
    env = dict(os.environ, GAZEBO_MASTER_URI=f"http://127.0.0.1:{port}",
               GAZEBO_IP="127.0.0.1", GAZEBO_MODEL_DATABASE_URI="")
    with (out / "gzserver.log").open("xb") as log:
        proc = subprocess.Popen(["gzserver", "--seed", "2026", "--iters", "300", str(world)],
                                env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                if trace.exists():
                    with trace.open("rb") as data:
                        data.seek(max(0, trace.stat().st_size - 200_000))
                        if b'"i":300,' in data.read():
                            break
                if proc.poll() is not None:
                    raise RuntimeError(f"{world}: gzserver exited before physics step 300")
                time.sleep(0.05)
            else:
                raise TimeoutError(f"{world}: physics step 300 did not arrive")
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
    rows = [json.loads(line) for line in trace.read_text().splitlines()]
    result = measure_trial(rows, 0, 250_000_000, (0, 0), True)
    if not result["contact_valid"]:
        raise RuntimeError(f"{out}: {result}")
    expected = fixture[-1] if fixture else None
    types = {event["type"] for event in result["events"]}
    assert (expected in types) if expected else not types, (case, types)
    assert any(row["ground_support_pairs"] > 0 for row in rows), case
    if case in {"wall_near_miss", "mesh_near_miss"}:
        assert result["near_miss_count"] == 1, result
    if case == "wheel_debris":
        assert any("wheel_" in part for event in result["events"] for part in event["parts"]), result
    if expected:
        assert result["peak_normal_force_n"] > 0 and result["normal_impulse_ns"] > 0, result
    if case == "moving_obstacle":
        assert any((point["normal_approach_mps"] or 0) > 0.1
                   for row in rows for pair in row["pairs"] if pair["other"] == fixture[0]
                   for point in pair["points"]), result
    (out / "trial.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(case, rtf, result["event_count"], result["contact_duration_s"],
          result["minimum_clearance_m"], result["near_miss_count"], flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("plugin", type=Path)
    parser.add_argument("--gz-port", type=int, required=True)
    parser.add_argument("--case", action="append", choices=FIXTURES,
                        help="Run only the selected fixture, repeatable")
    args = parser.parse_args()
    with socket.socket() as port:
        port.bind(("127.0.0.1", args.gz_port))
    args.root.mkdir()
    results = {}
    for case in args.case or FIXTURES:
        first = run_case(args.root.resolve(), args.plugin.resolve(), args.gz_port, case, 1)
        fast = run_case(args.root.resolve(), args.plugin.resolve(), args.gz_port, case, 4)
        for metric in ("event_count", "contact_duration_s", "near_miss_count"):
            assert first[metric] == fast[metric], (case, metric, first[metric], fast[metric])
        results[case] = {"rtf1": first, "rtf4": fast}
    with (args.root / "fixture_comparison.json").open("x") as file:
        json.dump(results, file, indent=2, allow_nan=False)


if __name__ == "__main__":
    main()
