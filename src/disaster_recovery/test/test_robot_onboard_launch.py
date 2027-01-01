"""Where robot_onboard_real.launch.py runs the controller and the onboard YOLO on the four cores of the Pi (#158)."""
import importlib.util
import os
from pathlib import Path
from typing import Any, List, Set

import pytest

launch = pytest.importorskip('launch')
pytest.importorskip('launch_ros')
FILE = Path(__file__).resolve().parents[1] / 'launch' / 'robot_onboard_real.launch.py'


def prefixes(monkeypatch: pytest.MonkeyPatch, cores: Set[int], yolo: str) -> List[str]:
    """What stands before the commands of the controller and of the YOLO node on a computer with these cores."""
    monkeypatch.setattr(os, 'sched_getaffinity', lambda pid: cores, raising=False)
    spec = importlib.util.spec_from_file_location('onboard_launch', FILE)
    assert spec is not None and spec.loader is not None
    module: Any = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name: str(FILE.parents[1]))
    context = launch.LaunchContext()
    context.launch_configurations['enable_onboard_yolo'] = yolo
    nodes: List[Any] = []
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, launch.actions.DeclareLaunchArgument):
            entity.execute(context)
        elif isinstance(entity, launch.actions.OpaqueFunction):
            nodes += entity.execute(context) or []
        else:
            nodes.append(entity)
    found = {}
    for node in nodes:
        name = node.node_executable
        name = name if isinstance(name, str) else ''.join(part.perform(context) for part in name)
        found[name] = ''.join(part.perform(context) for part in node.process_description.prefix or [])
    return [found['recovery_controller'], found['onboard_yolo_ncnn_node']]


def test_the_controller_goes_before_yolo_on_the_core_of_its_first_thread(monkeypatch: pytest.MonkeyPatch) -> None:
    controller, yolo = prefixes(monkeypatch, {0, 1, 2, 3}, 'true')
    assert controller == 'env OPENBLAS_NUM_THREADS=1 taskset -c 2'
    assert yolo == "env GOMP_CPU_AFFINITY='2 3' nice -n 9"


def test_without_yolo_or_on_another_computer_the_controller_runs_anywhere(monkeypatch: pytest.MonkeyPatch) -> None:
    assert prefixes(monkeypatch, {0, 1, 2, 3}, 'false')[0] == ''
    assert prefixes(monkeypatch, set(range(8)), 'true') == ['', '']
