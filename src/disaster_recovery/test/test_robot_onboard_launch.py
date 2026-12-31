"""Where robot_onboard_real.launch.py runs the controller and the onboard YOLO on the four cores of the Pi (#158)."""
import importlib.util
import os
from pathlib import Path
from typing import Any, List, Set

import pytest

launch = pytest.importorskip('launch')
pytest.importorskip('launch_ros')
FILE = Path(__file__).resolve().parents[1] / 'launch' / 'robot_onboard_real.launch.py'


def prefixes(monkeypatch: pytest.MonkeyPatch, cores: Set[int], yolo: str,
             native: str = 'false', env=None, box=False, details=None) -> List[str]:
    """What stands before the commands of the controller and of the YOLO node on a computer with these cores."""
    monkeypatch.setattr(os, 'sched_getaffinity', lambda pid: cores, raising=False)
    spec = importlib.util.spec_from_file_location('onboard_launch', FILE)
    assert spec is not None and spec.loader is not None
    module: Any = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name: str(FILE.parents[1]))
    context = launch.LaunchContext()
    context.launch_configurations['enable_onboard_yolo'] = yolo
    if native == 'true':
        context.launch_configurations['onboard_yolo_native'] = native
    if box:
        context.launch_configurations['low_box_model'] = 'private.onnx'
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
        if env is not None and name == 'onboard_yolo_ncnn_node':
            for key, value in node.process_description.additional_env or []:
                name_key = launch.utilities.perform_substitutions(context, key)
                env[name_key] = launch.utilities.perform_substitutions(context, value)
        found[name] = ''.join(part.perform(context) for part in node.process_description.prefix or [])
    if details is not None:
        details.update(found)
    return [found['recovery_controller'], found['onboard_yolo_ncnn_node']]


def test_the_controller_goes_before_yolo_on_the_core_of_its_first_thread(monkeypatch: pytest.MonkeyPatch) -> None:
    controller, yolo = prefixes(monkeypatch, {0, 1, 2, 3}, 'true')
    assert controller == 'env OPENBLAS_NUM_THREADS=1 taskset -c 2'
    assert yolo == "env GOMP_CPU_AFFINITY='2 3' nice -n 9"


def test_without_yolo_or_on_another_computer_the_controller_runs_anywhere(monkeypatch: pytest.MonkeyPatch) -> None:
    assert prefixes(monkeypatch, {0, 1, 2, 3}, 'false')[0] == ''
    assert prefixes(monkeypatch, set(range(8)), 'true') == ['', '']


def test_native_yolo_only_changes_detector_process(monkeypatch):
    env = {}
    controller, detector = prefixes(monkeypatch, {0, 1, 2, 3}, 'true', 'true', env)
    assert controller == 'env OPENBLAS_NUM_THREADS=1 taskset -c 2'
    assert env == {'TB3_YOLO_NATIVE': '1', 'OMP_WAIT_POLICY': 'PASSIVE'}
    assert "GOMP_CPU_AFFINITY='2 3'" in detector and 'nice -n 9' in detector


def test_launch_default_overrides_inherited_native_selector(monkeypatch):
    monkeypatch.setenv('TB3_YOLO_NATIVE', '1')
    env = dict(os.environ)
    prefixes(monkeypatch, {0, 1, 2, 3}, 'true', env=env)
    assert env['TB3_YOLO_NATIVE'] == '0'


def test_dual_detector_profile_prioritizes_recovery_on_four_cores(monkeypatch):
    env, details = {}, {}
    controller, yolo = prefixes(monkeypatch, set(range(4)), 'true', env=env, box=True, details=details)
    assert controller == 'env OPENBLAS_NUM_THREADS=1 taskset -c 2'
    assert yolo == "env GOMP_CPU_AFFINITY='2 3' nice -n 17"
    assert env == {'TB3_YOLO_NATIVE': '1', 'OMP_WAIT_POLICY': 'PASSIVE'}
    assert 'taskset -c 1' in details['low_box_node']
    assert details['stream_gate_node'] == 'taskset -c 0'
    assert prefixes(monkeypatch, set(range(8)), 'true', box=True, details=details) == ['', '']
    assert not details['stream_gate_node'] and not details['low_box_node']
