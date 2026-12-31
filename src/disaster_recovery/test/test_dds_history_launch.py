"""Verify startup without launching any motor driver."""
import importlib.util
from pathlib import Path

import pytest

launch = pytest.importorskip('launch')
pytest.importorskip('launch_ros')
BASE = Path(__file__).resolve().parents[1]
PROFILE = BASE / 'launch' / 'robot_onboard_real.launch.py'


def test_real_profile_starts_one_recorder_with_opt_out(monkeypatch):
    spec = importlib.util.spec_from_file_location('real_profile', PROFILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name: str(BASE))
    context = launch.LaunchContext()
    found = []
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, launch.actions.DeclareLaunchArgument):
            entity.execute(context)
        elif hasattr(entity, 'node_executable'):
            name = entity.node_executable
            if not isinstance(name, str):
                name = ''.join(part.perform(context) for part in name)
            if name == 'dds_history':
                found.append(entity)
    assert len(found) == 1
    assert found[0].condition.evaluate(context)
    context.launch_configurations['enable_dds_history'] = 'false'
    assert not found[0].condition.evaluate(context)


def test_recorder_is_packaged_and_covered_by_the_existing_stop_check():
    assert 'dds_history = disaster_recovery.dds_history:main' in (BASE / 'setup.py').read_text()
    for path in ('start_all.sh', 'stop_all.sh'):
        assert 'lib/disaster_recovery/dds_history' in (BASE.parents[1] / 'scripts' / 'rpi' / path).read_text()
