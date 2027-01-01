"""Check both consumers of the optional wheel-first installation without touching the live robot."""
from pathlib import Path
import shutil
import subprocess

import pytest
import yaml

from disaster_recovery.camera_mount import load_camera_mount


def test_front_drive_calibration_keeps_host_and_controller_in_one_frame(tmp_path):
    root = Path(__file__).resolve().parents[3]
    cfg = Path('src/disaster_recovery/config')
    dst = tmp_path / cfg
    dst.mkdir(parents=True)
    for name in ('onboard_yolo_params.yaml', 'lidar_mount.yaml', 'recovery_params_real.yaml'):
        shutil.copyfile(root / cfg / name, dst / name)

    def controller():
        return yaml.safe_load((dst / 'recovery_params_real.yaml').read_text())['recovery_controller']['ros__parameters']

    original = controller()
    patch = root / 'scripts/rpi/front-drive-calibration.patch'
    subprocess.run(['git', 'apply', str(patch)], cwd=tmp_path, check=True)
    host = load_camera_mount(str(dst / 'onboard_yolo_params.yaml'))
    actual = controller()
    assert actual == dict(original, pre_disconnect_scan_offset_x_m=-0.032, lidar_offset_y_m=0.0,
                          lidar_yaw_deg=0.0, cbf_front_offset_m=0.020, cbf_rear_offset_m=0.060)
    assert host.lidar == pytest.approx((-0.032, 0.0, 0.0))
    assert host.t_foot_cam[:3, 3] == pytest.approx((0.029, 0.009, 0.117))
    subprocess.run(['git', 'apply', '--reverse', str(patch)], cwd=tmp_path, check=True)
    for name in ('lidar_mount.yaml', 'recovery_params_real.yaml'):
        assert (dst / name).read_bytes() == (root / cfg / name).read_bytes()
