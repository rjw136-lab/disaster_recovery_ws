"""The ROS 2 Humble in-place build also has to work on a host without a C++ linker."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest


def copy_build_inputs(tmp_path):
    pkg = Path(__file__).resolve().parents[1]
    shutil.copyfile(pkg / 'setup.py', tmp_path / 'setup.py')
    dst = tmp_path / 'disaster_recovery'
    dst.mkdir()
    for suffix in ('*.c', '*.cpp', '*.h', '__init__.py'):
        for f in (pkg / 'disaster_recovery').glob(suffix):
            shutil.copyfile(f, dst / f.name)
    return dst


@pytest.mark.skipif(os.name != 'posix' or not shutil.which('cc'), reason='needs a C toolchain')
def test_build_without_cxx_keeps_python_path(tmp_path):
    dst = copy_build_inputs(tmp_path)
    subprocess.run([sys.executable, 'setup.py', 'build_ext', '--inplace'], check=True, cwd=tmp_path,
                   env=dict(os.environ, CXX='/bin/false'), timeout=120)
    assert not list(dst.glob('_yolo_input*.so'))
    assert list(dst.glob('_fast_paths*.so'))


@pytest.mark.skipif(not shutil.which('c++'), reason='needs C++ for the initial build')
def test_failed_native_rebuild_cannot_report_a_stale_module_as_success(tmp_path):
    dst = copy_build_inputs(tmp_path)
    cmd = [sys.executable, 'setup.py', 'build_ext', '--inplace', '--force']
    subprocess.run(cmd, check=True, cwd=tmp_path, timeout=120)
    assert list(dst.glob('_yolo_input*.so'))
    bad = subprocess.run(cmd, cwd=tmp_path, env=dict(os.environ, CXX='/bin/false'), timeout=120)
    assert bad.returncode != 0


@pytest.mark.skipif(os.name != 'posix' or not shutil.which('cc'), reason='needs a C toolchain')
def test_broken_http_rebuild_cannot_silently_keep_an_old_server(tmp_path):
    import sysconfig
    dst = copy_build_inputs(tmp_path)
    stale = dst / ('_tb3_http' + sysconfig.get_config_var('EXT_SUFFIX'))
    stale.write_bytes(b'previous install')
    # The temporary package omits native/tb3_http.cpp. A clean install can fall back,
    # but an incremental install would otherwise keep loading the previous server.
    bad = subprocess.run([sys.executable, 'setup.py', 'build_ext', '--inplace', '--force'],
                         cwd=tmp_path, timeout=120)
    assert bad.returncode != 0
