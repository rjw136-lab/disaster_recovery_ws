"""Onboard YOLO26n stage 3, task 1: the NCNN runtime moved into the package (#56).

The node imports the runtime from the package; scripts/yolo/ncnn_runner.py only re-exports it. ncnn itself is not
needed here: the manifest checks and the thread environment run without it.
"""
import os
import sys

WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
for _path in (os.path.join(WS_ROOT, 'scripts', 'yolo'), os.path.join(WS_ROOT, 'src', 'disaster_recovery')):
    if _path not in sys.path:
        sys.path.insert(0, _path)


def _stage2_manifest():
    """The fields of runs/v1_public_e100/weights/best_ncnn_model/export_manifest.json the node relies on."""
    return {
        'imgsz': 416,
        'precision': 'fp32',
        'names': {'0': 'low_obstacle', '1': 'person'},
        'nc': 2,
        'input_blobs': ['in0'],
        'output_blobs': ['out0'],
    }


def test_check_manifest_accepts_stage2_manifest():
    from disaster_recovery.onboard_yolo_runtime import check_manifest

    assert check_manifest(_stage2_manifest()) is None


def test_check_manifest_rejects_wrong_size_precision_names_blobs():
    """Each wrong field gives a non-empty error that names the field."""
    from disaster_recovery.onboard_yolo_runtime import check_manifest

    cases = {
        'imgsz': {'imgsz': 320},
        'precision': {'precision': 'fp16'},
        'names': {'names': {'0': 'person', '1': 'low_obstacle'}},
        'output_blobs': {'output_blobs': ['out0', 'out1']},
        'input_blobs': {'input_blobs': []},
    }
    for field, change in cases.items():
        manifest = _stage2_manifest()
        manifest.update(change)
        err = check_manifest(manifest)
        assert err and field in err, (field, err)


def test_set_thread_env_keeps_existing_values(monkeypatch):
    from disaster_recovery.onboard_yolo_runtime import set_thread_env

    monkeypatch.setenv('OMP_NUM_THREADS', '4')
    monkeypatch.delenv('OPENBLAS_NUM_THREADS', raising=False)
    monkeypatch.delenv('MKL_NUM_THREADS', raising=False)

    set_thread_env(2)

    assert os.environ['OMP_NUM_THREADS'] == '4'
    assert os.environ['OPENBLAS_NUM_THREADS'] == '1'
    assert os.environ['MKL_NUM_THREADS'] == '1'
    monkeypatch.delenv('OMP_NUM_THREADS')
    set_thread_env(2)
    assert os.environ['OMP_NUM_THREADS'] == '2'


def test_ncnn_runner_reexports():
    import ncnn_runner
    from disaster_recovery import onboard_yolo_decode, onboard_yolo_runtime

    assert ncnn_runner.preprocess is onboard_yolo_runtime.preprocess
    assert ncnn_runner.NcnnDetector is onboard_yolo_runtime.NcnnDetector
    assert ncnn_runner.dec is onboard_yolo_decode


def test_check_manifest_rejects_malformed_types():
    from typing import Any
    from disaster_recovery.onboard_yolo_runtime import check_manifest

    bad_root: Any = []
    assert check_manifest(bad_root)
    for field, change in (
        ('imgsz', {'imgsz': None}),
        ('imgsz', {'imgsz': True}),
        ('imgsz', {'imgsz': 'wide'}),
        ('names', {'names': ['low_obstacle', 'person']}),
        ('names', {'names': {'bad': 'low_obstacle'}}),
    ):
        manifest = _stage2_manifest()
        manifest.update(change)
        err = check_manifest(manifest)
        assert err and field in err, (field, change, err)
