"""Byte-for-byte checks for the optional 416 BGR to CHW converter."""
import importlib
import sys

import numpy as np
import pytest

from disaster_recovery import onboard_yolo_runtime as rt


def test_opt_in_falls_back_when_extension_is_unavailable(monkeypatch):
    monkeypatch.setitem(sys.modules, 'disaster_recovery._yolo_input', None)
    with pytest.warns(RuntimeWarning, match='NumPy'):
        assert rt.select_preprocessor(True) is rt.preprocess
    assert rt.select_preprocessor(False) is rt.preprocess


def extension():
    try:
        return importlib.import_module('disaster_recovery._yolo_input')
    except ModuleNotFoundError:
        pytest.skip('optional extension not built')


def test_native_input_matches_reference():
    extension()
    native = rt.select_preprocessor(True)
    assert native is not rt.preprocess
    rng = np.random.default_rng(42)
    for w, h in ((640, 480), (480, 640), (416, 416), (471, 333), (1, 1), (257, 82)):
        b = rng.integers(0, 256, (h, w, 3), dtype=np.uint8)
        for img in (b, b[:, ::-1]):
            ref, expected = rt.preprocess(img, 416)
            arr, pad = native(img, 416)
            assert pad == expected
            assert arr.shape == (3, 416, 416) and arr.dtype == np.float32
            assert arr.flags.c_contiguous and arr.flags.writeable
            assert arr.tobytes() == ref.tobytes()


@pytest.mark.parametrize('native,size', [(False, 320), (False, 416), (True, 416)])
def test_single_bgr_pixel_expands_without_opencv_resize(monkeypatch, native, size):
    # The Pi's OpenCV 4.5.4 fails inside Mat for every enlargement of a 1x1 BGR pixel.
    if native:
        extension()
    convert = rt.select_preprocessor(native)
    if native:
        assert convert is not rt.preprocess
    pixel = np.array([[[17, 75, 220]]], dtype=np.uint8)
    monkeypatch.setattr(rt.cv2, 'resize', lambda *a, **kw: pytest.fail('1x1 passed to OpenCV'))
    chw, _ = convert(pixel[:, ::-1], size)
    assert chw.shape == (3, size, size) and chw.flags.c_contiguous
    expected = np.array([220, 75, 17], dtype=np.float32) / np.float32(255)
    assert np.all(chw == expected[:, None, None])


def test_native_input_invalid_and_fallback():
    pack = extension().pack
    for src in (np.zeros((1, 1, 3), np.float32), np.ones((3, 3, 2), np.uint8),
                np.ones((4, 4, 3), np.uint8)[:, ::-1], np.zeros((0, 1, 3), np.uint8),
                np.zeros((417, 1, 3), np.uint8), np.zeros(3, np.uint8)):
        with pytest.raises((BufferError, ValueError, TypeError)):
            pack(src, 0, 0)
    src = np.zeros((3, 3, 3), dtype=np.uint8)
    for x, y in ((-1, 0), (0, -1), (414, 0), (0, 414), (2**62, 0)):
        with pytest.raises((ValueError, OverflowError)):
            pack(src, x, y)
    for s in (320, 416):
        ref, lb = rt.preprocess(src, s)
        actual, pad = rt.select_preprocessor(True)(src, s)
        assert lb == pad and ref.tobytes() == actual.tobytes()


@pytest.mark.parametrize('broken', ['error', 'wrong'])
def test_bad_native_conversion_falls_back_before_first_frame(monkeypatch, broken):
    from types import SimpleNamespace

    def broken_pack(*args):
        if broken == 'error':
            raise RuntimeError('native conversion failed')
        return bytearray(416 * 416 * 3 * 4)

    monkeypatch.setitem(sys.modules, 'disaster_recovery._yolo_input', SimpleNamespace(pack=broken_pack))
    with pytest.warns(RuntimeWarning, match='NumPy'):
        assert rt.select_preprocessor(True) is rt.preprocess


def test_probe_checks_top_padding_as_well_as_side_padding(monkeypatch):
    from types import SimpleNamespace

    pack = extension().pack

    def broken_top(src, dx, dy):
        buf = pack(src, dx, dy)
        if dy:
            buf[0] ^= 1
        return buf

    monkeypatch.setitem(sys.modules, 'disaster_recovery._yolo_input', SimpleNamespace(pack=broken_top))
    with pytest.warns(RuntimeWarning, match='NumPy'):
        assert rt.select_preprocessor(True) is rt.preprocess


def test_box_pack_matches_rotated_opencv_area_including_odd_weights():
    from disaster_recovery.low_box_detector import prepare_rgb
    pack = extension().pack_box
    rng = np.random.default_rng(594)
    ramp = np.arange(640*480*3, dtype=np.uint8).reshape((480, 640, 3))
    for img in (ramp, 255-ramp, rng.integers(0, 256, ramp.shape, np.uint8),
                np.zeros_like(ramp), np.full_like(ramp, 255)):
        expected = prepare_rgb(np.rot90(img))
        assert pack(img) == expected.tobytes()
    for bad in (ramp[:300], ramp[:, ::-1], ramp[:, :, 1], ramp.astype(np.int8)):
        with pytest.raises((BufferError, TypeError, ValueError)):
            pack(bad)


def test_box_pack_probes_before_selecting_optional_module(monkeypatch):
    from disaster_recovery import low_box_detector as box
    from types import SimpleNamespace
    assert box.camera_packer() is extension().pack_box
    broken = SimpleNamespace(pack_box=lambda image: bytearray(256*192*3*4))
    monkeypatch.setitem(sys.modules, 'disaster_recovery._yolo_input', broken)
    assert box.camera_packer() is None
    monkeypatch.setitem(sys.modules, 'disaster_recovery._yolo_input', None)
    assert box.camera_packer() is None
