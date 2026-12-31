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
