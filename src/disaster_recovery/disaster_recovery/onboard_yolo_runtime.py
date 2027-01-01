"""Run an exported YOLO26n NCNN model the way the robot does: pure ncnn, FP32 only, letterbox to 416 (#56).

Moved here from scripts/yolo/ncnn_runner.py so the onboard node can import it; the script now re-exports it. ncnn is
imported only inside NcnnDetector, after set_thread_env(), so the manifest checks run where ncnn is not installed.
"""
import importlib
import json
import os
import warnings
from typing import Any, Callable, Dict, Mapping, Optional, Tuple

import cv2
import numpy as np

from disaster_recovery import onboard_yolo_decode as dec

EXPECTED_NAMES: Dict[int, str] = {0: 'low_obstacle', 1: 'person'}
MANIFEST_NAME = 'export_manifest.json'


def load_manifest(model_dir: str) -> Dict[str, Any]:
    """The export manifest of an NCNN model folder; FileNotFoundError when it is missing."""
    with open(os.path.join(model_dir, MANIFEST_NAME), encoding='utf-8') as f:
        manifest: Dict[str, Any] = json.load(f)
    return manifest


def check_manifest(manifest: Mapping[str, Any], imgsz: int = 416,
                   names: Mapping[int, str] = EXPECTED_NAMES) -> Optional[str]:
    """None when the manifest is the model the node expects, else an error text that names the wrong field."""
    if not isinstance(manifest, Mapping):
        return f"manifest is {type(manifest).__name__}, expected mapping"
    raw_imgsz = manifest.get('imgsz', -1)
    if isinstance(raw_imgsz, bool):
        return f"imgsz is {raw_imgsz!r}, expected {imgsz}"
    try:
        got_imgsz = int(raw_imgsz)
    except (TypeError, ValueError):
        return f"imgsz is {raw_imgsz!r}, expected {imgsz}"
    if got_imgsz != int(imgsz):
        return f"imgsz is {raw_imgsz!r}, expected {imgsz}"
    if manifest.get('precision') != 'fp32':
        return f"precision is {manifest.get('precision')!r}, expected 'fp32'"
    raw_names = manifest.get('names')
    if not isinstance(raw_names, Mapping):
        return f"names is {raw_names!r}, expected {dict(names)}"
    try:
        got_names = {int(k): str(v) for k, v in raw_names.items()}
    except (TypeError, ValueError):
        return f"names are {raw_names!r}, expected {dict(names)}"
    if got_names != dict(names):
        return f"names are {got_names}, expected {dict(names)}"
    for key in ('input_blobs', 'output_blobs'):
        blobs = manifest.get(key)
        if not isinstance(blobs, (list, tuple)) or len(blobs) != 1:
            return f"{key} is {blobs!r}, expected exactly one blob"
    return None


def set_thread_env(num_threads: int) -> None:
    """Thread counts for OpenMP and the BLAS libraries, set before ncnn is imported; values already set stay."""
    os.environ.setdefault('OMP_NUM_THREADS', str(int(num_threads)))
    os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
    os.environ.setdefault('MKL_NUM_THREADS', '1')


def _resize_for_letterbox(bgr: np.ndarray, lb: dec.Letterbox) -> np.ndarray:
    # OpenCV 4.5.4 on Pi rejects even contiguous 1x1 BGR inputs when enlarged.
    # Linear interpolation of a single pixel is constant in every channel.
    if bgr.shape[:2] == (1, 1):
        return np.broadcast_to(bgr, (lb.new_h, lb.new_w, *bgr.shape[2:])).copy()
    return cv2.resize(bgr, (lb.new_w, lb.new_h), interpolation=cv2.INTER_LINEAR)


def preprocess(bgr: np.ndarray, imgsz: int) -> Tuple[np.ndarray, dec.Letterbox]:
    """BGR frame -> (3, imgsz, imgsz) float32 RGB in [0, 1] on a 114-grey letterbox canvas."""
    h, w = bgr.shape[:2]
    lb = dec.letterbox_params(w, h, imgsz)
    canvas = np.full((imgsz, imgsz, 3), 114, np.uint8)
    if (lb.new_w, lb.new_h) == (w, h):
        resized = bgr
    else:
        resized = _resize_for_letterbox(bgr, lb)
    canvas[lb.pad_y:lb.pad_y + lb.new_h, lb.pad_x:lb.pad_x + lb.new_w] = resized
    chw = canvas[:, :, ::-1].transpose(2, 0, 1).astype(np.float32) / 255.0
    return np.ascontiguousarray(chw), lb


def select_preprocessor(native: bool) -> Callable[[np.ndarray, int], Tuple[np.ndarray, dec.Letterbox]]:
    """Select once at model load. The built-in NumPy path remains available without a C++ compiler."""
    if not native:
        return preprocess

    def native_preprocess(bgr: np.ndarray, imgsz: int) -> Tuple[np.ndarray, dec.Letterbox]:
        if imgsz != 416 or bgr.dtype != np.uint8 or bgr.ndim != 3 or bgr.shape[2] != 3:
            return preprocess(bgr, imgsz)
        h, w = bgr.shape[:2]
        lb = dec.letterbox_params(w, h, imgsz)
        if (lb.new_w, lb.new_h) == (w, h):
            resized = np.ascontiguousarray(bgr)
        else:
            resized = _resize_for_letterbox(bgr, lb)
        buf = pack(resized, lb.pad_x, lb.pad_y)
        return np.frombuffer(buf, dtype=np.float32).reshape(3, imgsz, imgsz), lb

    try:
        pack = importlib.import_module('disaster_recovery._yolo_input').pack
        # Verify all levels, channel order and both borders before handing frames to the worker.
        data = np.arange(416 * 312 * 3, dtype=np.uint8)
        for shape in ((416, 312, 3), (312, 416, 3)):
            probe = data.reshape(shape)
            got, _ = native_preprocess(probe, 416)
            expected, _ = preprocess(probe, 416)
            if not np.array_equal(got.view(np.uint32), expected.view(np.uint32)):
                raise ValueError('input conversion differs from the reference')
    except (ImportError, AttributeError, BufferError, OSError, TypeError, ValueError, RuntimeError) as exc:
        warnings.warn(f'Native YOLO input unavailable, using NumPy: {exc}', RuntimeWarning, stacklevel=2)
        return preprocess
    return native_preprocess


class NcnnDetector:
    """One NCNN net in FP32 (fp16 packed/storage/arithmetic and bf16 off, no Vulkan)."""

    def __init__(self, model_dir: str, threads: int = 2):
        set_thread_env(threads)
        import ncnn

        manifest = load_manifest(model_dir)
        self.imgsz = int(manifest["imgsz"])
        self.names: Dict[int, str] = {int(k): str(v) for k, v in manifest["names"].items()}
        self.nc = len(self.names)
        self.input_blob = manifest["input_blobs"][0]
        self.output_blob = manifest["output_blobs"][0]
        self.net = ncnn.Net()
        opt = self.net.opt
        opt.num_threads = int(threads)
        opt.use_vulkan_compute = False
        opt.use_fp16_packed = False
        opt.use_fp16_storage = False
        opt.use_fp16_arithmetic = False
        opt.use_bf16_storage = False
        if self.net.load_param(os.path.join(model_dir, "model.ncnn.param")) or \
                self.net.load_model(os.path.join(model_dir, "model.ncnn.bin")):
            raise RuntimeError(f"ncnn could not load the model in {model_dir}")
        self._ncnn = ncnn
        self._preprocess = select_preprocessor(os.environ.get('TB3_YOLO_NATIVE') == '1')

    def raw(self, chw: np.ndarray) -> np.ndarray:
        """The output blob as ncnn returns it (shape not normalised)."""
        with self.net.create_extractor() as ex:
            ex.input(self.input_blob, self._ncnn.Mat(chw))
            ret, out = ex.extract(self.output_blob)
        if ret != 0:
            raise RuntimeError(f"ncnn extract({self.output_blob}) returned {ret}")
        return np.array(out)

    def warmup(self) -> Optional[str]:
        """One inference on a 114-grey frame; an error text unless the output is (anchor_count(imgsz), 4 + nc)."""
        chw = np.full((3, self.imgsz, self.imgsz), 114.0 / 255.0, np.float32)
        try:
            out = dec.normalize_raw_output(self.raw(chw), self.nc, self.imgsz)
        except (RuntimeError, ValueError) as e:
            return f"warmup failed: {e}"
        want = (dec.anchor_count(self.imgsz), 4 + self.nc)
        if out.shape != want:
            return f"warmup output shape {out.shape}, expected {want}"
        return None

    def detect(self, bgr: np.ndarray, conf_thres: float = 0.25, iou_thres: float = 0.7,
               max_det: int = 100) -> np.ndarray:
        chw, lb = self._preprocess(bgr, self.imgsz)
        raw = dec.normalize_raw_output(self.raw(chw), self.nc, self.imgsz)
        h, w = bgr.shape[:2]
        return dec.decode_detections(raw, conf_thres, iou_thres, lb, w, h, max_det=max_det)

    def detect_path(self, path: str, conf_thres: float = 0.25, iou_thres: float = 0.7) -> np.ndarray:
        bgr = cv2.imread(path, cv2.IMREAD_COLOR)
        if bgr is None:
            raise RuntimeError(f"cannot read {path}")
        return self.detect(bgr, conf_thres, iou_thres)
