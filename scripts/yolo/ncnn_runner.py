"""Run an exported YOLO26n NCNN model the way the robot will: pure ncnn, FP32 only, letterbox to 416.

Shared by check_ncnn_output.py and eval_empty_scene_fp.py. The decoding lives in the package module
disaster_recovery.onboard_yolo_decode, which the onboard node will import too; this file puts the repository's
package folder on sys.path when the package is not importable.
"""
import json
import os
import sys
from typing import Dict, Tuple

import cv2
import numpy as np

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "src", "disaster_recovery"))
try:
    from disaster_recovery import onboard_yolo_decode as dec
except ImportError:
    sys.path.insert(0, _PKG)
    from disaster_recovery import onboard_yolo_decode as dec


def preprocess(bgr: np.ndarray, imgsz: int) -> Tuple[np.ndarray, dec.Letterbox]:
    """BGR frame -> (3, imgsz, imgsz) float32 RGB in [0, 1] on a 114-grey letterbox canvas."""
    h, w = bgr.shape[:2]
    lb = dec.letterbox_params(w, h, imgsz)
    canvas = np.full((imgsz, imgsz, 3), 114, np.uint8)
    if (lb.new_w, lb.new_h) == (w, h):
        resized = bgr
    else:
        resized = cv2.resize(bgr, (lb.new_w, lb.new_h), interpolation=cv2.INTER_LINEAR)
    canvas[lb.pad_y:lb.pad_y + lb.new_h, lb.pad_x:lb.pad_x + lb.new_w] = resized
    chw = canvas[:, :, ::-1].transpose(2, 0, 1).astype(np.float32) / 255.0
    return np.ascontiguousarray(chw), lb


class NcnnDetector:
    """One NCNN net in FP32 (fp16 packed/storage/arithmetic and bf16 off, no Vulkan)."""

    def __init__(self, model_dir: str, threads: int = 2):
        import ncnn

        with open(os.path.join(model_dir, "export_manifest.json"), encoding="utf-8") as f:
            manifest = json.load(f)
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

    def raw(self, chw: np.ndarray) -> np.ndarray:
        """The output blob as ncnn returns it (shape not normalised)."""
        with self.net.create_extractor() as ex:
            ex.input(self.input_blob, self._ncnn.Mat(chw))
            ret, out = ex.extract(self.output_blob)
        if ret != 0:
            raise RuntimeError(f"ncnn extract({self.output_blob}) returned {ret}")
        return np.array(out)

    def detect(self, bgr: np.ndarray, conf_thres: float = 0.25, iou_thres: float = 0.7,
               max_det: int = 100) -> np.ndarray:
        chw, lb = preprocess(bgr, self.imgsz)
        raw = dec.normalize_raw_output(self.raw(chw), self.nc, self.imgsz)
        h, w = bgr.shape[:2]
        return dec.decode_detections(raw, conf_thres, iou_thres, lb, w, h, max_det=max_det)

    def detect_path(self, path: str, conf_thres: float = 0.25, iou_thres: float = 0.7) -> np.ndarray:
        bgr = cv2.imread(path, cv2.IMREAD_COLOR)
        if bgr is None:
            raise RuntimeError(f"cannot read {path}")
        return self.detect(bgr, conf_thres, iou_thres)
