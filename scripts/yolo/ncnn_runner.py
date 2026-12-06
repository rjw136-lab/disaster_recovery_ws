"""Run an exported YOLO26n NCNN model the way the robot will: pure ncnn, FP32 only, letterbox to 416.

Shared by check_ncnn_output.py and eval_empty_scene_fp.py. The runtime lives in the package module
disaster_recovery.onboard_yolo_runtime (and the decoding in onboard_yolo_decode), which the onboard node imports;
this file re-exports them and puts the repository's package folder on sys.path when the package is not importable.
"""
import os
import sys

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "src", "disaster_recovery"))
try:
    from disaster_recovery import onboard_yolo_runtime
except ImportError:
    sys.path.insert(0, _PKG)
    from disaster_recovery import onboard_yolo_runtime

dec = onboard_yolo_runtime.dec
preprocess = onboard_yolo_runtime.preprocess
NcnnDetector = onboard_yolo_runtime.NcnnDetector

__all__ = ["dec", "preprocess", "NcnnDetector"]
