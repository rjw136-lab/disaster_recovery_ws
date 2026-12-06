#!/usr/bin/env python3
"""Export trained YOLO26n weights to an FP32 NCNN model at imgsz 416 and record what came out.

Ultralytics exports through PNNX and turns the NMS-free head off for NCNN, so the model returns raw one-to-many
rows (see disaster_recovery/onboard_yolo_decode.py). FP16 and INT8 are not used: on the RPi 4 (Cortex-A72, no
FP16 arithmetic) mixed INT8/FP16 ran 1.5-2.2x slower than FP32 (Stopel et al., Energies 2026). The model folder
gets export_manifest.json: input and output blob names read from the .param file, sha256 of the weights and of
the model files, classes, imgsz and the ncnn, pnnx and Ultralytics versions.

Needs the ncnn and pnnx Python packages (pnnx pinned by Ultralytics, 20260526 for 8.4.212). Install them into a
folder of their own instead of the container's site-packages and turn Ultralytics' auto-install off, e.g.
  pip install --target /hdd/pydeps/ncnn_export ncnn==1.0.20261020 pnnx==20260526
  YOLO_AUTOINSTALL=False PYTHONPATH=/hdd/pydeps/ncnn_export python3 scripts/yolo/export_ncnn_fp32.py --weights best.pt
"""
import argparse
import hashlib
import json
import os
import sys
from typing import Dict, List, Optional, Tuple

IMGSZ = 416
NCNN_MAGIC = "7767517"


def read_param_io(param_path: str) -> Tuple[List[str], List[str]]:
    """(input blobs, output blobs) of an NCNN .param file: Input layers' blobs, and blobs no layer consumes."""
    with open(param_path, encoding="utf-8") as f:
        lines = [ln.split() for ln in f.read().splitlines() if ln.strip()]
    if not lines or lines[0] != [NCNN_MAGIC]:
        raise ValueError(f"{param_path}: not an NCNN param file (magic {lines[0] if lines else None})")
    inputs: List[str] = []
    produced: List[str] = []
    consumed = set()
    for parts in lines[2:]:
        kind, n_in, n_out = parts[0], int(parts[2]), int(parts[3])
        bottoms, tops = parts[4:4 + n_in], parts[4 + n_in:4 + n_in + n_out]
        consumed.update(bottoms)
        produced.extend(tops)
        if kind == "Input":
            inputs.extend(tops)
    return inputs, [b for b in produced if b not in consumed and b not in inputs]


def sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", required=True, help="trained .pt (best.pt of a train_yolo26n_416.py run)")
    return ap.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    import ncnn
    import pnnx
    import ultralytics
    from ultralytics import YOLO

    model = YOLO(args.weights)
    out_dir = str(model.export(format="ncnn", imgsz=IMGSZ, half=False, quantize=None, batch=1, dynamic=False,
                               device="cpu"))
    param, binf = os.path.join(out_dir, "model.ncnn.param"), os.path.join(out_dir, "model.ncnn.bin")
    inputs, outputs = read_param_io(param)
    names: Dict[int, str] = {int(k): str(v) for k, v in model.names.items()}
    manifest = {
        "weights": os.path.abspath(args.weights),
        "weights_sha256": sha256(args.weights),
        "param_sha256": sha256(param),
        "bin_sha256": sha256(binf),
        "imgsz": IMGSZ,
        "precision": "fp32",
        "names": names,
        "nc": len(names),
        "input_blobs": inputs,
        "output_blobs": outputs,
        "ncnn": ncnn.__version__,
        "pnnx": pnnx.__version__,
        "ultralytics": ultralytics.__version__,
    }
    with open(os.path.join(out_dir, "export_manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)
    print(json.dumps(manifest, indent=2))
    if len(inputs) != 1 or len(outputs) != 1:
        print(f"expected one input and one output blob, got {inputs} -> {outputs}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
