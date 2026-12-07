#!/usr/bin/env python3
"""Fit the camera's height, pitch, yaw and roll from floor tape marks (onboard YOLO26n stage 3, #56, design §7).

Input: a CSV with one row per tape mark, columns u,v (the tape centre in the photo, pixels) and x_m,y_m (where the
tape is, in base_footprint: metres ahead of and to the left of the wheel axle centre). The lens offset ahead of the
axle (camera_offset_x_m) is fixed from the tape-measure value. The fit minimises, like the design asks, the squared
distance between the floor point the node would compute for (u, v) and the tape position (Gauss-Newton, numerical
Jacobian). It first fits the pixel reprojection of the tape positions, which is defined for every guess, so a mark
that starts above the horizon of the initial guess does not stop it.

Pass: every mark within 2 m has a ground residual of 3 cm or less; otherwise the lens distortion needs calibrating.

Click the tape centres on the photo as collect_tb3_frames.py saved it. The camera is mounted sideways (#18), so the
CLI turns the marks and the photo upright by rotation_angle (from the params YAML, 270 on the robot) exactly as the
node turns its frames, fits on the upright image and draws on it.

  python3 scripts/yolo/fit_camera_extrinsics.py --marks tape.csv --image frame.jpg --out-png fit.png \
      --offset-x 0.04 --json fit.json
"""
import argparse
import csv
import json
import math
import os
import sys
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "src", "disaster_recovery"))
try:
    from disaster_recovery import onboard_yolo_geometry as geo
    from disaster_recovery.semantic_mapper_core import CameraIntrinsics
except ImportError:
    sys.path.insert(0, _PKG)
    from disaster_recovery import onboard_yolo_geometry as geo
    from disaster_recovery.semantic_mapper_core import CameraIntrinsics

Mark = Tuple[float, float, float, float]
COLUMNS = ("u", "v", "x_m", "y_m")
PASS_RESIDUAL_M = 0.03
PASS_WITHIN_M = 2.0
DEFAULT_PARAMS = os.path.join(_PKG, "config", "onboard_yolo_params.yaml")
# Guards wide open while fitting: the node's guards are about detections, not about tape marks.
_FIT_GUARDS = geo.GroundGuards(min_depression_deg=1e-6, min_range_m=0.0, max_range_m=1e6, bottom_margin_px=0)
_STEPS = np.array([1e-6, 1e-5, 1e-5, 1e-5])  # numerical Jacobian steps: metres, degrees, degrees, degrees


def load_marks(csv_path: str) -> List[Mark]:
    """Rows (u, v, x_m, y_m); ValueError when a column is missing or there is no row."""
    with open(csv_path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        missing = [c for c in COLUMNS if c not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f"{csv_path}: missing column(s) {', '.join(missing)}; need {','.join(COLUMNS)}")
        marks = [(float(r["u"]), float(r["v"]), float(r["x_m"]), float(r["y_m"])) for r in reader]
    if not marks:
        raise ValueError(f"{csv_path}: no marks")
    return marks


def _projector(theta: np.ndarray, intrinsics: CameraIntrinsics, dist: Sequence[float], offset_x_m: float,
               offset_y_m: float) -> geo.GroundProjector:
    ext = geo.CameraExtrinsics(height_m=float(theta[0]), pitch_deg=float(theta[1]), yaw_deg=float(theta[2]),
                               offset_x_m=offset_x_m, offset_y_m=offset_y_m, roll_deg=float(theta[3]))
    return geo.GroundProjector(intrinsics, dist, ext, _FIT_GUARDS)


def _undistorted_pixels(marks: Sequence[Mark], intrinsics: CameraIntrinsics, dist: Sequence[float]) -> np.ndarray:
    """The marks' pixels as an ideal pinhole camera would see them (same as the input when there is no distortion)."""
    uv = np.array([[m[0], m[1]] for m in marks], dtype=np.float64)
    if not np.any(np.asarray(dist, dtype=np.float64) != 0.0):
        return uv
    k = intrinsics
    cam = np.array([[k.fx, 0.0, k.cx], [0.0, k.fy, k.cy], [0.0, 0.0, 1.0]])
    norm = cv2.undistortPoints(uv.reshape(-1, 1, 2), cam, np.asarray(dist, dtype=np.float64)).reshape(-1, 2)
    return np.column_stack([k.fx * norm[:, 0] + k.cx, k.fy * norm[:, 1] + k.cy])


def ground_residuals(marks: Sequence[Mark], intrinsics: CameraIntrinsics, dist: Sequence[float],
                     ext: geo.CameraExtrinsics) -> np.ndarray:
    """Per mark, the distance (m) between the floor point computed for (u, v) and the tape; inf when off the floor."""
    proj = geo.GroundProjector(intrinsics, dist, ext, _FIT_GUARDS)
    out = []
    for u, v, x, y in marks:
        pt, _ = proj.project_pixel(u, v, intrinsics.width, intrinsics.height)
        out.append(math.inf if pt is None else math.hypot(pt.x - x, pt.y - y))
    return np.array(out)


def _gauss_newton(residual: Callable[[np.ndarray], Optional[np.ndarray]], theta0: np.ndarray,
                  iters: int) -> np.ndarray:
    """Gauss-Newton with central-difference Jacobian; a step that raises the cost (or leaves the domain) is halved."""
    theta = theta0.astype(np.float64).copy()
    r = residual(theta)
    if r is None:
        return theta
    cost = float(r @ r)
    for _ in range(iters):
        cols = []
        for i, h in enumerate(_STEPS):
            e = np.zeros(len(theta))
            e[i] = h
            rp, rm = residual(theta + e), residual(theta - e)
            if rp is None or rm is None:
                return theta
            cols.append((rp - rm) / (2.0 * h))
        jac = np.column_stack(cols)
        step = np.linalg.lstsq(jac, -r, rcond=None)[0]
        for _ in range(30):
            cand = theta + step
            rc = residual(cand)
            if rc is not None and float(rc @ rc) <= cost:
                break
            step = 0.5 * step
        else:
            return theta
        theta, r, cost = cand, rc, float(rc @ rc)
        if np.all(np.abs(step) < _STEPS * 1e-3):
            break
    return theta


def fit_extrinsics(marks: Sequence[Mark], intrinsics: CameraIntrinsics, dist_coeffs: Sequence[float],
                   offset_x_m: float, offset_y_m: float,
                   init: Sequence[float] = (0.14, 0.0, 0.0, 0.0),
                   iters: int = 50) -> Tuple[geo.CameraExtrinsics, np.ndarray]:
    """(height, pitch, yaw, roll) that best put the marks' pixels on the tape, and each mark's ground residual (m)."""
    dist = [float(c) for c in dist_coeffs]
    w, h = intrinsics.width, intrinsics.height
    uv = _undistorted_pixels(marks, intrinsics, dist)
    init_vec = list(init) + [0.0] * max(0, 4 - len(init))

    def pixel_res(theta: np.ndarray) -> Optional[np.ndarray]:
        if theta[0] <= 0.0:
            return None
        proj = _projector(theta, intrinsics, dist, offset_x_m, offset_y_m)
        try:
            pred = [proj.pixel_of_ground_point(m[2], m[3], w, h) for m in marks]
        except ValueError:
            return None
        return (np.array(pred, dtype=np.float64) - uv).reshape(-1)

    def ground_res(theta: np.ndarray) -> Optional[np.ndarray]:
        if theta[0] <= 0.0:
            return None
        proj = _projector(theta, intrinsics, dist, offset_x_m, offset_y_m)
        out = []
        for u, v, x, y in marks:
            pt, _ = proj.project_pixel(u, v, w, h)
            if pt is None:
                return None
            out.extend([pt.x - x, pt.y - y])
        return np.array(out)

    theta = _gauss_newton(pixel_res, np.array(init_vec[:4], dtype=np.float64), iters)
    theta = _gauss_newton(ground_res, theta, iters)
    ext = geo.CameraExtrinsics(height_m=float(theta[0]), pitch_deg=float(theta[1]), yaw_deg=float(theta[2]),
                               offset_x_m=offset_x_m, offset_y_m=offset_y_m, roll_deg=float(theta[3]))
    return ext, ground_residuals(marks, intrinsics, dist, ext)


def _reprojected_pixel(proj: geo.GroundProjector, x: float, y: float, k: CameraIntrinsics,
                       dist: Sequence[float]) -> Tuple[float, float]:
    """Where the tape at (x, y) should appear in the photo, distortion included."""
    u, v = proj.pixel_of_ground_point(x, y, k.width, k.height)
    if not np.any(np.asarray(dist, dtype=np.float64) != 0.0):
        return u, v
    cam = np.array([[k.fx, 0.0, k.cx], [0.0, k.fy, k.cy], [0.0, 0.0, 1.0]])
    pts = np.array([[(u - k.cx) / k.fx, (v - k.cy) / k.fy, 1.0]])
    img, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), cam, np.asarray(dist, dtype=np.float64))
    return float(img[0, 0, 0]), float(img[0, 0, 1])


def draw(img: np.ndarray, out_png: str, marks: Sequence[Mark], ext: geo.CameraExtrinsics, residuals: np.ndarray,
         k: CameraIntrinsics, dist: Sequence[float]) -> None:
    """On the upright photo. Green circle: clicked tape centre. Red cross: the tape projected with the fit."""
    img = img.copy()
    proj = geo.GroundProjector(k, dist, ext, _FIT_GUARDS)
    for (u, v, x, y), res in zip(marks, residuals):
        cv2.circle(img, (int(round(u)), int(round(v))), 6, (0, 200, 0), 2)
        pu, pv = _reprojected_pixel(proj, x, y, k, dist)
        cv2.drawMarker(img, (int(round(pu)), int(round(pv))), (0, 0, 255), cv2.MARKER_CROSS, 14, 2)
        cv2.putText(img, f"({x:.1f},{y:.1f}) {100.0 * res:.1f}cm", (int(u) + 8, int(v) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(
        img,
        f"h {ext.height_m:.4f}m p {ext.pitch_deg:.3f} y {ext.yaw_deg:.3f} r {ext.roll_deg:.3f} deg",
        (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 255), 2, cv2.LINE_AA)
    os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
    cv2.imwrite(out_png, img)


def load_camera(params_yaml: str) -> Tuple[CameraIntrinsics, List[float], Dict[str, Any]]:
    with open(params_yaml, encoding="utf-8") as f:
        p = yaml.safe_load(f)["onboard_yolo_ncnn_node"]["ros__parameters"]
    k = CameraIntrinsics(fx=float(p["fx"]), fy=float(p["fy"]), cx=float(p["cx"]), cy=float(p["cy"]),
                         width=int(p["image_width"]), height=int(p["image_height"]))
    return k, [float(c) for c in p["dist_coeffs"]], p


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--marks", required=True, help="CSV with columns u,v,x_m,y_m")
    ap.add_argument("--params-yaml", default=DEFAULT_PARAMS, help="node params YAML for the intrinsics")
    ap.add_argument("--offset-x", type=float, default=None, help="lens ahead of the axle, m (default: YAML)")
    ap.add_argument("--offset-y", type=float, default=None, help="lens left of the axle, m (default: YAML)")
    ap.add_argument("--image", default=None, help="the photo the marks were clicked on (sets the image size)")
    ap.add_argument("--out-png", default=None, help="draw marks and reprojected tape positions here")
    ap.add_argument("--json", default=None, help="write the fit and residuals here")
    ap.add_argument("--rotation", type=int, default=None, choices=geo.ROTATIONS,
                    help="override rotation_angle (0 when the marks are on an upright photo)")
    return ap.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    k_raw, dist_raw, p = load_camera(args.params_yaml)
    rotation = int(p.get("rotation_angle", 0)) if args.rotation is None else args.rotation
    img: Optional[np.ndarray] = None
    if args.image:
        img = cv2.imread(args.image, cv2.IMREAD_COLOR)
        if img is None:
            raise SystemExit(f"cannot read {args.image}")
        k_raw = k_raw.scaled(img.shape[1], img.shape[0])
    k, dist = geo.rotate_camera(k_raw, dist_raw, rotation)
    off_x = float(p["camera_offset_x_m"]) if args.offset_x is None else args.offset_x
    off_y = float(p["camera_offset_y_m"]) if args.offset_y is None else args.offset_y
    raw_marks = load_marks(args.marks)
    marks = [(*geo.rotate_pixel(u, v, k_raw.width, k_raw.height, rotation), x, y) for u, v, x, y in raw_marks]
    ext, residuals = fit_extrinsics(marks, k, dist, off_x, off_y)

    rows: List[Dict[str, Any]] = []
    has_near_mark = False
    for (u, v, x, y), res in zip(raw_marks, residuals):
        rng = math.hypot(x, y)
        if rng <= PASS_WITHIN_M:
            has_near_mark = True
        flag = rng <= PASS_WITHIN_M and not res <= PASS_RESIDUAL_M
        rows.append({"u": u, "v": v, "x_m": x, "y_m": y, "range_m": round(rng, 3),
                     "residual_m": None if not math.isfinite(res) else round(float(res), 4), "flag": flag})
    enough_marks = len(rows) >= 3
    all_finite = all(r["residual_m"] is not None for r in rows)
    passed = enough_marks and has_near_mark and all_finite and not any(r["flag"] for r in rows)
    print(f"camera_height_m: {ext.height_m:.4f}\ncamera_pitch_deg: {ext.pitch_deg:.3f}\n"
          f"camera_yaw_deg: {ext.yaw_deg:.3f}\ncamera_roll_deg: {ext.roll_deg:.3f}\n"
          f"camera_offset_x_m: {off_x:.3f}\ncamera_offset_y_m: {off_y:.3f}")
    for r in rows:
        mark = "  <-- over 3 cm within 2 m" if r["flag"] else ""
        print(f"  tape ({r['x_m']:+.2f}, {r['y_m']:+.2f}) m  residual {r['residual_m']} m{mark}")
    if passed:
        print("PASS")
    elif not enough_marks:
        print(f"FAIL: need at least 3 tape marks (got {len(rows)})")
    elif not has_near_mark:
        print(f"FAIL: no tape mark within {PASS_WITHIN_M:.1f} m to verify the 3 cm criterion")
    elif not all_finite:
        print("FAIL: at least one tape mark failed to project onto the floor")
    else:
        print("FAIL: a mark within 2 m is off by more than 3 cm; calibrate the lens distortion")

    if args.out_png:
        if img is None:
            raise SystemExit("--out-png needs --image")
        draw(geo.rotate_frame(img, rotation), args.out_png, marks, ext, residuals, k, dist)
    if args.json:
        doc = {"camera_height_m": ext.height_m, "camera_pitch_deg": ext.pitch_deg, "camera_yaw_deg": ext.yaw_deg,
               "camera_roll_deg": ext.roll_deg, "camera_offset_x_m": off_x, "camera_offset_y_m": off_y,
               "rotation_angle": rotation, "marks": rows, "pass": passed}
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(doc, f, indent=2)
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
