"""Ground contact from a small local box segmentation model. No ROS or wheel output."""
import importlib
import math
from pathlib import Path

import cv2
import numpy as np

from disaster_recovery.camera_mount import load_camera_mount


def prepare_rgb(upright):
    """Preserve the full vertical field. Training used area resampling, RGB and /255."""
    small = cv2.resize(upright, (192, 256), interpolation=cv2.INTER_AREA)
    chw = np.ascontiguousarray(small[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)
    chw /= np.float32(255.)
    return chw


def camera_packer():
    """Enable the optional C++ path only after checking the local OpenCV reference."""
    try:
        pack = importlib.import_module('disaster_recovery._yolo_input').pack_box
        raw = np.arange(480 * 640 * 3, dtype=np.uint8).reshape(480, 640, 3)
        if pack(raw) == prepare_rgb(np.rot90(raw)).tobytes():
            return pack
    except (ImportError, AttributeError, BufferError, OSError, TypeError, ValueError, RuntimeError):
        pass
    return None


def _foot_row(frame, left, right, bottom):
    """Snap to a broad horizontal intensity edge within about one output cell.

    A temperature gradient or a single tile joint crossing the box is insufficient.
    If the boundary is diagonal or ambiguous, keep the segmented edge.
    """
    lo = max(0, bottom-28)
    strip = frame[lo:bottom+29, left+3:right-3]
    if strip.shape[0] < 5 or strip.shape[1] < 12:
        return bottom
    lum = cv2.cvtColor(strip, cv2.COLOR_BGR2GRAY).astype(np.int16)
    diff = np.abs(lum[4:] - lum[:-4])
    strength = np.mean(np.minimum(diff, 50), axis=1)
    row = int(strength.argmax())
    if strength[row] > 14 and np.count_nonzero(diff[row] >= 12) > .5 * diff.shape[1]:
        edge = lo + row + 2
        # On this 480x640 mount the middle three mask rows cover the
        # distant floor. A bright carton can show two full-width edges:
        # its top outvotes the actual foot by just a few intensity levels.
        # Require a separate, comparably strong boundary closer to the
        # segmented bottom. A 30 mm face at 1 m spans about 15 pixels
        # with the 507 px focal length. Reject closer pairs of lines,
        # where print or a floor stripe can change the inferred width.
        if 319 <= bottom <= 359 and edge < bottom - 5:
            first = max(row + 8, bottom - 15 - lo - 2)
            end = min(len(strength), bottom + min(16, bottom-edge) - lo - 2)
            if first < end:
                foot = first + int(strength[first:end].argmax())
                if (foot-row >= 14 and strength[foot] >= max(35., .80 * strength[row])
                        and np.count_nonzero(diff[foot] >= 12) >= .80 * diff.shape[1]):
                    return lo + foot + 2
        return edge
    return bottom


class FloorEdges:
    def __init__(self, params):
        self.mount = load_camera_mount(str(params))
        k = self.mount.intrinsics
        if (k.width, k.height) != (480, 640):
            raise ValueError('low box model requires calibrated 480x640 upright images')

    def _hit(self, u, v):
        k = self.mount.intrinsics
        ray = self.mount.t_foot_cam[:3, :3] @ ((u-k.cx)/k.fx, (v-k.cy)/k.fy, 1.)
        if ray[2] >= -.01:
            return None
        lens = self.mount.t_foot_cam[:3, 3]
        pt = lens - ray * (lens[2]/ray[2])
        return float(pt[0]), float(pt[1])

    def decode(self, upright, probability, *, hints=None):
        # ARM ORT 1.19.2 sometimes emits -5.96e-8 for sigmoid at the lower tail.
        eps = np.finfo(np.float32).eps
        if (probability.shape != (32, 24) or not np.isfinite(probability).all()
                or probability.min() < -eps or probability.max() > 1.+eps):
            raise ValueError('invalid box probability map')
        probability = np.clip(probability, 0., 1.)
        _, labels, stats, _ = cv2.connectedComponentsWithStats((probability >= .5).astype(np.uint8))
        boxes = []
        for i, (u, v, w, h, area) in enumerate(stats[1:], 1):
            if area < 6 or w < 3 or h < 2 or area < .70*w*h:
                continue
            values = probability[labels == i]
            score = float(values.mean())
            if values.max() < .90:
                continue
            tentative = score < (.85 if area < 12 else .83)
            if tentative and (hints is None or area < 12 or w < 12
                              or np.count_nonzero(values >= .83)*2 <= area):
                continue
            left, right, bottom = int(u)*20, int(u+w)*20 - 1, int(v+h)*20 - 1
            clipped = bottom >= 632
            if not clipped:
                bottom = _foot_row(upright, left, right, bottom)
                clipped = bottom >= 632
            a, b, c, d = self.mount.straight_box((left, bottom, right, bottom))
            lhit, rhit = self._hit(a, b), self._hit(c, d)
            if lhit is None or rhit is None:
                continue
            x, yl, yr = min(lhit[0], rhit[0]), lhit[1], rhit[1]
            # A skirting board at the lateral crop looks like a partial box.
            # Demand stronger support outside the wheel span, retaining near
            # observations and those already overlapping the centre corridor.
            if ((left == 0 or right == 479) and x > .36 and (yr > .08 or yl < -.08)
                    and score < .93):
                continue
            if (.12 <= x <= 1.20 and -1 <= yr < yl <= 1 and .065 <= yl-yr <= .50
                    and all(map(math.isfinite, (x, yl, yr)))):
                if not tentative:
                    boxes.append([x, yl, yr, score, clipped])
                elif (not clipped and x <= .36 and yl-yr >= .14
                      and abs(yl+yr) < .35*(yl-yr)):
                    # Never put a weak component in the normal detection list.
                    hints.append([x, yl, yr, score, False])
        return sorted(boxes, key=lambda b: b[0])[:8]


class CentreProbe:
    """Check the wheel path for a low face which appeared gradually.

    Sample at about 4 Hz until there is a candidate. Accept only when
    consecutive centre masks agree and one has strong support. Stay idle
    while the primary is tracking a face, including short gaps on turns.
    """

    def __init__(self):
        self.last = self.covered = -math.inf
        self.pause(-math.inf)

    def pause(self, stamp, covered=False):
        if stamp <= self.last:
            self.covered = -math.inf
        if covered:
            self.covered = stamp
        self.last = stamp
        self.seen = self.strong = -math.inf
        self.face = None

    def check(self, stamp, boxes, recheck):
        if boxes:
            self.pause(stamp, covered=True)
            return boxes
        if stamp <= self.last:
            self.pause(-math.inf)
        if stamp-self.covered < .55 or (stamp-self.seen > .20 and stamp-self.last < .249):
            return boxes
        self.last = stamp
        for b in recheck():
            x, left, right, score, cut = b
            width = left-right
            if (cut or x > .40 or width < .14 or score < .87
                    or abs(left+right) >= .35*width):
                continue
            old = self.face
            agree = (old is not None and .035 <= stamp-self.seen <= .19
                     and abs(old[0]-x) <= .06 and abs(old[1]+old[2]-left-right) < .12)
            if not agree:
                self.strong = -math.inf
            if score >= .90:
                self.strong = stamp
            self.face, self.seen = b, stamp
            if agree and stamp-self.strong <= .19:
                return [b]
            break
        return boxes


class CropEvidence:
    """Distinguish a newly obstructed view from an isolated mask on a continuous floor pattern.

    Raw uncut contacts always pass. A clipped region has no measurable depth.
    Preserve the first sight after startup or a frame gap, a large image change,
    a recent approach or an already active cropped hazard. Otherwise report
    uncertainty for reduced speed, never evidence of free space.
    """

    def __init__(self):
        self.last = self.recent = self.changed = -math.inf
        self.previous = None
        self.count = 0
        self.centre = CentreProbe()
        self.uncertain = self.rechecked = False
        self.probe_until = self.last_crop = self.occluded_until = -math.inf
        self._follow_crop = self.followed_crop = False

    def filter(self, chw, stamp, boxes, recheck=None):
        # Lower 40 x 32 samples cover columns 40:440 and rows 300:620 of
        # the upright photo. The upper rows supply an exposure-change reference.
        tile = np.stack([cv2.resize(channel[:248, 16:176], (40, 62), interpolation=cv2.INTER_AREA)
                         for channel in chw[0]])
        self.uncertain = self.rechecked = False
        if not .015 <= stamp-self.last <= .15 or self.previous is None:
            self._follow_crop = False
            self.count = 0
            self.recent = self.changed = -math.inf
            self.probe_until = stamp + .12
            self.last_crop = self.occluded_until = -math.inf
        else:
            diff = np.max(np.abs(tile-self.previous), axis=0) >= 12./255.
            lower = np.count_nonzero(diff[30:])/diff[30:].size
            if lower >= .20:
                self.changed = stamp
            if lower >= .30 and lower - np.count_nonzero(diff[:25])/diff[:25].size >= .20:
                self.probe_until = max(self.probe_until, stamp + .12)
        self.previous, self.last = tile, stamp
        self.count += 1
        # Change alone is never a detection. Only consult the small second
        # mask when there is no near face and a new view needs checking.
        probing = stamp <= max(self.probe_until, self.occluded_until)
        self.followed_crop = self._follow_crop and not probing and not boxes
        self._follow_crop = False
        if (recheck is not None and (probing or self.followed_crop)
                and not any(x <= .30 and r < .10 and l > -.10 for x, l, r, _, _ in boxes)):
            self.rechecked = True
            candidates = recheck()
            # A broad moving crop at the end of the probe window may become
            # clear one exposure later. Never return the borderline mask, or
            # let an extra check extend itself on the same weak evidence.
            if len(candidates) == 1 and not boxes:
                x, left, right, score, cut = candidates[0]
                centred = (cut and x <= .30 and left-right >= .14
                           and abs(left+right) < .35*(left-right))
                self._follow_crop = (probing and centred and .83 <= score < .87
                                     and self.count > 3 and stamp-self.changed <= .20)
                if self.followed_crop and not centred:
                    candidates = []
            elif self.followed_crop:
                candidates = []
            extra = [b for b in candidates if b[0] <= .30 and b[1] > -.10 and b[2] < .10 and b[3] >= .87]
            # A weak secondary crop on a steady first view can be a floor
            # seam. Mark it uncertain unless motion or a prior approach
            # supports it. Never discard a primary observation in this test.
            if self.count <= 3 and stamp-self.changed > .20 and stamp-self.recent > .55:
                accepted = [b for b in extra if not b[4] or b[3] >= .90]
                self.uncertain = len(accepted) != len(extra)
                extra = accepted
            # An expired follow-up must not prime another probe or latch a
            # stationary crop. Check support before committing any crop state.
            if self.followed_crop and extra and stamp-self.changed > .20 and stamp-self.recent > .55:
                self.uncertain = True
                return boxes
            if extra:
                self.probe_until = stamp + .32
                if any(b[4] for b in extra):
                    # A close object can leave the lower field throughout braking.
                    # After two distinct masks keep looking during standstill and
                    # backing up. The timeout controls inference, never clearance.
                    if .035 <= stamp-self.last_crop <= .26:
                        self.occluded_until = stamp + 12.
                    self.last_crop = stamp
                    if stamp <= self.occluded_until:
                        self.recent = stamp
                boxes = sorted(boxes+extra, key=lambda b: b[0])[:8]
        if any(not cut and x <= .36 and r < .14 and l > -.14 for x, l, r, _, cut in boxes):
            self.recent = stamp
            if stamp <= self.occluded_until:
                self.probe_until = stamp + .32
                self.last_crop = self.occluded_until = -math.inf
        if not any(row[4] for row in boxes):
            return boxes
        if (self.count <= 3 or stamp-self.changed <= .20 or stamp-self.recent <= .55):
            self.recent = stamp
            return boxes
        self.uncertain = True
        return [row for row in boxes if not row[4]]


class BoxDetector:
    """One CPU thread, no busy waiting. Load only the local ONNX file supplied at launch."""

    def __init__(self, model_path, params):
        import onnxruntime as ort

        self.edges = FloorEdges(params)
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')
        self.net, self.input_name = self._session(ort, options, model_path)
        near_path = Path(model_path).with_suffix('.near.onnx')
        self.near = self._session(ort, options, near_path) if near_path.is_file() else None
        self.evidence = CropEvidence()
        self.floor_hint = None
        self.floor_ambiguous = False
        self.pack = camera_packer() if self.edges.mount.rotation_deg == 270 else None

    @staticmethod
    def _session(ort, options, path):
        net = ort.InferenceSession(str(path), options, providers=['CPUExecutionProvider'])
        inp, = net.get_inputs()
        out, = net.get_outputs()
        if (inp.shape != [1, 3, 256, 192] or out.shape != [1, 1, 32, 24]
                or inp.type != 'tensor(float)' or out.type != 'tensor(float)'):
            raise ValueError('expected 256x192 RGB input and 32x24 probability map')
        return net, inp.name

    def detect_camera(self, raw, stamp=None):
        """Avoid a full-size rotated copy. Only the small strips used for edge refinement are read."""
        if self.pack is not None and raw.flags.c_contiguous:
            chw = np.frombuffer(self.pack(raw), dtype=np.float32).reshape(1, 3, 256, 192)
            return self._run(np.rot90(raw), chw, stamp)
        from disaster_recovery.onboard_yolo_geometry import rotate_frame
        return self.detect(rotate_frame(raw, self.edges.mount.rotation_deg), stamp=stamp)

    def detect(self, upright, stamp=None):
        if upright.shape != (640, 480, 3) or upright.dtype != np.uint8:
            raise ValueError('wrong resolution, rotation or format')
        return self._run(upright, prepare_rgb(upright), stamp)

    def _run(self, upright, chw, stamp=None):
        response, = self.net.run(None, {self.input_name: chw})
        hints = [] if stamp is not None else None
        boxes = self.edges.decode(upright, response[0, 0], hints=hints)
        self.floor_hint = hints[0] if not boxes and hints and len(hints) == 1 else None
        self.floor_ambiguous = not boxes and hints is not None and len(hints) > 1
        if stamp is None:
            return boxes

        def recheck():
            self.evidence.rechecked = True
            net, name = self.near
            mask, = net.run(None, {name: chw})
            return self.edges.decode(upright, mask[0, 0])

        boxes = self.evidence.filter(chw, stamp, boxes, recheck if self.near is not None else None)
        if self.near is None or self.evidence.rechecked or self.evidence.uncertain:
            # The additional look immediately follows an ordinary probe.
            # A miss must not shift the periodic centre check by a frame.
            if boxes or not self.evidence.followed_crop:
                self.evidence.centre.pause(stamp, covered=bool(boxes))
            return boxes
        return self.evidence.centre.check(stamp, boxes, recheck)
