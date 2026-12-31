"""Short-range camera observations for return, separate from the laser and permanent map."""
import json
import math
from typing import NamedTuple


class _Disc(NamedTuple):
    x: float
    y: float
    radius: float
    stamp: float


def _pose_at(history, stamp):
    """Interpolate a camera exposure on the same local clock as raw wheel odometry."""
    after = None
    for row in reversed(history):
        if row[0] <= stamp:
            if after is None or stamp == row[0]:
                return row[1:] if stamp - row[0] <= .08 else None
            dt = after[0] - row[0]
            if not 0 < dt <= .15:
                return None
            dx, dy = after[1] - row[1], after[2] - row[2]
            turn = math.remainder(after[3] - row[3], 2*math.pi)
            if math.hypot(dx, dy) > dt or abs(turn) > 5*dt:
                return None
            f = (stamp - row[0]) / dt
            return row[1]+f*dx, row[2]+f*dy, row[3]+f*turn
        after = row
    return None


def _same(a, b):
    return math.hypot(a.x-b.x, a.y-b.y) <= min(.16, .06 + .5*min(a.radius, b.radius))


def _valid(row):
    if not isinstance(row, list) or len(row) != 5 or type(row[4]) is not bool:
        return False
    if not all(type(q) in (int, float) and math.isfinite(q) for q in row[:4]):
        return False
    x, left, right, score, _ = row
    return .12 <= x <= 1.20 and -1.0 <= right < left <= 1.0 and 0 <= score <= 1


class LowBoxMemory:
    """A first nearby face can slow a return. Two distinct frames normally establish a footprint.

    A strong close contact also persists when the measured forward motion itself
    carries the object beneath the camera before a second exposure.
    Track stationary objects in raw wheel coordinates. A beam passing over a low box
    is never clearance evidence. Keep the last near footprint through camera occlusion
    and the turn past the box. Explicit resets and odometry discontinuities clear it.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.last_stamp = -math.inf
        self._last_now = -math.inf
        self._slow_until = self._caution_until = -math.inf
        self._slow = math.inf
        self._clip_stamp = -math.inf
        self._clip_hold = False
        self._last_crop = None
        self._revealed_foot = None
        self._blind_pose = None
        self._coasted = False
        self._clear_frames = 0
        self._approach = None
        self._pending = []
        self._fixed = []

    def _revealed(self, stamp, pose, depth, left, right):
        """After braking on two cropped views, use the first measurable foot revealed by backing up."""
        if (not self._clip_hold or self._last_crop is None or depth > .26
                or right >= .10 or left <= -.10):
            return False
        ts, x, y, yaw = self._last_crop
        dx, dy = pose[0]-x, pose[1]-y
        return (.035 <= stamp-ts <= .26 and math.hypot(dx, dy) < .05
                and -.05 < dx*math.cos(yaw)+dy*math.sin(yaw) < -.002
                and abs(math.remainder(pose[2]-yaw, 2*math.pi)) < .16)

    def observe(self, data, now, history):
        if not isinstance(data, str) or not 0 < len(data) <= 4096:
            return False
        try:
            obj = json.loads(data)
            stamp, rows = obj['stamp'], obj['boxes']
            uncertain = obj.get('uncertain', False)
            if (type(uncertain) is not bool or type(stamp) not in (float, int) or not math.isfinite(stamp)
                    or not -.01 <= now-stamp <= .25 or stamp <= self.last_stamp
                    or not isinstance(rows, list) or len(rows) > 8 or not all(map(_valid, rows))):
                return False
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError):
            return False
        pose = _pose_at(history, stamp)
        if pose is None or not all(map(math.isfinite, pose)):
            return False
        self.last_stamp = stamp
        if uncertain:
            self._caution_until = stamp + .32
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        foot = self._revealed_foot
        self._revealed_foot = None
        previous = [d for d in self._pending if stamp - d.stamp <= .26]
        pending = []
        blind = False
        for depth, left, right, score, clipped in rows:
            if score < .65:
                continue
            if right < .14 and left > -.14 and (clipped or depth < .36):
                blind |= clipped
                # Start at the first braking exposure, including intermittent
                # detections. A later pair might arrive after the wheels stop.
                if clipped and self._blind_pose is None and right < .10 and left > -.10:
                    self._blind_pose = (stamp, x, y, yaw)
                # No triangulation when the floor contact is cut off.
                stop_at = 0. if clipped else max(0., depth - .04)
                if now >= self._slow_until or stop_at <= self._slow:
                    self._slow, self._slow_until = stop_at, stamp + .32
            if clipped:
                continue
            # A single view has no rear edge. Approximate the footprint with a
            # padded disc behind the front edge, bounded to a single small carton.
            r = min(.29, max(.08, .5*(left-right) + .025))
            dx, dy = depth + min(.11, .68*r), .5*(left+right)
            new = _Disc(x+c*dx-s*dy, y+s*dx+c*dy, r, stamp)
            if (depth <= .26 and score >= .90 and right < .10 and left > -.10
                    and (self._approach is None or depth < self._approach[1])):
                self._approach = (new, depth, x, y, c, s)
            pending.append(new)
            if not any(_same(new, old) and stamp-old.stamp >= .035 for old in previous):
                if self._revealed(stamp, pose, depth, left, right):
                    # Keep braking on the crop while waiting for the usual second exposure.
                    self._revealed_foot = new
                continue
            for i, old in enumerate(self._fixed):
                if _same(new, old):
                    # Anchor in odometry. The apparent width shrinks at the image edge.
                    self._fixed[i] = _Disc(old.x, old.y, max(old.radius, r), stamp)
                    break
            else:
                if len(self._fixed) < 8:
                    self._fixed.append(new)
        # Only fall back to the exposed foot if the next image loses the contact.
        # A consistent pair still supplies its second (normal) anchor.
        if (foot is not None and not pending and not blind and len(self._fixed) < 8
                and not any(_same(foot, old) for old in self._fixed)):
            self._fixed.append(foot)
        # A clipped contact needs fresh negative views to release after losing the feed.
        self._pending = pending
        if blind:
            self._clip_hold |= .035 <= stamp-self._clip_stamp <= .26
            self._clear_frames = 0
            self._clip_stamp = stamp
            self._last_crop = (stamp, x, y, yaw)
        elif not uncertain:
            self._clip_stamp = -math.inf
            self._clear_frames += 1
            if self._clear_frames >= 5:
                self._clip_hold = False
        return True

    def prune(self, now, pose, returning):
        if now < self._last_now:
            self.reset()
        self._last_now = now
        if self._blind_pose is not None:
            stamp, x, y, yaw = self._blind_pose
            dx, dy = pose[0]-x, pose[1]-y
            forward = dx*math.cos(yaw) + dy*math.sin(yaw)
            # During braking a cropped object can disappear under the camera.
            # Empty images from farther forward cannot clear that blind area.
            # Keep the approach direction only, never invent a floor position.
            if returning and now-stamp <= .45 and forward >= .01:
                self._coasted = True
            if (forward < -.02 or math.hypot(dx, dy) > .45 or
                    (now-stamp > .45 and (not returning or not self._coasted))):
                self._blind_pose = None
                self._coasted = False
        if self._approach is not None:
            disc, depth, px, py, c, s = self._approach
            advance = (pose[0]-px)*c + (pose[1]-py)*s
            if now - disc.stamp > .45 or advance < -.01:
                self._approach = None
            elif returning and advance >= .01 and depth-advance <= .21:
                if len(self._fixed) < 8 and not any(_same(disc, old) for old in self._fixed):
                    self._fixed.append(disc)
                self._approach = None
        # Do not forget an obstacle in the blind region because its timer ran out.
        self._fixed = [
            d for d in self._fixed
            if math.hypot(d.x-pose[0], d.y-pose[1]) < 1.65 and
            (now - d.stamp < (45. if returning else 3.) or
             (returning and math.hypot(d.x-pose[0], d.y-pose[1]) < d.radius + .48))
        ]

    def discs(self, pose):
        """Confirmed discs in the robot frame at the current control tick."""
        if not self._fixed:
            return []
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return [(c*(d.x-x)+s*(d.y-y), c*(d.y-y)-s*(d.x-x), d.radius) for d in self._fixed]

    def front_limit(self, now, pose, nose):
        """Extra forward cap only. The existing planner and shield choose the actual turn."""
        if self._clip_hold or (self._coasted and math.cos(pose[2] - self._blind_pose[3]) > 0.):
            return 0.
        gap = self._slow - nose if now <= self._slow_until else math.inf
        for x, y, radius in self.discs(pose):
            width = radius + .14
            if x > 0 and abs(y) < width:
                gap = min(gap, x - nose + .14 - math.sqrt(width**2 - y**2))
        cap = max(0., gap) / .70
        return min(cap, .06) if now <= self._caution_until else cap
