"""Short-range camera observations for return, separate from the laser and permanent map."""
import json
import math
from typing import NamedTuple


_FOOTPRINT_PADDING = .025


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
    if not all(type(q) in (int, float) and -1.20 <= q <= 1.20 for q in row[:4]):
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
        self._retreated = None
        self._centre_crop = False
        self._revealed_foot = None
        self._blind_pose = None
        self._coasted = False
        self._double_crop = False
        self._furthest = 0.
        self._braked_path = None
        self._clear_frames = 0
        self._approach = None
        self._return_origin = False
        self._slow_face = None
        self._braking_before_crop = False
        self._distant = None
        self._last_position = None
        self._approach_progress = 0.
        self._excess_motion = 0.
        self._returning = False
        self._pending = []
        self._fixed = []

    def _slowed_into_crop(self, stamp, x, y, yaw):
        """Use an earlier floor contact only to verify motion into a centred crop."""
        if self._slow_face is None:
            return False
        ts, px, py, angle, depth, left, right = self._slow_face
        dx, dy = x - px, y - py
        c, s = math.cos(angle), math.sin(angle)
        advance = dx*c + dy*s
        return (.035 <= stamp-ts <= .45 and abs(math.remainder(yaw-angle, 2*math.pi)) < .16
                and math.hypot(dx, dy) <= .22*(stamp-ts)+.02
                and right < dy*c - dx*s < left and advance >= .01 and depth-advance <= .21)

    def _revealed(self, stamp, pose, depth, left, right, score):
        """Recognise a brief view of the floor contact after braking and backing up."""
        if (self._last_crop is None or depth > .26
                or right >= .10 or left <= -.10):
            return False
        ts, x, y, yaw = self._last_crop
        dx, dy = pose[0]-x, pose[1]-y
        forward = dx*math.cos(yaw) + dy*math.sin(yaw)
        turn = abs(math.remainder(pose[2]-yaw, 2*math.pi))
        if not .035 <= stamp-ts <= .45 or math.hypot(dx, dy) >= .05:
            return False
        if self._clip_hold and stamp-ts <= .26 and -.05 < forward < -.002 and turn < .16:
            return True
        # A real retreat may uncover a brief view of the floor contact after
        # missed frames or during the following turn. Never place a crop itself.
        if self._retreated is None or not self._centre_crop:
            return False
        when, rx, ry = self._retreated
        # The exposure can precede the odometry tick that confirmed the
        # retreat by at most the 250 ms accepted message age.
        return (-.25 <= stamp-when <= 1. and math.hypot(pose[0]-rx, pose[1]-ry) < .05
                and forward <= .002 and turn < .25 and right < 0 < left and score >= .83)

    def _approaching_face(self, stamp, pose, rows, hint, uncertain, history):
        """Only corroborate a broad near mask against a previously measured floor edge."""
        if not self._returning or self._fixed or uncertain or self._blind_pose is not None:
            self._distant = None
            return False
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        if rows:
            self._distant = None
            if len(rows) == 1:
                depth, left, right, score, clipped = rows[0]
                if (not clipped and depth >= .40 and score >= .83 and right < 0 < left
                        and .14 <= left-right <= .50):
                    self._distant = (stamp, x, y, yaw, depth, .5*(left+right))
                    self._approach_progress = 0.
                    self._excess_motion = 0.
                    self._last_position = (x, y)
            return False
        if self._distant is None:
            return False
        start, ox, oy, angle, distance, offset = self._distant
        u, v = math.cos(angle), math.sin(angle)
        # A turn or a retreat between two exposures must also cancel the
        # association. Use the intervening raw samples, in timestamp order.
        samples = [(stamp, x, y, yaw)]
        for row in reversed(history):
            if row[0] <= self.last_stamp:
                break
            if row[0] < stamp:
                samples.append(row)
        prev = self.last_stamp
        px, py = self._last_position
        if stamp-prev > .25 or stamp-start > 8.:
            self._distant = None
            return False
        for t, sx, sy, angle_now in reversed(samples):
            advance = u*(sx-ox) + v*(sy-oy)
            # Allow one 20 mm timing error over any contiguous interval.
            # Waiting cannot bank distance, nor can each encoder reading add
            # a fresh allowance to a burst of physically impossible motion.
            self._excess_motion = max(0., self._excess_motion
                                      + math.hypot(sx-px, sy-py) - .22*(t-prev))
            if (not 0 < t-prev <= .15 or not all(map(math.isfinite, (sx, sy, angle_now)))
                    or abs(math.remainder(angle_now-angle, 2*math.pi)) >= .16
                    or self._excess_motion > .02
                    or advance < self._approach_progress-.01 or advance > .22*(t-start)+.04):
                self._distant = None
                return False
            self._approach_progress = max(self._approach_progress, advance)
            prev, px, py = t, sx, sy
        self._last_position = (x, y)
        if hint is None:
            return False
        previous = self._distant
        self._distant = None
        if not _valid(hint):
            return False
        depth, left, right, score, clipped = hint
        if (clipped or depth > .36 or not .65 <= score < .83 or not .14 <= left-right <= .50
                or abs(left+right) >= .35*(left-right)):
            return False
        # Compare front centres in the same raw wheel frame. A ground edge on
        # a turn, or an isolated weak mask without the prior, cannot place a disc.
        lateral = .5*(left+right)
        dx = x + c*depth - s*lateral - (ox + u*distance - v*offset)
        dy = y + s*depth + c*lateral - (oy + v*distance + u*offset)
        if math.hypot(dx, dy) > .06:
            return False
        if advance < .14:
            # A consistent but early mask is neither evidence of a different
            # object nor sufficient to place an obstacle. Do not renew its age.
            self._distant = previous
            return False
        return True

    def observe(self, data, now, history, *, use_return_evidence=True):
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
            self._distant = None
            self._slow_face = None
            return False
        hint = obj.get('floor_hint')
        if not use_return_evidence:
            self._return_origin = False
            self._slow_face = self._distant = None
            self._braking_before_crop = False
        ambiguous = obj.get('floor_ambiguous', False) is not False
        corroborated = use_return_evidence and self._approaching_face(
            stamp, pose, rows, hint, uncertain or ambiguous, history)
        if corroborated:
            rows = [hint]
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
        centre_crop = False
        for depth, left, right, score, clipped in rows:
            if score < .65:
                continue
            if right < .14 and left > -.14 and (clipped or depth < .36):
                blind |= clipped
                centre_crop |= clipped and right < 0 < left and score >= .83
                # Start at the first braking exposure, including intermittent
                # detections. A later pair might arrive after the wheels stop.
                if clipped and self._blind_pose is None and right < .10 and left > -.10:
                    self._blind_pose = (stamp, x, y, yaw)
                    self._braking_before_crop = (
                        right < 0 < left and score >= .83 and self._slowed_into_crop(stamp, x, y, yaw))
                    self._double_crop = False
                    self._furthest = 0.
                # No triangulation when the floor contact is cut off.
                stop_at = 0. if clipped else max(0., depth - .04)
                if now >= self._slow_until or stop_at <= self._slow:
                    self._slow, self._slow_until = stop_at, stamp + .32
            if clipped:
                continue
            # A single view has no rear edge. Approximate the footprint with a
            # padded disc behind the front edge, bounded to a single small carton.
            r = min(.29, max(.08, .5*(left-right) + _FOOTPRINT_PADDING))
            dx, dy = depth + min(.11, .68*r), .5*(left+right)
            new = _Disc(x+c*dx-s*dy, y+s*dx+c*dy, r, stamp)
            if (depth <= .26 and score >= .90 and right < .10 and left > -.10
                    and (self._approach is None or depth < self._approach[1])):
                # A missed frame must not move the origin of a brake that is still
                # in progress. Do not count the two exposures as a confirmed pair.
                preserve = False
                if self._return_origin and self._approach is not None:
                    prior, distance, px, py, ux, uy = self._approach
                    progress = (x-px)*ux + (y-py)*uy
                    preserve = (stamp-prior.stamp <= .45 and _same(prior, new)
                                and progress > 0. and (distance-progress <= .21 or
                                                       abs(distance-progress-depth) <= .02))
                if not preserve:
                    self._approach = (new, depth, x, y, c, s)
                    self._return_origin = use_return_evidence
            if (use_return_evidence and depth <= .26 and score >= .83 and right < 0 < left
                    and (self._slow_face is None or stamp-self._slow_face[0] > .45)):
                self._slow_face = (stamp, x, y, yaw, depth, left, right)
            pending.append(new)
            if not corroborated and not any(_same(new, old) and stamp-old.stamp >= .035 for old in previous):
                if self._revealed(stamp, pose, depth, left, right, score):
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
            pair = .035 <= stamp-self._clip_stamp <= .26
            self._clip_hold |= pair
            if self._blind_pose is not None and centre_crop and self._centre_crop and pair:
                self._double_crop = True
            self._clear_frames = 0
            self._clip_stamp = stamp
            self._last_crop = (stamp, x, y, yaw)
            self._centre_crop = centre_crop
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
        self._returning = returning
        # Retain the exposure until the last admissible delivery. Matching
        # still uses the .45 s exposure interval in _slowed_into_crop.
        if not returning or (self._slow_face is not None and now-self._slow_face[0] > .45+.25):
            self._slow_face = None
        if not returning:
            # Retain normal single-frame braking across handover, but cannot
            # combine observations across manual and return operation.
            self._return_origin = False
            self._distant = None
            self._braking_before_crop = False
            self._retreated = None
            self._double_crop = False
        if self._braked_path is not None:
            _, bx, by, _ = self._braked_path
            if not returning or math.hypot(pose[0]-bx, pose[1]-by) >= 1.65:
                self._braked_path = None
        if self._blind_pose is not None:
            stamp, x, y, yaw = self._blind_pose
            dx, dy = pose[0]-x, pose[1]-y
            forward = dx*math.cos(yaw) + dy*math.sin(yaw)
            # During braking a cropped object can disappear under the camera.
            # Empty images from farther forward cannot clear that blind area.
            # Keep the approach direction only, never invent a floor position.
            # The first measured face may have triggered most of the braking
            # before the camera lost its lower edge. Still require two crops.
            early = self._braking_before_crop and self._double_crop and forward >= 0.
            if returning and now-stamp <= .45 and (forward >= .01 or early):
                self._coasted = True
                self._furthest = max(self._furthest, forward)
            if returning and self._coasted and forward < -.02 and math.hypot(dx, dy) < .05:
                self._retreated = (now, pose[0], pose[1])
                if self._double_crop:
                    self._braked_path = (now, x+self._furthest*math.cos(yaw),
                                        y+self._furthest*math.sin(yaw), yaw)
            if (forward < -.02 or math.hypot(dx, dy) > .45 or
                    (now-stamp > .45 and (not returning or not self._coasted))):
                self._blind_pose = None
                self._coasted = False
        if self._approach is not None:
            disc, depth, px, py, c, s = self._approach
            advance = (pose[0]-px)*c + (pose[1]-py)*s
            if (now - disc.stamp > .45 or advance < -.01
                    or math.hypot(pose[0]-px, pose[1]-py) > .22*(now-disc.stamp)+.02):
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

    def footprint_centers(self):
        """Raw odometry anchors, independent of map correction and new width measurements."""
        return tuple((d.x, d.y) for d in self._fixed)

    def discs(self, pose):
        """Confirmed discs in the robot frame at the current control tick."""
        if not self._fixed:
            return []
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return [(c*(d.x-x)+s*(d.y-y), c*(d.y-y)-s*(d.x-x), d.radius) for d in self._fixed]

    def planning_discs(self, pose, nose):
        """Keep the braking lane out of the local route after a genuine retreat.

        This exclusion is referenced to the furthest axle pose while braking,
        independently of any distance encoded by a cropped image. A measured
        footprint takes priority if it spans the previous direction of travel.
        """
        discs = self.discs(pose)
        if self._braked_path is None:
            return discs
        when, bx, by, yaw = self._braked_path
        if self._last_now - when < .45:
            return discs
        r = .14
        along_x, along_y = math.cos(yaw), math.sin(yaw)
        cx, cy = bx + (nose+r)*along_x, by + (nose+r)*along_y
        # A turn can reveal only one edge of the carton. Check lateral support
        # in the original braking frame, independently of longitudinal bias.
        # The planning margin itself is not evidence of an observed width.
        for foot in self._fixed:
            dx, dy = foot.x-cx, foot.y-cy
            lateral = abs(dy*along_x - dx*along_y)
            if (math.hypot(dx, dy) <= r+foot.radius and
                    lateral <= foot.radius-_FOOTPRINT_PADDING):
                return discs
        dx, dy = cx-pose[0], cy-pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        discs.append((c*dx+s*dy, c*dy-s*dx, r))
        return discs

    def front_limit(self, now, pose, nose, *, guard_retreat=True):
        """Extra forward cap only. The existing planner and shield choose the actual turn."""
        if self._clip_hold or (self._coasted and math.cos(pose[2] - self._blind_pose[3]) > 0.):
            return 0.
        # Allow the camera to reveal a real floor edge before inserting the
        # planning disc, but do not drive back into the just-vacated blind area.
        if guard_retreat and self._braked_path is not None:
            when, _, _, yaw = self._braked_path
            if self._last_now - when < .45 and math.cos(pose[2]-yaw) > 0.:
                return 0.
        gap = self._slow - nose if now <= self._slow_until else math.inf
        for x, y, radius in self.planning_discs(pose, nose):
            width = radius + .14
            if x > 0 and abs(y) < width:
                gap = min(gap, x - nose + .14 - math.sqrt(width**2 - y**2))
        cap = max(0., gap) / .70
        return min(cap, .06) if now <= self._caution_until else cap
