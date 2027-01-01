"""Where the robot is relative to the way it came (Phase 5).

On the way out a scan is kept as an anchor every 0.25 m. On the way back every scan is laid over the anchors around the
robot, so the pose is measured against the way out itself and not summed up over the whole drive (Sprunk et al., IROS
2013; Bogoslavskyi et al., ICRA 2016). Where the scan shows something to match, the error does not grow with the way.

Between two scans the wheels give the distance and the gyro the heading. Prediction and scan are weighted by what each
of them knows. What a scan cannot tell, such as the place along a bare corridor, stays with the prediction, and there
the error does grow. From the difference between the two the filter also learns the scale errors of gyro and wheels,
which carry it where nothing can be matched.

Two places that look the same and that the odometry cannot tell apart are the same to it: a robot that is carried by
hand into another room like the first one does not notice.

Pure Python and NumPy, no ROS. The loops over points and cells are there in C as well (route_kernels.py), with the same
results bit for bit: whoever changes one has to change the other (test_route_kernels_identical.py).

Units: m, rad, s. Points are in base_link at the time of the scan, in beam order.
"""

from collections import OrderedDict
import math
import threading
import warnings
from typing import List, NamedTuple, Optional, Tuple, cast

import numpy as np

from disaster_recovery import route_kernels as kernels
from disaster_recovery.scan_matching import _nearest_points

Pose = Tuple[float, float, float]


def _wrap(a: float) -> float:
    return math.remainder(a, 2.0 * math.pi)


def compose(a: Pose, b: Pose) -> Pose:
    """Pose b, given in the frame a, in the frame of a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], _wrap(a[2] + b[2])


def between(a: Pose, b: Pose) -> Pose:
    """Pose b as seen from a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return c * dx + s * dy, -s * dx + c * dy, _wrap(b[2] - a[2])


SURFACE_SPREAD = 0.03  # beams about their surface, m: the real LDS-01 has 9 mm below 1 m and 15 to 18 mm beyond
_BESIDE = np.arange(1, 17)  # beams on either side that may lie on the same surface


def surface_normals(pts: np.ndarray, sensor: Tuple[float, float]) -> Tuple[np.ndarray, np.ndarray]:
    """
    Points on a smooth surface and the unit normals there, turned towards the sensor.

    A line is laid through the neighbours within 0.15 m, more where the beams are farther apart, without a gap in
    between:
    at 1 cm of noise the two adjacent beams on a wall 0.5 m away would give a normal that is wrong by half a radian.
    Next to
    a corner only the neighbours of one side are used. The short faces of door frames, pillars and niches are all that
    tells how far down a corridor the robot is.
    """
    n = len(pts)
    if n < 5:
        return np.zeros((0, 2)), np.zeros((0, 2))
    p = np.asarray(pts, dtype=np.float64)
    fast = kernels.normals(p, sensor, SURFACE_SPREAD**2, len(_BESIDE))
    if fast is not None:
        return cast(Tuple[np.ndarray, np.ndarray], fast)
    step = np.hypot(*(np.roll(p, -1, axis=0) - p).T)  # from each beam to the next
    spacing = np.minimum(step, np.roll(step, 1))
    radius = np.clip(3.5 * spacing, 0.15, 0.50)
    gap_ok = step <= np.clip(4.0 * np.minimum(spacing, np.roll(spacing, -1)), 0.10, 0.30)
    idx = np.arange(n)[:, None]
    # How many beams on either side belong to it, and then the moments of any stretch of beams from running sums
    count = []
    for side in (1, -1):
        near = p[(idx + side * _BESIDE) % n] - p[:, None, :]
        joined = gap_ok[(idx + _BESIDE - 1) % n if side > 0 else (idx - _BESIDE) % n] & (
            near[..., 0] ** 2 + near[..., 1] ** 2 <= radius[:, None] ** 2
        )
        count.append(np.minimum(np.logical_and.accumulate(joined, axis=1).sum(1), (n - 1) // 2))
    ahead, behind = count
    q = p - p.mean(0)
    x, y = np.tile(q[:, 0], 3), np.tile(q[:, 1], 3)
    run = np.zeros((6, 3 * n + 1))
    np.cumsum(np.stack((np.ones(3 * n), x, y, x * x, y * y, x * y)), axis=1, out=run[:, 1:])
    here = np.arange(n) + n
    best = np.full(n, np.inf)
    nor = np.zeros((n, 2))
    for k, (a0, a1) in enumerate(((behind, ahead), (0, ahead), (behind, 0))):
        m, x, y, xx, yy, xy = run[:, here + a1 + 1] - run[:, here - a0]
        x, y = x / m, y / m
        xx, yy, xy = xx / m - x * x, yy / m - y * y, xy / m - x * y
        root = np.sqrt(0.25 * (xx - yy) ** 2 + xy**2)
        thin, wide = np.maximum(0.5 * (xx + yy) - root, 0.0), 0.5 * (xx + yy) + root
        spread = thin * m / np.maximum(m - 2.0, 1.0)  # of single points about the line
        ok = (m >= 4) & (spread <= SURFACE_SPREAD**2) & (wide >= 6.0 * np.maximum(thin, 1e-6))
        score = np.maximum(spread, 1e-5) * (1.0 + 6.0 / m)  # few points lie on a line by chance
        # direction of the smaller spread; of the two ways to write it, the one that does not vanish
        a, b = np.stack((xy, thin - xx), axis=1), np.stack((thin - yy, xy), axis=1)
        way = np.where((np.abs(a).sum(1) >= np.abs(b).sum(1))[:, None], a, b)
        size = np.hypot(way[:, 0], way[:, 1])
        better = ok & (size > 1e-12) & (score < (0.9 if k else 1.0) * best)
        nor[better] = way[better] / size[better, None]
        best[better] = score[better]
    ok = np.isfinite(best)
    q, nor = p[ok], nor[ok]
    away = ((np.asarray(sensor) - q) * nor).sum(1) < 0.0
    nor[away] *= -1.0
    return q, nor


def thin_out(pts: np.ndarray, nor: np.ndarray, most: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """At most so many points, and how many each stands for. Of the few that look along a corridor every one is kept."""
    n = len(pts)
    if n <= most:
        return pts, nor, np.ones(n)
    along = np.abs(nor @ np.linalg.eigh(nor.T @ nor)[1][:, 0]) > 0.6
    if along.sum() > most // 2:
        along[:] = False
    rest = np.flatnonzero(~along)
    some = rest[np.linspace(0, len(rest) - 1, most - int(along.sum())).astype(int)]
    take = np.concatenate((np.flatnonzero(along), some))
    weight = np.concatenate((np.ones(int(along.sum())), np.full(len(some), len(rest) / len(some))))
    return pts[take], nor[take], weight


_CELL = 0.05
_AROUND = sorted(((dx, dy) for dx in range(-3, 4) for dy in range(-3, 4)), key=lambda q: -(q[0] ** 2 + q[1] ** 2))
_SHIFTS = np.array(_AROUND, dtype=np.int64)


class Surfaces:
    """What some anchors know together, with a table of the nearest point for every square of 5 cm."""

    TABLE_REACH = 0.15

    def __init__(self, anchors: List['Anchor']) -> None:
        self.pts, self.nor = np.vstack([a.pts for a in anchors]), np.vstack([a.nor for a in anchors])
        self.trust = np.concatenate([a.trust for a in anchors])
        self.low = self.pts.min(0) - 5 * _CELL
        cell = ((self.pts - self.low) / _CELL).astype(np.int64)
        self.shape = cell.max(0) + 6
        cells = int(self.shape[0] * self.shape[1])
        every = np.argsort(self.trust, kind='stable')  # what stood still last, so that nothing doubtful hides it
        flat = cell[every, 0] * self.shape[1] + cell[every, 1]
        # from the far squares to the near ones, which overwrite them
        table = kernels.paint(cells, flat, every, _SHIFTS[:, 0] * self.shape[1] + _SHIFTS[:, 1])
        if table is None:
            table = np.full(cells, -1, dtype=np.int64)
            for dx, dy in _AROUND:
                table[flat + dx * self.shape[1] + dy] = every
        self.table = table

    def nearest(self, x: np.ndarray, y: np.ndarray, reach: float, exact: bool) -> Tuple[np.ndarray, np.ndarray]:
        """Index of the nearest point and its distance; from the table to within half a square."""
        if reach > self.TABLE_REACH or exact:
            return _nearest_points(
                x,
                y,
                self.pts[:, 0].copy(),
                self.pts[:, 1].copy(),
                np.empty((len(x), len(self.pts))),
                np.empty((len(x), len(self.pts))),
            )
        cx, cy = ((x - self.low[0]) / _CELL).astype(np.int64), ((y - self.low[1]) / _CELL).astype(np.int64)
        inside = (cx >= 0) & (cy >= 0) & (cx < self.shape[0]) & (cy < self.shape[1])
        j = np.where(inside, self.table[np.where(inside, cx * self.shape[1] + cy, 0)], -1)
        dist = np.hypot(x - self.pts[j, 0], y - self.pts[j, 1])
        dist[j < 0] = np.inf
        return j, dist


def _pairs(ref: Surfaces, pts: np.ndarray, nor: np.ndarray, weight: np.ndarray, x: np.ndarray, c: float, s: float,
           reach: float, kappa: float, exact: bool) -> kernels.Found:
    """The points that have a partner from the pose x: how far each is off, its weight in the match, how many points of
    the scan it stands for, and the rows of the derivatives, plain and weighted."""
    qx, qy = c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]  # about the robot
    nx, ny = c * nor[:, 0] - s * nor[:, 1], s * nor[:, 0] + c * nor[:, 1]
    j, dist = ref.nearest(qx + x[0], qy + x[1], reach, exact)
    same = (dist <= reach) & (nx * ref.nor[j, 0] + ny * ref.nor[j, 1] > 0.8)
    j, ax, ay, count = j[same], qx[same], qy[same], weight[same]
    mx, my = ref.nor[j, 0], ref.nor[j, 1]
    e = (ax + x[0] - ref.pts[j, 0]) * mx + (ay + x[1] - ref.pts[j, 1]) * my
    w = count * ref.trust[j] / (1.0 + (e / kappa) ** 2) ** 2
    J = np.stack((mx, my, my * ax - mx * ay), axis=1)
    return e, w, count, J, J * w[:, None]


def _spots(middle: np.ndarray, shift: np.ndarray) -> np.ndarray:
    """Every pair middle + (shift, shift) once, in order."""
    fast = kernels.spots(middle, shift)
    if fast is not None:
        return fast
    return np.unique((middle[:, None, None] + np.stack(np.meshgrid(shift, shift), -1)).reshape(-1, 2), axis=0)


def _map(cell: np.ndarray, rows: int, cols: int) -> np.ndarray:
    """A flat map with 1 in these cells and 0.4 around them."""
    field = kernels.field(cell, rows, cols)
    if field is None:
        field = np.zeros(rows * cols, dtype=np.float32)
        for dx, dy in ((x, y) for x in (-1, 0, 1) for y in (-1, 0, 1)):
            at = (cell[:, 0] + dx) * cols + cell[:, 1] + dy
            field[at] = np.maximum(field[at], 1.0 if dx == dy == 0 else 0.4)
    return field


def _scores(field: np.ndarray, spot: np.ndarray, beam: np.ndarray) -> np.ndarray:
    """Mean of the map under the beams of every turn (rows) laid down at every spot (columns)."""
    fast = kernels.scores(field, spot, beam)
    return np.stack([field[spot[:, None] + b].mean(1) for b in beam]) if fast is None else fast


class Anchor(NamedTuple):
    """One scan of the way out, already where it belongs."""

    pose: Pose
    pts: np.ndarray  # in the frame of the route
    nor: np.ndarray
    trust: np.ndarray  # 1 where another anchor saw the same surface in the same place, else NEW: it may have moved


class Match(NamedTuple):
    pose: Pose
    info: np.ndarray  # (3, 3), of the scan alone
    share: float  # of the points, how many lie on something the anchors know
    rms: float  # of those, m
    seen: Tuple[float, float]  # how well the scan fixes the place in its weakest and its best direction, 0 to 1
    weak: Tuple[float, float]  # that weakest direction, on the route
    points: int  # how many of the chosen ones had a partner


# How far wheels and gyro may be off. Scales: the real robot turned 0.2 to 0.8 % too far by its gyro (recordings of
# 24 December 2026 against the LiDAR); wheels: 1 % is a wheel worn by 0.3 mm.
SCALE_GYRO, SCALE_WHEEL = 0.008, 0.010
ALONG, ACROSS, HEADING_M, HEADING_TURN = 0.015, 0.010, 0.003, 0.005  # per root metre, per root radian
PUSHED, PUSHED_TURN = 0.010, 0.002  # per root second: something may push the robot while its wheels stand still
SCAN_SIGMA = 0.015  # one beam against the anchors, m
SCAN_WEIGHT = 0.5  # neighbouring beams err together
NEW = 0.1  # weight of what only one anchor has seen, against what stood still between two of them
NORMAL_NOISE = 0.01  # share of a bare wall that seems to look along it, from the noise of the normals alone
SHARED = np.diag(
    [0.005**2, 0.005**2, math.radians(0.1) ** 2]
)  # error of the anchors themselves, the same for every beam
FLOOR = 0.36 * SHARED
TOP_SPEED, TOP_TURN = 0.5, 4.0  # m/s and rad/s, more than the motors can do (0.22 and 2.84)
GATE = 16.3  # chi-square, three degrees of freedom, 99.9 %
DOUBT = 6.3  # the same, 90 %: worth asking whether the scan knows better than the wheels
SOURCE_POINTS, ANCHOR_POINTS = 120, 140
CERTAIN_SEEN = (
    0.02  # two beams in a hundred that fix the weakest direction give it to 4 cm; a bare corridor stays below 0.01
)
MARKS, MARKS_FIT = (
    8,
    0.25,
)  # of so many marks that should be in view fewer are there: the walls fit, but the place along them is wrong
ADRIFT_AFTER = 8  # scans of which that must be true
AGREED_FAR = 5  # net votes for a distant place or a turn missed by the gyro
LOST_AFTER = 3  # scans in a row that fit nowhere near the prediction, before it is looked for in a wider area
LOOK_AT = 64  # anchors, 16 m of the way, that a robot that is lost is looked for at with every scan
LEAST_POINTS, LEAST_TO_LOOK = 15, 25  # on surfaces: to correct the prediction, and to look for the robot elsewhere
GYRO_HOLDS = 0.10  # rad: more than the gyro errs by since the last sure place, 3 deg at the most in replays of B122
EMPTY = 0.25  # share of the known surfaces in view for which nothing at all came back: 0.17 at the most at right places
STRAY_M = 5.0  # m of travel in conflict with the route
LOOK_FIRST_S = 10.0  # maximum stationary search with usable returns, also after odometry restarts
SCAN_STALE_TIMEOUT_S = 0.5  # same freshness horizon for command release and wide-search evidence
STILL_M = 0.005  # ignore wheel jitter when checking a stationary fix
VERIFY_M = 0.30  # require a fit beyond one anchor interval after a disputed stationary fix
SURE_OF_HOME = 0.08, 1.0  # m, standard deviation and way without a fit: with less, a start with few points will do


_CHECKING = threading.RLock()


class RouteLocalizer:
    ANCHOR_EVERY_M = 0.25
    ANCHORS_WITHIN_M = 1.2
    FAR_M = 2.5  # as far beside its route the robot still sees much of what an anchor saw
    MAX_ANCHORS = 8
    START_SCANS = 5  # the robot stands at the start: several scans of the place that matters most

    _kernels_checked = False

    def __init__(self, sensor: Tuple[float, float] = (-0.032, 0.0)) -> None:
        use_kernels_if_they_agree()
        self.sensor = sensor
        self.reset()

    def reset(self) -> None:
        self.anchors: List[Anchor] = []
        self.where: np.ndarray = np.zeros((0, 2))
        self.raw: Optional[Pose] = None  # odometry at the last scan
        self.time: Optional[float] = None
        self.x: np.ndarray = np.zeros(5)  # x, y, heading on the route, scale of the gyro, scale of the wheels
        self.P: np.ndarray = np.diag([1e-6, 1e-6, 1e-8, SCALE_GYRO**2, SCALE_WHEEL**2])
        self.last: Optional[Match] = None
        self.accepted = False
        self.unmatched_m = 0.0  # driven since the last scan that fitted
        self.blind_out = 0.0  # outbound part of an entirely unobserved round trip
        self.misses = 0  # scans in a row that did not fit
        self.adrift = 0  # scans whose walls fitted and whose marks did not, less those where they did
        self.looks = 0
        self.agreed = 0
        self.unsure_m = 0.0  # driven, by the wheels, since the last place that is sure
        self.unsure_turn = 0.0  # turned, by the gyro, since then; a sum, because whole turns count as well
        self.contradicted = False  # since then a scan did not fit, or the odometry jumped
        self.way = 0.0  # driven, by the wheels, since the last scan
        self.broke = False  # since the last sure place the odometry jumped
        self.wait_for_fit = False
        self.jump_since: Optional[float] = None
        self.probe_way = 0.0  # inbound motion once timeout-based travel starts, until a full fix
        self.wall_support = False
        self.rest_fix: Optional[Pose] = None  # odometry at a stationary recovery
        self.verify_from: Optional[Pose] = None
        self.require_motion = False  # a relocation cannot be confirmed by more scans from the same spot
        self.gaps: np.ndarray = np.empty((0, 2))  # parts of the outbound route with too few surfaces for any anchor
        self.points = 0  # on surfaces, in the last scan
        self.sparse_scans = 0
        self.strayed = 0.0  # driven on the way back, lost, among surfaces that are not those of the route
        self.found: Optional[Pose] = None  # correction of the odometry that a wide search proposed at the last scan
        self.view = np.full(180, np.inf)
        self._recent: OrderedDict[Tuple[int, ...], Surfaces] = OrderedDict()
        self.normals = np.zeros((0, 2)), np.zeros((0, 2))  # surfaces in the last scan
        self.known: Optional[Tuple[Tuple[int, Tuple[int, ...]], Surfaces]] = None
        self.fine = False  # on the way out, where errors add up, and near the start every millimetre counts
        self.weight = np.ones(0)  # how many points of the scan each chosen one stands for
        self.sure: Pose = (0.0, 0.0, 0.0)  # where the last scan fitted
        # Anchors taken while no scan fitted. Wheels may have been spinning all that time: they go when the robot is
        # found where it was before, and stay when it has moved on along them.
        self.doubtful: Optional[int] = None
        self.doubtful_scans = [0, 0]  # since then: all, and those that fitted

    def start_from(self, raw: Pose, pose: Pose, t: float) -> None:
        """The odometry reads raw where the robot stands at pose."""
        self.raw, self.time = raw, t
        self.x[:3] = pose
        # The odometry may have restarted in INIT, before there was a route to lose.
        self.P[:3, :3] = np.diag([1e-6, 1e-6, 1e-8])
        self.misses = 0
        self._now_sure()

    # ------------------------------------------------------------------ prediction

    @property
    def pose(self) -> Pose:
        return float(self.x[0]), float(self.x[1]), float(self.x[2])

    def at(self, raw: Pose) -> Pose:
        """Pose on the route now, from the odometry now and what the last scan left."""
        if self.raw is None:
            return raw
        return compose(self.pose, self._moved_by(between(self.raw, raw)))

    def _moved_by(self, said: Pose) -> Pose:
        """What the robot did when wheels and gyro said this. The odometry turned the way with its own heading; half of
        what that heading was wrong by is taken back."""
        back, k = -0.5 * float(self.x[3]) * said[2], 1.0 - float(self.x[4])
        c, s = k * math.cos(back), k * math.sin(back)
        return c * said[0] - s * said[1], s * said[0] + c * said[1], (1.0 - float(self.x[3])) * said[2]

    @staticmethod
    def jumped(a: Pose, b: Pose, dt: float) -> bool:
        """No motion of this robot: an encoder that jumped, or an odometry that started again from zero."""
        dx, dy, dth = between(a, b)
        return math.hypot(dx, dy) > TOP_SPEED * dt + 0.05 or abs(dth) > TOP_TURN * dt + 0.25

    def rebase(self, a: Pose, b: Pose) -> None:
        """The odometry went from a to b while the robot stood still: from now on it counts from there."""
        if self.raw is not None:
            self.raw = compose(b, between(a, self.raw))
        if self.verify_from is not None:
            self.verify_from = compose(b, between(a, self.verify_from))
        self._clear_votes()
        self.jump_since, self.wall_support = None, False
        self.contradicted, self.broke = True, True
        self.wait_for_fit, self.accepted, self.rest_fix = True, False, None
        self.misses = max(self.misses, LOST_AFTER)
        self.unsure_m = max(self.unsure_m, 3.0)
        self.P[:3, :3] += np.diag([0.1**2, 0.1**2, 0.1**2])  # what it did in between nobody has measured

    def _predict(self, raw: Pose, dt: float) -> None:
        assert self.raw is not None
        dt = max(dt, 0.0)
        if self.jumped(self.raw, raw, dt):
            self.rebase(self.raw, raw)
        dx, dy, dth = between(self.raw, raw)
        ex, ey, eth = self._moved_by((dx, dy, dth))
        c, s = math.cos(self.x[2]), math.sin(self.x[2])
        F = np.eye(5)
        across = np.array([-s * ex - c * ey, c * ex - s * ey])  # the way, a quarter turn on
        F[:2, 2] = across
        F[:2, 3], F[2, 3] = -0.5 * dth * across, -dth
        F[:2, 4] = np.array([-across[1], across[0]]) / (1.0 - self.x[4])
        way = math.hypot(dx, dy)
        rest = PUSHED**2 * dt
        q = np.diag([ALONG**2 * way + rest, ACROSS**2 * way + rest])
        R = np.array([[c, -s], [s, c]])
        Q = np.zeros((5, 5))
        Q[:2, :2] = R @ q @ R.T
        Q[2, 2] = HEADING_M**2 * way + HEADING_TURN**2 * abs(dth) + PUSHED_TURN**2 * dt
        self.x[:3] = compose(self.pose, (ex, ey, eth))
        self.P = F @ self.P @ F.T + Q
        self.way = way
        self.unmatched_m += way
        self.unsure_m += way
        self.unsure_turn += dth

    # ------------------------------------------------------------------ matching

    def _polar(self, pts: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        x, y = pts[:, 0] - self.sensor[0], pts[:, 1] - self.sensor[1]
        return np.hypot(x, y), np.arctan2(y, x)

    def _around(self, pose: Pose, pts: np.ndarray, within: float = ANCHORS_WITHIN_M,
                polar: Optional[Tuple[np.ndarray, np.ndarray]] = None) -> List[int]:
        """The anchors to match against: near, not behind a wall, and of several visits those of the first."""
        if not self.anchors:
            return []
        d = np.hypot(self.where[:, 0] - pose[0], self.where[:, 1] - pose[1])
        near = np.flatnonzero(d <= within)
        if not len(near):
            return []
        if len(near) > 16:
            near = np.sort(near[np.argsort(d[near])[:16]])
        # An anchor is in view when the scan reaches at least that far in its direction
        rng, bearing = self._polar(pts) if polar is None else polar
        towards, away = [], []
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for k in near:
            dx, dy = self.where[k, 0] - pose[0], self.where[k, 1] - pose[1]
            bx, by = c * dx + s * dy - self.sensor[0], -s * dx + c * dy - self.sensor[1]
            towards.append(math.atan2(by, bx))
            away.append(math.hypot(bx, by))
        view = kernels.in_view(bearing, rng, towards, away)
        if view is None:
            view = []
            for to, dist in zip(towards, away):
                cone = np.abs(np.remainder(bearing - to + math.pi, 2 * math.pi) - math.pi) < 0.06
                view.append(dist < 0.30 or not cone.any() or float(np.median(rng[cone])) > dist - 0.10)
        if not any(view):  # all of them behind a wall: this is another room
            return []
        seen = near[np.array(view)]
        run = seen
        if len(seen) > 1 and seen[-1] - seen[0] > len(seen) + 1:
            runs = np.split(seen, np.flatnonzero(np.diff(seen) > 3) + 1)
            minima = [d[r].min() for r in runs]
            first = next((i for i, distance in enumerate(minima) if distance <= 0.8), None)
            run = runs[int(np.argmin(minima)) if first is None else first]
        return list(run[np.argsort(d[run])[: self.MAX_ANCHORS]])

    def _surfaces(self, chosen: List[int]) -> Surfaces:
        key = (len(self.anchors), tuple(sorted(chosen)))
        if self.known is None or self.known[0] != key:
            # Search revisits the same surfaces in different orders. Cache only small tables.
            ref = self._recent.get(key[1])
            if ref is None:
                ref = Surfaces([self.anchors[k] for k in key[1]])
                if ref.table.nbytes <= 256 * 1024:
                    self._recent[key[1]] = ref
                    if len(self._recent) > 8:
                        self._recent.popitem(last=False)
            else:
                self._recent.move_to_end(key[1])
            self.known = (key, ref)
        return self.known[1]

    def _lay_over(
        self,
        pts: np.ndarray,
        nor: np.ndarray,
        guess: Pose,
        expected: Pose,
        prior: np.ndarray,
        chosen: List[int],
        reach: float,
        steps: int = 25,
        pair_cap: int = 20,
    ) -> Optional[Match]:
        """Point to line, with the prediction as prior: the pose that explains both best."""
        ref = self._surfaces(chosen)
        x, x0 = np.array(guess, dtype=float), np.array(expected, dtype=float)
        H: np.ndarray = np.zeros((3, 3))
        kappa = max(
            0.03, 0.5 * reach
        )  # wide at first: door frames that are off by a few centimetres must pull, not drop out
        done, polish = False, 0  # polish: the last steps with the exact nearest points instead of the table
        fast = kernels.pairs(pts, nor, self.weight, ref, _CELL)
        for _ in range(steps):
            c, s = math.cos(x[2]), math.sin(x[2])
            found = None if fast is None else fast.step(x, c, s, reach, kappa, polish > 0 or reach > ref.TABLE_REACH)
            if found is None:
                found = _pairs(ref, pts, nor, self.weight, x, c, s, reach, kappa, polish > 0)
            e, w, count, J, Jw = found
            if len(e) < min(pair_cap, max(10, len(pts) // 4)):
                return None
            H = Jw.T @ J
            g = Jw.T @ e
            # Seen along a bare wall, noise in the normals looks like knowledge of the place along it: take that out of
            # the information and of the pull alike, else a single weak mark is overshot instead of pulled onto
            total = float(w.sum())
            lam, vec = np.linalg.eigh(H[:2, :2])
            denom = np.maximum(lam, 1e-9)
            keep = np.minimum(np.maximum((lam - NORMAL_NOISE * total) / denom, 0.0), 1.0)
            much = H[:, :2] @ vec
            drop = much * ((1.0 - keep) / denom)
            k = SCAN_WEIGHT / SCAN_SIGMA**2
            H, g = k * (H - drop @ much.T), k * (g - drop @ (vec.T @ g[:2]))
            step = -np.linalg.solve(H + prior, g + prior @ np.array([x[0] - x0[0], x[1] - x0[1], _wrap(x[2] - x0[2])]))
            x += step
            small = abs(step[0]) + abs(step[1]) < 5e-4 and abs(step[2]) < 5e-4
            if polish or (small and done and not self.fine):
                polish += 1
                if small or polish > 3:
                    break
            elif small and done:
                polish = 1
            done = small and reach <= 0.10
            reach, kappa = max(0.10, 0.7 * reach), max(0.03, 0.7 * kappa)
        fit = np.abs(e) < 0.05
        return Match(
            (float(x[0]), float(x[1]), _wrap(float(x[2]))),
            H,
            float(count[fit].sum() / self.weight.sum()),
            float(np.sqrt(np.average(e[fit] ** 2, weights=count[fit]))) if fit.any() else 1.0,
            (float(keep[0] * lam[0] / total), float(keep[1] * lam[1] / total)),
            (float(vec[0, 0]), float(vec[1, 0])),
            len(e),
        )

    # ------------------------------------------------------------------ one scan

    def update(self, t: float, raw: Pose, scan: np.ndarray, outbound: bool) -> bool:
        """One scan with the odometry pose of its moment. True when the scan was used; the pose is in self.pose."""
        was_lost, matched_after_jump = self.lost, self.broke and self.accepted
        self.accepted, self.last, self.reason = False, None, ''
        if self.raw is None or self.time is None:
            self.start_from(raw, raw, t)
        else:
            if not 0.0 < t - self.time <= SCAN_STALE_TIMEOUT_S:
                self._clear_votes()
            self._predict(raw, t - self.time)
        self.raw, self.time = raw, t
        if outbound and not self.anchors:
            self.blind_out += self.way
        disputed = self.contradicted
        prediction = self.pose
        pts, nor = self.normals = surface_normals(scan, self.sensor)
        self.points = len(pts)
        self.sparse_scans = self.sparse_scans + 1 if self.points < LEAST_TO_LOOK else 0
        if self.sparse_scans:
            self._clear_votes()  # no wide search can check the previous candidate
        if len(pts) < LEAST_POINTS:
            if outbound and self.doubtful is None and not self._near_gap(self.ANCHOR_EVERY_M):
                self.gaps = np.vstack((self.gaps, self.x[:2]))
            self.reason = 'too few points'
            self.misses += len(self.anchors) > 0
            self._account(outbound, matched_after_jump)
            return False
        self._look(scan)
        src, src_n, self.weight = thin_out(pts, nor, SOURCE_POINTS)
        self.fine = outbound or (
            len(self.where) > 0 and math.hypot(self.x[0] - self.where[0, 0], self.x[1] - self.where[0, 1]) < 0.5
        )
        chosen = self._around(self.pose, scan)
        if not chosen and not outbound:
            chosen = self._sure_only(self._around(self.pose, scan, self.FAR_M))
        sure = self._sure_only(chosen)
        # First where it should be, only then where it was: a corridor looks alike in more than one place
        found = self.doubtful is not None and bool(sure) and self._back_on(src, src_n, sure)
        if not found and not (self.lost and self._still_there(src, src_n, scan)):
            if chosen:
                self._correct(src, src_n, chosen, outbound)
            else:
                self.reason = 'no anchor near'
                self.misses += 1
            if self.lost or self.adrift >= ADRIFT_AFTER:
                self._search(src, src_n, scan)
            else:
                self._clear_votes()  # _correct may have just lowered adrift below the threshold
        if self.doubtful is not None and outbound:  # on the way back they would agree with themselves
            self._settle()
        # A scan that fits nowhere has no known place. After half a metre the route goes on from the odometry all the
        # same.
        if outbound and (self.accepted or not chosen or self.unmatched_m > 0.5):
            self._remember(pts, nor)
        # A wide search can relocate a stationary robot while its walls still fit and lost stays false.
        relocated = self.accepted and not self._same(prediction, self.pose)
        if outbound:
            self.rest_fix = None
        elif (was_lost or relocated) and not self.lost and self.way <= STILL_M:
            self.rest_fix = raw
            # After a conflict even a single familiar crate can fit at the prediction in a different room.
            # A second recovery at the prediction must not waive an earlier relocation.
            if relocated or (disputed and not self.require_motion):
                self.verify_from = raw
                self.require_motion = relocated
        elif self.rest_fix is not None and math.hypot(*between(self.rest_fix, raw)[:2]) > STILL_M:
            # Repeated scans from one spot can repeat the same mistake. Check the first new view immediately.
            if not self.accepted and self.points >= LEAST_TO_LOOK:
                self.misses, self.contradicted = LOST_AFTER, True
            self.rest_fix = None
        if self.verify_from is not None and self.accepted and not self.lost and self.adrift < ADRIFT_AFTER:
            # When people leave, a strong fit in both directions can confirm the prediction even at the start.
            confirmed = not self.require_motion and not relocated and self.last is not None and self._certain(self.last)
            if confirmed or math.hypot(*between(self.verify_from, raw)[:2]) >= VERIFY_M:
                self.verify_from = None
                self.require_motion = False
        self._account(outbound, matched_after_jump)
        return self.accepted

    def _near_gap(self, radius: float) -> bool:
        return bool(np.any(np.hypot(*(self.gaps - self.x[:2]).T) <= radius))

    def _account(self, outbound: bool, matched_after_jump: bool) -> None:
        """How far it has gone astray: driven back, lost, beside its route by its own reckoning, or on it where less
        than a third of what should be in view is. A new object can hide those surfaces. A known gap or two compatible
        scans already allow travel after an odometry jump. Only travel released by the timeout starts a second count."""
        # Charge motion since the previous scan to the permission that preceded it. Once moving under this
        # exception, even a known gap, a pair of compatible scans or a brief link cannot renew the 5 m allowance.
        if self.broke and not outbound and (self.probe_way > 0.0 or self._probe_allowed(self.time)):
            self.probe_way += self.way
        self.wall_support = False
        if not self.lost and not self.broke:
            self.strayed = 0.0
            self.jump_since, self.probe_way = None, 0.0
            return
        if outbound:  # a link that comes back for a moment does not find the robot
            return
        gap = self._near_gap(self.ANCHORS_WITHIN_M)
        if self.broke:
            if self.jump_since is None:
                self.jump_since = self.time
            self.wait_for_fit = not (gap or (matched_after_jump and self.accepted and self.doubtful is None))
        n = len(self.anchors) if self.doubtful is None else self.doubtful
        if n < 2:
            return
        a, here = self.where[: n - 1], self.x[:2]
        leg = self.where[1:n] - a
        u = np.clip(((here - a) * leg).sum(1) / np.maximum((leg**2).sum(1), 1e-9), 0.0, 1.0)
        beside = float(np.hypot(*(a + u[:, None] * leg - here).T).min()) > self.ANCHORS_WITHIN_M
        if beside and gap:
            return
        if not beside and self.points >= LEAST_TO_LOOK and not (self.accepted and self.doubtful is None):
            d = np.hypot(*(self.where[:n] - here).T)
            near = [int(k) for k in np.argsort(d)[: self.MAX_ANCHORS] if d[k] <= self.ANCHORS_WITHIN_M]
            if near:
                ref, dist, seen, facing = self._in_view(self.pose, near)
                due = facing & (dist < 3.0)
                beside = due.sum() >= 20 and float((np.abs(seen[due] - dist[due]) <= 0.30).mean()) < 0.3
                # A missing end feature can veto a fit indefinitely even when the corridor walls agree.
                # Only relax the travel veto, and only with current support on the trusted route.
                m = self.last
                self.wall_support = (self.broke and not beside and self.doubtful is None and m is not None
                                     and m.share >= 0.40 and m.rms <= 0.027 and not self._bent(m))
        if beside:
            self.strayed += self.way
            if self.broke:
                self.wait_for_fit = True

    @property
    def hold(self) -> bool:
        return self.hold_at(self.time)

    def _probe_allowed(self, now: Optional[float]) -> bool:
        return (self.wait_for_fit and self.wall_support and now is not None and self.jump_since is not None
                and now >= self.jump_since + LOOK_FIRST_S)

    def hold_at(self, now: Optional[float]) -> bool:
        """Use the control clock between scans. Stale support cannot release a stop."""
        if self.strayed >= STRAY_M or self.probe_way >= STRAY_M:
            return True
        fresh = now is not None and self.time is not None and 0.0 <= now - self.time <= SCAN_STALE_TIMEOUT_S
        return self.wait_for_fit and not (fresh and self._probe_allowed(now))

    def _correct(self, pts: np.ndarray, nor: np.ndarray, chosen: List[int], outbound: bool) -> None:
        P = self.P[:3, :3].copy()
        spread = math.sqrt(max(P[0, 0], P[1, 1]))
        approach = (not outbound and self.fine and self.unsure_m < 0.5 and self.doubtful is None
                    and not self.broke and spread <= SURE_OF_HOME[0])
        m = self._lay_over(
            pts,
            nor,
            self.pose,
            self.pose,
            np.linalg.inv(P + SHARED),
            chosen,
            float(np.clip(0.10 + 3.0 * spread, 0.15, 0.40)),
            pair_cap=LEAST_POINTS if approach else 20,
        )
        good = m is not None and m.rms <= 0.027 and (  # points anywhere within the 5 cm that count: 0.029
            m.share >= 0.40
            or (m.points >= 18 and self._share_in_range(m, chosen, pts) >= 0.40)
            or self._all_there(m, chosen, pts, nor) > 0
        )
        if good and m is not None:
            sparse = approach and m.points < min(20, len(pts) // 4)
            good = self._credible(m, chosen, pts, nor, sparse)
        surprise = self._surprise(cast(Match, m), P) if good else math.inf
        wrong = False
        if m is not None and surprise <= GATE:
            marks, there, _, empty = self._expected(m, chosen, pts, nor)
            # A sideways lift can keep one wall in place before the three-miss alarm trips.
            if m.seen[0] < CERTAIN_SEEN and empty > EMPTY:
                good, surprise = False, math.inf
            wrong = surprise <= DOUBT and marks >= MARKS and there < MARKS_FIT
        # Wheels that slipped, a robot that was pushed, or a wrong match? Only a scan that fits nearly everywhere and
        # fixes both directions may overrule the prediction. The gyro does not slip, and of a slip no scale is learned.
        if (surprise > DOUBT or wrong) and len(pts) >= LEAST_TO_LOOK:
            loose = P + np.diag([0.15**2, 0.15**2, 0.025**2])
            again = self._lay_over(pts, nor, self.pose, self.pose, np.linalg.inv(loose + SHARED), chosen, 0.35)
            if again is not None and (
                self._proven(again, chosen, pts, nor) and again.share >= cast(Match, m).share + 0.03
                if wrong
                else self._certain(again) and self._credible(again, chosen, pts, nor)
            ):
                self._take(again, loose, learn=False)
                return
        if surprise <= DOUBT:
            self._take(cast(Match, m), P)
            self.adrift = self.adrift + 1 if wrong else max(self.adrift - 1, 0)
            return
        if surprise <= GATE:
            self._take(cast(Match, m), P)
            return
        self.last, self.reason = m, 'contradicts the odometry' if good else 'does not fit'
        self.misses += 1
        self.contradicted = True

    def _share_in_range(self, m: Match, chosen: List[int], pts: np.ndarray) -> float:
        """Of the points that lie where an anchor could have seen them, how many fit: what comes into range as the robot
        drives on speaks against nothing. Three good anchors of B122 had been put in doubt for it, the last ones before
        the debris, and without them the place where the link broke could not be known."""
        c, s = math.cos(m.pose[2]), math.sin(m.pose[2])
        x, y = c * pts[:, 0] - s * pts[:, 1] + m.pose[0], s * pts[:, 0] + c * pts[:, 1] + m.pose[1]
        away = np.hypot(x[:, None] - self.where[chosen, 0], y[:, None] - self.where[chosen, 1]).min(1)
        return m.share * float(self.weight.sum()) / max(float(self.weight[away <= 3.4].sum()), 18.0)

    def _back_on(self, pts: np.ndarray, nor: np.ndarray, sure: List[int]) -> bool:
        """Past the doubtful anchors, seen or not, and on those from before: does the scan fit these where the robot
        should be?"""
        P = self.P[:3, :3]
        m = self._lay_over(pts, nor, self.pose, self.pose, np.linalg.inv(P + SHARED), sure, 0.30)
        if m is None or not self._proven(m, sure, pts, nor) or self._surprise(m, P) > GATE:
            return False
        self._forget_doubtful()
        self._clear_votes()
        self._take(m, P.copy())
        return True

    def _still_there(self, pts: np.ndarray, nor: np.ndarray, scan: np.ndarray) -> bool:
        """Did the wheels turn while the robot stayed where the last scan fitted?"""
        guess = (self.sure[0], self.sure[1], self._heading())
        chosen = self._sure_only(self._around(guess, scan))
        if not chosen or len(pts) < LEAST_TO_LOOK:
            return False
        flat = np.linalg.inv(np.diag([0.3, 0.3, 0.15]) ** 2)
        m = self._lay_over(pts, nor, guess, guess, flat, chosen, 0.30)
        if m is None or not self._proven(m, chosen, pts, nor) or self._bent(m):
            return False
        self._forget_doubtful()
        self._take(m, self._loosened(m), learn=False)
        return True

    def _heading(self) -> float:
        """Heading by the gyro since the last sure place. Scans of a tilted robot that seemed to fit may have bent the
        believed one."""
        return _wrap(self.sure[2] + (1 - float(self.x[3])) * self.unsure_turn)

    def _bent(self, m: Match) -> bool:
        """Another heading than that of the gyro since the last sure place: the floor in front of a tilted robot. Three
        such fits in a row had turned the believed heading by 32 deg, and the robot drove off beside its route."""
        return abs(_wrap(m.pose[2] - self._heading())) > GYRO_HOLDS

    def _clear_votes(self) -> None:
        self.found, self.agreed = None, 0

    def _now_sure(self) -> None:
        self.sure, self.unsure_m, self.unsure_turn, self.contradicted = self.pose, 0.0, 0.0, False
        self.broke = self.wait_for_fit = False
        if self.adrift < ADRIFT_AFTER:  # else the walls fit and the marks do not, and _search() is counting its votes
            self._clear_votes()

    def _sure_only(self, anchors: List[int]) -> List[int]:
        return [k for k in anchors if self.doubtful is None or k < self.doubtful]

    def _forget_doubtful(self) -> None:
        if self.doubtful is not None:
            self._recent.clear()
            self.known = None
            del self.anchors[self.doubtful:]
            self.where = self.where[: self.doubtful]
            self.doubtful = None

    def _settle(self) -> None:
        """Doubtful anchors are part of the route once the robot has moved on along them with nearly every scan
        fitting."""
        self.doubtful_scans[0] += 1
        self.doubtful_scans[1] += self.accepted
        first = self.anchors[self.doubtful].pose if self.doubtful is not None else self.pose
        n, fitted = self.doubtful_scans
        if n >= 10 and fitted >= 0.8 * n and math.hypot(self.x[0] - first[0], self.x[1] - first[1]) > 1.5:
            self.doubtful = None
            self._clear_votes()
            if self.broke:
                # The new segment shows the way back. It cannot itself confirm the jump on the scan that settled it.
                self.misses = max(self.misses, LOST_AFTER)
                self.wait_for_fit = False
            else:
                self._now_sure()
        elif n >= 50:
            self.doubtful_scans = [0, 0]  # judged anew every ten seconds

    def _loosened(self, m: Match) -> np.ndarray:
        """Covariance of a prediction that was as far off as the match says."""
        far = math.hypot(m.pose[0] - self.x[0], m.pose[1] - self.x[1])
        return self.P[:3, :3] + np.diag([far**2 + 0.01, far**2 + 0.01, 0.2**2])

    @staticmethod
    def _certain(m: Match) -> bool:
        return m.points >= 20 and m.share >= 0.65 and m.rms <= 0.025 and m.seen[0] >= CERTAIN_SEEN

    def _expected(
        self, m: Match, chosen: List[int], pts: np.ndarray, nor: np.ndarray
    ) -> Tuple[int, float, float, float]:
        """
        Is what the anchors know to be here really here? Number of marks that should be in view, the share of them that
        is, and the share of all other surfaces that the beams went through. Marks look along the weakest direction,
        like
        the door frames of a corridor. Behind something nearer, or where nothing came back, a surface is neither; the
        share of those in view for which nothing came back is the fourth number.
        """
        ref, dist, near, facing = self._in_view(m.pose, chosen)
        c, s = math.cos(m.pose[2]), math.sin(m.pose[2])
        inside = facing & (dist < 3.2) & (near > dist - 0.15)
        known = inside & np.isfinite(near)
        inside &= dist < 3.0
        empty = float((~known[inside]).mean()) if inside.any() else 0.0
        weak = np.array(m.weak)
        mark = np.flatnonzero(known & (np.abs(ref.nor @ weak) > 0.6))
        rest = known & (np.abs(ref.nor @ weak) <= 0.6)
        through = float((near[rest] > dist[rest] + 0.15).mean()) if rest.any() else 0.0
        if not len(mark):
            return 0, 1.0, through, empty
        R = np.array([[c, -s], [s, c]])
        seen = np.abs(nor @ R.T @ weak) > 0.5
        if not seen.any():
            return len(mark), 0.0, through, empty
        q = pts[seen] @ R.T + np.array(m.pose[:2])
        off = np.hypot(ref.pts[mark, 0][:, None] - q[:, 0], ref.pts[mark, 1][:, None] - q[:, 1]).min(1)
        return len(mark), float((off <= 0.08).mean()), through, empty

    def _in_view(self, pose: Pose, chosen: List[int]) -> Tuple[Surfaces, np.ndarray, np.ndarray, np.ndarray]:
        """What the anchors know, as seen from there: distances, what the scan returned in the same directions, and
        which of them stood still and face the robot."""
        ref = self._surfaces(chosen)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = ref.pts[:, 0] - pose[0], ref.pts[:, 1] - pose[1]
        x, y = c * dx + s * dy - self.sensor[0], -s * dx + c * dy - self.sensor[1]
        dist = np.hypot(x, y)
        facing = (-((ref.nor[:, 0] * dx + ref.nor[:, 1] * dy)) > 0.2 * dist) & (ref.trust >= 1.0)
        return ref, dist, self.view[(np.degrees(np.arctan2(y, x)) / 2.0).round().astype(int) % 180], facing

    def _look(self, scan: np.ndarray) -> None:
        """Nearest return of every 2 degrees and its neighbours: the beams do not hit an edge exactly."""
        x, y = scan[:, 0] - self.sensor[0], scan[:, 1] - self.sensor[1]
        k, r = (np.degrees(np.arctan2(y, x)) / 2.0).round().astype(int) % 180, np.hypot(x, y)
        near = np.full(180, np.inf)
        np.minimum.at(near, k, r)
        self.view = np.minimum(near, np.minimum(np.roll(near, 1), np.roll(near, -1)))

    def _proven(self, m: Optional[Match], chosen: List[int], pts: np.ndarray, nor: np.ndarray) -> bool:
        """Good enough to believe the scan and not the wheels, near to where the robot should be: the scan fits, and
        what should be there is."""
        if m is None or not self._certain(m):
            return False
        facts = self._expected(m, chosen, pts, nor)
        return self._unopposed(facts) and (facts[0] >= MARKS or m.seen[0] >= 0.10)

    def _all_there(self, m: Match, chosen: List[int], pts: np.ndarray, nor: np.ndarray) -> int:
        """However much else the scan shows, is everything there that should be in view, and does it fix both
        directions? Beside its route, and among new debris, the robot sees much that no anchor saw. That speaks against
        nothing. Then the number of marks, else 0."""
        if m.points < 12 or m.rms > 0.025 or m.seen[0] < 0.05:
            return 0
        marks, there, through, empty = self._expected(m, chosen, pts, nor)
        return marks if marks >= MARKS and there >= 0.8 and through <= 0.05 and empty <= 0.10 else 0

    @staticmethod
    def _unopposed(facts: Tuple[int, float, float, float]) -> bool:
        """Is anything missing that should be in view? One crate looks like the next, but not all that is around it."""
        marks, there, through, empty = facts
        return through <= 0.15 and empty <= EMPTY and (marks < MARKS or there >= 0.7)

    def _credible(
        self, m: Match, chosen: List[int], pts: np.ndarray, nor: np.ndarray, sparse: bool = False
    ) -> bool:
        """Who is lost needs a better reason to believe that he is where he thought than one who is not. With two fifths
        of the scan on known surfaces and none of the marks there, a robot was sure of the start 3.7 m away from it."""
        if not (self.lost or sparse or self.rest_fix is not None):
            return True
        facts = self._expected(m, chosen, pts, nor)
        if sparse and (facts[0] < MARKS or m.seen[0] < 0.10):
            return False
        return not self._bent(m) and self._unopposed(facts)

    def _surprise(self, m: Match, P: np.ndarray) -> float:
        """Squared distance, in standard deviations, of what the scan alone says from the prediction."""
        pull = np.linalg.solve(P + SHARED, self._moved(m.pose))
        return float(pull @ self._moved(m.pose) + pull @ np.linalg.pinv(m.info, rcond=1e-9) @ pull)

    def _take(self, m: Match, P: np.ndarray, learn: bool = True) -> None:
        """The pose that was found becomes the pose; what the scales had to do with the difference is learned. A robot
        that was lost knows its place again only when the scan fixes both directions: two bare walls do not."""
        found = not learn or (not self.lost and not self.broke) or m.seen[0] >= CERTAIN_SEEN or self.sure_of_home
        self.P[:3, :3] = P
        wide = P + SHARED
        back = np.linalg.inv(wide)
        K = self.P[:, :3] @ back if learn else np.vstack((P @ back, np.zeros((2, 3))))
        step = K @ self._moved(m.pose)
        # (wide + scan^-1)^-1, written so that a direction the scan does not see needs no inverse
        S = back - back @ np.linalg.inv(back + m.info) @ back
        new = self.P - self.P[:, :3] @ S @ self.P[:3, :] if learn else self.P.copy()
        if not learn:
            new[:3, :3] = P - P @ S @ P
            new[3:, :3] = new[:3, 3:].T * 0.0
            new[:3, 3:] = 0.0
        self.P = 0.5 * (new + new.T)
        self.P[:3, :3] += np.diag(np.maximum(np.diag(FLOOR) - np.diag(self.P[:3, :3]), 0.0))
        self.x[:3] = float(self.x[0] + step[0]), float(self.x[1] + step[1]), _wrap(float(self.x[2] + step[2]))
        self.x[3:] = np.clip(self.x[3:] + step[3:], -0.03, 0.03)
        self.last, self.accepted, self.reason, self.unmatched_m = m, True, '', 0.0
        if found:
            self.misses = 0
            if self.doubtful is None:
                self._now_sure()
        if not learn:
            self.adrift = 0
            self._clear_votes()

    def _search(self, pts: np.ndarray, nor: np.ndarray, scan: np.ndarray) -> None:
        """Lost: lay the scan over all of the sure route that the robot can be near to, at once, so that places that
        look alike compete (after Olson, ICRA 2009): every 0.25 m and 4 deg on a coarse map, and the best of them in
        earnest. Believed when no other place fits as well and the same place wins again, far from the predicted one
        five times in all. Twice as far as the wheels went, for the robot may have been carried or thrown."""
        assert self.raw is not None
        self.looks += 1
        if self.looks % 2 and self.way > STILL_M:  # standing still it has nothing else to do
            return
        sure = np.array(self._sure_only(list(range(len(self.anchors)))), dtype=int)
        if len(pts) < LEAST_TO_LOOK or not len(sure):
            return
        away = np.hypot(self.where[sure, 0] - self.sure[0], self.where[sure, 1] - self.sure[1])
        near = np.sort(sure[np.argsort(away)[: max(1, min(LOOK_AT, int((away <= 2.0 * self.unsure_m + 1.5).sum())))]])
        # Spots every two cells of a map of 12.5 cm around the anchors and the predicted place. The scan, turned once,
        # lies on the same cells beside each of them
        size, shift = 0.125, 2 * np.arange(-9, 10)
        middle = 2 * np.round(np.vstack((self.x[:2], self.where[near[::4]])) / (2 * size)).astype(int)
        spots = _spots(middle, shift)
        # Allow for both signs of any rotated beam. A fixed 31-cell border can wrap or overflow for an 8 m scan.
        border = max(31, math.ceil(float(np.hypot(*pts.T).max()) / size))
        low, high = spots.min(0) - border, spots.max(0) + border + 1
        cell = np.floor(np.vstack([self.anchors[k].pts for k in near]) / size).astype(int)
        cell = cell[((cell > low) & (cell < high)).all(1)] - low
        wide = int(high[1] - low[1]) + 1
        field = _map(cell, int(high[0] - low[0] + 1), wide)
        src = pts[np.linspace(0, len(pts) - 1, min(len(pts), 60)).astype(int)]
        heading = self._heading() if self.lost else float(self.x[2])
        turns = np.radians(np.arange(-20.0, 20.1, 4.0))
        c, s = np.cos(heading + turns)[:, None], np.sin(heading + turns)[:, None]
        across = np.floor((s * src[:, 0] + c * src[:, 1]) / size)
        beam = np.floor((c * src[:, 0] - s * src[:, 1]) / size) * wide + across
        spot = (spots - low) @ np.array([wide, 1])
        table = _scores(field, spot, beam.astype(int))
        spots = spots * size
        here = self.last.share if self.accepted and self.doubtful is None and self.last is not None else 0.0
        flat = np.linalg.inv(np.diag([1.0, 1.0, 0.5]) ** 2)
        hits: List[Tuple[float, Match]] = []
        polar = self._polar(scan)
        fine, self.fine = self.fine, False
        for _ in range(4):
            t, k = np.unravel_index(int(np.argmax(table)), table.shape)
            if table[t, k] < 0.15:
                break
            guess = (float(spots[k, 0]), float(spots[k, 1]), _wrap(heading + float(turns[t])))
            table[:, np.hypot(spots[:, 0] - guess[0], spots[:, 1] - guess[1]) < 0.35] = 0.0
            some = self._sure_only(self._around(guess, scan, self.FAR_M, polar))
            m = self._lay_over(pts, nor, guess, guess, flat, some, 0.35, 12) if some else None
            # Being carried with odometry off can also turn the robot. Beyond GYRO_HOLDS require all five votes.
            if m is None or abs(_wrap(m.pose[2] - heading)) > 0.45 or m.share < here + 0.10:
                continue
            some = self._sure_only(self._around(m.pose, scan, self.FAR_M, polar)) or some
            # Two fifths of a scan fit in many places. Elsewhere everything must be there that should be, or nothing new
            share, marks = self._share_in_range(m, some, pts), self._all_there(m, some, pts, nor)
            if (
                (m.points >= LEAST_TO_LOOK and marks and (share >= 0.40 or (share >= 0.30 and marks >= 20)))
                or (self._near_by(m) and self._proven(m, some, pts, nor))
                # An isolated patch of 24 points can match perfectly in two different places.
                or (m.points >= 30 and m.share >= 0.90 and self._certain(m)
                    and self._unopposed(self._expected(m, some, pts, nor)))
            ):
                hits.append((share, m))
        self.fine = fine
        best, m = max(hits, key=lambda h: h[0], default=(0.0, None))
        if m is None or any(
            share > best - 0.10 and math.hypot(h.pose[0] - m.pose[0], h.pose[1] - m.pose[1]) > 0.3 for share, h in hits
        ):
            self.agreed = max(0, self.agreed - 1)
            if not self.agreed:
                self.found = None
            return
        again = self.found is not None and self._same(compose(self.found, self.raw), m.pose)
        self.agreed = self.agreed + 1 if again else 1
        self.found = compose(m.pose, between(self.raw, (0.0, 0.0, 0.0)))
        if again and (self._near_by(m) or self.agreed >= AGREED_FAR):
            self._forget_doubtful()
            self._take(m, self._loosened(m), learn=False)

    def _near_by(self, m: Match) -> bool:
        return math.hypot(m.pose[0] - self.x[0], m.pose[1] - self.x[1]) < 1.0 and not self._bent(m)

    @staticmethod
    def _same(a: Pose, b: Pose) -> bool:
        """The same place?"""
        return math.hypot(a[0] - b[0], a[1] - b[1]) < 0.20 and abs(_wrap(a[2] - b[2])) < 0.10

    @property
    def lost(self) -> bool:
        """No scan has fitted for a while, or only anchors that were taken while none did: the pose is a guess."""
        return self.misses >= LOST_AFTER or self.doubtful is not None

    @property
    def sure_of_home(self) -> bool:
        """Good enough to say that this is the start. A start of which too few points are seen for a fit will do, as
        long as nothing spoke against the odometry since the last scan that fitted, and that was not long ago."""
        spread = math.sqrt(float(np.linalg.eigvalsh(self.P[:2, :2])[1]))
        # With no anchors, misses stays zero. Limit each leg of a blind round trip, including link interruptions.
        way = self.unmatched_m if self.anchors else max(self.blind_out, self.unmatched_m - self.blind_out)
        near = spread <= SURE_OF_HOME[0] and way <= SURE_OF_HOME[1]
        return (not self.broke and not self.contradicted and self.doubtful is None and self.adrift < ADRIFT_AFTER
                and self.verify_from is None and (near or (bool(self.anchors) and not self.lost)))

    def _moved(self, pose: Pose) -> np.ndarray:
        return np.array([pose[0] - self.x[0], pose[1] - self.x[1], _wrap(pose[2] - self.x[2])])

    def _new_place(self) -> bool:
        return (
            len(self.anchors) < self.START_SCANS
            or float(np.hypot(self.where[:, 0] - self.x[0], self.where[:, 1] - self.x[1]).min()) >= self.ANCHOR_EVERY_M
        )

    def _remember(self, pts: np.ndarray, nor: np.ndarray) -> None:
        if not self._new_place():
            return
        pose = self.pose
        c, s = math.cos(pose[2]), math.sin(pose[2])
        R = np.array([[c, -s], [s, c]])
        if not self.accepted and self.doubtful is None and len(self.anchors) >= self.START_SCANS and self.misses:
            self.doubtful, self.doubtful_scans = len(self.anchors), [0, 0]
        pts, nor, _ = thin_out(pts, nor, ANCHOR_POINTS)
        pts, nor = pts @ R.T + np.array(pose[:2]), nor @ R.T
        trust = np.full(len(pts), NEW)
        work = np.empty((len(pts), ANCHOR_POINTS)), np.empty((len(pts), ANCHOR_POINTS))
        close: np.ndarray = np.zeros(0, dtype=int)
        if len(self.where):
            close = np.flatnonzero(np.hypot(self.where[:, 0] - pose[0], self.where[:, 1] - pose[1]) <= 1.5)
        # Updating trust changes which ref point wins a cell, even for older anchors.
        self._recent.clear()
        self.known = None
        for k in close[-10:]:
            old = self.anchors[k]
            n = len(old.pts)
            j, dist = _nearest_points(
                pts[:, 0],
                pts[:, 1],
                old.pts[:, 0].copy(),
                old.pts[:, 1].copy(),
                work[0][:, :n].copy(),
                work[1][:, :n].copy(),
            )
            off = np.abs(((pts - old.pts[j]) * old.nor[j]).sum(1))
            still = (dist <= 0.15) & (off <= 0.04) & ((nor * old.nor[j]).sum(1) > 0.8)
            trust[still] = 1.0
            old.trust[j[still]] = 1.0
        self.anchors.append(Anchor(pose, pts, nor, trust))
        self.where = np.vstack((self.where, [pose[:2]]))


def _short_drive() -> List[bytes]:
    """What a localizer knows after each scan of a drive in a made-up hall: out, back, and looking for its place."""
    loc, seen = RouteLocalizer(), []
    beams = np.arange(360)
    angle = np.radians(beams)
    for k in range(20):
        x, turn = 0.12 * min(k, 14), 0.01 * k       # the last scans are taken where the robot stands and turns
        ahead, left = np.cos(angle + turn), np.sin(angle + turn)
        r = np.minimum(np.where(ahead > 0, 3.1 - x, 1.2 + x) / np.maximum(np.abs(ahead), 1e-9),
                       np.where(left > 0, 0.9, 0.7) / np.maximum(np.abs(left), 1e-9))
        r = np.where((beams + 7 * k) % 97 < 9, 0.6 * r, r) + 0.008 * np.sin(12.9898 * beams + 78.233 * k)
        scan = np.stack((r * np.cos(angle) - 0.032, r * np.sin(angle)), axis=1)[r <= 3.5]
        if k >= 17:     # as if the marks had been missing for long: it looks along the whole route
            loc.adrift, loc.unsure_m = ADRIFT_AFTER + 1, 3.0
        elif k >= 14:   # as if lost
            loc.misses, loc.unsure_m = LOST_AFTER, 3.0
        # the controller hands over both kinds of numbers: float64 when it corrected the time of the beams
        scan = scan.astype(np.float32) if k % 2 else scan
        loc.update(0.2 * k, (x, 0.0, turn), scan, k < 14)
        m = loc.last
        # as update() found them: computing them once more took an eighth of the whole check on the Raspberry Pi
        seen += [a.tobytes() for a in loc.normals]
        seen += [loc.x.tobytes(), loc.P.tobytes(), loc.view.tobytes(), loc.weight.tobytes(),
                 b'' if m is None else np.array([*m.pose, *m.info.flat, m.share, m.rms, *m.seen, *m.weak]).tobytes()]
        if loc.known is not None:
            seen.append(loc.known[1].table.tobytes())
    # _search() uses only the best place on its map, so the map and the spots on it are compared here as well
    many = np.arange(200)
    seen.append(_map(np.stack((1 + many % 38, 1 + 7 * many % 48), axis=1), 40, 50).tobytes())
    seen.append(_spots(np.array([[4, -6], [-40, 10], [0, 0], [4, -6]]), 2 * np.arange(-9, 10)).tobytes())
    field = np.abs(np.sin(12.9898 * np.arange(4000.0))).astype(np.float32)      # sums that no map of _search() has
    for beams_used in (25, 32, 47, 60):
        beam = 131 * np.arange(3 * beams_used).reshape(3, beams_used) % 3000
        seen.append(_scores(field, np.arange(500), beam).tobytes())
    return seen


def use_kernels_if_they_agree() -> bool:
    """The C versions against the Python ones on this computer, once, before the first localizer starts. Another NumPy
    or another C library may add up or round in another order, and a last bit moves the pose by millimetres. Whatever
    goes wrong here, the robot can still be localized in Python."""
    with _CHECKING:     # another thread waits here: it must not start while the C versions are switched off
        if RouteLocalizer._kernels_checked:
            return kernels.LIB is not None
        RouteLocalizer._kernels_checked = True      # now, because the check makes localizers of its own
        if kernels.LIB is None:
            warnings.warn("route_kernels.c is not built. The route localizer runs in Python: on the Raspberry Pi a "
                          "scan then takes longer than a control tick while the robot looks for its place (#158)",
                          RuntimeWarning, stacklevel=3)
            return False
        lib, same, why = kernels.LIB, False, "do not repeat the Python ones on this computer"
        size = np.setbufsize(8192)      # with another one scores() would go to Python and stay unchecked
        try:
            fast = _short_drive()
            kernels.LIB = None
            same = _short_drive() == fast
        except Exception as e:
            why = f"could not be checked ({type(e).__name__}: {e})"
        finally:
            np.setbufsize(size)
            kernels.LIB = lib if same else None
        if not same:
            warnings.warn(f"The C versions of the route localizer {why}: they are not used, and the route localizer is "
                          "slow (#158)", RuntimeWarning, stacklevel=3)
        return same
