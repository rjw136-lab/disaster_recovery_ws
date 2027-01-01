"""Names and distances of the things in the view from behind the robot (#129).

A detector finds a thing in a photo; the depth of that photo says where it stands. From then on the name stays at that
place in the room, and its distance changes with the robot, not only with the next photo. The distance is measured to
where the thing touches the floor. Its size is measured in metres too: what is lower than the beam of the LiDAR is
shown in yellow and with its height, for the robot itself sees nothing there (#135).
"""
import copy
import itertools
import math
from typing import Any, Callable, Dict, List, NamedTuple, Optional, Sequence, Set, Tuple

import cv2
import numpy as np
from drive_types import Found, Pose
from PIL import Image, ImageDraw, ImageFont

# Only what may stand in a building is shown: any other name is a mistake here
KOREAN = {
    'person': '사람', 'chair': '의자', 'cabinet/shelf': '책장·수납장', 'desk': '책상', 'dining table': '탁자',
    'coffee table': '탁자', 'stool': '걸상', 'bench': '벤치', 'couch': '소파', 'bed': '침대', 'storage box': '상자',
    'computer box': '컴퓨터 본체', 'basket': '바구니', 'barrel/bucket': '통', 'trash bin/can': '휴지통',
    'backpack': '배낭', 'handbag': '가방', 'luggage': '여행 가방', 'suitcase': '여행 가방', 'umbrella': '우산',
    'sneakers': '신발', 'leather shoes': '신발', 'boots': '신발', 'slippers': '슬리퍼', 'sandals': '슬리퍼',
    'bottle': '병', 'cup': '컵', 'canned': '캔', 'book': '책', 'tv': '모니터', 'laptop': '노트북', 'printer': '프린터',
    'fan': '선풍기', 'air conditioner': '에어컨', 'refrigerator': '냉장고', 'washing machine': '세탁기',
    'radiator': '방열기', 'extension cord': '연장선', 'potted plant': '화분', 'sink': '세면대', 'toilet': '변기',
    'fire extinguisher': '소화기', 'fire hydrant': '소화전', 'traffic cone': '고깔', 'ladder': '사다리',
    'broom': '빗자루', 'mop': '대걸레', 'shovel': '삽', 'toy': '장난감', 'wheelchair': '휠체어', 'stroller': '유모차',
    'trolley': '손수레', 'dog': '개', 'cat': '고양이', 'soccer': '공', 'basketball': '공', 'low_obstacle': '낮은 장애물',
}
ALIVE = ('person', 'dog', 'cat')
PERSON, LOW, OTHER = (255, 120, 60), (255, 205, 40), (70, 200, 255)       # RGB
LOW_M, MOST_M = 0.17, 1.2               # lower than this it is under the LiDAR's beam (0.182 m); more is not measured


# A tall appliance can exceed the old 1.2 m limit even with its top fully in view.
FURNITURE = ('cabinet/shelf', 'refrigerator')
FURNITURE_MAX_M = 2.5


def _area(b: Sequence[float]) -> float:
    return max(b[2] - b[0], 0.0) * max(b[3] - b[1], 0.0)


def _both(a: Sequence[float], b: Sequence[float]) -> float:
    return _area((max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])))


def part_inside(a: Sequence[float], b: Sequence[float]) -> float:
    """How much of the smaller box lies in the other."""
    return _both(a, b) / max(min(_area(a), _area(b)), 1.0)


def overlap(a: Sequence[float], b: Sequence[float]) -> float:
    return _both(a, b) / max(_area(a) + _area(b) - _both(a, b), 1.0)


def _covers(q: Found, f: Found) -> bool:
    """Whether the thing q fills most of the box of f. A box alone says less: a low thing may stand in front of q."""
    if q.shape is None:
        return overlap(q.box, f.box) > 0.5
    x0, y0, x1, y1 = (max(int(v), 0) for v in f.box)
    part = q.shape[y0:y1 + 1, x0:x1 + 1]
    return bool(part.size) and float(part.mean()) > 0.5


def _same_person(q: Found, f: Found) -> bool:
    """A person far behind another lies in the box of the nearer one, but not in the shape."""
    if q.name != 'person' or f.name != 'person':
        return False
    if q.shape is None or f.shape is None:
        return part_inside(q.box, f.box) > 0.5
    both, smaller = np.count_nonzero(q.shape & f.shape), min(np.count_nonzero(q.shape), np.count_nonzero(f.shape))
    return both > 0.5 * max(smaller, 1)


def where_people_are(found: Sequence[Found], shape: Tuple[int, int]) -> Optional[np.ndarray]:
    """rows x cols bool, or None. Also the points that lie on the floor: shoes."""
    people = None
    for f in found:
        if f.name in ALIVE:
            people = np.zeros(shape, bool) if people is None else people
            x0, y0, x1, y1 = (max(int(v), 0) for v in (f.box[0], f.box[1], f.box[2] + 1, f.box[3] + 1))
            part = np.s_[y0:y1, x0:x1]
            people[part] |= True if f.shape is None else f.shape[part]
    return people


def _sound(found: Sequence[Found]) -> List[Found]:
    """Without a box that is no box. A shape without a point says no more than the box."""
    return [f if f.shape is None or f.shape.any() else f._replace(shape=None)
            for f in found if all(map(math.isfinite, (*f.box, f.score)))]


def merge(sharp: Optional[Sequence[Found]], wide: Sequence[Found], own: Sequence[Found]) -> List[Found]:
    """One name for one thing. sharp: best at people and chairs (None: there is no such detector); wide: many kinds;
    own: low things on our floors. A person whom only one of them sees is kept, and marked as not agreed; also one whom
    another detector takes for the chair below."""
    sharp, wide, own = None if sharp is None else _sound(sharp), _sound(wide), _sound(own)
    out = [f for f in sharp or [] if f.name in ('chair', *ALIVE)]
    left = {'chair', 'dog', 'cat'} if sharp is not None else set()
    for f in sorted(wide, key=lambda f: -f.score):
        if f.name not in KOREAN or f.name in left:
            continue
        if f.name == 'person':
            if not any(_same_person(q, f) for q in out):
                out.append(f)
        elif not any(overlap(q.box, f.box) > 0.6
                     or (KOREAN[q.name] == KOREAN[f.name] and part_inside(q.box, f.box) > 0.7) for q in out):
            out.append(f)
    for f in own:
        if f.name in KOREAN and not any(_covers(q, f) if f.name == 'low_obstacle' else _same_person(q, f) or (
                q.name == f.name != 'person' and part_inside(q.box, f.box) > 0.5) for q in out):
            out.append(f)
    answers = [sharp or [], wide, own]
    return [f._replace(agreed=sum(any(_same_person(q, f) for q in answer) for answer in answers) > 1) for f in out]


class Spot(NamedTuple):
    """A thing in one photo, robot frame, metres."""
    x: float                            # where it touches the floor, on the near side
    y: float
    deep: float                         # away from the robot
    wide: float
    top: float
    whole: bool                         # the photo shows its upper end too
    core: np.ndarray                    # which points it has
    side: float                         # how far the middle of its near side lies to the left of x, y


def _chair_outline(f: Found) -> Dict[str, Any]:
    """Keep the gaps between the legs. Coordinates are thousandths of the detection box."""
    if f.name != 'chair' or f.shape is None:
        return {}
    left, top, right, bottom = f.box
    x, y = max(0, int(left)), max(0, int(top))
    if right - left < 3 or bottom - top < 3:
        return {}
    mask = f.shape[y:int(bottom) + 1, x:int(right) + 1].astype(np.uint8)
    if not mask.size:
        return {}
    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    # Never send a partial object when the mask is badly fragmented.
    rings: List[List[int]] = []
    budget = 256
    for contour in contours:
        if cv2.contourArea(contour) < 4:
            continue
        points = cv2.approxPolyDP(contour, 1.0, True).reshape(-1, 2)
        if len(points) < 3:
            continue
        budget -= len(points)
        if budget < 0 or len(rings) >= 32:
            return {}
        unit = (points + (x - left, y - top)) / (right - left, bottom - top)
        rings.append(np.rint(np.clip(unit, 0, 1) * 1000).astype(int).ravel().tolist())
    return {'rings': rings} if rings else {}


class Look(NamedTuple):
    """What the last photo showed."""
    found: Found
    far: Optional[float]                # m; None: nobody can tell
    thing: 'Optional[Thing]'
    again: bool = False                 # without a place: the photo before showed it as well


class Thing:
    _count = itertools.count(1)

    def __init__(self, name: str, at: Tuple[float, float], yaw: float, spot: Spot, score: float, now: float):
        self.name, self.at, self.score, self.hits, self.seen = name, at, score, 1, now
        self.number, self.away = next(self._count), now       # away: until when no photo has shown its place
        self.agreed = False                                   # stays True once two detectors have seen it
        self.yaw, self.deep, self.wide, self.side = yaw, spot.deep, spot.wide, spot.side
        self.top, self.whole = spot.top, spot.whole
        self.measured = math.hypot(spot.x, spot.y)            # from this near
        self.cm = round(100 * self.top)

    def measure(self, spot: Spot, yaw: float) -> bool:
        """The size from another photo. What was seen from near counts for more than what is seen from far. True: it is
        seen from another side now, and its place is another one too."""
        far = math.hypot(spot.x, spot.y)
        part = 0.5 * min(1.0, (self.measured / max(far, 1e-3)) ** 2)
        self.measured = min(far, 1.02 * self.measured)
        turned = math.remainder(yaw - self.yaw, 2 * math.pi)
        aside = 1.0 if abs(turned) > 0.5 else part            # from another side: its width there is another one
        self.yaw += aside * turned
        self.deep, self.wide, self.side = (was + aside * (new - was) for was, new in (
            (self.deep, spot.deep), (self.wide, spot.wide), (self.side, spot.side)))
        if self.whole and spot.whole:
            self.top += part * (spot.top - self.top)
        elif not self.whole:                                  # until now only: at least this high
            self.top, self.whole = spot.top if spot.whole else max(self.top, spot.top), spot.whole
        elif spot.top > self.top + 0.03 or self.top < LOW_M <= spot.top:    # higher than it was said to be, and cut off
            self.top, self.whole = spot.top, False
        if abs(100 * self.top - self.cm) > 0.7:               # the label does not flicker between two numbers
            self.cm = round(100 * self.top)
        return aside == 1.0

    @property
    def height_m(self) -> Optional[float]:
        if not self.whole:
            return None
        return round(self.top, 4) if self.name in FURNITURE else self.cm / 100

    @property
    def low(self) -> bool:
        """The LiDAR looks over it."""
        return self.whole and self.top < LOW_M and self.name not in ALIVE

    @property
    def colour(self) -> Tuple[int, int, int]:
        return PERSON if self.name == 'person' else LOW if self.low else OTHER


class Names:
    KEEP_S, ALIVE_S = 3.4, 1.6          # a name stays this long after the last photo of it; people walk away
    AWAY_S = 60.0                       # and this long while the camera looks elsewhere (people do not)
    NEAR_M, NEAR_PART = 0.45, 0.15      # within this, or this share of its distance, it is the same thing
    WALK_M = 1.0                        # and a person who was seen a moment ago within this
    BESIDE = 31                         # photo points: what hides a thing lies within half of this beside its own find
    SURE = 0.60                         # shown at once; below this it must be found twice, or by two detectors
    TALL_M, REACH_M = 0.015, 6.0
    TOP = 0.17                          # a wide window cuts off 11 % at the top, and the buttons lie over the rest
    EACH, MANY = 4, {'person': 20, 'low_obstacle': 8}         # of ten chairs only the nearest get a name

    def __init__(self, font: str, size: int = 24):
        self._font, self._size = ImageFont.truetype(font, size), size
        self._labels: Dict[Tuple[str, Tuple[int, int, int]], np.ndarray] = {}
        self.things: List[Thing] = []                         # replaced, not changed: another thread writes them
        self._last: List[Look] = []
        self._when = -math.inf                                # the photo before

    def forget(self) -> None:
        self.things, self._last = [], []

    def see(self, found: Sequence[Found], foot: np.ndarray, standing: np.ndarray, pose: Pose,
            now: float, camera: Optional[Tuple[float, float, float]] = None,
            floor_confirmed: bool = False) -> Tuple[np.ndarray, Optional[np.ndarray]]:
        """foot: where each point of the photo lies, robot frame; standing: not floor. Both as drive_scene gives them.

        floor_confirmed: a reliable plane and scale were fitted to this very photo.
        Returns the outlines to paint on the photo (rows x cols x 4) and where people are (or None)."""
        rows, cols = standing.shape
        tint = np.zeros((rows, cols, 4), np.uint8)
        taken: Set[int] = set()
        last: List[Look] = []
        cores: List[Tuple[Any, Tuple[int, int, int], np.ndarray]] = []
        view, things = self._field(foot, pose), [copy.copy(t) for t in self.things]
        for t in things:
            if t.name not in ALIVE and t.hits > 2 and now - t.seen < self.AWAY_S and not view(t.at):
                t.away = now
        things = [t for t in things if self._left(t, now) > 0]
        visible: List[Found] = []
        finds: List[Tuple[Found, Any, np.ndarray]] = []
        for f in sorted(found, key=lambda f: -f.score):       # the surest chooses first which thing it is
            x0, y0 = max(int(f.box[0]), 0), max(int(f.box[1]), 0)
            x1, y1 = min(int(f.box[2]) + 1, cols), min(int(f.box[3]) + 1, rows)
            if x1 - x0 < 3 or y1 - y0 < 3:
                visible.append(f)
                continue
            part = np.s_[y0:y1, x0:x1]
            # A near tile can fill the bottom edge like a cropped torso. Require
            # positive floor evidence, never discard a box just for lacking range.
            if (floor_confirmed and f.name == 'person' and not f.agreed and y0 >= .65 * rows and y1 >= .98 * rows
                    and x1 - x0 >= max(.5 * cols, 2 * (y1 - y0))):
                region = foot[part]
                above = standing[part]
                if f.shape is not None:
                    region, above = region[f.shape[part]], above[f.shape[part]]
                if (above.size >= 60 and np.isfinite(region).all() and np.all(region[..., 0] > 0)
                        and np.mean(above) <= .02 and np.all(np.abs(region[..., 2]) < self.TALL_M)):
                    continue
            visible.append(f)
            finds.append((f, part, standing[part] if f.shape is None else standing[part] & f.shape[part]))
        spots = [self._place(foot[part], body, f.shape is None, part[0].start > 3, alive=f.name in ALIVE,
                             limit=FURNITURE_MAX_M if f.name in FURNITURE else MOST_M)
                 for f, part, body in finds]
        for k, ((f, part, body), spot) in enumerate(zip(finds, list(spots))):
            if spot is not None and self._seen_through(k, finds, spots, foot):
                spot = self._place(foot[part], body, f.shape is None, part[0].start > 3, through=True,
                                   limit=FURNITURE_MAX_M if f.name in FURNITURE else MOST_M) or spot
            if spot is None:
                last.append(self._without_place(f, now))
                continue                                      # flat on the floor: nothing to bump into
            if camera is not None and f.shape is not None and f.name in FURNITURE:
                spot = self._face_height(spot, foot[part], camera, f.box[1] - part[0].start)
            thing = self._follow(things, f, spot, pose, now, taken)
            taken.add(id(thing))
            last.append(Look(f, math.hypot(spot.x, spot.y), thing))
            thing.agreed = thing.agreed or f.agreed
            cores.append((part, thing.colour, spot.core))
        for part, colour, core in reversed(cores):            # and is painted last
            core = cv2.morphologyEx(core.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
            edge = cv2.morphologyEx(cv2.copyMakeBorder(core, 1, 1, 1, 1, cv2.BORDER_CONSTANT), cv2.MORPH_GRADIENT,
                                    np.ones((3, 3), np.uint8))[1:-1, 1:-1]
            tint[part][core > 0] = (*colour, 46)
            tint[part][edge > 0] = (*colour, 235)
        people = where_people_are(visible, (rows, cols))
        self.things, self._last, self._when = things, last, now     # only now: nothing is kept of a photo that fails
        return tint, people

    def glance(self, found: Sequence[Found], now: float) -> None:
        """A photo whose distances are of no use: what is in it is told all the same, and what is too old goes."""
        self.things, self._last = ([t for t in self.things if self._left(t, now) > 0],
                                   [self._without_place(f, now) for f in found])
        self._when = now

    def _without_place(self, f: Found, now: float) -> Look:
        lately = now - self._when < 1.5
        return Look(f, None, None, lately and any(q.found.name == f.name and overlap(q.found.box, f.box) > 0.3
                                                  for q in self._last))

    def _left(self, t: Thing, now: float) -> float:
        """Seconds until the name goes."""
        return (self.ALIVE_S if t.name in ALIVE else self.KEEP_S) - (now - max(t.seen, t.away))

    @staticmethod
    def _field(foot: np.ndarray, pose: Pose) -> Callable[[Tuple[float, float]], bool]:
        """Whether a photo from this place would show what stands at a point, if nothing is in front of it."""
        ends = foot[foot.shape[0] // 2, [foot.shape[1] // 12, -foot.shape[1] // 12], :2]
        left, right = np.arctan2(ends[:, 1], ends[:, 0])

        def view(at: Tuple[float, float]) -> bool:
            dx, dy = at[0] - pose[0], at[1] - pose[1]
            return right < math.remainder(math.atan2(dy, dx) - pose[2], 2 * math.pi) < left and dx * dx + dy * dy > 0.09
        return view

    @staticmethod
    def _parts(far: np.ndarray, body: np.ndarray, first: float = 0.1) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """The near and the far points of a find, if hardly any lie in between. first: so large a part counts."""
        near, middle = np.quantile(far[body], (first, 0.5))
        between = body & (far > 1.2 * near) & (far < middle / 1.12)
        if middle <= 1.4 * near or np.count_nonzero(between) >= 0.06 * np.count_nonzero(body):
            return None
        near_ones = body & (far <= 1.2 * near)
        return None if np.count_nonzero(near_ones) < 60 else (near_ones, body & (far >= middle / 1.12))

    def _seen_through(self, k: int, finds: Sequence[Tuple[Found, Any, np.ndarray]], spots: Sequence[Optional[Spot]],
                      foot: np.ndarray) -> bool:
        """Whether the near points of a find are those of another one: the legs of a chair, through which it is seen.

        They lie in the box of a larger find, beside its points, and are as far away: it has its own name there.
        In its shape they need not be: just the wheel that hides the thing is often missing. Of a person the near part
        counts, and of a find without a shape: its box holds what is behind it too (a chair's feet, found as low)."""
        f, part, body = finds[k]
        far = np.hypot(foot[part][..., 0], foot[part][..., 1])
        parts = None if f.name in ALIVE or f.shape is None else self._parts(far, body)
        if parts is None:
            return False
        near, (rows, cols) = float(np.median(far[parts[0]])), np.nonzero(parts[0])
        y, x = np.median(rows) + part[0].start, np.median(cols) + part[1].start
        for j, (q, at, its) in enumerate(finds):
            inside = at[0].start <= y < at[0].stop and at[1].start <= x < at[1].stop
            if j != k and inside and spots[j] is not None and np.count_nonzero(its) > 4 * len(rows):
                there = np.hypot(foot[at][..., 0], foot[at][..., 1])
                low, high = np.quantile(there[its], (0.05, 0.9))
                around = np.zeros(foot.shape[:2], np.uint8)
                around[at] = its & (there < 1.3 * near) & (there > 0.7 * near)
                around[part][parts[0]] = 0                    # not itself
                beside = cv2.dilate(around, np.ones((self.BESIDE, self.BESIDE), np.uint8))[part] > 0
                if 0.9 * low < near < 1.15 * high and np.count_nonzero(beside & parts[0]) > 0.6 * len(rows):
                    return True
        return False

    def _place(self, foot: np.ndarray, body: np.ndarray, only_box: bool, whole: bool, through: bool = False,
               alive: bool = False, limit: float = MOST_M) -> Optional[Spot]:
        """through: the near part of it belongs to another thing (_seen_through). Else the near part counts: a wall
        that shines through a trolley does not carry it away."""
        if np.count_nonzero(body) < 60:
            return None
        far, high = np.hypot(foot[..., 0], foot[..., 1]), foot[..., 2]
        parts = self._parts(far, body, 0.03 if alive and not only_box else 0.1)       # a hand is enough
        if parts is not None:
            body = parts[through]
        core = body & (far < (1.35 if only_box else 1.6) * np.quantile(far[body], 0.3))        # not what is behind it
        dist = far[core]
        if len(dist) < 30 or np.quantile(high[core], 0.98) < self.TALL_M or dist.min() > self.REACH_M:
            return None
        low = core & (high < 0.04)
        columns = np.flatnonzero(low.any(0))
        if len(columns) > 5:                                  # where it touches the floor
            row = len(low) - 1 - low[::-1].argmax(0)[columns]
            points, d = foot[row, columns, :2], far[row, columns]
            d_here = float(np.quantile(d, 0.2))               # a cord that runs away from the robot: its near end
            near = d <= np.quantile(d, 0.4)
        else:                                                 # its foot is outside the photo: the nearest part
            points, d = foot[core][:, :2], dist
            d_here = float(np.quantile(d, 0.1))
            near = d <= d_here
        if d_here > self.REACH_M:                             # and what has no distance lies far away (drive_models)
            return None
        x, y = np.median(points[near], 0)
        ux, uy = np.array([x, y]) / max(math.hypot(x, y), 1e-6)
        top = float(np.quantile(high[core], 0.995))
        whole = whole and top < limit
        flat = whole and top < LOW_M and not only_box         # the camera looks down on it: both ends are in view
        if flat:                                              # up to where nothing of it is seen for 12 cm
            core = body & (high < top + 0.02)
            ahead = np.sort(far[core])
            gaps = np.flatnonzero(np.diff(ahead) > 0.12)
            core = core & (far <= (ahead[gaps[0]] if len(gaps) else ahead[-1]))
        along, aside = foot[core][:, :2] @ (ux, uy), foot[core][:, :2] @ (-uy, ux)
        left, right = np.quantile(aside, (0.995, 0.005))
        front, back = np.quantile(along, (0.02, 0.99)) if flat else (d_here, np.quantile(along, 0.95))
        wide = float(left - right)
        return Spot(float(ux * front), float(uy * front), min(max(float(back - front), 0.02),
                                                              1.5 if flat else max(wide, 0.05)), wide,
                    min(top, limit), whole, core, float(left + right) / 2)

    @staticmethod
    def _face_height(spot: Spot, points: np.ndarray, camera: Tuple[float, float, float], edge: float) -> Spot:
        """Intersect rays at the box top with the front face. A mask often omits the thin top rim.

        Use the measured camera centre and the rays already corrected for pitch by DriveScene.
        Require a broad, consistent face and agreement with the observed height.
        """
        if not spot.whole or spot.top < .3 or not 0 <= edge < 1:
            return spot
        core = spot.core
        z = points[..., 2]
        middle = core & (z > .15 * spot.top) & (z < .75 * spot.top)
        cols = np.flatnonzero(middle.sum(0) >= 10)
        if len(cols) < max(10, .4 * core.shape[1]):
            return spot
        rays = points[:, cols] - camera
        distance = np.linalg.norm(rays[..., :2], axis=2)
        if not np.isfinite(rays).all() or distance.min() <= 0:
            return spot
        face = np.nanmedian(np.where(middle[:, cols], distance, np.nan), axis=0)
        slope = rays[:2, :, 2] / distance[:2]
        height = camera[2] + face * ((1 - edge) * slope[0] + edge * slope[1])
        lo, top, hi = np.quantile(height, (.25, .5, .75))
        if hi - lo > .08 * top or abs(top - spot.top) > .15 * spot.top or top >= FURNITURE_MAX_M:
            return spot
        return spot._replace(top=float(top))

    def _near(self, far: float) -> float:
        return max(self.NEAR_M, self.NEAR_PART * far)

    def _follow(self, things: List[Thing], f: Found, spot: Spot, pose: Pose, now: float, taken: Set[int]) -> Thing:
        c, s = math.cos(pose[2]), math.sin(pose[2])
        at, reach = (pose[0] + c * spot.x - s * spot.y, pose[1] + s * spot.x + c * spot.y), self._near(
            math.hypot(spot.x, spot.y))
        yaw = pose[2] + math.atan2(spot.y, spot.x)

        def walked(t: Thing) -> float:                        # else one person who walks would leave a row of names
            return min(0.3 + 2.0 * (now - t.seen), self.WALK_M) if f.name in ALIVE else 0.0
        near = [t for t in things if KOREAN[t.name] == KOREAN[f.name] and id(t) not in taken
                and math.dist(t.at, at) < max(reach, walked(t))]
        if not near:
            things.append(Thing(f.name, at, yaw, spot, f.score, now))
            return things[-1]
        t = min(near, key=lambda t: math.dist(t.at, at))
        t.at = at if t.measure(spot, yaw) or f.name in ALIVE else ((t.at[0] + at[0]) / 2, (t.at[1] + at[1]) / 2)
        t.score, t.hits, t.seen = max(0.8 * t.score, f.score), t.hits + 1, now
        return t

    @classmethod
    def _shown(cls, t: Thing) -> bool:
        return t.hits > 1 or t.score >= cls.SURE or t.agreed

    @staticmethod
    def _word(t: Thing) -> str:
        """One detector alone: a doll, or a person half hidden."""
        name = '장애물' if t.name == 'low_obstacle' and t.top > 0.3 else KOREAN[t.name]
        return name + '?' if t.name == 'person' and not t.agreed else name

    @classmethod
    def _box(cls, q: Look) -> Optional[Dict[str, Any]]:
        """For the photo in the page. None: not sure enough yet."""
        f, t = q.found, q.thing
        if not (f.score >= cls.SURE or f.agreed or q.again if t is None else cls._shown(t)):
            return None
        # A 3D track remembers earlier agreement. Only this photo's votes may trigger a person alarm.
        if f.name == 'person':
            word = KOREAN[f.name] if f.agreed else KOREAN[f.name] + '?'
        else:
            word = cls._word(t) if t is not None else KOREAN[f.name]
        return {**_chair_outline(f), 'name': f.name, 'word': word, 'score': round(f.score, 2),
                'box': [round(v, 1) for v in f.box],
                'distance_m': None if q.far is None else round(q.far, 2),
                'height_m': None if t is None else t.height_m, 'low': t is not None and t.low}

    @classmethod
    def boxes_of(cls, found: Sequence[Found]) -> List[Dict[str, Any]]:
        """Of a photo of which nothing else is known."""
        return [box for box in (cls._box(Look(f, None, None)) for f in found) if box is not None]

    def report(self) -> Dict[str, Any]:
        """For the page. boxes: what is in the last photo; things: what stands where, in the frame of the wheels."""
        boxes = [box for box in map(self._box, self._last) if box is not None]
        things = [{'id': t.number, 'name': t.name, 'word': self._word(t), 'x': round(t.at[0], 3),
                   'y': round(t.at[1], 3), 'yaw': round(t.yaw, 3), 'size': [round(t.deep, 3), round(t.wide, 3)],
                   'side': round(t.side, 3), 'height_m': t.height_m, 'low': t.low, 'score': round(t.score, 2)}
                  for t in self.things if self._shown(t)]
        return {'boxes': boxes, 'things': things}

    # ---- on the picture ----
    def low(self, now: float) -> List[Tuple[float, ...]]:
        """What the LiDAR looks over: x, y of the middle of the near side, the way it is seen from (rad), depth, width,
        height."""
        return [(t.at[0] - t.side * math.sin(t.yaw), t.at[1] + t.side * math.cos(t.yaw), t.yaw, t.deep, t.wide, t.top)
                for t in self.things if t.low and self._shown(t) and self._left(t, now) > 0]

    def write(self, picture: np.ndarray, vp: np.ndarray, robot: Pose, now: float) -> List[Dict[str, Any]]:
        """Name and distance above each thing, painted into the picture (BGR). Returns what was written."""
        rows, cols = picture.shape[:2]
        todo = []
        for t in self.things:
            if self._left(t, now) <= 0 or not self._shown(t):
                continue
            q = vp @ np.array([t.at[0], t.at[1], t.top + 0.03, 1.0])
            if q[3] <= 0.05:
                continue
            x, y = (q[0] / q[3] / 2 + 0.5) * cols, (0.5 - q[1] / q[3] / 2) * rows
            if -40 < x < cols + 40 and -200 < y < rows:
                todo.append((math.dist(t.at, robot[:2]), x, max(y, 4.0), t))
        boxes: List[Tuple[int, int, int, int]] = []
        count: Dict[str, int] = {}
        done: List[Thing] = []
        written = []
        for d, x, y, t in sorted(todo, key=lambda k: k[0]):
            what = KOREAN[t.name]
            if t.name not in ALIVE and any(KOREAN[q.name] == what and math.dist(q.at, t.at) < self._near(d)
                                           for q in done):
                continue                                      # two finds of one thing
            done.append(t)
            count[what] = count.get(what, 0) + 1
            if count[what] > self.MANY.get(t.name, self.EACH):
                continue                                      # it keeps its outline
            show_height = t.low or (t.whole and t.name in FURNITURE)
            text = f'{self._word(t)}{f" · 높이 {t.cm} cm" if show_height else ""} · 거리 {d:.1f} m'
            colour = t.colour
            label = self._label(text, colour)
            h, w = label.shape[:2]
            x0, y0 = int(min(max(x - w / 2, 2), cols - w - 2)), int(max(y - h - 10, self.TOP * rows))
            down = False
            for _ in range(12):                               # over another label: above that one, or below it
                hit = next((b for b in boxes if x0 < b[2] and x0 + w > b[0] and y0 < b[3] and y0 + h > b[1]), None)
                if hit is None:
                    break
                down = down or hit[1] - h - 3 < self.TOP * rows
                y0 = hit[3] + 3 if down else hit[1] - h - 3
            else:
                continue                                      # no free place: the nearer things keep theirs
            if x0 < 0 or y0 + h > rows:
                continue
            boxes.append((x0, y0, x0 + w, y0 + h))
            fade = min(1.0, self._left(t, now) / 0.7)
            if fade > 0.5 and y > y0 + h:
                cv2.line(picture, (int(x), y0 + h), (int(x), int(y)), colour[::-1], 2, cv2.LINE_AA)
            under, a = picture[y0:y0 + h, x0:x0 + w], label[..., 3:] * fade
            under[:] = (under * (1 - a) + label[..., :3] * a).astype(np.uint8)
            written.append({'name': t.name, 'text': text, 'distance_m': round(d, 2)})
        return written

    def _label(self, text: str, colour: Tuple[int, int, int]) -> np.ndarray:
        """BGR and strength (0..1). Drawn once, then remembered."""
        if (text, colour) not in self._labels:
            w, h = int(self._font.getlength(text)) + 16, self._size + 12
            image = Image.new('RGBA', (w, h), (*colour, 0))
            draw = ImageDraw.Draw(image)
            draw.rounded_rectangle((0, 0, w - 1, h - 1), 6, fill=(16, 20, 26, 210), outline=(*colour, 255), width=2)
            draw.text((8, 3), text, font=self._font, fill=(255, 255, 255, 255))
            a = np.asarray(image).astype(np.float32)
            if len(self._labels) > 2000:
                self._labels.clear()
            self._labels[text, colour] = np.dstack([a[..., 2::-1], a[..., 3:] / 255])
        return self._labels[text, colour]
