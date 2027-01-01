"""The view from behind the robot, built from its own photos and drawn on the GPU of the server (#129).

A photo and its depth picture become a surface that stands where the robot saw it. The last photos stay: where a newer
photo looked, the older surface is thrown away for good, so the work does not grow with the number of photos. Nothing
is invented: what no photo saw stays empty.

Frame: the wheels' own (odom), metres, z up, the robot's foot on z = 0.

A photo is worked out in one thread (take, mark: no graphics context) and drawn in another (apply, draw: the thread that
made the class). Drawing never waits for the networks: what it needs comes as plain arrays, in a Change.
"""
import copy
import math
from typing import Any, Dict, List, NamedTuple, Optional, Sequence, Tuple

import cv2
import moderngl
import numpy as np
import torch
import torch.nn.functional as nnf
from drive_types import Lens, Pose
from drive_sweep import SweepMap, eviction_index

FAR_M = 9.0                             # farther things are drawn at this distance
DRAW_FAR = 12.0
RIM = 0.02                              # a bend of 1/distance like this means: here one thing ends
GPU = torch.device('cuda')
LIDAR_Z = 0.182                         # m: the LiDAR above the floor; its beam is flat

PHOTO_VS = '''#version 330
uniform mat4 vp; uniform vec3 eye, fwd; in vec3 pos; in vec2 uv; out vec2 t; out float z; out vec3 at;
void main() { at = pos; t = uv; z = dot(pos - eye, fwd); gl_Position = vp * vec4(pos, 1.0); }'''
PHOTO_FS = '''#version 330
uniform sampler2D photo, seen, tint; uniform mat4 to_now; uniform vec4 lens; uniform vec3 eye, ground;
uniform vec2 robot; uniform float cut, back, soft; uniform int old, painted, plain;
in vec2 t; in float z; in vec3 at; layout(location=0) out vec4 colour; layout(location=1) out vec4 dist;
void main() {
  dist = vec4(0, 0, 0, 1);
  if (plain == 1) { colour = vec4(ground * (1.0 - 0.35 * clamp(z / 12.0, 0.0, 1.0)), 0.0); return; }
  bool on_floor = at.z < 0.012;
  if (old == 1) {
    vec2 to = normalize(robot - eye.xy), of = at.xy - eye.xy;
    if (at.z > 0.03 && (z < cut - back || (abs(of.x * to.y - of.y * to.x) < 0.28 && z < cut + 0.10))) discard;
    vec4 q = to_now * vec4(at, 1.0);                          // the present photo wins where both looked
    if (q.z > 0.12) {
      vec2 p = q.xy / q.z * lens.xy + lens.zw; float b = on_floor ? 0.015 + soft : 0.015;
      float far = texture(seen, p).r; bool side = at.z > 0.12 && abs(p.x - 0.5) > 0.38 && far < 1.5;
      if (all(greaterThan(p, vec2(b))) && all(lessThan(p, vec2(1.0 - b)))
          && q.z < (side ? far * 1.02 + 0.01 : far * 1.12 + 0.06)) discard;
    }
  }
  colour = vec4(texture(photo, t).rgb, 1.0);
  if (painted == 1) { vec4 q = texture(tint, t); colour.rgb = mix(colour.rgb, q.rgb, q.a); }
  if (on_floor) { vec2 e = min(t, 1.0 - t); colour.a = smoothstep(0.012, 0.015 + soft, min(e.x, e.y)); }
  dist = vec4(z, 0, 0, 1);
}'''
SOLID_VS = '''#version 330
uniform mat4 vp; uniform vec4 stand; in vec3 pos, n; in vec4 col; out vec3 nn; out vec4 c;   // stand: x, y, cos, sin
out float far;
vec3 turned(vec3 p) { return vec3(stand.z * p.x - stand.w * p.y, stand.w * p.x + stand.z * p.y, p.z); }
void main() {
  nn = turned(n); c = col; gl_Position = vp * vec4(turned(pos) + vec3(stand.xy, 0.0), 1.0); far = gl_Position.w;
}'''
SOLID_FS = '''#version 330
uniform float lit; uniform sampler2D dist; uniform int behind, ss; in vec3 nn; in vec4 c; in float far; out vec4 o;
void main() {
  if (behind == 1) {                                          // what a wall or a cupboard hides is only hinted at
    float seen = texelFetch(dist, ivec2(gl_FragCoord.xy) * ss, 0).r;
    if (seen > 0.0 && far > seen * 1.08 + 0.30) { o = c * 0.22; return; }
  }
  float light = max(0.0, dot(normalize(nn + vec3(0, 0, 1e-6)), normalize(vec3(0.35, -0.45, 0.82))));
  o = vec4(c.rgb * mix(1.0, 0.69 + 0.31 * light, lit), 1.0) * c.a;
}'''
# One unconnected dot per measured cell. No wall interpolation over missing beams.
HIT_VS = '''#version 330
uniform mat4 vp; uniform float height; in vec2 point; in float fresh; out float live;
void main() {
  gl_Position = vp * vec4(point, height, 1.0);
  gl_PointSize = clamp(10.0 / sqrt(max(0.25, gl_Position.w)), 4.0, 11.0);
  live = fresh;
}'''
HIT_FS = '''#version 330
uniform sampler2D dist; uniform int ss; in float live; out vec4 o;
void main() {
  float radius = length(gl_PointCoord - 0.5);
  if (radius > 0.5) discard;
  float seen = texelFetch(dist, ivec2(gl_FragCoord.xy) * ss, 0).r;
  if (seen > 0.0 && 1.0/gl_FragCoord.w > seen * 1.06 + 0.08) discard;
  vec3 tint = mix(vec3(0.56,0.68,0.77), vec3(0.06,0.97,0.91), live);
  vec3 rgb = mix(tint, vec3(0.02,0.13,0.19), smoothstep(0.26,0.39,radius));
  float a = mix(0.52,0.98,live) * (1.0-smoothstep(0.42,0.5,radius));
  o = vec4(rgb*a, a);
}'''
LAST_VS = '''#version 330
out vec2 t;
void main() {
  t = vec2(gl_VertexID == 1 ? 2.0 : 0.0, gl_VertexID == 2 ? 2.0 : 0.0); gl_Position = vec4(t * 2.0 - 1.0, 0.0, 1.0);
}'''
LAST_FS = '''#version 330
uniform sampler2D scene, dist, top; uniform vec3 r, u, f, ground, wall; uniform float zoom, eye_z, far, wide;
uniform int ss; in vec2 t; out vec4 o;
void main() {                                                 // upside down: the first row read is the top one
  vec2 p = vec2(t.x, 1.0 - t.y), whole = vec2(textureSize(scene, 0)); vec3 sum = vec3(0);
  ivec2 at = ivec2(p * vec2(textureSize(top, 0))) * ss;
  for (int j = 0; j < ss; j++) for (int i = 0; i < ss; i++) {
    ivec2 k = at + ivec2(i, j); vec3 c = texelFetch(scene, k, 0).rgb; vec2 w = (vec2(k) + 0.5) / whole * 2.0 - 1.0;
    if (texelFetch(dist, k, 0).r <= 0.0) {
      float dz = f.z + w.x * wide / zoom * r.z + w.y / zoom * u.z, zf = dz < 0.0 ? eye_z / max(-dz, 1e-6) : far;
      c = zf < far ? ground * (1.0 - 0.35 * clamp(zf / far, 0.0, 1.0)) : wall * 0.8;
    }
    sum += c;
  }
  vec4 q = texture(top, p); o = vec4((sum / float(ss * ss) * (1.0 - q.a) + q.rgb).bgr, 1.0);
}'''


def _most(x: torch.Tensor, n: int) -> torch.Tensor:
    return nnf.max_pool2d(x[None, None], 2 * n + 1, 1, n)[0, 0]


def _least(x: torch.Tensor, n: int) -> torch.Tensor:
    return -_most(-x, n)


def _steep(inverse: torch.Tensor, n: int) -> torch.Tensor:
    return _most(inverse, n) / _least(inverse, n) - 1


def _bend(z: torch.Tensor) -> torch.Tensor:
    """How far each point lies off the straight line of its neighbours in 1/distance: nothing on any flat surface."""
    inverse = 1 / z
    p = nnf.pad(inverse[None, None], (1, 1, 1, 1), mode='replicate')[0, 0]
    return torch.maximum((p[1:-1, 2:] + p[1:-1, :-2] - 2 * inverse).abs(),
                         (p[2:, 1:-1] + p[:-2, 1:-1] - 2 * inverse).abs()) / inverse


def tidy_edges(z: torch.Tensor, picture: torch.Tensor, reach: int = 3) -> torch.Tensor:
    """At the rim of a thing the network's distance slides from near to far over a few points. Seen from another side
    these points are shreds. Each takes the distance of the neighbours that have its own colour (weighted median)."""
    inverse = 1 / z
    rim = torch.nonzero((_steep(inverse, reach) > 0.06) & (_most(_bend(z), reach) > RIM))
    if len(rim) == 0:
        return z
    step = torch.arange(-reach, reach + 1, device=GPU)
    dy, dx = (a.reshape(-1) for a in torch.meshgrid(step, step, indexing='ij'))
    y, x = (rim[:, :1] + dy).clamp(0, z.shape[0] - 1), (rim[:, 1:] + dx).clamp(0, z.shape[1] - 1)
    unlike = ((picture[y, x] - picture[rim[:, 0], rim[:, 1]][:, None]) ** 2).sum(-1)
    weight = torch.exp(-unlike / (2 * 0.06 ** 2) - (dy ** 2 + dx ** 2) / (2 * reach ** 2))
    weight = weight / (0.02 + _steep(inverse, 1)[y, x]) + 1e-6            # those on the slide itself say little
    value, order = inverse[y, x].sort(1)
    total = weight.gather(1, order).cumsum(1)
    middle = (total < total[:, -1:] / 2).sum(1, keepdim=True).clamp(max=value.shape[1] - 1)
    z = z.clone()
    z[rim[:, 0], rim[:, 1]] = 1 / value.gather(1, middle)[:, 0]
    return z


def _solve3(m: torch.Tensor, v: torch.Tensor) -> torch.Tensor:
    """m x = v for one 3 x 3 matrix. torch.linalg waits for the card to finish; this does not."""
    a, b, c = m[:, 0], m[:, 1], m[:, 2]
    bc = torch.linalg.cross(b, c)
    det = (a * bc).sum()
    det = torch.where(det.abs() < 1e-12, torch.full_like(det, 1e-12), det)
    parts = (v * bc).sum(), (a * torch.linalg.cross(v, c)).sum(), (a * torch.linalg.cross(b, v)).sum()
    return torch.stack(parts) / det


class Ground:
    """Finds the floor in a depth picture, which also gives the metres: how high the camera sits is known."""
    NEAR, REACH = 1.6, 3.0              # m: floor used for the metres; how far low things are looked for
    FLOOR = 0.86                        # share of the floor's distance that still counts as floor, if none is found
    SEED, GROW = 0.012, 0.006           # m: this high is a thing for sure; its lower parts next to it
    LEAN = 0.12
    SHARE = 0.3                         # of the nearest points must be floor (0.81 to 1 in the drives, a wall 0.13)

    def __init__(self, lens: Lens):
        self.lens, rows, cols = lens, lens.height, lens.width
        u, v = (torch.arange(n, device=GPU, dtype=torch.float32) for n in (cols, rows))
        self.ray = torch.stack([((u - lens.cx) / lens.fx)[None].expand(rows, cols),
                                ((v - lens.cy) / lens.fy)[:, None].expand(rows, cols),
                                torch.ones(rows, cols, device=GPU)], -1)
        m = torch.tensor(lens.foot_from_cam, dtype=torch.float32, device=GPU)
        self.foot, self.at, self.height = self.ray @ m[:, :3].T, m[:, 3], float(m[2, 3])
        down = -self.foot[..., 2]
        self.plane = torch.where(down > 0.004, self.height / down.clamp(min=0.004), torch.full_like(down, 1e3))
        self.uv = torch.stack(torch.meshgrid((u + 0.5) / cols, (v + 0.5) / rows, indexing='xy'), -1)
        self._near = torch.nonzero((self.plane < self.NEAR).reshape(-1))[:, 0]
        self._view = self.plane < self.REACH
        self._rows = torch.nonzero(self._view[:, cols // 2])[:, 0].flip(0)      # from the robot outwards
        horizon = lens.cy - lens.fy * lens.foot_from_cam[2][2] / lens.foot_from_cam[2][1]
        self._beyond = (v - 0.08 * (v - horizon)).long().clamp(0, rows - 1)     # this row sees the floor 8 % farther
        y, x = torch.meshgrid(torch.linspace(-1, 1, rows, device=GPU), torch.linspace(-1, 1, cols, device=GPU),
                              indexing='ij')
        self._ramp = torch.stack([x, y, torch.ones_like(x)], -1)
        step = max(1, rows // 160)
        some = torch.zeros_like(self._view)
        some[::step, ::step] = True
        self._some = torch.nonzero((some & self._view).reshape(-1))[:, 0]
        self._a = self._ramp.reshape(-1, 3)[self._some].double()
        self._level = (1 / self.plane).reshape(-1)[self._some].double()
        self._fit_count = 0
        self._floor_fit = None                                # valid only for this lens and lean
        self.scale: Optional[torch.Tensor] = None             # of the last photo with enough floor
        self._ahead = torch.zeros((), dtype=torch.bool, device=GPU)
        self.sure = False                                     # the last photo showed the floor: its metres are its own
        self.usable = len(self._near) >= 500 and len(self._some) >= 300 and len(self._rows) >= 20
        if self.usable:
            self._base = _solve3(self._a.T @ self._a, self._a.T @ self._level)

    def metres(self, guess: torch.Tensor) -> torch.Tensor:
        """The network's depth, stretched until the floor just ahead lies where it must.

        A photo without floor (a wall right ahead) says nothing about the stretch: the last one that did is used."""
        inverse = guess.clamp(min=0.05).reciprocal()
        if not self.usable:
            return inverse.reciprocal().clamp(max=FAR_M)
        x, y = inverse.reshape(-1)[self._near], (1 / self.plane).reshape(-1)[self._near]
        k = (y / x).median()
        for _ in range(8):
            good = (x * k - y).abs() < 0.10 * y
            w = good.float() / y
            k = torch.where(good.sum() >= 500, (w * x * y).sum() / (w * x * x).sum().clamp(min=1e-9), k)
        self._ahead = floor = ((x * k - y).abs() < 0.10 * y).float().mean() > self.SHARE
        k = self.scale = torch.where(floor, k, torch.ones_like(k) if self.scale is None else self.scale)
        return 1 / (inverse * k).clamp(min=1 / FAR_M)

    def split(self, z: torch.Tensor, *, record: bool = False) -> Tuple[torch.Tensor, torch.Tensor]:
        """Which points are floor, and the depth with the slow bend of the network taken out.

        A flat floor is a straight ramp of 1/distance over the picture, also when the robot leans. The ramp is fitted to
        this photo; what still stands up from about 1 cm is a thing. How much too near the network puts the floor at
        2 to 3 m (up to a quarter) holds for the things at that distance as well: they are moved with it."""
        rough = (z / self.plane > self.FLOOR) & (self.plane < 50)
        rough = _least(_most(rough.float(), 1), 1) > 0.5
        self.sure = False
        if not self.usable:
            return rough, z
        ok, bend, s, thing = self._replay(z) if record else self._fit(z)
        # metres() replaces _ahead for every frame. Never capture that tensor in the graph.
        fits, ahead = torch.stack([ok, self._ahead]).tolist()
        cols = z.shape[1]
        self.sure = fits and ahead
        if not fits:
            return rough, z
        said = bend.clamp(0.94, 1.06) / (self._ramp[:, cols // 2] @ s.float()).clamp(min=1e-3)
        return torch.where(self._view, thing <= 0.5, rough), self._stretch(z, said)

    def _replay(self, z: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        """Run only on the scene stream. Replacing Ground for a new tilt also retires this graph."""
        self._fit_count += 1
        if self._fit_count <= 3:                              # warm up on real frames
            return self._fit(z)
        if self._floor_fit is None:
            # torch.cuda.graph() would synchronize the other networks and empty their
            # allocator caches on every tilt change. Capture this warmed stream alone.
            graph, depth = torch.cuda.CUDAGraph(), torch.empty_like(z)
            graph.capture_begin(capture_error_mode='thread_local')
            try:
                outputs = self._fit(depth)
            finally:
                graph.capture_end()
            self._floor_fit = graph, depth, outputs
        graph, depth, outputs = self._floor_fit
        depth.copy_(z)
        graph.replay()
        return outputs

    def _fit(self, z: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        """The fixed GPU operations for one camera geometry, without changing any frame state."""
        rows, cols = z.shape
        inverse = 1 / z
        y, level, a = inverse.reshape(-1)[self._some].double(), self._level, self._a
        ok = (y / level - 1).abs() < 0.25
        s, enough = self._base, torch.ones((), dtype=torch.bool, device=GPU)
        for i in range(14):                                   # what is nearer than the ramp is dropped sooner: a thing
            enough = enough & (ok.sum() >= 300)
            w = (ok / level)[:, None] * a
            s = _solve3(w.T @ w, w.T @ (y * ok / level))
            e = y / (a @ s).clamp(min=1e-3) - 1
            t = 0.12 if i < 5 else 0.06
            ok = (e < t * 0.6) & (e > -t)
        level_enough = (s - self._base).abs()[:2].max() <= self.LEAN * level.max()   # else a table, or a robot in hand
        ratio = (self._ramp @ s.float()).clamp(min=1e-3) / inverse
        flat = self._view & (ratio > 0.93) & (ratio < 1.07)
        good = flat.sum(1) > cols * 0.15
        good = good & good[self._beyond]                      # the foot of a wall looks like floor for a few rows
        middle = torch.where(flat, ratio, torch.nan).nanmedian(1).values
        row = torch.arange(rows, device=GPU)
        nearest = ((row[:, None] - row[None]).abs() + 10 * rows * ~good[None]).argmin(1)
        bend, wide = middle[nearest].nan_to_num(1.0), max(3, rows // 40)
        bend = nnf.avg_pool1d(nnf.pad(bend[None, None], (wide, wide), mode='replicate'), 2 * wide + 1, 1)[0, 0]
        ratio = ratio / bend.clamp(0.94, 1.06)[:, None]
        high = torch.where(self._view, self.height * (1 - ratio), torch.zeros_like(z))
        grow = (self._view & (high > self.GROW)).float()
        thing = _most(_least((self._view & (high > self.SEED)).float(), 1), 1) * grow      # one lone point is no thing
        for _ in range(12):
            thing = _most(thing, 3) * grow
        return enough & level_enough & (good.sum() >= 20), bend, s, thing

    def at_height(self, z: torch.Tensor, high: float) -> torch.Tensor:
        """For each column of the photo: x, y (robot frame) of the nearest thing at this height; nan where none is."""
        foot = self.foot * z[..., None] + self.at
        up = foot[..., 2].flip(0) >= high                     # from the robot outwards
        first, column = up.int().argmax(0), torch.arange(z.shape[1], device=GPU)
        row = z.shape[0] - 1 - first
        above, below = foot[row, column], foot[(row + 1).clamp(max=z.shape[0] - 1), column]
        part = ((high - below[:, 2]) / (above[:, 2] - below[:, 2]).clamp(min=1e-6)).clamp(0, 1)[:, None]
        at = (below + part * (above - below))[:, :2]
        step = (above - below)[:, :2].norm(dim=1)             # a rim: between its two sides nothing stands
        good = up.any(0) & (first > 0) & (step < 0.15 * above[:, :2].norm(dim=1))
        return torch.where(good[:, None], at, torch.nan)

    def _stretch(self, z: torch.Tensor, floor: torch.Tensor) -> torch.Tensor:
        """floor: how far the network puts the floor in each row. The camera's height says how far it really is."""
        rows = self._rows
        said = torch.cummax(floor[rows], 0).values
        gain = self.plane[rows, z.shape[1] // 2] / said
        k = torch.searchsorted(said, z.contiguous()).clamp(1, len(said) - 1)
        part = ((z - said[k - 1]) / (said[k] - said[k - 1]).clamp(min=1e-6)).clamp(0, 1)
        beyond = 1 - 0.5 * ((z - said[-1]) / 1.5).clamp(0, 1)                 # farther out about half of it is left
        return z * (1 + (torch.lerp(gain[k - 1], gain[k], part) - 1) * beyond)


class Lean:
    """How much the floor ahead leans against the robot, or the camera has given way since it was measured (#134).

    One degree moves a thing at 2 m by a third of its distance. The LiDAR knows how far away the things are that stand
    at its own height: the lean is the one with which the photo says the same. It is learned over the photos."""
    MOST, START = math.radians(2.0), math.radians(0.6)        # rad: never more; how much is to be expected at first
    AT_BEST, LOOSE = math.radians(0.10), math.radians(0.25)   # one photo tells no better; it changes like this over
    WAY_M, TURN, STILL = 0.3, 0.5, math.radians(0.05)         # this way or turn of the robot, and so much in any case
    NEAR_M = 0.03                                             # all distances together may be wrong by this
    TORN = math.radians(0.8)                                  # one that does not agree counts up to this much
    COLUMNS = 40                                              # with fewer it is not worth asking

    def __init__(self) -> None:
        self.value, self._var = 0.0, self.START ** 2
        self._pose: Optional[Pose] = None

    @property
    def unsure(self) -> float:
        return math.sqrt(self._var)

    def learn(self, said: np.ndarray, scan: np.ndarray, lens: Lens, used: float, pose: Pose) -> None:
        """said: where the photo puts what stands at the LiDAR's height, for each column, worked out with the lens and
        the lean `used`; scan: the LiDAR's points. Both in the robot's frame at the moment of the photo."""
        if self._pose is not None:
            way, turn = math.dist(pose[:2], self._pose[:2]), abs(math.remainder(pose[2] - self._pose[2], 2 * math.pi))
            self._var = min(self._var + self.LOOSE ** 2 * (way / self.WAY_M + turn / self.TURN) + self.STILL ** 2,
                            self.START ** 2)
        self._pose = pose
        seen = self._compare(said, scan, lens)
        if seen is not None:
            missing, var = seen
            gain, far = self._var / (self._var + var), 3 * math.sqrt(self._var + var)
            off = used + missing - self.value                 # one odd photo does not carry it away, nor make it surer
            self.value = min(self.MOST, max(-self.MOST, self.value + gain * min(far, max(-far, off))))
            self._var *= 1 - gain if abs(off) < far else 1.0

    def _compare(self, said: np.ndarray, scan: np.ndarray, lens: Lens) -> Optional[Tuple[float, float]]:
        """The lean that is still missing, and its variance. None: there is too little to compare."""
        scan = scan[scan[:, 0] > 0.1]
        if len(scan) < 8:
            return None
        ahead, height, (x, y) = lens.foot_from_cam[0][3], lens.foot_from_cam[2][3], lens.lidar
        angle, far = np.arctan2(scan[:, 1] - y, scan[:, 0] - x), np.hypot(scan[:, 0] - x, scan[:, 1] - y)
        order = np.argsort(angle)
        angle, far = angle[order], far[order]
        said = said[np.isfinite(said).all(1) & (said[:, 0] > ahead + 0.1)]
        a = np.arctan2(said[:, 1] - y, said[:, 0] - x)
        k = np.searchsorted(angle, a).clip(1, len(angle) - 1)
        low, high, near = angle[k - 1], angle[k], np.minimum(far[k - 1], far[k])
        one_thing = (low <= a) & (a <= high) & (high - low < 0.045) & (np.abs(far[k] - far[k - 1]) < 0.06 * near)
        there = far[k - 1] + (a - low) / np.maximum(high - low, 1e-6) * (far[k] - far[k - 1])
        true = there * np.cos(a) + x - ahead                                    # along the robot, from the camera
        use = one_thing & (true > 0.1)
        true, gap = true[use], height * (1 / true[use] - 1 / (said[use, 0] - ahead))
        use = np.abs(gap) < self.MOST                                           # else they see different things
        true, gap = true[use], gap[use]
        if len(true) < self.COLUMNS:
            return None
        weight = (true ** 2 / (height * (0.02 + 0.03 * true))) ** 2
        (lean, part), (other, more) = (self._settle(gap, weight, v) for v in (0.0, self._middle(gap, weight)))
        if part < 0.6 * more:                                 # what holds now has the lead
            lean = other
        total = float(weight.sum())
        common = height * self.NEAR_M * float((weight / true ** 2).sum()) / total             # see NEAR_M
        torn = float((weight * np.minimum(np.abs(gap - lean), self.TORN) ** 2).sum()) / total
        return lean, self.AT_BEST ** 2 + common ** 2 + torn / 4 + 9 / total     # 9 columns see one beam

    @staticmethod
    def _middle(gap: np.ndarray, weight: np.ndarray) -> float:
        order = np.argsort(gap)
        total = np.cumsum(weight[order])
        return float(gap[order[np.searchsorted(total, total[-1] / 2)]])

    @staticmethod
    def _settle(gap: np.ndarray, weight: np.ndarray, lean: float) -> Tuple[float, float]:
        """The nearest value on which many columns agree, and how much of the weight they have."""
        for _ in range(12):
            w = weight / (1 + (gap - lean) ** 2 * weight / 2.0)
            lean = float((w * gap).sum() / w.sum())
        return lean, float(weight[(gap - lean) ** 2 * weight < 6.25].sum() / weight.sum())


def leaning(lens: Lens, lean: float) -> Lens:
    """The camera looks farther down by this angle (rad)."""
    c, s, m = math.cos(lean), math.sin(lean), np.array(lens.foot_from_cam)
    m[:, :3] = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ m[:, :3]
    return lens._replace(foot_from_cam=tuple(tuple(row) for row in m.tolist()))


class Photo:
    """One photo as a surface, in the memory of the networks."""
    def __init__(self, key: Any, pose: Pose, points: torch.Tensor, tri: torch.Tensor, pixel: torch.Tensor,
                 seen: torch.Tensor, to_cam: np.ndarray):
        self.key, self.pose, self.points, self.tri, self.pixel = key, pose, points, tri, pixel
        self.seen, self.to_cam = seen, to_cam                 # distance along the lens axis; world -> camera
        self.people: Optional[torch.Tensor] = None
        self.colour: Optional[torch.Tensor] = None            # of its points, as long as newer photos are fitted to it
        self.shown: Optional[torch.Tensor] = None             # which points still have a triangle; None: all
        self.unsure = 0.0                                     # rad: how well its lean was known
        self.judged = False                                   # the detectors have looked for people in it (mark)


class Change(NamedTuple):
    """What a photo, or what was found in it, changes in the drawing."""
    lens: Lens
    drawn: Tuple[Photo, ...]            # the photos that stand there now, from old to new
    cut: Dict[Photo, np.ndarray]        # the triangles of those that have new ones
    colours: Tuple[np.ndarray, np.ndarray]                    # of the empty floor and the empty distance
    corners: Optional[np.ndarray] = None                      # of a new photo, the last of `drawn`: x, y, z, u, v
    picture: Optional[np.ndarray] = None                      # and its colours (BGR)
    seen: Optional[np.ndarray] = None   # how far the last photo sees, at half its size
    tint: Optional[np.ndarray] = None   # what is painted over the last photo


class Sheet:
    """One photo in the memory of the drawing."""
    def __init__(self, vertices: moderngl.Buffer, texture: moderngl.Texture):
        self.vertices, self.texture = vertices, texture
        self.array: Optional[moderngl.VertexArray] = None

    def release(self) -> None:
        for thing in (self.array, self.vertices, self.texture):
            if thing is not None:
                thing.release()
        self.array = None


class DriveScene:
    FLATTEN = True                      # see _flat_walls
    CUT = 1.10                          # neighbours farther apart than this (ratio) are two things in any case
    EVEN = (1, 1, 2, 4, 8, 4, 2, 1, 1)  # rounds that take the ripple out of a surface: how many points apart
    STEEP, ROUGH, CLOSE = 0.012, 0.010, 3.0    # close by, almost edge-on to the camera and not flat either: guesswork
    PIECE, LOOSE = 200, 800             # smaller pieces (photo points) are not drawn; LOOSE: those that hang in the air
    UP = 0.004                          # m: the photos lie this much above the empty floor
    STEP, TURN = 0.22, 0.20             # m, rad: a photo stays when the robot has moved this much since the last kept
    BACK, SOFT, LIFT = 0.35, 0.12, 16.0
    NEAR_KEPT, WAY_KEPT = 4, 1.5         # a new photo is fitted to so many kept ones, from places not farther than this
    APART, UNLIKE = 0.15, 0.22          # where both put the same thing: up to this ratio (log) apart; colour (0 to 1)
    PULL = 0.8                          # so much of the way it is moved: a mistake does not go on for ever
    LEAN_STEP = math.radians(0.04)      # a smaller change of the lean is not worth working the photo out again
    ODD = 1.25                          # a photo whose distances differ this much (ratio) from the last one is odd

    def __init__(self, width: int, height: int, smooth: int = 2, photos: int = 48):
        """The scene is drawn `smooth` times as wide and high as the picture that comes out: the edges get smooth."""
        self.width, self.height, self.smooth, self.most = width, height, smooth, max(photos, 2)
        g = self.g = moderngl.create_standalone_context(backend='egl')
        g.gc_mode = 'auto'
        big, size = (width * smooth, height * smooth), (width, height)
        self._colour, self._dist = g.texture(big, 4), g.texture(big, 4, dtype='f4')
        self._scene = g.framebuffer([self._colour, self._dist], g.depth_renderbuffer(big))
        self._many = g.framebuffer([g.renderbuffer(size, 4, samples=4)], g.depth_renderbuffer(size, samples=4))
        self._top = g.texture(size, 4)
        self._one, self._end = g.framebuffer([self._top]), g.framebuffer([g.texture(size, 3)])
        self._draw_photo = g.program(vertex_shader=PHOTO_VS, fragment_shader=PHOTO_FS)
        self._draw_solid = g.program(vertex_shader=SOLID_VS, fragment_shader=SOLID_FS)
        self.sweep = SweepMap()
        self._dots = g.program(vertex_shader=HIT_VS, fragment_shader=HIT_FS)
        self._set(self._dots, dist=5, ss=smooth, height=LIDAR_Z)
        self._hits = g.buffer(reserve=self.sweep.LIMIT * 12, dynamic=True)
        self._dots_array = g.vertex_array(self._dots, [(self._hits, '2f 1f', 'point', 'fresh')])
        self._draw_last = g.program(vertex_shader=LAST_VS, fragment_shader=LAST_FS)
        self._last = g.vertex_array(self._draw_last, [])
        for name, unit in (('photo', 0), ('seen', 1), ('tint', 7)):
            self._draw_photo[name].value = unit
        for name, unit in (('scene', 4), ('dist', 5), ('top', 6)):
            self._draw_last[name].value = unit
        self._set(self._draw_solid, dist=5, ss=smooth, behind=0)
        self._set(self._draw_photo, back=self.BACK, soft=self.SOFT)
        self._set(self._draw_last, ss=smooth, far=DRAW_FAR)
        body = robot_body()
        self._body = self._solid(np.c_[body[:, :6], body[:, 6:] * 1.25, np.ones(len(body))])
        self._shadow = self._solid(robot_shadow())
        self._ribbon = g.buffer(reserve=64 * 1024, dynamic=True)
        self._ribbon_drawn = self._solid(self._ribbon)
        self._corners = g.buffer(reserve=48)
        self._plain = g.vertex_array(self._draw_photo, [(self._corners, '3f', 'pos')])
        self._seen: Optional[moderngl.Texture] = None
        self._tint: Optional[moderngl.Texture] = None
        self.lens: Optional[Lens] = None                      # of the photos, and of what is drawn
        self.lean = 0.0                                       # rad: how much farther down the camera looks (Lean)
        self._drawn_lens: Optional[Lens] = None
        self._sheets: Dict[Photo, Sheet] = {}
        self._lane = torch.cuda.Stream()                      # not behind the networks' work in the queue of the card
        self.forget()

    @staticmethod
    def _set(program: moderngl.Program, **values: Any) -> None:
        for name, value in values.items():
            program[name].value = value

    def forget(self) -> None:
        """Start again: the robot was carried away, or its wheels count from zero again."""
        self.forget_photos()
        self.clear()

    def forget_photos(self) -> None:
        """The half of forget that belongs to take and mark. The lean and the metres of the last start go as well."""
        self.lens = None                                      # take() begins anew
        self.photos: List[Photo] = []                         # oldest first; the last one is the present photo
        self._colours = np.array([0.55, 0.45, 0.35]), np.full(3, 0.6)
        self._coloured = self._left_out = False
        self.standing: Optional[Tuple[np.ndarray, np.ndarray]] = None
        self.floor_confirmed = False

    def clear(self) -> None:
        """The half that belongs to the drawing."""
        self.sweep.clear()
        self._hit_key = (0, 0)
        for sheet in self._sheets.values():
            sheet.release()
        self._sheets = {}
        self.drawn: Tuple[Photo, ...] = ()
        self.painted = False
        self.floor_colour, self.wall_colour = np.array([0.55, 0.45, 0.35]), np.full(3, 0.6)

    # ---- a new photo ----
    def add(self, key: Any, picture: np.ndarray, depth: np.ndarray, pose: Pose, lens: Lens,
            scan: Optional[np.ndarray] = None) -> bool:
        """take and apply in one go. False: the photo was left out."""
        change = self.take(key, picture, depth, pose, lens, scan)
        if change is not None:
            self.apply(change)
        return change is not None

    def take(self, key: Any, picture: np.ndarray, depth: np.ndarray, pose: Pose, lens: Lens,
             scan: Optional[np.ndarray] = None) -> Optional[Change]:
        """picture: BGR; depth: what the network says, metres, both lens.height x lens.width.
        scan: x, y of the LiDAR's points, seen from the robot at the moment of the photo.

        One or two photos in a hundred come out of the network at half their distances, and the next is right again.
        Such a photo is left out (None). Never two in a row: then it is the room that has changed."""
        if depth.shape != (lens.height, lens.width) or picture.shape != (lens.height, lens.width, 3):
            raise ValueError(f'picture {picture.shape} and depth {depth.shape} do not fit the camera')
        with torch.inference_mode(), torch.cuda.stream(self._lane):
            if lens != self.lens:
                self.forget_photos()
                self.lens, self._ground, self._lean, self.lean = lens, Ground(lens), Lean(), 0.0
                self._grid = _triangles(lens.height, lens.width)
            before = self._ground, self._ground.scale, self.lean, copy.copy(self._lean)
            try:
                photo, floor, foot = self._stand_up(key, picture, depth, pose, scan)
            except Exception:
                self._ground, self._ground.scale, self.lean, self._lean = before
                raise
            nothing = not len(photo.tri)                      # a covered camera: the last photo stays, and its age
            self._left_out = not nothing and not self._left_out and self._is_odd(photo)
            if nothing or self._left_out:
                self._ground, self._ground.scale, self.lean, self._lean = before
                return None
            flat = floor.cpu().numpy()
            self.floor_confirmed = self._ground.sure
            self.standing = foot.cpu().numpy(), ~flat         # for the names, robot frame
            cut = self._settle_last()
            cut[photo] = photo.tri.contiguous().cpu().numpy()
            uv = self._ground.uv.reshape(-1, 2)[photo.pixel]
            corners = torch.cat([photo.points, uv], 1).contiguous().cpu().numpy()
            photo.seen = _least(photo.seen, 1)[::2, ::2].contiguous()     # the nearest of the neighbours: clean edges
            seen = photo.seen.cpu().numpy()
        self.photos.append(photo)
        if len(self.photos) > self.most:
            del self.photos[eviction_index(self.photos)]
        for old in self.photos[:-2 * self.NEAR_KEPT]:
            old.colour = None                                 # no new photo is fitted to it any more
        self._look_at_colours(picture, flat)
        return Change(lens, tuple(self.photos), cut, self._colours, corners, picture, seen)

    def apply(self, change: Change) -> None:
        """Hands a change over to the drawing. Changes must come in the order in which they were made."""
        g, last = self.g, change.drawn[-1]
        if change.lens != self._drawn_lens:
            self.clear()
            self._drawn_lens, self._seen = change.lens, None
        for photo in [p for p in self._sheets if p not in change.drawn]:
            self._sheets.pop(photo).release()
        if change.corners is not None and change.picture is not None:
            rgba = cv2.cvtColor(change.picture, cv2.COLOR_BGR2RGBA)
            texture = g.texture((rgba.shape[1], rgba.shape[0]), 4, rgba)
            texture.build_mipmaps()
            texture.anisotropy = 8.0
            texture.repeat_x = texture.repeat_y = False
            self._sheets[last] = Sheet(g.buffer(change.corners), texture)
            self.painted = False
        for photo, tri in change.cut.items():
            sheet = self._sheets.get(photo)
            if sheet is None:
                continue
            if sheet.array is not None:
                sheet.array.release()
            sheet.array = None if not len(tri) else g.vertex_array(
                self._draw_photo, [(sheet.vertices, '3f 2f', 'pos', 'uv')], g.buffer(tri))
        if change.seen is not None:
            if self._seen is None:
                self._seen = g.texture(change.seen.shape[::-1], 1, dtype='f4')
                self._seen.filter = moderngl.NEAREST, moderngl.NEAREST
                self._seen.repeat_x = self._seen.repeat_y = False
            self._seen.write(change.seen)
        if change.tint is not None:
            size = change.tint.shape[1], change.tint.shape[0]
            if self._tint is None or self._tint.size != size:
                self._tint = g.texture(size, 4)
                self._tint.repeat_x = self._tint.repeat_y = False
            self._tint.write(change.tint)
            self.painted = True
        self.drawn = change.drawn
        self.floor_colour, self.wall_colour = change.colours

    def _is_odd(self, photo: Photo) -> bool:
        """Whether the things of the last photo are at quite another distance in this one."""
        if not self.photos or not len(self.photos[-1].points):
            return False
        lens, points = self._ground.lens, self.photos[-1].points
        q = _to_camera(points, photo.to_cam)
        z = q[:, 2].clamp(min=1e-3)
        u, v = (q[:, 0] / z * lens.fx + lens.cx).round().long(), (q[:, 1] / z * lens.fy + lens.cy).round().long()
        inside = (z > 0.8) & (z < 5.0) & (u >= 0) & (u < lens.width) & (v >= 0) & (v < lens.height)
        # Index once. Separate boolean gathers for u, v and z each synchronize the GPU.
        selected = torch.nonzero(inside & (points[:, 2] > 0.03)).flatten()
        if selected.numel() < 3000:
            return False
        ratio = float((photo.seen[v[selected], u[selected]] / z[selected]).median())
        return not 1 / self.ODD < ratio < self.ODD

    def _settle_last(self) -> Dict[Photo, np.ndarray]:
        """The present photo is about to be an older one: keep it if the robot has moved on, else throw it away.

        Returns the triangles of the photos that have lost some."""
        cut: Dict[Photo, np.ndarray] = {}
        if not self.photos:
            return cut
        last, stays = self.photos.pop(), True
        if self.photos:
            before, now = self.photos[-1].pose, last.pose
            stays = (math.hypot(now[0] - before[0], now[1] - before[1]) > self.STEP
                     or abs(math.remainder(now[2] - before[2], 2 * math.pi)) > self.TURN)
        if last.people is not None and stays:
            self._keep(last, ~last.people.reshape(-1)[last.pixel], True, cut)
        if self.photos:
            sizes = [len(old.points) for old in self.photos]
            points = torch.cat([old.points for old in self.photos])
            hidden = self._covered(points, last, gone=not stays).split(sizes)
            touched = torch.stack([part.any() for part in hidden]).tolist()        # one wait for the card, not one each
            for old, part, hit in zip(self.photos, hidden, touched):
                if hit:
                    self._keep(old, ~part, False, cut)
        if stays:
            self.photos.append(last)
        self.photos = [photo for photo in self.photos if photo is last or len(photo.tri)]
        return cut

    def _covered(self, points: torch.Tensor, by: Photo, gone: bool = False) -> torch.Tensor:
        """Points of an older photo in or in front of what the newer one saw. As in PHOTO_FS.

        gone: only those that the newer photo clearly looked through. The thing was taken away."""
        lens = self.lens
        assert lens is not None
        q = _to_camera(points, by.to_cam)
        z = q[:, 2].clamp(min=1e-3)
        u = (q[:, 0] / z * lens.fx + lens.cx + 0.5) / lens.width
        v = (q[:, 1] / z * lens.fy + lens.cy + 0.5) / lens.height
        edge = torch.where(points[:, 2] < 0.012, 0.015 + self.SOFT, 0.015)
        inside = (q[:, 2] > 0.12) & (torch.minimum(u, v) > edge) & (torch.maximum(u, v) < 1 - edge)
        rows, cols = by.seen.shape
        seen = _least(by.seen, 8) if gone else by.seen                   # not the rim of a thing that is still there
        far = seen[(v * rows).long().clamp(0, rows - 1), (u * cols).long().clamp(0, cols - 1)]
        if gone:
            return inside & (q[:, 2] < far * 0.85 - 0.10)
        side = (points[:, 2] > 0.12) & ((u - 0.5).abs() > 0.38) & (far < 1.5)
        return inside & (q[:, 2] < torch.where(side, far * 1.02 + 0.01, far * 1.12 + 0.06))

    @staticmethod
    def _keep(photo: Photo, wanted: torch.Tensor, every: bool, cut: Dict[Photo, np.ndarray]) -> None:
        """Throws the triangles away that have no wanted corner (every: any unwanted corner)."""
        if len(photo.tri) == 0:
            return
        corners = wanted[photo.tri]
        tri = photo.tri[corners.all(1) if every else corners.any(1)]
        if len(tri) != len(photo.tri):
            photo.tri = tri
            photo.shown = torch.zeros(len(photo.points), dtype=torch.bool, device=GPU)
            photo.shown[tri.reshape(-1).long()] = True
            cut[photo] = tri.contiguous().cpu().numpy()

    def _find_floor(self, guess: torch.Tensor, pose: Pose,
                    scan: Optional[np.ndarray]) -> Tuple[torch.Tensor, torch.Tensor]:
        """The floor and the metres of a photo, with the lean that the LiDAR shows."""
        floor, z = self._ground.split(self._ground.metres(guess), record=True)
        if scan is None or self.lens is None or not self._ground.usable:
            return floor, z
        if not self._ground.sure:                             # its metres are those of an older photo
            return floor, z
        said = self._ground.at_height(z, LIDAR_Z).cpu().numpy()
        self._lean.learn(said, scan, self._ground.lens, self.lean, pose)
        if abs(self._lean.value - self.lean) < self.LEAN_STEP:
            return floor, z
        self.lean, scale = self._lean.value, self._ground.scale
        self._ground = Ground(leaning(self.lens, self.lean))
        self._ground.scale = scale
        return self._ground.split(self._ground.metres(guess))

    def _stand_up(self, key: Any, picture: np.ndarray, depth: np.ndarray, pose: Pose,
                  scan: Optional[np.ndarray]) -> Tuple[Photo, torch.Tensor, torch.Tensor]:
        guess = torch.from_numpy(np.ascontiguousarray(depth, 'f4')).to(GPU)
        colour = torch.from_numpy(np.ascontiguousarray(picture)).to(GPU) / 255
        floor, z = self._find_floor(guess, pose, scan)
        ground, lens = self._ground, self._ground.lens
        c, s = math.cos(pose[2]), math.sin(pose[2])
        to_world = np.eye(4)
        to_world[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ np.array(lens.foot_from_cam)[:, :3]
        to_world[:3, 3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ np.array(lens.foot_from_cam)[:, 3]
        to_world[:3, 3] += (pose[0], pose[1], self.UP)
        to_cam = np.linalg.inv(to_world).astype('f4')
        z = torch.where(floor, z, tidy_edges(z, colour))
        far_surface = torch.minimum(z, ground.plane)
        z = torch.where(floor, ground.plane, far_surface).clamp(max=FAR_M)
        joined = self._joined(z, floor)
        z = torch.minimum(self._even(z, floor, joined), ground.plane)
        foot = ground.foot * z[..., None] + ground.at         # as measured: the names take their distances from it
        # For drawing only, keep measured surfaces in front of the extrapolated distant floor.
        z = torch.where(floor & (ground.plane > Ground.REACH), far_surface.clamp(max=FAR_M), z)
        z = torch.minimum(self._like_the_kept(z, floor, colour, pose, to_cam), ground.plane)      # only for the drawing
        if self.FLATTEN:
            flat = self._flat_walls(z, floor)
            moved = (flat != z).reshape(-1)[self._grid].any(1)
            joined, z = torch.where(moved, self._joined(flat, floor), joined), flat
        drawn = ground.foot * z[..., None] + ground.at
        turn = torch.tensor([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=torch.float32, device=GPU)
        world = drawn @ turn.T + torch.tensor([pose[0], pose[1], self.UP], dtype=torch.float32, device=GPU)
        tri = self._grid[self._sound(z, floor, joined)]
        used = torch.zeros(z.numel(), dtype=torch.bool, device=GPU)
        used[tri.reshape(-1)] = True
        new = (torch.cumsum(used, 0) - 1).int()
        pixel = torch.nonzero(used).flatten()
        photo = Photo(key, pose, world.reshape(-1, 3)[pixel], new[tri], pixel, z, to_cam)
        photo.colour, photo.unsure = colour.reshape(-1, 3)[pixel], self._lean.unsure
        return photo, floor, foot

    @staticmethod
    def _still_there(photo: Photo) -> torch.Tensor:
        """Which points of an older photo count: not what was cut away since, and no person."""
        there = torch.ones(len(photo.points), dtype=torch.bool, device=GPU) if photo.shown is None else photo.shown
        return there if photo.people is None else there & ~photo.people.reshape(-1)[photo.pixel]

    def _like_the_kept(self, z: torch.Tensor, floor: torch.Tensor, colour: torch.Tensor, pose: Pose,
                       to_cam: np.ndarray) -> torch.Tensor:
        """The same chair comes out of the network now 5 % nearer, now 5 % farther: at the rim of a photo its legs would
        not meet those of the photo before. So a new photo is stretched, each surface as a whole, until it lies on the
        kept ones (agy's idea, #136). Only where both show the same colour at nearly the same place: what was moved and
        what no kept photo has seen stay where they are. Nothing is fitted to a person of an older photo, nor to a
        photo from before the LiDAR had shown the lean: standing still, the robot would keep its mistake."""
        # In the last photo nobody may have looked for people yet
        kept = [p for p in self.photos[:-1] or self.photos if (p.judged or p is not self.photos[-1])
                and p.colour is not None and len(p.tri)
                and p.unsure <= 2 * self._lean.unsure
                and math.dist(p.pose[:2], pose[:2]) <= self.WAY_KEPT][-self.NEAR_KEPT:]
        lens = self.lens
        if not kept or lens is None:
            return z
        rows, cols = z.shape
        points, seen_as = (torch.cat([v[::4] for v in part]) for part in (
            [p.points for p in kept], [p.colour for p in kept if p.colour is not None]))
        still = torch.cat([self._still_there(p)[::4] for p in kept])
        q = _to_camera(points, to_cam)
        far = q[:, 2].clamp(min=1e-3)
        u, v = (q[:, 0] / far * lens.fx + lens.cx).round().long(), (q[:, 1] / far * lens.fy + lens.cy).round().long()
        there = still & (points[:, 2] > 0.03) & (q[:, 2] > 0.2) & (q[:, 2] < 5.0)
        step = torch.tensor([(0, 0), (0, -1), (0, 1), (-1, 0), (1, 0)], device=GPU)
        y, x = v + step[:, :1], u + step[:, 1:]               # a point of a leg also counts for its neighbours
        at = y.clamp(0, rows - 1) * cols + x.clamp(0, cols - 1)
        apart = (far / z.reshape(-1)[at].clamp(min=0.05)).log()
        unlike = (seen_as - colour.reshape(-1, 3)[at]).abs().mean(-1)
        good = there & (y >= 0) & (y < rows) & (x >= 0) & (x < cols) & ~floor.reshape(-1)[at]
        good &= (apart.abs() < self.APART) & (unlike < self.UNLIKE)
        cost = torch.where(good, apart.abs() + 0.5 * unlike + 0.03 * (step != 0).any(1)[:, None], 9.0)
        best = torch.full((rows * cols,), 9.0, device=GPU).scatter_reduce_(0, at.reshape(-1), cost.reshape(-1), 'amin')
        first = good & (cost <= best[at])
        many = torch.zeros(rows * cols, device=GPU).index_add_(0, at.reshape(-1), first.reshape(-1).float())
        total = torch.zeros(rows * cols, device=GPU).index_add_(0, at.reshape(-1), (apart * first).reshape(-1))
        weight = torch.where(best < 9, torch.exp(-(best / 0.25) ** 2), torch.zeros_like(best))
        weight, wanted = weight.reshape(rows, cols), (weight * total / many.clamp(min=1)).reshape(rows, cols)
        log = z.clamp(0.1, 10).log()                          # along each surface, not across its rim
        right = ((log[:, 1:] - log[:, :-1]).abs() < 0.045) & ~floor[:, :-1] & ~floor[:, 1:]
        down = ((log[1:] - log[:-1]).abs() < 0.045) & ~floor[:-1] & ~floor[1:]
        ways = {1: (right, down)}
        for n in (1, 2, 4):
            right, down = right[:, :-n] & right[:, n:], down[:-n] & down[n:]
            ways[2 * n] = right, down
        both = torch.stack([wanted, weight])
        for n in (1, 2, 4, 8, 8, 4, 2, 1, 1, 2, 4, 2, 1):
            right, down = ways[n]
            along = nnf.pad((both[:, :, n:] - both[:, :, :-n]) * right, (n, n))
            across = nnf.pad((both[:, n:] - both[:, :-n]) * down, (0, 0, n, n))
            both = both + 0.2 * (along[:, :, n:] - along[:, :, :-n] + across[:, n:] - across[:, :-n])
        stretch = (self.PULL * both[0] / (both[1] + 0.05)).clamp(-self.APART, self.APART).exp()
        return torch.where(floor, z, z * stretch)

    def _flat_walls(self, z: torch.Tensor, floor: torch.Tensor) -> torch.Tensor:
        """Walls and cupboards seen at a sharp angle, without the waves the network puts into them.

        See-through drawers came out as a net full of holes: the network looks into some of them. In the upper part of
        the photo an upright flat surface has one 1/distance per column: a straight ramp from column to column. Only
        where a sixth of the photo's width agrees on such a ramp, and it is steep, is the depth drawn to it. It must
        also meet the floor where a wall would: a coat over a chair does not. What stands 12 % or more before the wall,
        what is 18 % behind it, and its lowest 4 cm stay as they are."""
        rows, cols = z.shape
        inverse, wide = 1 / z, max(16, cols // 6)
        upper = inverse[:rows * 7 // 16:4]
        middle = upper.median(0).values
        spread = ((upper - middle).abs() / middle).median(0).values
        u = torch.arange(cols, dtype=z.dtype, device=z.device)
        x = u[:wide] - (wide - 1) * 0.5
        strips = middle.unfold(0, wide, 4)                    # overlapping strips of columns, one every 4 points
        mean, slope = strips.mean(1), (strips * x).sum(1) / x.square().sum()
        off = (strips - mean[:, None] - slope[:, None] * x).square().mean(1).sqrt()
        rise = slope.abs() * wide
        lowest = rows - 1 - (~floor).flip(0).int().argmax(0)
        foot = self._ground.plane[(lowest + 1).clamp(max=rows - 1), torch.arange(cols, device=z.device)]
        stands = ((mean[:, None] + slope[:, None] * x) * foot.unfold(0, wide, 4) - 1).abs() < 0.2
        good = ((off < 0.024 * mean) & (spread.unfold(0, wide, 4).mean(1) < 0.036)
                & (rise > 0.20) & (rise > 0.15 * mean) & (stands.float().mean(1) > 0.5))
        from_strip = u - u.unfold(0, wide, 4).mean(1)[:, None]
        w = (1 - (from_strip / (0.65 * wide)).square()).clamp_min(0) * good[:, None]
        total = w.sum(0)
        ramp = ((mean[:, None] + slope[:, None] * from_strip) * w).sum(0) / total.clamp_min(0.01)
        ramp = ramp.clamp_min(1 / FAR_M)
        behind = ramp / inverse - 1                           # the network looks into things, so it errs to this side
        far = torch.where(behind > 0, behind, -1.4 * behind)
        column = ((behind[:rows * 7 // 16:4].abs() < 0.09).float().mean(0) > 0.65) & (total > 0.5)
        column = column & (good[:, None] & (from_strip.abs() <= wide / 2)).any(0)               # not past its end
        high = self._ground.foot[..., 2] * z + self._ground.at[2]
        part = ((0.18 - far) / 0.05).clamp(0, 1) * ((high - 0.036) / 0.044).clamp(0, 1)
        return torch.where(column & ~floor, torch.lerp(z, 1 / ramp, part), z)

    def _joined(self, z: torch.Tensor, floor: torch.Tensor) -> torch.Tensor:
        """Which triangles of the photo's grid are one surface and not a jump from one thing to the next.

        A flat surface, also one seen at a sharp angle, is a straight ramp of 1/distance; a jump bends it. Near things
        are judged more strictly: there the viewer sees a jump from the side."""
        near = z.reshape(-1)[self._grid]
        high, low = near.amax(1), near.amin(1)
        limit = (0.012 + 0.025 * low).clamp(0.02, self.CUT - 1)
        smooth = (high < low * self.CUT) & (_bend(z).reshape(-1)[self._grid].amax(1) < limit)
        flat = floor.reshape(-1)[self._grid].all(1)
        return smooth | (high < low * (1 + limit)) | ((low > 0.8 * FAR_M) & (high < low * self.CUT)) | flat

    def _even(self, z: torch.Tensor, floor: torch.Tensor, joined: torch.Tensor) -> torch.Tensor:
        """Takes the ripple out of 1/distance, but only between neighbours on the same surface.

        From the camera a ripple of a few centimetres cannot be seen; from the side it is a saw. Points that lie some
        way apart smooth the wider waves; each of these ways must be one surface all along."""
        lower, upper = joined.reshape(2, z.shape[0] - 1, z.shape[1] - 1)
        right = (nnf.pad(lower, (0, 0, 1, 0)) | nnf.pad(upper, (0, 0, 0, 1))) & ~floor[:, :-1] & ~floor[:, 1:]
        down = (nnf.pad(lower, (1, 0)) | nnf.pad(upper, (0, 1))) & ~floor[:-1] & ~floor[1:]
        ways = {1: (right, down)}
        for step in (1, 2, 4):
            right, down = right[:, :-step] & right[:, step:], down[:-step] & down[step:]
            ways[2 * step] = right, down
        inverse = 1 / z
        for step in self.EVEN:
            right, down = ways[step]
            dx = nnf.pad((inverse[:, step:] - inverse[:, :-step]) * right, (step, step))
            dy = nnf.pad((inverse[step:] - inverse[:-step]) * down, (0, 0, step, step))
            inverse = inverse + 0.2 * (dx[:, step:] - dx[:, :-step] + dy[step:] - dy[:-step])
        return torch.minimum(torch.maximum(1 / inverse, z * 0.94), z * 1.06)

    def _sound(self, z: torch.Tensor, floor: torch.Tensor, joined: torch.Tensor) -> torch.Tensor:
        """The triangles that are drawn: without guesswork and without crumbs."""
        inverse = 1 / z
        mean = nnf.avg_pool2d(nnf.pad(inverse[None, None], (3, 3, 3, 3), mode='replicate'), 7, 1)[0, 0]
        rough = ((mean - inverse).abs() / inverse).reshape(-1)[self._grid].amax(1)
        near = z.reshape(-1)[self._grid]
        high, low = near.amax(1), near.amin(1)
        wanted = joined & ((high / low - 1 < self.STEEP) | (rough < self.ROUGH) | (low > self.CLOSE)
                           | floor.reshape(-1)[self._grid].any(1))
        # A low camera sees the distant floor almost edge-on. Two adjacent rows can
        # be metres apart in range and still lie within centimetres in height.
        # Only the display mesh may follow this ramp. Keep lateral edges open.
        h = self._ground.foot[..., 2] * z + self._ground.at[2]
        side = (z[:, 1:] - z[:, :-1]).abs() < 0.22 * z[:, :-1]
        ramp = (z > Ground.REACH) & (h >= -0.001) & (h < self._ground.height + 0.15)
        down = ramp[:-1] & ramp[1:] & (z[:-1] >= z[1:] * 0.90) & ((h[:-1] - h[1:]).abs() < 0.065)
        down &= z[:-1] < 1.65 * z[1:]
        strip = down[:, :-1] & down[:, 1:] & side[:-1] & side[1:]
        wanted = (wanted.reshape(2, *strip.shape) | strip).flatten()
        cells = wanted.reshape(2, z.shape[0] - 1, z.shape[1] - 1).all(0)
        solid = cells.cpu().numpy().astype(np.uint8)
        _, piece, about, _ = cv2.connectedComponentsWithStats(solid, connectivity=4)
        low = (h < 0.06)[1:, 1:].cpu().numpy()
        thick = cv2.erode(solid, np.ones((9, 9), np.uint8)) > 0                  # a wheel, not a thread
        on_floor = np.bincount(piece[floor[1:, 1:].cpu().numpy() | (low & thick)], minlength=len(about)) > 0
        whole = (about[:, cv2.CC_STAT_AREA] >= np.where(on_floor, self.PIECE, self.LOOSE))[piece] & (piece > 0)
        points = nnf.max_pool2d(torch.from_numpy(whole).to(GPU).float()[None, None], 2, 1, 1) > 0
        return wanted & points.reshape(-1)[self._grid].any(1)

    def _look_at_colours(self, picture: np.ndarray, floor: np.ndarray) -> None:
        """The colours of the empty floor and the empty distance come from the photos, and change slowly."""
        small, flat = picture[::4, ::4, ::-1] / 255.0, floor[::4, ::4]
        part, (ground, wall) = 0.1 if self._coloured else 1.0, self._colours
        if flat.sum() > 300:
            ground = (1 - part) * ground + part * np.median(small[flat], 0)
            self._coloured = True
        up = small[:small.shape[0] * 2 // 5].reshape(-1, 3)
        up = up[up.max(1) < 0.97]
        if len(up):
            light = up.mean(1)
            wall = (1 - part) * wall + part * np.median(up[light >= np.quantile(light, 0.6)], 0)
        self._colours = ground, wall

    # ---- what the detectors say about a photo, a moment later ----
    def paint(self, key: Any, tint: np.ndarray, people: Optional[np.ndarray]) -> None:
        """mark and apply in one go."""
        change = self.mark(key, tint, people)
        if change is not None:
            self.apply(change)

    def mark(self, key: Any, tint: np.ndarray, people: Optional[np.ndarray]) -> Optional[Change]:
        """tint: rows x cols x 4 over that photo. people: where a person is; only the present photo shows them."""
        photo = next((p for p in reversed(self.photos) if p.key == key), None)
        if photo is None or self.lens is None:
            return None
        present, seen, photo.judged = photo is self.photos[-1], None, True
        cut: Dict[Photo, np.ndarray] = {}
        if people is not None and people.any():
            with torch.inference_mode(), torch.cuda.stream(self._lane):
                mask = _most(torch.from_numpy(people.astype('f4')).to(GPU), 4) > 0
                photo.people = mask
                rows, cols = photo.seen.shape
                hole = nnf.interpolate(mask[None, None].float(), (rows, cols), mode='nearest')[0, 0] > 0
                photo.seen = torch.where(hole, torch.zeros_like(photo.seen), photo.seen)   # what is behind them stays
                if present:
                    seen = photo.seen.contiguous().cpu().numpy()
                else:
                    self._keep(photo, ~mask.reshape(-1)[photo.pixel], True, cut)
        if not present and not cut:
            return None
        return Change(self.lens, tuple(self.photos), cut, self._colours, seen=seen,
                      tint=np.ascontiguousarray(tint) if present else None)

    # ---- drawing ----
    def prepare_sweep(self, now: float) -> Tuple[int, int]:
        """Upload only after a new scan or when dots transition to historical."""
        self.sweep.expire(now)
        n = len(self.sweep.xy)
        first_new = int(self.sweep.times.searchsorted(now - self.sweep.LIVE))
        key = self.sweep.revision, first_new
        if n and key != self._hit_key:
            points = np.empty((n, 3), dtype='f4')
            points[:, :2] = self.sweep.xy
            points[:first_new, 2] = 0.
            points[first_new:, 2] = 1.
            self._hits.write(points.tobytes())
        self._hit_key = key
        return n, first_new

    def viewer(self, robot: Pose, turn: float = 0.0, tilt: float = 0.36, dist: float = 1.5) -> Tuple[np.ndarray, ...]:
        """Behind the robot: where the viewer is and what is looked at."""
        x, y, a = robot[0], robot[1], robot[2] + turn
        # Keep the driving view looking ahead. Centre the overhead view on the axle.
        ahead = max(0., .30 * dist - .165) * math.cos(tilt) * min(1., max(0., (1.5 - tilt) / .5))
        flat = dist * math.cos(tilt)
        return (np.array([x - 0.62 * flat * math.cos(a), y - 0.62 * flat * math.sin(a), 0.05 + dist * math.sin(tilt)]),
                np.array([x + ahead * math.cos(a), y + ahead * math.sin(a), 0.075]))

    def draw(self, eye: np.ndarray, at: np.ndarray, robot: Pose, ahead: Sequence[Sequence[float]],
             trail: Sequence[Sequence[float]], low: Sequence[Sequence[float]] = (),
             fov: float = 0.95) -> Tuple[np.ndarray, np.ndarray]:
        """The picture (BGR) and the matrix that says where a place lies in it.

        low: things that get a frame of their true size: x, y, yaw, depth, width, height (Names.low)."""
        g, last, wide = self.g, self._draw_last, self.width / self.height
        vp, (r, u, f), zoom = look(eye, at, fov, wide)
        self._scene.use()
        self._scene.clear(0, 0, 0, 0)
        self._surfaces(vp, eye, f, robot)
        frames = [box_frame(box, eye) for box in low]
        self._solids(vp, robot, np.asarray(ahead, float).reshape(-1, 2), np.asarray(trail, float).reshape(-1, 2),
                     np.concatenate(frames) if frames else None)
        self._set(last, r=tuple(r), u=tuple(u), f=tuple(f), ground=tuple(self.floor_colour), zoom=zoom,
                  wall=tuple(self.wall_colour), eye_z=float(eye[2]), wide=wide)
        self._end.use()
        g.disable(moderngl.DEPTH_TEST | moderngl.BLEND)
        for texture, unit in ((self._colour, 4), (self._dist, 5), (self._top, 6)):
            texture.use(unit)
        self._last.render(moderngl.TRIANGLES, vertices=3)
        picture = np.empty((self.height, self.width, 3), np.uint8)
        self._end.read_into(picture, components=3, alignment=1)
        return picture, vp

    def _surfaces(self, vp: np.ndarray, eye: np.ndarray, forward: np.ndarray, robot: Pose) -> None:
        """The empty floor, then the photos from old to new: the newer wins where two lie on the same plane."""
        g, p = self.g, self._draw_photo
        p['vp'].write(vp.T.tobytes())
        cut = float((np.array([robot[0], robot[1], 0.1]) - eye) @ forward) - 0.12
        if forward[2] < -.94:                           # overhead: keep the rear surfaces visible
            cut = 0.
        self._set(p, eye=tuple(eye), fwd=tuple(forward), robot=(float(robot[0]), float(robot[1])), cut=cut, painted=0,
                  ground=tuple(self.floor_colour), plain=1, old=0)
        far = 60.0
        self._corners.write(np.array([[robot[0] + a * far, robot[1] + b * far, -0.004]
                                      for a, b in ((-1, -1), (1, -1), (-1, 1), (1, 1))], 'f4').tobytes())
        g.enable(moderngl.DEPTH_TEST)
        g.disable(moderngl.BLEND)
        self._plain.render(moderngl.TRIANGLE_STRIP)
        self._set(p, plain=0)
        if not self.drawn or self._drawn_lens is None or self._seen is None:
            return
        lens, present = self._drawn_lens, self.drawn[-1]
        p['to_now'].write(present.to_cam.T.tobytes())
        self._set(p, lens=(lens.fx / lens.width, lens.fy / lens.height, (lens.cx + 0.5) / lens.width,
                           (lens.cy + 0.5) / lens.height))
        self._seen.use(1)
        if self._tint is not None:
            self._tint.use(7)
        g.enable(moderngl.BLEND)
        g.depth_func = '<='
        g.blend_func = moderngl.SRC_ALPHA, moderngl.ONE_MINUS_SRC_ALPHA, moderngl.ONE, moderngl.ONE_MINUS_SRC_ALPHA
        for n, photo in enumerate(self.drawn, 1):
            sheet = self._sheets.get(photo)
            if sheet is None or sheet.array is None:
                continue
            self._set(p, old=int(photo is not present), painted=int(photo is present and self.painted))
            g.polygon_offset = 0.0, -self.LIFT * n
            sheet.texture.use(0)
            sheet.array.render(moderngl.TRIANGLES)
        g.polygon_offset = 0.0, 0.0
        g.disable(moderngl.BLEND)
        g.depth_func = '<'

    def _solids(self, vp: np.ndarray, robot: Pose, ahead: np.ndarray, trail: np.ndarray,
                frames: Optional[np.ndarray]) -> None:
        g, p, (x, y, a) = self.g, self._draw_solid, robot
        here, there = (0.0, 0.0, 1.0, 0.0), (float(x), float(y), math.cos(a), math.sin(a))
        self._many.use()
        self._many.clear(0, 0, 0, 0)
        p['vp'].write(vp.T.tobytes())
        g.enable(moderngl.BLEND)
        g.blend_func = moderngl.ONE, moderngl.ONE_MINUS_SRC_ALPHA
        g.disable(moderngl.DEPTH_TEST)
        self._set(p, lit=0.0, stand=here)
        self._band(trail, 0.012, (0.35, 0.75, 1.0, 0.55), 1.0)
        self._set(p, stand=there)
        self._shadow.render()
        self._set(p, stand=here)
        self._band(ahead, 0.075, (0.05, 0.40, 1.0, 0.95), 0.35)
        g.enable(moderngl.DEPTH_TEST)
        self._set(p, lit=1.0, stand=there)
        self._body.render()
        if len(self.sweep.xy):
            self._dist.use(5)
            self._dots['vp'].write(vp.T.tobytes())
            g.enable(moderngl.PROGRAM_POINT_SIZE)
            self._dots_array.render(moderngl.POINTS, vertices=len(self.sweep.xy))
            g.disable(moderngl.PROGRAM_POINT_SIZE)
        if frames is not None:                                # the robot hides what lies behind it
            self._dist.use(5)
            self._set(p, lit=0.0, stand=here, behind=1)
            self._hand_over(frames)
            self._ribbon_drawn.render(moderngl.TRIANGLES, vertices=len(frames))
            self._set(p, behind=0)
        g.disable(moderngl.BLEND)
        g.copy_framebuffer(self._one, self._many)

    def _hand_over(self, corners: np.ndarray) -> None:
        data = corners.astype('f4').tobytes()
        self._ribbon.orphan(max(len(data), self._ribbon.size))
        self._ribbon.write(data)

    def _solid(self, corners: Any) -> moderngl.VertexArray:
        """corners: position, normal, colour with alpha of each, or a buffer of them."""
        if isinstance(corners, np.ndarray):
            corners = self.g.buffer(corners.astype('f4').tobytes())
        return self.g.vertex_array(self._draw_solid, [(corners, '3f 3f 4f', 'pos', 'n', 'col')])

    def _band(self, p: np.ndarray, half: float, colour: Tuple[float, ...], end: float) -> None:
        """A flat ribbon along the points; it fades to `end` of its strength."""
        if len(p) > 1:
            p = p[np.r_[True, np.hypot(*np.diff(p, axis=0).T) > 0.004]]
        if len(p) < 2:
            return
        t = np.gradient(p, axis=0)
        t /= np.maximum(np.linalg.norm(t, axis=1), 1e-9)[:, None]
        side = np.c_[-t[:, 1], t[:, 0]] * half
        corners = np.zeros((len(p), 2, 10), 'f4')             # left and right of each point
        corners[:, 0, :2], corners[:, 1, :2], corners[..., 5] = p + side, p - side, 1
        corners[..., 6:9], corners[..., 9] = colour[:3], np.linspace(1, end, len(p))[:, None] * colour[3]
        self._hand_over(corners)
        self._ribbon_drawn.render(moderngl.TRIANGLE_STRIP, vertices=2 * len(p))


def _to_camera(points: torch.Tensor, to_cam: np.ndarray) -> torch.Tensor:
    m = torch.from_numpy(to_cam).to(GPU)
    return points @ m[:3, :3].T + m[:3, 3]


def _triangles(rows: int, cols: int) -> torch.Tensor:
    """Two triangles for each cell of the grid: first the one half of all cells, then the other."""
    k = torch.arange(rows * cols, device=GPU, dtype=torch.int32).reshape(rows, cols)
    a, b, c, d = k[:-1, :-1], k[:-1, 1:], k[1:, :-1], k[1:, 1:]
    return torch.cat([torch.stack([d, c, b], -1).reshape(-1, 3), torch.stack([c, a, b], -1).reshape(-1, 3)])


def look(eye: np.ndarray, at: np.ndarray, fov: float, aspect: float,
         near: float = 0.05, far: float = 60.0) -> Tuple[np.ndarray, Tuple[np.ndarray, np.ndarray, np.ndarray], float]:
    f = np.subtract(at, eye)
    f = f / np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    zoom = 1 / math.tan(fov / 2)
    view, lens = np.eye(4), np.zeros((4, 4))
    view[:3, :3] = r, u, -f
    view[:3, 3] = -view[:3, :3] @ eye
    lens[0, 0], lens[1, 1], lens[2, 2] = zoom / aspect, zoom, (far + near) / (near - far)
    lens[2, 3], lens[3, 2] = 2 * far * near / (near - far), -1
    return (lens @ view).astype('f4'), (r, u, f), zoom


CORNERS = np.array([(i, j - 0.5, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)], float)
EDGES = np.array([(a, b) for a in range(8) for b in range(a) if (a ^ b) in (1, 2, 4)])


def box_frame(box: Sequence[float], eye: np.ndarray) -> np.ndarray:
    """The twelve edges of a box, each as a strip that faces the viewer; in the picture all are equally thick.
    box: x, y of the middle of its near side, yaw, depth, width, height. Position, normal, colour of each corner."""
    x, y, yaw, deep, wide, high = box
    c, s = math.cos(yaw), math.sin(yaw)
    corner = CORNERS * (deep, wide, high) @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + (x, y, 0.004)
    a, b = corner[EDGES[:, 0]], corner[EDGES[:, 1]]
    look_at = (a + b) / 2 - eye
    side = np.cross(b - a, look_at)
    side *= (0.0016 * np.linalg.norm(look_at, axis=1) / np.maximum(np.linalg.norm(side, axis=1), 1e-9))[:, None]
    strip = np.stack([a - side, a + side, b + side, a - side, b + side, b - side], 1).reshape(-1, 3)
    return np.c_[strip, np.tile([0, 0, 1, 1.0, 0.80, 0.16, 0.95], (len(strip), 1))]


def robot_shadow() -> np.ndarray:
    """A soft shadow under the robot: discs on top of each other. Position, normal, colour of each corner."""
    angle, out = np.linspace(0, 2 * np.pi, 33), []
    for r in np.linspace(.055, .145, 16):
        c = np.c_[r * np.cos(angle), r * np.sin(angle), 0 * angle]
        out.append(np.stack([np.zeros((32, 3)), c[:-1], c[1:]], 1).reshape(-1, 3))
    corners = np.concatenate(out) + (-.032, 0, 0)
    return np.c_[corners, np.tile([0, 0, 1, 0, 0, 0, 1 - .39 ** (1 / 16)], (len(corners), 1))]


def robot_body() -> np.ndarray:
    """The TurtleBot3 Burger of the web page (web/view3d.js, robotBody): position, normal, colour of each corner.

    The +X camera looks past the drive axle, with the caster trailing behind it."""
    dark, plate, brass = (0.095, 0.115, 0.145), (0.225, 0.275, 0.34), (0.78, 0.51, 0.19)
    trim, alloy, glass = (0.025, 0.74, 0.65), (0.65, 0.72, 0.77), (0.045, 0.10, 0.15)
    out: List[Any] = []

    def tube(r: float, h: float, at: Sequence[float], colour: Sequence[float], n: int = 28, top: Optional[float] = None,
             lie: bool = False, forward: bool = False) -> None:
        a = np.linspace(0, 2 * np.pi, n + 1)
        end = r if top is None else top
        ring = np.c_[np.cos(a), np.sin(a), 0 * a]
        low, high = ring * r, ring * end + (0, 0, h)
        side = np.stack([low[:-1], low[1:], high[1:], low[:-1], high[1:], high[:-1]], 1)
        across = np.stack([ring[:-1], ring[1:], ring[1:], ring[:-1], ring[1:], ring[:-1]], 1)
        pos: List[Any] = [side.reshape(-1, 3)]
        normal: List[Any] = [across.reshape(-1, 3)]
        for c, z, up in ((low, 0.0, -1.0), (high, h, 1.0)):   # the two lids
            pos.append(np.stack([np.tile([0, 0, z], (n, 1)), c[:-1], c[1:]], 1).reshape(-1, 3))
            normal.append(np.tile([0, 0, up], (3 * n, 1)))
        order = [2, 0, 1] if forward else [0, 2, 1] if lie else [0, 1, 2]
        corners = np.concatenate(pos)[:, order] + at
        out.append(np.c_[corners, np.concatenate(normal)[:, order], np.tile(colour, (len(corners), 1))])

    def block(size: Sequence[float], at: Sequence[float], colour: Sequence[float]) -> None:
        for k in range(3):
            i, j = (k + 1) % 3, (k + 2) % 3
            for s in (-1, 1):
                c = np.tile(np.asarray(at, float), (4, 1))
                c[:, k] += s * size[k] / 2
                c[:, i] += np.array([-1, 1, 1, -1]) * size[i] / 2
                c[:, j] += np.array([-1, -1, 1, 1]) * size[j] / 2
                n = np.zeros(3)
                n[k] = s
                out.append(np.c_[c[[0, 1, 2, 0, 2, 3]], np.tile(n, (6, 1)), np.tile(colour, (6, 1))])

    pearl, blue = (.76, .77, .79), (.035, .235, .89)
    # Axle centred on x=0. Radial hub caps, bolts and ribs distinguish the tyres.
    for sign in (-1, 1):
        hub = sign * .080
        block((.045, .024, .031), (-.009, sign*.052, .051), dark)
        tube(.010, .014, (0, sign*.067-.007, .033), alloy, lie=True)
        tube(.033, .018, (0, hub-.009, .033), dark, lie=True)
        for radius, width, colour in ((.022, .0185, alloy), (.017, .019, plate), (.009, .0195, blue)):
            tube(radius, width, (0, hub-width/2, .033), colour, lie=True)
        for a in np.arange(6) * math.pi / 3:
            tube(.0022, .0195, (.013*math.cos(a), hub-.00975, .033+.013*math.sin(a)), dark, 8, lie=True)
        for a in np.arange(24) * math.pi / 12:
            tube(.0013, .017, (.032*math.cos(a), hub-.0085, .033+.032*math.sin(a)), plate, 6, lie=True)
        # Slim wheel guards. The inside of each lip clears the raised tread.
        arc = np.linspace(.18 * math.pi, .82 * math.pi, 17)
        axis = np.c_[np.cos(arc), np.zeros_like(arc), np.sin(arc)]
        rim = np.array([0, sign, 0])
        for r0, y0, r1, y1, normal in ((.037, .065, .037, .089, axis),
                                       (.037, .089, .0345, .089, np.tile(rim, (len(arc), 1))),
                                       (.0345, .089, .0345, .065, -axis)):
            a = axis*r0 + rim*y0 + (0, 0, .033)
            b = axis*r1 + rim*y1 + (0, 0, .033)
            quad = np.stack((a[:-1], a[1:], b[1:], b[:-1]), 1)
            ns = np.stack((normal[:-1], normal[1:], normal[1:], normal[:-1]), 1)
            idx = [0, 1, 2, 0, 2, 3]
            out.append(np.c_[quad[:, idx].reshape(-1, 3), ns[:, idx].reshape(-1, 3),
                             np.tile(pearl, (6*(len(arc)-1), 1))])
    # Trailing ball caster and socket.
    tube(.014, .015, (-.087, 0, .021), dark)
    for k in range(8):
        a, b = k*math.pi/8, (k+1)*math.pi/8
        tube(.012*math.sin(a), .012*(math.cos(a)-math.cos(b)), (-.087, 0, .012*(1-math.cos(a))),
             alloy, 16, top=.012*math.sin(b))

    # Rounded covers in robot coordinates. Each profile is (height, inset, normal elevation).
    # Match the browser model in web/view3d.js. Everything is built once, at scene creation.
    def cover(x0: float, x1: float, half_width: float, radius: float,
              profile: Sequence[Tuple[float, float, float]], colour: Sequence[float]) -> None:
        angle = np.concatenate([np.linspace(k, k + 1, 7) for k in range(4)]) * math.pi / 2
        radial = np.c_[np.cos(angle), np.sin(angle)]
        centres = np.repeat([(x1-radius, half_width-radius), (x0+radius, half_width-radius),
                             (x0+radius, radius-half_width), (x1-radius, radius-half_width)], 7, axis=0)
        count = len(radial)
        face = np.arange(count)
        next_face = (face + 1) % count
        triangles = np.stack((face, next_face, next_face+count, face, next_face+count, face+count), axis=1)
        rings = []
        for z, inset, elevation in profile:
            xy = centres + (radius-inset) * radial
            ring = np.c_[xy, np.full(count, z), radial * math.cos(elevation), np.full(count, math.sin(elevation))]
            if rings:
                out.append(np.c_[np.vstack((rings[-1], ring))[triangles.ravel()], np.tile(colour, (6*count, 1))])
            rings.append(ring)
        for ring, direction in ((rings[0], -1), (rings[-1], 1)):
            centre = np.tile([(x0+x1)/2, 0, ring[0, 2]], (count, 1))
            lid = np.stack((centre, ring[:, :3], ring[next_face, :3]), axis=1).reshape(-1, 3)
            out.append(np.c_[lid, np.tile([0, 0, direction, *colour], (3*count, 1))])

    cover(-.102, .020, .0695, .017, [
        (.024, .005, -math.pi/2), (.0255, .0015, -math.pi/4), (.029, 0, 0),
        (.083, 0, 0), (.084, .0005, math.pi/4)], pearl)
    cover(-.102, .020, .0695, .017, [(.084, .0005, 0), (.087, .0005, 0)], blue)
    cover(-.102, .020, .0695, .017, [
        (.087, .0005, -math.pi/4), (.088, 0, 0), (.136, 0, 0),
        (.140, .0015, math.pi/4), (.142, .006, math.pi/2)], pearl)
    cover(.020, .039, .066, .008, [
        (.017, .003, -math.pi/2), (.020, 0, 0), (.037, 0, 0), (.040, .003, math.pi/2)], pearl)
    for sign in (-1, 1):
        for x in (-.079, .008):
            tube(.0035, .001, (x, sign*.046, .142), alloy, 12)
            tube(.0014, .0012, (x, sign*.046, .142), plate, 8)
        for i in range(11):
            block((.0034, .001, .017), (-.075 + i*.006, sign*.0695, .115), dark)
        tube(.0025, .002, (-.005, sign*.0695-.001, .115), trim, 12, lie=True)
    # Rear grille visible from the default chase camera, front bumper fasteners.
    for i in range(-5, 6):
        block((.001, .0035, .013), (-.102, i*.006, .114), plate)
    for y in (-.048, .048):
        tube(.0026, .0008, (.039, y, .028), plate, 12, forward=True)
    block((.099, .086, .029), (-.032, 0, .055), dark)
    # Lower controller, then the Raspberry Pi directly behind the camera.
    block((.085,.056,.003), (-.032,0,.083), (.055,.24,.42))
    block((.042,.022,.009), (-.030,0,.089), dark)
    for y in (-.022, .022):
        block((.076,.006,.009), (-.032,y,.089), dark)
        for x in (-.069, -.011):
            tube(.0025, .006, (x,y,.102), brass, 8)
            tube(.002, .001, (x,y,.1088), alloy, 8)
    block((.085,.056,.0016), (-.042,0,.108), (.045,.51,.31))
    # Ethernet, two stacked USB pairs, side power/video sockets.
    for y, insert in ((-.018, dark), (0, (.08,.37,.85)), (.018, dark)):
        block((.018,.015,.016), (-.080,y,.117), alloy)
        if y < 0:
            block((.001,.012,.010), (-.089,y,.117), dark)
            block((.001,.003,.002), (-.089,y+.005,.124), (.37,.97,.26))
        else:
            for z in (.1135, .1205):
                block((.001,.012,.005), (-.089,y,z), glass)
                block((.001,.010,.0018), (-.0896,y,z), insert)
    for x in (-.016, -.033, -.046):
        block((.009,.007,.004), (x,-.027,.111), alloy)
        block((.007,.001,.002), (x,-.0305,.111), dark)
    # SoC, RAM, GPIO, camera ribbon and mounting foot.
    block((.016,.016,.003), (-.030,.003,.1105), alloy)
    block((.012,.011,.002), (-.051,.003,.110), dark)
    block((.051,.005,.004), (-.034,.025,.111), dark)
    for x in np.linspace(-.058, -.010, 20):
        for y in (.0237, .0263):
            block((.001,.001,.006), (x,y,.116), brass)
    block((.004,.029,.005), (.016,.009,.104), dark)
    block((.024,.012,.001), (.002,.009,.114), (.95,.73,.40))
    block((.002,.012,.006), (-.009,.009,.112), alloy)
    # LDS-01, sensor window, upper cap and a turquoise heading chevron.
    for r, z, h, col in ((.036,.142,.010,dark), (.035,.152,.004,(.04, 1., .89)), (.033,.156,.017,glass),
                         (.035,.173,.009,dark), (.031,.182,.005,plate), (.024,.187,.002,dark)):
        tube(r, h, (-.032, 0, z), col, n=40)
    for k in range(6):
        for sign in (-1, 1):
            block((.0035,.004,.0015), (-.019-.002*k, sign*.0018*k, .190), trim)
    block((.004,.026,.026), (.016,.009,.117), (.035,.38,.29))
    block((.008,.016,.016), (.022,.009,.117), dark)
    # Recessed black lens with a metal bezel and a small reflection.
    for radius, x, length, colour in ((.017, .020, .002, alloy), (.015, .022, .003, dark),
                                      (.012, .025, .002, (.02, .03, .05)), (.009, .027, .001, glass),
                                      (.0065, .028, .001, (.025, .065, .19))):
        tube(radius, length, (x, .009, .117), colour, forward=True)
    tube(.0018, .0004, (.029, .012, .120), (.28, .68, 1.), 12, forward=True)
    return np.concatenate(out).astype('f4')
