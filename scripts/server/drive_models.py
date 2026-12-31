"""The networks behind the view from behind the robot (#129): one for depth, up to three for names.

None of the weights are part of this repository; README_DETAILED.md says where they come from. Depth Pro 2 and H2-DETR
may be used for research only, not commercially. All run in float16: the V100 has no fast bfloat16. Every loader
returns a function that takes an upright BGR picture. Each network has its own queue on the card: two of them work side
by side, and who waits for an answer does not wait for the other networks as well.

The processor has little to do (#137): what a network asks of the card is recorded once, and who waits for the card
sleeps.
"""
import contextlib
import ctypes
import os
import sys
import threading
from typing import Any, Callable, Dict, Iterator, List, Optional, Tuple

import cv2
import numpy as np
import torch
from drive_types import Found

Depth = Callable[[np.ndarray, float, str], np.ndarray]        # picture, focal length in points, run -> metres
Finder = Callable[[np.ndarray], List[Found]]


def wait_asleep() -> None:
    """A thread that waits for the card sleeps. As the driver comes, it keeps a processor core fully busy instead.

    To be called before the card is used for the first time."""
    cuda = ctypes.CDLL('libcuda.so.1')
    if cuda.cuInit(0) or cuda.cuDevicePrimaryCtxSetFlags_v2(0, 4):                # 4: CU_CTX_SCHED_BLOCKING_SYNC
        raise RuntimeError('the driver of the card does not take the setting')


class Recorded:
    """What a network asks of the card, recorded once (a CUDA graph) and then started as a whole.

    The V100 is done with many of the small steps sooner than the processor has asked for the next one. The answers are
    the same to the last bit. turns: a network that remembers its last n photos writes each into the next of n places;
    each place needs a recording of its own. An answer is written over by the next one."""
    _one_at_a_time = threading.Lock()

    def __init__(self, work: Callable[[torch.Tensor], Any], turns: int = 1):
        self._work, self._turns, self._turn = work, turns, 0
        self._takes: List[Tuple[torch.cuda.CUDAGraph, Any]] = []
        self._x: Optional[torch.Tensor] = None

    def __call__(self, x: torch.Tensor, afresh: bool = False) -> Any:
        """In the caller's queue. afresh: as if this photo had been the last n ones too."""
        if self._x is None or x.shape != self._x.shape or x.dtype != self._x.dtype:
            self._record(x)
            afresh = True
        else:
            self._x.copy_(x)
        answer = None
        for _ in range(self._turns if afresh else 1):
            graph, answer = self._takes[self._turn]
            graph.replay()
            self._turn = (self._turn + 1) % self._turns
        return answer

    def _record(self, x: torch.Tensor) -> None:
        with self._one_at_a_time:
            self._takes, self._turn, self._x = [], 0, None    # when it goes wrong, the next photo tries it again
            x, takes, pool = x.clone(), [], None
            for _ in range(max(3, self._turns)):              # what a network makes only once must not be recorded
                self._work(x)
            for _ in range(self._turns):
                graph = torch.cuda.CUDAGraph()
                with torch.cuda.graph(graph, pool=pool, stream=torch.cuda.current_stream(),
                                      capture_error_mode='thread_local'):
                    answer = self._work(x)
                pool = graph.pool()                           # they run one after the other, always in this order
                takes.append((graph, answer))
            self._takes, self._x = takes, x


def _box(b: np.ndarray) -> Tuple[float, float, float, float]:
    return float(b[0]), float(b[1]), float(b[2]), float(b[3])


def load_depth(folder: str) -> Depth:
    """Depth Pro 2 L. It looks at the last eight photos of the same run too, which keeps the distances from jumping."""
    from depth_pro_2 import DepthPro2
    from depth_pro_2.model import to_normalized_tensor
    net = DepthPro2.from_pretrained(folder, precision=torch.float16).cuda().eval()
    gpu, lane = torch.device('cuda'), torch.cuda.Stream()
    rope, places = net.encoder.rope, {}                       # made anew for each photo, from the processor's memory
    make_places = rope.get_embed

    def get_places(shape: Tuple[int, int]) -> Any:
        if shape not in places:
            places[shape] = make_places(shape=shape)
        return places[shape]

    rope.get_embed = get_places
    photos = 8
    streams: Dict[Tuple[int, ...], Recorded] = {}
    last: List[str] = []

    def depth(picture: np.ndarray, focal: float, run: str) -> np.ndarray:
        with torch.inference_mode(), torch.cuda.stream(lane):
            if picture.shape not in streams:
                streams.clear()
                one = torch.ones((), device=gpu)              # the focal length is only a factor
                stream = net.stream(window=photos, f_px=one, mode='unbuffered')
                streams[picture.shape] = Recorded(lambda x: stream.step(x)[0]['depth'].float(), photos)
            x = to_normalized_tensor(np.ascontiguousarray(picture[..., ::-1]), gpu)
            z = streams[picture.shape](x, afresh=last != [run]) * focal
            last[:] = [run]
            usable = z.isfinite() & (z > 0.03)                # what is no distance counts as far away, not as near
            share = usable.float().mean()
            out = torch.where(usable, z, 60.0).clamp(max=60.0).reshape(picture.shape[:2]).cpu().numpy()
            if float(share) < 0.5:
                last.clear()
                raise ValueError('the network gave no distances')
            return out

    return depth


def load_yolo(weights: str, size: int, lowest: float) -> Finder:
    from ultralytics import YOLO
    net, lane = YOLO(weights), torch.cuda.Stream()

    # Warm up once, including the source, letterbox settings and one-image batch used by postprocess.
    with torch.cuda.stream(lane):
        net.predict(np.zeros((640, 480, 3), np.uint8), imgsz=size, conf=lowest, quantize=16, device=0,
                    verbose=False, max_det=60, retina_masks=True)
    recorded = Recorded(net.predictor.model.forward)
    net.predictor.model.forward = lambda x, **_: recorded(x)

    def find(picture: np.ndarray) -> List[Found]:
        with torch.inference_mode(), torch.cuda.stream(lane):
            # The same BGR camera and model on every call. Skip reopening the source and timing each stage.
            predictor = net.predictor
            im = predictor.preprocess([picture])
            r = predictor.postprocess(predictor.inference(im), im, [picture])[0]
            shapes = None if r.masks is None else r.masks.data.bool().cpu().numpy()
            rows = r.boxes.data.cpu().numpy()
            boxes, scores, kinds = rows[:, :4], rows[:, -2], rows[:, -1]
        return [Found(r.names[int(kinds[k])], float(scores[k]), _box(boxes[k]),
                      None if shapes is None else shapes[k]) for k in range(len(scores))]

    return find


@contextlib.contextmanager
def _inside(folder: str) -> Iterator[None]:
    """H2-DETR finds its settings only from its own folder."""
    before = os.getcwd()
    os.chdir(folder)
    sys.path.insert(0, folder)
    try:
        yield
    finally:
        os.chdir(before)
        sys.path.remove(folder)


def load_h2(folder: str, weights: str, lowest: float) -> Finder:
    """H2-DETR-X with shapes, from a copy of its own code."""
    folder, weights = os.path.abspath(folder), os.path.abspath(weights)
    gpu, lane = torch.device('cuda'), torch.cuda.Stream()
    with _inside(folder):
        from tools.inference.torch_inf import build_model, mscoco_label2name_remap80 as names
        net, size, _ = build_model('configs/h2detr_seg/h2detr_seg_x.yml', weights, gpu)
    for part in net.modules():
        if isinstance(getattr(part, 'project', None), torch.Tensor):       # else fetched anew for each photo
            part.project = part.project.to(gpu)
    mean = torch.tensor([0.485, 0.456, 0.406], device=gpu)[None, :, None, None]
    std = torch.tensor([0.229, 0.224, 0.225], device=gpu)[None, :, None, None]
    resize, whole = torch.nn.functional.interpolate, torch.ones(1, 2, device=gpu)

    def ask(x: torch.Tensor) -> Any:
        with torch.autocast('cuda', dtype=torch.float16, cache_enabled=False):
            return net(x, whole)                              # boxes as parts of the picture's width and height

    recorded = Recorded(ask)

    def find(picture: np.ndarray) -> List[Found]:
        rows, cols = picture.shape[:2]
        with torch.inference_mode(), torch.cuda.stream(lane):
            x = torch.from_numpy(cv2.cvtColor(picture, cv2.COLOR_BGR2RGB)).to(gpu).permute(2, 0, 1)[None].float() / 255
            x = (resize(x, tuple(size), mode='bilinear', antialias=True) - mean) / std
            return _h2_results(recorded(x), names, lowest, rows, cols)

    return find


def _h2_results(output: Tuple[torch.Tensor, ...], names: Dict[int, str], lowest: float,
                rows: int, cols: int) -> List[Found]:
    """Select matching rows once. Copy all box coordinates, scores and class IDs in one device transfer."""
    kinds, boxes, scores, shapes = output
    resize = torch.nn.functional.interpolate
    keep = (scores[0] > lowest).nonzero().flatten()
    if not keep.numel():
        return []
    masks = shapes[0].index_select(0, keep)
    info = torch.cat((boxes[0].float(), scores[0, :, None].float(), kinds[0, :, None].float()), dim=1)
    selected = info.index_select(0, keep)
    shape = (resize(masks[None].float(), (rows, cols), mode='bilinear')[0] > 0).cpu().numpy()
    data = selected.cpu().numpy()
    box = data[:, :4] * (cols, rows, cols, rows)
    score, kind = data[:, 4], data[:, 5]
    return [Found(names.get(int(kind[k]), str(int(kind[k]))), float(score[k]), _box(box[k]), shape[k])
            for k in range(len(score))]
