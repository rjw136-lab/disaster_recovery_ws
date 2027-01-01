"""Drive-view detection fast path. No weights or live server required."""
import contextlib
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

torch = pytest.importorskip('torch')
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts' / 'server'))
import drive_models as models  # noqa: E402


def test_yolo_opens_source_once_and_keeps_native_masks(monkeypatch):
    seen = []
    rgb = np.zeros((12, 7, 3), np.uint8)
    rgb[2, 4] = 123
    shape = torch.zeros(1, 12, 7)
    shape[0, 2, 4] = 1
    row = torch.tensor([[1, 2, 3, 4, 0.75, 2]])
    result = SimpleNamespace(names={2: 'chair'}, masks=SimpleNamespace(data=shape),
                             boxes=SimpleNamespace(data=row, xyxy=row[:, :4], conf=row[:, 4], cls=row[:, 5]))

    def predict(picture, **kwargs):
        seen.append(kwargs)
        return [result]

    def postprocess(output, image, original):
        assert output is image is rgb and original[0] is rgb
        return [result]

    predictor = SimpleNamespace(model=SimpleNamespace(forward=lambda x: x), preprocess=lambda xs: xs[0],
                                inference=lambda x: x, postprocess=postprocess)
    net = SimpleNamespace(predict=predict, predictor=predictor)
    monkeypatch.setitem(sys.modules, 'ultralytics', SimpleNamespace(YOLO=lambda weights: net))
    monkeypatch.setattr(torch.cuda, 'Stream', lambda: None)
    monkeypatch.setattr(torch.cuda, 'stream', lambda _: contextlib.nullcontext())
    find = models.load_yolo('model.pt', 640, 0.3)
    for _ in range(2):
        found, = find(rgb)
        assert (found.name, found.score, found.box) == ('chair', 0.75, (1., 2., 3., 4.))
        np.testing.assert_array_equal(found.shape, shape[0].numpy().astype(bool))
    assert len(seen) == 1
    assert seen[0]['imgsz'] == 640 and seen[0]['retina_masks'] and seen[0]['conf'] == 0.3


def test_h2_strict_cutoff_box_scale_and_mask_alignment():
    kinds = torch.tensor([[2, 0, 1]])
    boxes = torch.tensor([[[0., 0., 0.5, 1.], [0., 0., 1., 1.], [0.5, 0., 1., 1.]]])
    scores = torch.tensor([[0.75, 0.5, 0.625]])
    shapes = torch.tensor([[[[1., -1.]], [[1., 1.]], [[-1., 1.]]]])
    result = kinds, boxes, scores, shapes
    names = {0: 'person', 1: 'chair', 2: 'dog'}
    found = models._h2_results(result, names, 0.5, 4, 8)
    assert [(f.name, f.box, f.score) for f in found] == [
        ('dog', (0., 0., 4., 4.), 0.75), ('chair', (4., 0., 8., 4.), 0.625)]
    np.testing.assert_array_equal(found[0].shape, np.indices((4, 8))[1] < 4)
    np.testing.assert_array_equal(found[1].shape, np.indices((4, 8))[1] >= 4)
    assert models._h2_results(result, names, 0.75, 4, 8) == []
