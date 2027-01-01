"""Local box detector, using synthetic heatmaps and the measured calibration."""
from pathlib import Path

import numpy as np
import pytest

from disaster_recovery.low_box_detector import FloorEdges, prepare_rgb

PARAMS = Path(__file__).resolve().parents[1] / 'config' / 'onboard_yolo_params.yaml'
BLANK = np.zeros((640, 480, 3), dtype=np.uint8)


def test_preprocessing_is_rgb_float32_and_keeps_full_portrait():
    frame = BLANK.copy()
    frame[:, :240, 2] = 255
    frame[:, 240:, 0] = 255
    x = prepare_rgb(frame)
    assert x.shape == (1, 3, 256, 192) and x.flags.c_contiguous and x.dtype == np.float32
    np.testing.assert_allclose(x[0, :, 0, 0], [1., 0., 0.])
    np.testing.assert_allclose(x[0, :, -1, -1], [0., 0., 1.])


def test_ground_contact_and_orientation():
    edges = FloorEdges(PARAMS)
    response = np.zeros((32, 24), dtype=np.float32)
    response[11:18, 5:12] = .95
    (x, left, right, score, clipped), = edges.decode(BLANK, response)
    assert .53 < x < .65 and left > .12 and abs(right) < .04
    assert .93 < score <= 1 and clipped is False


def test_tiny_high_confidence_box_at_distance_and_weak_isolated_pixel():
    edges = FloorEdges(PARAMS)
    mask = np.zeros((32, 24), dtype=np.float32)
    mask[14:16, 9:14] = .91
    mask[21, 20] = .99
    (x, left, right, _, _), = edges.decode(BLANK, mask)
    assert .80 < x < 1.16 and left > 0 > right
    assert edges.decode(BLANK, mask*.7) == []


def test_lower_edge_is_a_brake_only_when_clipped_and_horizon_is_ignored():
    edges = FloorEdges(PARAMS)
    mask = np.zeros((32, 24), dtype=np.float32)
    mask[2:8, 4:16] = .90
    assert edges.decode(BLANK, mask) == []
    mask[16:, 3:21] = .92
    row, = edges.decode(BLANK, mask)
    assert row[-1] is True and .14 < row[0] < .23
    mask[0, 0] = np.nan
    with pytest.raises(ValueError):
        edges.decode(BLANK, mask)


def test_floor_edge_refinement_uses_broad_boundary_not_a_single_vertical_stripe():
    edges = FloorEdges(PARAMS)
    image = BLANK.copy()
    image[266:361, 100:380] = 210
    image[:, 204:222] = 255
    mask = np.zeros((32, 24), dtype=np.float32)
    mask[13:17, 5:19] = .96
    row, = edges.decode(image, mask)
    assert .54 < row[0] < .61


def test_two_broad_edges_use_the_floor_near_the_segmented_bottom():
    # The top/front contrast can be slightly sharper than the floor contact.
    mask = np.zeros((32, 24), dtype=np.float32)
    mask[14:16, 8:16] = .96
    image = BLANK.copy()
    image[:307, 160:320] = 215
    image[307:326, 160:320] = 155
    image[326:, 160:320] = 110
    (x, left, right, _, clipped), = FloorEdges(PARAMS).decode(image, mask)
    assert .81 < x < .88 and right < 0 < left and not clipped


@pytest.mark.parametrize('delta,width', [(20, 160), (60, 64)])
def test_weak_or_partial_floor_line_does_not_replace_a_broad_edge(delta, width):
    from disaster_recovery.low_box_detector import _foot_row
    image = BLANK.copy()
    image[:307, 160:320] = 215
    image[307:, 160:320] = 155
    image[326:, 160:160+width] -= delta
    assert abs(_foot_row(image, 160, 319, 319) - 307) <= 2


@pytest.mark.parametrize('bottom', [419, 519, 619])
def test_close_foot_is_preserved_even_with_two_strong_boundaries(bottom):
    from disaster_recovery.low_box_detector import _foot_row
    image = BLANK.copy()
    image[:bottom-12, 160:320] = 215
    image[bottom-12:bottom+7, 160:320] = 155
    image[bottom+7:, 160:320] = 110
    assert abs(_foot_row(image, 160, 319, bottom) - (bottom - 12)) <= 2


def test_nearby_line_within_one_blurred_front_face_is_not_a_second_boundary():
    from disaster_recovery.low_box_detector import _foot_row
    image = BLANK.copy()
    image[:334, 160:320] = 210
    image[334:343, 160:320] = 155
    image[343:, 160:320] = 111
    assert abs(_foot_row(image, 160, 319, 339) - 334) <= 2


def test_sparse_diagonal_wall_junction_cannot_claim_a_box():
    mask = np.zeros((32, 24), dtype=np.float32)
    for i in range(7):
        mask[13+i, i:i+4] = .97
    assert not FloorEdges(PARAMS).decode(BLANK, mask)


def test_fuzzy_medium_confidence_patch_is_not_a_box():
    mask = np.zeros((32, 24), dtype=np.float32)
    mask[12:19, 8:16] = .72
    assert not FloorEdges(PARAMS).decode(BLANK, mask)


def test_pi_arm_sigmoid_single_float_error_tolerance_only():
    edges = FloorEdges(PARAMS)
    heat = np.zeros((32, 24), dtype=np.float32)
    heat[10:19, 8:16] = np.nextafter(np.float32(1.), np.float32(2.))
    heat[0, 0] = -5.9604645e-8
    obj, = edges.decode(BLANK, heat)
    assert obj[3] == 1.
    heat[0, 0] = -1.e-4
    with pytest.raises(ValueError):
        edges.decode(BLANK, heat)


def test_clipped_side_wall_requires_stronger_support_than_an_in_path_or_near_box():
    edges = FloorEdges(PARAMS)
    response = np.zeros((32, 24), dtype=np.float32)
    response[13:18, :5] = .87
    response[15, 2] = .98
    assert not edges.decode(BLANK, response)
    assert len(edges.decode(BLANK, np.roll(response, 10, axis=1))) == 1
    # A close face at the same physical width covers more columns.
    near = np.zeros_like(response)
    near[18:27, :12] = .87
    near[19, 2] = .98
    assert len(edges.decode(BLANK, near)) == 1
    response[13:18, :5] = .97
    assert len(edges.decode(BLANK, response)) == 1


def test_floor_continuity_needs_a_short_uninterrupted_history_and_never_vetoes_a_new_object():
    from disaster_recovery.low_box_detector import CropEvidence
    gate = CropEvidence()
    view = prepare_rgb(BLANK)
    crop = [[.169, .077, -.069, .95, True]]
    assert gate.filter(view, 1., crop) == crop
    for i in range(1, 22):
        gate.filter(view, 1.+.05*i, [])
    assert gate.filter(view, 2.10, crop) == [] and gate.uncertain
    # No usable earlier contact. A newly inserted packet must brake on the first exposure.
    new = view.copy()
    new[:, :, 138:, 8:176] = .55
    assert gate.filter(new, 2.15, crop) == crop and not gate.uncertain
    for i in range(30):
        assert gate.filter(new, 2.20+.05*i, crop) == crop
    assert gate.filter(view, 4.1, crop) == crop
    assert gate.filter(view, .3, crop) == crop


def test_approaching_a_visible_box_preserves_the_crop_without_a_sudden_change():
    from disaster_recovery.low_box_detector import CropEvidence
    gate = CropEvidence()
    view = prepare_rgb(BLANK)
    visible = [[.35, .09, -.1, .895, False]]
    crop = [[.169, .077, -.069, .95, True]]
    for i in range(12):
        gate.filter(view, i*.05, [])
    assert gate.filter(view, .6, visible) == visible
    gate.filter(view, .65, [])
    assert gate.filter(view, .7, crop) == crop
    assert not gate.uncertain


def test_near_recheck_only_on_start_or_new_foreground_and_confirmed_while_backing():
    from disaster_recovery.low_box_detector import CropEvidence
    state = CropEvidence()
    plain = prepare_rgb(BLANK)
    changed = plain.copy()
    changed[:, :, 140:, :] = .25
    crop = [[.17, .09, -.06, .92, True]]
    seen = [[.21, .08, -.06, .90, False]]
    calls = []

    def check():
        calls.append(True)
        return crop if len(calls) < 4 else seen

    for n in range(8):
        assert not state.filter(plain, 1.+n*.05, [], lambda: [])
    assert not state.filter(plain, 1.4, [], check) and not calls
    assert state.filter(changed, 1.45, [], check) == crop
    assert state.filter(changed, 1.50, [], check) == crop
    assert state.filter(changed, 1.60, [], check) == crop
    assert state.filter(changed, 1.65, [], check) == seen
    assert state.filter(changed, 1.70, seen, check) == seen and len(calls) == 4
    assert state.filter(plain, 2.5, [], lambda: seen) == seen


def test_near_recheck_cannot_set_a_location_from_changes_alone_or_from_far_away():
    from disaster_recovery.low_box_detector import CropEvidence
    state = CropEvidence()
    view = prepare_rgb(BLANK)
    far = [.50, .10, -.08, .96, False]
    weak = [.19, .15, -.06, .85, False]
    side = [.24, .19, .11, .97, True]
    assert state.filter(view, 1., [], lambda: [far, weak, side]) == []
    assert state.filter(view, 1.1, [far], lambda: []) == [far]
    for n in range(2, 6):
        state.filter(view, 1.+n*.1, [])
    # Large uniform exposure changes cannot create an obstacle through this path.
    assert not state.filter(view+.30, 1.60, [], lambda: pytest.fail("uniform change"))


def test_confirmed_near_crop_rechecks_while_its_foot_is_hidden_then_visible_on_reverse():
    from disaster_recovery.low_box_detector import CropEvidence
    state = CropEvidence()
    view = prepare_rgb(BLANK)
    crop = [[.17, .09, -.06, .92, True]]
    reveal = [[.21, .08, -.06, .90, False]]
    for i in range(2):
        assert state.filter(view, 1.+.05*i, [], lambda: crop) == crop
    for i in range(2, 140):
        assert not state.filter(view, 1.+.05*i, [], lambda: [])
    assert state.filter(view, 8., [], lambda: crop) == crop
    assert state.filter(view, 8.05, [], lambda: reveal) == reveal
    assert state.filter(view, 8.10, [], lambda: reveal) == reveal
    for i in range(3, 12):
        state.filter(view, 8.+.05*i, [], lambda: [])
    assert not state.filter(view, 8.6, [], lambda: pytest.fail("old confirmed crop"))


def test_isolated_recheck_cannot_prime_a_later_crop():
    from disaster_recovery.low_box_detector import CropEvidence
    state = CropEvidence()
    view = prepare_rgb(BLANK)
    crop = [[.17, .09, -.06, .92, True]]
    assert state.filter(view, .5, [], lambda: crop) == crop
    for i in range(1, 15):
        state.filter(view, .5+.05*i, [], lambda: [])
    assert not state.filter(view, 1.25, [], lambda: pytest.fail("isolated crop primed"))


def test_periodic_probe_rescues_an_approach_without_a_large_brightness_change():
    from disaster_recovery.low_box_detector import CentreProbe
    probe = CentreProbe()
    obj = [.39, .09, -.08, .91, False]
    closer = [.36, .09, -.09, .89, False]
    assert not probe.check(1., [], lambda: [obj])
    assert probe.check(1.05, [], lambda: [closer]) == [closer]
    assert probe.check(1.10, [], lambda: [closer]) == [closer]
    assert probe.check(1.15, [obj], lambda: pytest.fail('primary already sees a box')) == [obj]
    assert not probe.check(1.2, [], lambda: pytest.fail('repeat after primary'))
    assert not probe.check(1.4, [], lambda: [closer])
    assert not probe.check(1.8, [], lambda: [closer])
    assert not probe.check(.6, [], lambda: [closer])


def test_periodic_probe_is_sparse_and_never_anchors_unrelated_or_clipped_masks():
    from disaster_recovery.low_box_detector import CentreProbe
    probe = CentreProbe()
    calls = []
    def check():
        calls.append(True)
        return [[.22, .135, -.02, .94, False], [.20, .081, -.081, .94, True],
                [.21, .067, -.067, .96, False], [.25, .10, -.12, .85, False]]
    for i in range(20):
        assert not probe.check(i*.05, [], check)
    assert len(calls) == 4
    assert not probe.check(1.0, [], lambda: [[.35, .12, -.12, .94, False]])
    assert not probe.check(1.05, [], lambda: [[.20, .12, -.12, .94, False]])
    probe.pause(1.1)
    assert not probe.check(1.15, [], lambda: pytest.fail('independent near check in progress'))


def test_static_floor_at_start_is_not_a_confirmed_secondary_crop():
    from disaster_recovery.low_box_detector import CropEvidence
    state = CropEvidence()
    view = prepare_rgb(BLANK)
    weak = [[.169, .077, -.038, .879, True]]
    strong = [[.169, .077, -.052, .923, True]]
    for n in range(3):
        assert state.filter(view, 1.+.05*n, [], lambda: weak) == []
        assert state.uncertain
    assert state.filter(view, 2., [], lambda: strong) == strong
    assert state.filter(view, 2.05, [], lambda: weak) == weak
    assert state.filter(view, 3., weak, lambda: []) == weak


def test_changed_foreground_uses_first_secondary_mask_without_waiting_for_a_pair():
    from disaster_recovery.low_box_detector import CropEvidence
    state = CropEvidence()
    view = prepare_rgb(BLANK)
    weak = [[.169, .077, -.038, .879, True]]
    for i in range(8):
        state.filter(view, i*.05, [], lambda: [])
    new = view.copy()
    new[:, :, 140:, :] = .30
    assert state.filter(new, .40, [], lambda: weak) == weak
    assert not state.uncertain


def test_periodic_probe_never_adds_a_second_face_over_a_known_box_or_during_brief_gaps():
    from disaster_recovery.low_box_detector import CentreProbe
    probe = CentreProbe()
    far = [[.60, .14, -.05, .92, False]]
    near = [[.22, .08, -.08, .96, False]]
    assert not probe.check(1., [], lambda: near)
    assert probe.check(1.05, far, lambda: near) == far
    for k in range(1, 11):
        assert not probe.check(1.05+k*.05, [], lambda: pytest.fail('face still recent'))
    assert not probe.check(1.65, [], lambda: near)
    assert probe.check(1.70, [], lambda: near) == near


def test_floor_light_patch_and_lopsided_mask_cannot_claim_centre():
    from disaster_recovery.low_box_detector import CentreProbe
    for face in ([.27, .074, -.082, .895, False], [.337, .15, -.063, .94, False]):
        probe = CentreProbe()
        for n in range(10):
            assert not probe.check(.05*n, [], lambda: [face])


@pytest.mark.parametrize('with_near', [True, False])
def test_local_pair_is_optional_and_only_streaming_uses_the_near_mask(tmp_path, monkeypatch, with_near):
    import sys
    from types import SimpleNamespace
    from disaster_recovery.low_box_detector import BoxDetector

    path = tmp_path/'boxes.onnx'
    path.touch()
    if with_near:
        path.with_suffix('.near.onnx').touch()
    calls = []

    class Session:
        def __init__(self, name, config, providers):
            assert providers == ['CPUExecutionProvider']
            assert config.intra_op_num_threads == config.inter_op_num_threads == 1
            self.near = '.near.' in name
            self.name = 'check' if self.near else 'primary'

        def get_inputs(self):
            return [SimpleNamespace(name=self.name, shape=[1, 3, 256, 192], type='tensor(float)')]

        def get_outputs(self):
            return [SimpleNamespace(shape=[1, 1, 32, 24], type='tensor(float)')]

        def run(self, _, feeds):
            assert list(feeds) == [self.name]
            calls.append((self.name, feeds[self.name]))
            out = np.zeros((1, 1, 32, 24), dtype=np.float32)
            if self.near:
                out[0, 0, 20:, 2:22] = .95
            return [out]

    monkeypatch.setitem(sys.modules, 'onnxruntime', SimpleNamespace(
        InferenceSession=Session,
        SessionOptions=lambda: SimpleNamespace(add_session_config_entry=lambda *args: None)))
    detector = BoxDetector(path, PARAMS)
    assert detector.detect(BLANK) == [] and len(calls) == 1
    result = detector.detect_camera(np.zeros((480, 640, 3), np.uint8), stamp=1.)
    assert bool(result) == with_near
    assert detector.evidence.rechecked == with_near
    if with_near:
        assert result[0][4] and calls[2][1] is calls[1][1]


def test_low_contrast_hint_never_enters_normal_detections_or_survives_a_blank_frame():
    from types import SimpleNamespace
    from disaster_recovery.low_box_detector import BoxDetector, CropEvidence
    mask = np.zeros((32, 24), np.float32)
    mask[16:27, :] = .62
    mask[16:23, :] = .92
    detector = BoxDetector.__new__(BoxDetector)
    detector.edges = FloorEdges(PARAMS)
    detector.input_name, detector.near = 'input', None
    detector.evidence = CropEvidence()
    detector.net = SimpleNamespace(run=lambda *args: [mask[None, None]])
    assert detector.detect(BLANK, stamp=2.) == []
    x, l, r, score, cut = detector.floor_hint
    assert .16 < x < .31 and l > 0 > r and not cut
    assert .65 < score < .83
    mask[:] = 0.
    assert detector.detect(BLANK, stamp=2.05) == [] and detector.floor_hint is None


@pytest.mark.parametrize('mode', ['clipped', 'narrow', 'edge', 'no_majority', 'no_peak', 'far', 'normal'])
def test_floor_hint_requires_one_broad_visible_low_centre_component(mode):
    mask = np.zeros((32, 24), np.float32)
    u, v, w = {
        'clipped': (0, 21, 24), 'narrow': (8, 16, 8), 'edge': (0, 16, 14),
        'far': (4, 6, 16),
    }.get(mode, (0, 16, 24))
    mask[v:v+11, u:u+w] = .62
    mask[v:v+(5 if mode == 'no_majority' else 7), u:u+w] = .86 if mode == 'no_peak' else .92
    if mode == 'normal':
        mask[v:v+11, u:u+w] = .93
    hints = []
    detections = FloorEdges(PARAMS).decode(BLANK, mask, hints=hints)
    assert not hints and bool(detections) == (mode == 'normal')

def test_separate_weak_floor_components_cancel_an_unconfirmed_match():
    from types import SimpleNamespace
    from disaster_recovery.low_box_detector import BoxDetector, CropEvidence
    mask = np.zeros((32, 24), np.float32)
    for start in (17, 23):
        mask[start:start+5, :] = .61
        mask[start:start+3, :] = .94
    detector = BoxDetector.__new__(BoxDetector)
    detector.edges = FloorEdges(PARAMS)
    detector.input_name, detector.near = 'input', None
    detector.evidence = CropEvidence()
    detector.net = SimpleNamespace(run=lambda *args: [mask[None, None]])
    hints = []
    assert detector.edges.decode(BLANK, mask, hints=hints) == [] and len(hints) == 2
    assert detector.detect(BLANK, stamp=2.) == []
    assert detector.floor_hint is None and detector.floor_ambiguous
    mask[:] = 0.
    assert detector.detect(BLANK, stamp=2.05) == [] and not detector.floor_ambiguous


@pytest.mark.parametrize('score', [.869, .87, .92])
@pytest.mark.parametrize('delta', [.035, .05, .08, .11])
def test_a_moving_central_crop_can_trigger_one_more_check_without_lowering_scores(delta, score):
    from disaster_recovery.low_box_detector import CropEvidence
    state = CropEvidence()
    plain = prepare_rgb(BLANK)
    changed = plain.copy()
    changed[:, :, 140:, :] = .25
    weak = [.17, .09, -.07, .85, True]
    strong = [.17, .09, -.07, score, True]
    for k in range(7):
        assert not state.filter(plain, k*.05, [], lambda: [])
    for t in (.35, .40):
        assert not state.filter(changed, t, [], lambda: [])
    assert not state.filter(changed, .45, [], lambda: [weak])
    assert state.rechecked and not state.uncertain
    # Old motion evidence cannot authorize a later crop.
    result = state.filter(changed, .45+delta, [], lambda: [strong])
    assert result == ([strong] if delta <= .08 and score >= .87 else [])
    assert state.uncertain == (delta > .08 and score >= .87)


@pytest.mark.parametrize('change', ['still', 'side', 'full', 'multiple', 'weak_again', 'other', 'primary'])
def test_extra_crop_check_expires_and_cannot_escalate_clutter(change):
    from disaster_recovery.low_box_detector import CropEvidence
    state = CropEvidence()
    plain = prepare_rgb(BLANK)
    weak = [.17, .09, -.07, .85, True]
    side = [.17, .18, .02, .96, True]
    full = [.19, .10, -.06, .95, False]
    if change == 'still':
        assert not state.filter(plain, .35, [], lambda: [])
        assert not state.filter(plain, .40, [], lambda: [])
    else:
        for k in range(7):
            assert not state.filter(plain, k*.05, [], lambda: [])
        plain[:, :, 140:, :] = .25
        for t in (.35, .40):
            assert not state.filter(plain, t, [], lambda: [])
    maybe = {'side': [[.17, .18, .02, .85, True]], 'full': [[.2, .08, -.08, .85, False]],
             'multiple': [weak, weak]}.get(change, [weak])
    assert not state.filter(plain, .45, [], lambda: maybe)
    calls = []
    def check():
        calls.append(True)
        return [side if change == 'other' else weak]
    main = [full] if change == 'primary' else []
    assert state.filter(plain, .50, main, check) == main
    assert not state.filter(plain, .55, [], lambda: pytest.fail("an extra check cannot extend itself"))
    assert len(calls) == int(change in ('weak_again', 'other'))


def test_failed_extra_look_does_not_delay_periodic_centre_check():
    from types import SimpleNamespace
    from disaster_recovery.low_box_detector import BoxDetector, CropEvidence

    def calls(with_weak):
        heat = np.zeros((1, 1, 32, 24), np.float32)
        det = BoxDetector.__new__(BoxDetector)
        det.evidence = CropEvidence()
        det.input_name = 'input'
        det.edges = FloorEdges(PARAMS)
        det.net = SimpleNamespace(run=lambda *args: [heat])
        triggered = []

        def near(*args):
            triggered.append(i)
            result = heat.copy()
            if i == 9 and with_weak:
                result[:, :, 19:, :] = .85
                result[:, :, 19, 0] = .95
            return [result]

        det.near = (SimpleNamespace(run=near), 'input')
        changed = BLANK.copy()
        changed[340:] = 255
        for i in range(21):
            assert not det.detect(BLANK if i < 7 else changed, stamp=.05*i)
        return triggered

    basic = calls(False)
    assert calls(True) == sorted([*basic, 10])


def test_rejected_followup_cannot_start_a_probe_or_confirm_a_stationary_floor():
    from disaster_recovery.low_box_detector import CropEvidence
    state = CropEvidence()
    plain = prepare_rgb(BLANK)
    changed = plain.copy()
    changed[:, :, 140:, :] = .25
    weak = [.17, .09, -.07, .85, True]
    strong = [.17, .09, -.07, .92, True]
    for k in range(7):
        assert not state.filter(plain, k*.05, [], lambda: [])
    for t in (.35, .40):
        assert not state.filter(changed, t, [], lambda: [])
    assert not state.filter(changed, .45, [], lambda: [weak])
    assert not state.filter(changed, .56, [], lambda: [strong])
    assert state.uncertain
    for t in (.61, .66):
        assert not state.filter(changed, t, [], lambda: [strong])
        assert not state.rechecked
    assert state.probe_until < .56 and state.last_crop < .56 and state.occluded_until < .56
