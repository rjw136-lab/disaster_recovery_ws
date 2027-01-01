"""The map and the photos reach the page complete, in the right place, and never hold up the driving commands (#127)."""
import http.client
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import pytest
from test_scene_builder import FAR, MOUNT, picture

from disaster_recovery import web_telemetry_node as wtn
from disaster_recovery.map_alignment import PoseHistory
from disaster_recovery.map_picture import wall_outlines
from disaster_recovery.relief_map import JOIN_M
from disaster_recovery.scan_points import Scan
from disaster_recovery.scene_worker import DepthClient, SceneWorker


def jpeg(img):
    return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()


def at_once(stamp_s, xy):
    """A scan of these points on the robot, all measured at the same moment, by a LiDAR over the axle."""
    scan = Scan(np.hypot(xy[:, 0], xy[:, 1]), np.arctan2(xy[:, 1], xy[:, 0]), np.full(len(xy), stamp_s), 0.02)
    return scan, (0.0, 0.0, 0.0)


class Robot:
    """Odometry at 20 Hz along x at 0.1 m/s from t = 0 to 10 s, with a place of odom in the map."""
    def __init__(self, turn=0.0):
        self.history, self.map_from_odom, self.warnings = PoseHistory(20.0), None, []
        for k in range(201):
            self.history.add(k * 0.05, (0.005 * k, 0.0, turn * k * 0.05))

    def worker(self, depth=None):
        return SceneWorker(MOUNT, self.history.at, lambda: self.map_from_odom, self.warnings.append, depth)


@pytest.fixture
def depth_server():
    """Answers with the true depth of a wall 1.1 m in front, wrongly scaled; .mode chooses a failure."""
    true = picture((0.0, 0.0, 0.0), 1.1)[1][2::4, 2::4]

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def do_POST(self):
            self.rfile.read(int(self.headers['Content-Length']))
            server.asked.append(self.headers['X-Auth-Token'])
            guess = {'zeros': true * 0, 'flat': true * 0 + 2.0, 'small': true[::2, ::2]}.get(server.mode, true * 0.7)
            body = guess.astype('<f2').tobytes() + b'x' * (50_000_000 if server.mode == 'endless' else 0)
            self.send_response(401 if server.mode == 'refuse' else 200)
            self.send_header('X-Shape', 'x'.join(str(n) for n in guess.shape))
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except ConnectionError:
                pass                                             # the client did not want so much

        def log_message(self, *args):
            pass

    class Server(ThreadingHTTPServer):
        mode = 'ok'
        asked: list = []

    server = Server(('127.0.0.1', 0), Handler)
    server.asked = []
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield server
    server.shutdown()
    server.server_close()


def test_a_picture_becomes_floor_and_a_pin_at_the_place_of_its_own_time():
    robot = Robot()
    robot.map_from_odom = (1.0, 2.0, 0.0)
    worker = robot.worker()
    worker.offer_scan(5.0, *at_once(5.0, FAR))
    worker.offer_detections(5.0, [{'box': [0, 0, 100, 100], 'person': True}])
    worker.use_picture(jpeg(picture((0.5, 0.0, 0.0))[0]), 5.0)         # t = 5 s: x = 0.5 in odom, 1.5 in the map
    state = worker.state(time.monotonic())
    assert state['floor']['tiles'] and state['depth'] == 'off' and state['shape'] is None
    assert [(p['x'], p['y'], p['person']) for p in state['pins']] == [(1.5, 2.0, True)]
    kind, body = worker.fetch(f"/api/pins/{state['pins'][0]['id']}.jpg")
    assert kind == 'image/jpeg' and np.asarray(cv2.imdecode(np.frombuffer(body, np.uint8), 1)).shape == (640, 480, 3)
    i, j, rev = state['floor']['tiles'][0]
    assert worker.fetch(f'/api/floor/{i}_{j}.webp?rev={rev}')[0] == 'image/webp'
    robot.map_from_odom = (4.0, 0.0, 0.0)
    worker.map_replaced(robot.map_from_odom)
    worker.settle()
    state = worker.state(time.monotonic())
    assert state['floor']['tiles'] == [] and (state['pins'][0]['x'], state['pins'][0]['y']) == (4.5, 0.0)


def test_while_the_gpu_server_answers_only_its_word_makes_a_photo_one_with_a_person():
    robot = Robot()
    worker, photo = robot.worker(), jpeg(picture((0.5, 0.0, 0.0))[0])
    worker.offer_picture(photo, 5.0)
    worker.offer_detections(5.0, [{'box': [0, 0, 100, 100], 'person': True}])      # the small network: a jacket
    worker.offer_people(4.0, False)
    worker.use_picture(photo, 5.0)
    assert [p['person'] for p in worker.state(time.monotonic())['pins']] == [False]
    worker.offer_people(5.0, True)                                                 # half a second later: somebody
    worker.offer_people(4.9, True)                                                 # a photo that is gone already
    pins = worker.state(time.monotonic())['pins']
    assert [p['person'] for p in pins] == [False, True] and worker.fetch(f'/api/pins/{pins[1]["id"]}.jpg')[1] == photo
    worker._server_named -= 3.0
    worker.offer_detections(9.9, [{'box': [0, 0, 100, 100], 'person': True}])
    worker.use_picture(photo, 9.9)
    assert worker.state(time.monotonic())['pins'][-1]['person'], 'without the server the small network counts'


def test_a_new_map_does_not_wait_for_the_photos_and_takes_no_picture_placed_in_the_old_one(monkeypatch):
    robot = Robot()
    robot.map_from_odom = (0.0, 0.0, 0.0)
    worker = robot.worker()
    worker.offer_scan(5.0, *at_once(5.0, FAR))

    def turned_meanwhile(*args):
        robot.map_from_odom = (0.0, 0.0, math.pi / 2)            # the new map is turned, its origin stays
        with worker._lock:                                       # someone is loading a tile
            t = time.perf_counter()
            worker.map_replaced(robot.map_from_odom)
            assert time.perf_counter() - t < 0.02
        return 0.0, 0.0
    monkeypatch.setattr(worker, '_motion', turned_meanwhile)
    worker.use_picture(jpeg(picture((0.5, 0.0, 0.0))[0]), 5.0)
    worker.settle()
    state = worker.state(time.monotonic())
    assert state['floor']['tiles'] == [] and state['pins'] == []


def test_nothing_of_the_old_map_is_named_until_it_has_been_carried_over():
    worker = Robot().worker()
    worker.offer_scan(5.0, *at_once(5.0, FAR))
    worker.use_picture(jpeg(picture((0.5, 0.0, 0.0))[0]), 5.0)
    assert worker.state(time.monotonic())['floor']['tiles']
    worker.map_replaced((4.0, 0.0, 0.0))
    state = worker.state(time.monotonic())
    assert state['floor']['tiles'] == [] and state['pins'] == [] and state['shape'] is None
    worker.settle()
    assert worker.state(time.monotonic())['pins'][0]['x'] == 4.5


def test_a_scan_without_a_single_return_proves_no_free_floor():
    worker = Robot().worker()
    worker.offer_scan(5.0, *at_once(5.0, np.empty((0, 2))))
    worker.use_picture(jpeg(picture((0.5, 0.0, 0.0), 0.7)[0]), 5.0)
    assert worker.state(time.monotonic())['floor']['tiles'] == []


def test_the_walls_are_written_in_small_pieces(monkeypatch):
    """json.dumps does not let another thread run; a whole map at once held up the 50 ms stop timer by 0.4 s."""
    worker, sizes, dumps = Robot().worker(), [], json.dumps

    def counted(value, **kw):
        sizes.append(len(value))
        return dumps(value, **kw)
    monkeypatch.setattr(json, 'dumps', counted)
    worker.draw_map(np.random.default_rng(1).integers(0, 101, (200, 200)).astype(np.int16), 0.05, (0.0, 0.0))
    monkeypatch.undo()
    walls = json.loads(worker.fetch('/api/walls.json')[1])
    assert len(walls) > 100 and max(sizes) <= 3000
    assert walls == wall_outlines(worker._last_grid[0], 0.05, (0.0, 0.0))


def test_no_floor_while_turning_and_nothing_without_a_pose():
    worker = Robot(turn=0.5).worker()
    worker.offer_scan(5.0, *at_once(5.0, FAR))
    img = jpeg(picture((0.5, 0.0, 0.0))[0])
    worker.use_picture(img, 5.0)
    worker.use_picture(img, 50.0)
    state = worker.state(time.monotonic())
    assert state['floor']['tiles'] == [] and state['pins'] == []


def test_the_lidar_is_turned_to_the_moment_of_the_picture():
    robot = Robot(turn=1.0)
    worker = robot.worker()
    worker.offer_scan(4.9, *at_once(4.9, np.array([[2.0, 0.0]])))                      # straight ahead 0.1 s earlier
    pose, then = robot.history.at(5.0), robot.history.at(4.9)
    assert pose is not None and then is not None
    got = worker._lidar_at(5.0, pose)[0]
    want = (then[0] + 2 * math.cos(then[2]) - pose[0], then[1] + 2 * math.sin(then[2]) - pose[1])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    assert got == pytest.approx((c * want[0] + s * want[1], c * want[1] - s * want[0]), abs=1e-9)
    assert worker._lidar_at(5.3, pose) is None


def test_a_ray_is_placed_from_where_the_robot_was_at_its_moment_also_when_that_becomes_known_later():
    """The last odometry comes after the scan. Placed at once and then turned again, the points were 7 cm off (#142)."""
    robot = Robot(turn=0.24)
    late = PoseHistory(20.0)
    worker = SceneWorker(MOUNT, late.at, lambda: None, robot.warnings.append)

    def whole(t):
        pose = robot.history.at(t)
        assert pose is not None
        return pose
    times, far, angles = 5.0 - 0.00056 * np.arange(360), 3.0, np.radians(np.arange(360))
    worker.offer_scan(5.0, Scan(np.full(360, far), angles, times, math.radians(1.0)), (0.025, -0.006, 0.05))
    for k in range(201):
        late.add(k * 0.05, whole(k * 0.05))
    pose = whole(5.1)
    got = worker._lidar_at(5.1, pose, 0.0)
    assert got is not None
    for ray in (0, 1, 180, 358, 359):
        x, y, yaw = whole(times[ray])
        a = yaw + 0.05 + angles[ray]
        want = np.array([x + 0.025 * math.cos(yaw) + 0.006 * math.sin(yaw) + far * math.cos(a) - pose[0],
                         y + 0.025 * math.sin(yaw) - 0.006 * math.cos(yaw) + far * math.sin(a) - pose[1]])
        c, si = math.cos(pose[2]), math.sin(pose[2])
        assert got[ray] == pytest.approx((c * want[0] + si * want[1], c * want[1] - si * want[0]), abs=2e-3), ray


def test_the_gpu_server_gets_the_scan_of_the_moment_and_none_while_the_robot_turns():
    for turn, some in ((0.1, True), (0.6, False)):
        robot = Robot(turn=turn)
        worker = robot.worker()
        worker.offer_scan(5.0, *at_once(5.0, np.array([[1.0, 0.0]])))
        got = worker.scan_at(5.1, robot.history.at(5.1))
        assert (got is not None) == some
        if some:                                                 # it has moved 1 cm along x and turned by 0.01
            assert got[0] == pytest.approx([1 - 0.01 * math.cos(0.5), 0.01 * math.sin(0.5) - 0.01], abs=1e-3)
    assert worker.scan_at(9.0, robot.history.at(9.0)) is None, 'no scan near that moment'


def test_the_shape_comes_from_the_depth_server_in_metres(depth_server):
    worker = Robot().worker(DepthClient(f'http://127.0.0.1:{depth_server.server_port}', 'secret'))
    worker.offer_scan(5.0, *at_once(5.0, np.array([[1.1, 1.1 * math.tan(a)] for a in np.radians(np.arange(-60, 61))])))
    worker.use_picture(jpeg(picture((0.5, 0.0, 0.0), 1.1)[0]), 5.0)
    state = worker.state(time.monotonic())
    assert depth_server.asked == ['secret'] and state['depth'] == 'ok'
    camera = json.loads(worker.fetch('/api/camera.json')[1])
    depth = np.frombuffer(worker.fetch(f"/api/shape.bin?rev={state['shape']['rev']}")[1], '<u2')
    depth = depth.reshape(camera['rows'], camera['cols'])
    r, c = np.nonzero(depth)
    assert len(r) > 1000
    ray = np.stack([(c * 4 + 1.5 - camera['cx']) / camera['fx'], (r * 4 + 1.5 - camera['cy']) / camera['fy'],
                    np.ones(len(r))])
    points = np.array(camera['foot_from_cam']) @ np.vstack([ray * depth[r, c] / 1000.0, np.ones(len(r))])
    assert np.median(np.abs(points[0] - 1.1)) < 0.03
    assert worker.fetch('/api/shape.bin?rev=99') is None


def passed_a_wall(depth_server, detections=(), robot=None, looks=3):
    robot = robot or Robot()
    worker = robot.worker(DepthClient(f'http://127.0.0.1:{depth_server.server_port}', ''))
    worker.offer_scan(5.0, *at_once(5.0, np.array([[1.1, 1.1 * math.tan(a)] for a in np.radians(np.arange(-60, 61))])))
    if detections is not None:
        worker.offer_detections(5.0, list(detections))
    for k in range(looks):
        worker.use_picture(jpeg(picture((0.5, 0.0, 0.0), 1.1)[0]), 5.0, 100.0 + k)
    return worker


def surface(worker):
    """Points of the kept surface in the map, as the page computes them."""
    relief, out = worker.state(time.monotonic())['relief'], [np.zeros((0, 3))]
    for i, j, rev in relief['blocks']:
        kind, body = worker.fetch(f'/api/relief/{i}_{j}.bin?rev={rev}')
        assert kind == 'application/octet-stream'
        n = np.frombuffer(body, '<u4', 1)[0]
        xyz = np.frombuffer(body, '<u2', n * 4, 8).reshape(-1, 4)[:, :3] / 1000.0
        out.append(xyz + [i * relief['block_m'] - JOIN_M, j * relief['block_m'] - JOIN_M, 0.0])
    return np.concatenate(out)


def test_what_was_passed_is_kept_in_its_place_in_the_map(depth_server):
    robot = Robot()
    robot.map_from_odom = (2.0, 1.0, math.pi / 2)
    points = surface(passed_a_wall(depth_server, robot=robot))
    assert len(points) > 300 and np.abs(points[:, 1] - 2.6).max() < 0.12      # the wall is 1.1 m ahead of (2.0, 1.5)
    worker = Robot().worker()
    for gone in ('/api/relief/9_9.bin?rev=1', '/api/relief/x.bin', '/api/relief/1.bin'):
        assert worker.fetch(gone) is None


def test_what_was_passed_does_not_move_into_a_new_map(depth_server):
    worker = passed_a_wall(depth_server)
    assert worker.state(time.monotonic())['relief']['blocks']
    worker.map_replaced((5.0, 5.0, 0.0))
    assert worker.state(time.monotonic())['relief']['blocks'] == []
    worker.settle()
    assert worker.state(time.monotonic())['relief']['blocks'] == [] and worker.fetch('/api/relief/1_0.bin') is None


def test_a_person_does_not_stay_behind_as_a_shape(depth_server):
    worker = passed_a_wall(depth_server, [{'box': [0.0, 0.0, 480.0, 640.0], 'person': True}])
    assert worker.state(time.monotonic())['shape'] is not None and len(surface(worker)) == 0


def test_a_picture_that_yolo_has_not_judged_yet_is_not_kept(depth_server):
    """YOLO runs (it answered for an earlier picture) but is late: there may be a person in this one."""
    worker = passed_a_wall(depth_server, None, looks=0)
    worker.offer_detections(4.5, [])
    for k in range(3):
        worker.use_picture(jpeg(picture((0.5, 0.0, 0.0), 1.1)[0]), 5.0, 100.0 + k)
    assert worker.state(time.monotonic())['shape'] is not None and len(surface(worker)) == 0
    assert len(surface(passed_a_wall(depth_server, None))) > 300            # without YOLO nothing waits for it


@pytest.mark.parametrize('mode', ['zeros', 'flat', 'small', 'endless'])
def test_an_answer_that_is_no_depth_picture_gives_no_shape(depth_server, mode):
    depth_server.mode = mode
    worker = Robot().worker(DepthClient(f'http://127.0.0.1:{depth_server.server_port}', ''))
    worker.offer_scan(5.0, *at_once(5.0, FAR))
    t = time.monotonic()
    worker.use_picture(jpeg(picture((0.5, 0.0, 0.0), 1.1)[0]), 5.0)
    assert worker.state(time.monotonic())['shape'] is None and time.monotonic() - t < 1.5
    assert worker.state(time.monotonic())['depth'].startswith('ok' if mode == 'flat' else 'unreachable')


def test_a_depth_server_that_fails_costs_no_floor_and_is_not_asked_all_the_time(depth_server):
    depth_server.mode = 'refuse'
    worker = Robot().worker(DepthClient(f'http://127.0.0.1:{depth_server.server_port}', ''))
    for stamp in (5.0, 5.05):
        worker.offer_scan(stamp, *at_once(stamp, FAR))
        worker.use_picture(jpeg(picture((0.5, 0.0, 0.0))[0]), stamp)
    state = worker.state(time.monotonic())
    assert len(depth_server.asked) == 1 and state['depth'].startswith('unreachable')
    assert state['shape'] is None and state['floor']['tiles']
    with pytest.raises(ValueError):
        DepthClient('192.0.2.5:8790', '')


def test_the_map_and_its_walls_belong_together_and_the_last_ones_stay_available():
    worker = Robot().worker()
    grid = np.zeros((40, 60), np.int16)
    for k in range(5):
        grid[5 + k, 10:20] = 90
        worker.draw_map(grid.copy(), 0.05, (-1.0, -1.0))
        worker.draw_map(grid.copy(), 0.05, (-1.0, -1.0))                # the same map again is no new map
    assert worker.map_meta['rev'] == 5
    walls = json.loads(worker.fetch('/api/walls.json?rev=3')[1])
    assert max(walls[0][1::3]) - min(walls[0][1::3]) == pytest.approx(0.15, abs=0.03)
    assert worker.fetch('/api/map.png?rev=1') is None and worker.fetch('/api/map.png?rev=99') is None
    assert worker.fetch('/api/map.png')[0] == 'image/png'
    assert worker.fetch('/api/floor/nonsense.webp') is None and worker.fetch('/api/pins/../x') is None


def test_a_large_map_does_not_hold_up_the_stop_timer(monkeypatch):
    """The 50 ms timer that stops the robot when the page is gone shares its thread with the /map callback."""
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    monkeypatch.setattr(wtn.WebTelemetryNode, '_start_http_server', lambda self: None)
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = wtn.WebTelemetryNode(parameter_overrides=[
        rclpy.parameter.Parameter('auto_launch_stack', value=False),
        rclpy.parameter.Parameter('auto_launch_cartographer', value=False)])
    try:
        rng = np.random.default_rng(1)
        spent = []
        for k in range(6):
            m = OccupancyGrid()
            m.info.width, m.info.height, m.info.resolution = 400, 400, 0.05
            m.data = rng.integers(0, 101, 160000, dtype=np.int8).tolist()
            t = time.perf_counter()
            node._cb_map(m)
            spent.append(time.perf_counter() - t)
        assert sorted(spent)[3] < 0.05
        end = time.monotonic() + 10
        while json.loads(node.snapshot_json())['map_meta']['rev'] == 0 and time.monotonic() < end:
            time.sleep(0.05)
        assert json.loads(node.snapshot_json())['map_meta']['width'] == 400
    finally:
        node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_the_page_can_load_all_of_it(monkeypatch):
    import rclpy
    import socket
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    node = wtn.WebTelemetryNode(parameter_overrides=[
        rclpy.parameter.Parameter('auto_launch_stack', value=False),
        rclpy.parameter.Parameter('auto_launch_cartographer', value=False),
        rclpy.parameter.Parameter('port', value=port)])
    try:
        node.scene.draw_map(np.full((20, 20), 90, np.int16), 0.05, (0.0, 0.0))
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        for path, kind in (('/view3d.js', 'text/javascript; charset=utf-8'), ('/api/map.png?rev=1', 'image/png'),
                           ('/api/walls.json?rev=1', 'application/json'), ('/api/camera.json', 'application/json')):
            conn.request('GET', path)
            reply = conn.getresponse()
            body = reply.read()
            assert (reply.status, reply.headers['Content-Type']) == (200, kind) and body, path
        conn.request('GET', '/api/pins/1.jpg')
        reply = conn.getresponse()
        assert reply.status == 204 and reply.read() == b''
        conn.close()
    finally:
        node.destroy_node()
        if not was_ok and rclpy.ok():
            rclpy.shutdown()


def test_reset_photos_keeps_grid_and_rejects_pre_reset_images():
    worker = Robot().worker()
    frame = jpeg(picture((0.5, 0.0, 0.0))[0])
    worker.draw_map(np.zeros((20, 20), np.int8), 0.05, (0.0, 0.0))
    grid = worker.map_meta.copy()
    worker.offer_scan(5.0, *at_once(5.0, FAR))
    worker.offer_detections(5.0, [])
    worker.offer_picture(frame, 5.0)
    old = time.monotonic()
    worker.use_picture(frame, 5.0, old)
    before = worker.state(old)
    assert before['floor']['tiles'] and before['pins']
    worker.reset_photos()
    worker.offer_people(5.0, True)
    worker.use_picture(frame, 5.0, old)
    state = worker.state(time.monotonic())
    assert state['floor']['tiles'] == [] and state['pins'] == [] and worker.map_meta == grid
    assert worker.fetch(f"/api/pins/{before['pins'][0]['id']}.jpg") is None
    worker.use_picture(frame, 5.0)
    after = worker.state(time.monotonic())
    assert after['pins'][0]['id'] > before['pins'][0]['id']
    assert after['floor']['tiles'][0][2] > before['floor']['tiles'][0][2]


def test_all_sides_at_the_camera_time_even_during_a_turn_but_no_lean_updates():
    robot = Robot(turn=0.6)
    worker = robot.worker()
    worker.offer_scan(5.0, *at_once(5.0, np.array([[1., 0.], [0., 1.], [-1., 0.], [0., -1.]])))
    stamp, points, steady = worker.sweep_at(5.1, robot.history.at(5.1))
    assert stamp == 5.0 and not steady
    assert points == pytest.approx(worker._lidar_at(5.1, robot.history.at(5.1), 0.0))
    assert len(points) == 4 and min(points[:, 0]) < -0.9
    assert worker.sweep_at(5.2, robot.history.at(5.2)) is None
