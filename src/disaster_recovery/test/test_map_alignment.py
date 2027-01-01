"""Map, robot and what the camera sees must be drawn in one frame, whatever this computer's clock says (#127)."""
import importlib.util
import json
import math
import os
import re
from types import SimpleNamespace

import numpy as np
import pytest

from disaster_recovery import web_telemetry_node as wtn
from disaster_recovery.camera_mount import load_camera_mount
from disaster_recovery.map_alignment import PoseHistory, apply_pose, back, map_with_true_lidar, then
from disaster_recovery.onboard_yolo_geometry import CameraExtrinsics, GroundGuards, GroundProjector
from disaster_recovery.semantic_mapper_core import CameraIntrinsics

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
MOUNT = os.path.join(PKG, 'config', 'onboard_yolo_params.yaml')
LIDAR = 0.025, -0.006, math.radians(2.6)            # where it was measured on the robot; the URDF says -0.032, 0, 0
LUA = os.path.join(PKG, 'config', 'turtlebot3_lds_2d_robot_clock.lua')


def stamp(t):
    return SimpleNamespace(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


@pytest.fixture
def ros():
    import rclpy
    was_ok = rclpy.ok()
    if not was_ok:
        rclpy.init()
    yield rclpy
    if not was_ok and rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def web(ros, monkeypatch):
    monkeypatch.setattr(wtn.WebTelemetryNode, '_start_http_server', lambda self: None)
    node = wtn.WebTelemetryNode(parameter_overrides=[
        ros.parameter.Parameter('auto_launch_stack', value=False),
        ros.parameter.Parameter('auto_launch_cartographer', value=False),
    ])
    yield node
    node.destroy_node()


def odom(t, x, y, yaw):
    from nav_msgs.msg import Odometry
    m = Odometry()
    m.header.stamp.sec, m.header.stamp.nanosec = stamp(t).sec, stamp(t).nanosec
    m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return m


def one_ray(t, r):
    from sensor_msgs.msg import LaserScan
    m = LaserScan()
    m.header.stamp.sec, m.header.stamp.nanosec = stamp(t).sec, stamp(t).nanosec
    m.angle_increment, m.range_min, m.range_max, m.ranges = 0.1, 0.12, 3.5, [float(r)]
    return m


def tf(parent, child, x, y, yaw, t=10.0, z=0.0):
    from geometry_msgs.msg import TransformStamped
    m = TransformStamped()
    m.header.frame_id, m.child_frame_id = parent, child
    m.header.stamp.sec, m.header.stamp.nanosec = stamp(t).sec, stamp(t).nanosec
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = float(x), float(y), float(z)
    m.transform.rotation.z, m.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return m


def test_lidar_points_use_the_pose_of_the_moment_they_were_measured(web):
    for t, yaw in ((10.0, 0.0), (10.2, 1.0)):
        web._cb_odom(odom(t, 2.0, 1.0, yaw))
    web._cb_scan(one_ray(10.1, 1.0))
    point = json.loads(web.snapshot_json())['scan_pts'][0]
    x, y = apply_pose(LIDAR, 1.0, 0.0)                           # straight ahead of the LiDAR, on the robot
    assert (point['x'], point['y']) == pytest.approx(apply_pose((2.0, 1.0, 0.5), x, y), abs=2e-3)


def test_a_pose_from_another_time_is_not_used_for_a_scan(web):
    web._cb_odom(odom(10.0, 0.0, 0.0, 0.0))
    web._cb_odom(odom(90.0, 5.0, 0.0, 0.0))                      # 80 s without odometry: no line between the two
    web._cb_scan(one_ray(50.0, 1.0))
    seen = json.loads(web.snapshot_json())
    assert seen['scan_pts'] == [] and seen['min_lidar'] == pytest.approx(1.0)
    web._cb_scan(one_ray(90.04, 1.0))                            # the usual case: the scan is a little newer
    assert json.loads(web.snapshot_json())['scan_pts'][0]['x'] == pytest.approx(5.0 + 1.024, abs=2e-3)


def test_one_odometry_message_out_of_order_does_not_empty_the_memory():
    history = PoseHistory(5.0)
    for t in (10.0, 10.05, 10.15, 10.1):
        history.add(t, (t, 0.0, 0.0))
    assert history.at(10.02) is not None and history.at(10.1) == pytest.approx((10.1, 0.0, 0.0))
    history.add(3.0, (3.0, 0.0, 0.0))                            # the clock was set back: start again
    assert len(history) == 1


def test_a_clock_that_stands_still_does_not_fill_the_memory():
    history = PoseHistory(5.0)
    for k in range(3000):
        history.add(10.0, (float(k), 0.0, 0.0))
    assert len(history) == 1 and history.at(10.0) == (2999.0, 0.0, 0.0)
    for k in range(3000):
        history.add(11.0 + k * 1e-4, (0.0, 0.0, 0.0))
    assert len(history) <= 1000


URDF_LIDAR = -0.032, 0.0, 0.0


@pytest.mark.parametrize('robot', ((0.0, 0.0, 0.0), (1.5, -0.4, 2.2), (-3.0, 2.0, -1.0)))
def test_the_map_is_put_right_for_a_lidar_that_sits_elsewhere_than_the_urdf_says(robot):
    true_map_from_odom = (0.3, 0.7, 0.4)
    lidar_in_the_map = then(then(true_map_from_odom, robot), LIDAR)                  # this is what Cartographer finds
    believed = then(then(lidar_in_the_map, back(URDF_LIDAR)), back(robot))           # and this is what TF says then
    assert math.dist(believed[:2], true_map_from_odom[:2]) > 0.05
    got = map_with_true_lidar(believed, robot, URDF_LIDAR, LIDAR)
    assert got == pytest.approx(true_map_from_odom, abs=1e-9)
    assert map_with_true_lidar(believed, robot, LIDAR, LIDAR) == pytest.approx(believed, abs=1e-9)


def test_wall_and_lidar_points_lie_on_each_other_on_the_page(web):
    """The map is drawn by Cartographer, the points by this program. Both come from the same LiDAR."""
    from std_msgs.msg import String
    robot = (1.0, 0.5, 0.8)
    web._cb_odom(odom(10.0, *robot))
    web._tf_buffer.set_transform(tf('map', 'odom', 0.2, -0.1, 0.3), 'test')
    in_the_map = apply_pose(then(then((0.2, -0.1, 0.3), robot), URDF_LIDAR), 1.0, 0.0)      # as Cartographer has it
    for urdf in (None, '<robot name="tb3"><joint name="scan_joint"><origin xyz="-0.032 0 0.172"/></joint></robot>'):
        if urdf:
            web._cb_robot_description(String(data=urdf))
        web._poll_map_tf()
        web._cb_scan(one_ray(10.0, 1.0))
        page = json.loads(web.snapshot_json())
        m, p = page['map_from_odom'], page['scan_pts'][0]
        assert apply_pose((m['x'], m['y'], m['yaw']), p['x'], p['y']) == pytest.approx(in_the_map, abs=4e-3)
        assert page['robot_model']['scan_x'] == 0.025, 'the page draws the LiDAR where it is'


def test_the_map_stands_still_while_the_robot_turns_before_the_next_transform(web):
    """The place of odom in the map belongs to the moment it was found. With a later pose the map slid by 11 cm."""
    web._cb_odom(odom(9.9, 1.0, 0.5, 0.0))
    web._cb_odom(odom(10.0, 1.0, 0.5, 0.0))
    web._tf_buffer.set_transform(tf('map', 'odom', 0.2, -0.1, 0.3, 10.0), 'test')
    web._poll_map_tf()
    before = web._map_from_odom
    for k in range(1, 11):
        web._cb_odom(odom(10.0 + 0.1 * k, 1.0, 0.5, math.pi * k / 10))
        web._poll_map_tf()
    assert web._map_from_odom == before
    web._tf_buffer.set_transform(tf('map', 'odom', 0.2, -0.1, 0.3, 10.01), 'test')      # it comes late
    web._poll_map_tf()
    assert web._map_from_odom == pytest.approx(before, abs=0.004)


def test_a_transform_that_comes_before_its_odometry_waits_for_it(web):
    web._cb_odom(odom(9.95, 1.0, 0.5, 0.0))
    web._tf_buffer.set_transform(tf('map', 'odom', 0.2, -0.1, 0.3, 10.0), 'test')
    web._poll_map_tf()
    assert web._map_from_odom is None
    web._cb_odom(odom(10.0, 1.0, 0.5, 0.3))
    web._cb_odom(odom(10.05, 1.0, 0.5, 0.6))
    web._poll_map_tf()
    assert web._map_from_odom == pytest.approx(
        map_with_true_lidar((0.2, -0.1, 0.3), (1.0, 0.5, 0.3), URDF_LIDAR, LIDAR))


def test_the_urdf_is_asked_where_the_lidar_sits():
    joint = '<robot name="r"><joint name="scan_joint"><origin xyz="{}" rpy="{}"/></joint></robot>'
    assert wtn.parse_urdf_lidar(joint.format('0.02 -0.01 0.17', '0 0 0.05')) == (0.02, -0.01, 0.05)
    for broken in ('', '<robot/>', joint.format('a b c', '0 0 0'), joint.format('0 0 0', '0 0 nan')):
        assert wtn.parse_urdf_lidar(broken) == (-0.032, 0.0, 0.0)


def test_the_page_gets_the_place_of_odom_in_the_map(web):
    assert json.loads(web.snapshot_json())['map_from_odom'] is None
    web._lidar = None                                            # as if the URDF were right
    web._tf_buffer.set_transform(tf('map', 'odom', 0.5, -0.2, 0.3), 'test')
    web._poll_map_tf()
    got = json.loads(web.snapshot_json())['map_from_odom']
    assert [got['x'], got['y'], got['yaw']] == pytest.approx([0.5, -0.2, 0.3], abs=1e-3)


def test_the_trail_is_kept_in_the_map_and_follows_a_new_map(web):
    web._lidar = None
    web._cb_odom(odom(10.0, 1.0, 0.0, 0.0))
    web._tf_buffer.set_transform(tf('map', 'odom', 0.0, 1.0, 0.0, 10.0), 'test')
    web._poll_map_tf()                                           # the first transform also moves what came before
    assert [(p['x'], p['y']) for p in json.loads(web.snapshot_json())['trail']] == [(1.0, 1.0)]
    web._tf_buffer.set_transform(tf('map', 'odom', 0.05, 1.0, 0.0, 11.0), 'test')
    web._poll_map_tf()                                           # a small correction leaves the driven way alone
    web._cb_odom(odom(11.0, 2.0, 0.0, 0.0))
    assert [(p['x'], p['y']) for p in json.loads(web.snapshot_json())['trail']] == [(1.0, 1.0), (2.05, 1.0)]
    web._tf_buffer.set_transform(tf('map', 'odom', 3.0, 0.0, 0.0, 12.0), 'test')
    web._poll_map_tf()                                           # Cartographer started again: another map
    trail = json.loads(web.snapshot_json())['trail']
    assert [(p['x'], p['y'], p['seq']) for p in trail] == [(4.0, 0.0, 1), (5.0, 0.0, 2)]


def test_a_map_position_that_stops_being_renewed_is_reported(web, monkeypatch):
    now = SimpleNamespace(t=100.0)
    monkeypatch.setattr(wtn, 'time', SimpleNamespace(monotonic=lambda: now.t))
    web._tf_buffer.set_transform(tf('map', 'odom', 0.5, 0.0, 0.0), 'test')
    web._poll_map_tf()
    assert json.loads(web.snapshot_json())['map_from_odom']['online'] is True
    now.t += 10.0
    web._poll_map_tf()
    assert json.loads(web.snapshot_json())['map_from_odom']['online'] is False


def test_the_status_pose_does_not_replace_fresh_odometry(web):
    from std_msgs.msg import String
    web._cb_odom(odom(10.0, 1.0, 2.0, 0.0))
    web._cb_status(String(data='STATE:NORMAL_TELEOP|FAULTS:NONE|STACK:3|POSE:9.0,9.0,0.0'))
    robot = json.loads(web.snapshot_json())['robot']
    assert (robot['x'], robot['y']) == (1.0, 2.0)


# ---- Cartographer must not run ahead with this computer's clock ----
def test_the_map_settings_only_add_the_clock_line():
    stock = '/opt/ros/humble/share/turtlebot3_cartographer/config/turtlebot3_lds_2d.lua'
    ours = open(LUA, encoding='utf-8').read()
    assert re.search(r'^\s*use_pose_extrapolator = false,', ours, re.M)
    if os.path.exists(stock):
        def lines(text):
            rows = [row.strip() for row in text.splitlines()]
            return [row for row in rows if row and not row.startswith(('--', '/*'))]
        rest = [r for r in lines(ours) if 'use_pose_extrapolator' not in r]
        assert rest == lines(open(stock, encoding='utf-8').read())


def test_every_way_of_starting_cartographer_uses_these_settings(ros, web, monkeypatch):
    started = []

    def popen(cmd, **kw):
        started.append(cmd)
        return SimpleNamespace(pid=0)
    monkeypatch.setattr(wtn.subprocess, 'Popen', popen)
    monkeypatch.setattr(web, 'get_node_names', lambda: ['host_ai_pipeline'])
    monkeypatch.setattr(web, '_http_stop', SimpleNamespace(wait=lambda s: False, set=lambda: None))
    web.set_parameters([ros.parameter.Parameter('auto_launch_cartographer', value=True)])
    web._auto_launch_companion_nodes()
    web._managed_procs.clear()
    carto = ' '.join(next(c for c in started if 'turtlebot3_cartographer' in c))
    assert 'configuration_basename:=' + os.path.basename(LUA) in carto
    folder = re.findall(r'cartographer_config_dir:=(\S+)', carto)[0]
    assert os.path.isfile(os.path.join(folder, os.path.basename(LUA)))

    path = os.path.join(PKG, '..', '..', 'scripts', 'host', 'start.py')
    source = open(path, encoding='utf-8').read()
    assert source.count('cartographer.launch.py') == 1 and source.count('CARTOGRAPHER_LAUNCH') == 3
    spec = importlib.util.spec_from_file_location('host_start_for_map', path)
    assert spec is not None and spec.loader is not None
    host = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(host)
    assert 'configuration_basename:=' + os.path.basename(LUA) in host.CARTOGRAPHER_LAUNCH


# ---- One measured camera position for every program ----
def test_the_mount_gives_the_same_floor_point_as_the_robot(ros):
    mount = load_camera_mount(MOUNT)
    raw = CameraIntrinsics(507.0, 507.0, 320.0, 240.0, 640, 480)
    robot = GroundProjector(raw, [0.0] * 5, CameraExtrinsics(0.117, 7.5, -1.53, 0.029, 0.009, -0.53),
                            GroundGuards(), 270)
    assert (mount.rotation_deg, mount.intrinsics.width, mount.intrinsics.height) == (270, 480, 640)
    for u, v in ((240.0, 420.0), (100.0, 380.0), (400.0, 550.0), (400.0, 600.0)):
        want, reason = robot.project_pixel(u, v, 480, 640)
        k = mount.intrinsics
        ray = mount.t_foot_cam[:3, :3] @ np.array([(u - k.cx) / k.fx, (v - k.cy) / k.fy, 1.0])
        lens = mount.t_foot_cam[:3, 3]
        hit = lens - ray * lens[2] / ray[2]
        if v == 600.0:
            # With the lens closer to the axle this ray enters the 20 cm exclusion zone.
            assert np.linalg.norm(hit[:2]) < 0.20
            assert want is None and reason == 'range'
            continue
        assert want is not None and hit == pytest.approx([want.x, want.y, 0.0], abs=1e-6)


def test_the_place_of_the_lidar_comes_from_its_own_file(tmp_path):
    assert load_camera_mount(MOUNT).lidar == pytest.approx(LIDAR)
    alone = tmp_path / 'mount.yaml'
    alone.write_text(open(MOUNT, encoding='utf-8').read(), encoding='utf-8')
    assert load_camera_mount(str(alone)).lidar is None, 'nobody has measured it: the URDF counts'


def test_a_mount_without_a_measured_height_is_refused(tmp_path):
    text = open(MOUNT, encoding='utf-8').read()
    broken = tmp_path / 'mount.yaml'
    broken.write_text(re.sub(r'camera_height_m: [\d.]+', 'camera_height_m: 0.0', text), encoding='utf-8')
    with pytest.raises(ValueError):
        load_camera_mount(str(broken))


@pytest.fixture
def mapper(ros, tmp_path):
    from disaster_recovery.semantic_map_node import SemanticMapNode
    node = SemanticMapNode()
    node.save_on_shutdown = False
    for manager in (node.marker_manager, node.display_manager):
        manager.min_hits, manager.min_span_sec = 1, 0.0
    node.sent = {'robot': [], 'page': []}

    def into(place):
        return SimpleNamespace(publish=lambda m: node.sent[place].append(json.loads(m.data)['objects']))
    node.pub_cached_objects, node.pub_display_objects = into('robot'), into('page')
    yield node
    node.destroy_node()


def person_box(x, y):
    """The upright box of a person 0.3 m wide and 1 m high standing at (x, y) in front of the robot."""
    m = load_camera_mount(MOUNT)
    uv = []
    for dy in (-0.15, 0.15):
        for z in (0.0, 0.35):
            p = np.linalg.inv(m.t_foot_cam) @ np.array([x, y + dy, z, 1.0])
            k = m.intrinsics
            uv.append((k.fx * p[0] / p[2] + k.cx, k.fy * p[1] / p[2] + k.cy))
    a = np.array(uv)
    return [float(a[:, 0].min()), float(a[:, 1].min()), float(a[:, 0].max()), float(a[:, 1].max())]


def seen(box, t=10.0, rotation=270):
    from std_msgs.msg import String
    return String(data=json.dumps({
        'stamp': {'sec': int(t), 'nanosec': 0}, 'image_width': 640, 'image_height': 480, 'rotation_angle': rotation,
        'detections': [{'class_id': 0, 'class_name': 'person', 'conf': 0.9, 'bbox_xyxy': box}]}))


@pytest.mark.parametrize('place', [(1.2, 0.0), (1.6, 0.35), (1.0, -0.25)])
def test_a_person_is_placed_with_the_measured_camera_but_not_sent_to_the_robot(mapper, place):
    mapper.tf_buffer.set_transform(tf('map', 'odom', 0.4, 0.0, 0.0), 'test')
    mapper.tf_buffer.set_transform(tf('odom', 'base_footprint', 1.0, 2.0, math.pi / 2), 'test')
    mapper.cb_detection_objects(seen(person_box(*place)))
    assert mapper.sent['page'], 'the person never reached the page'
    got = mapper.sent['page'][-1][0]
    assert (got['x'], got['y']) == pytest.approx((1.0 - place[1], 2.0 + place[0]), abs=0.06)
    # The return controller feeds these objects to the CBF. Not before a test on the floor.
    assert all(objects == [] for objects in mapper.sent['robot'])


def camera_tf():
    from geometry_msgs.msg import TransformStamped
    cam = TransformStamped()
    cam.header, cam.child_frame_id = tf('a', 'b', 0, 0, 0).header, 'camera_rgb_optical_frame'
    cam.header.frame_id = 'base_link'
    cam.transform.translation.x, cam.transform.translation.z = 0.04, 0.13
    cam.transform.rotation.x, cam.transform.rotation.y = -0.5, 0.5
    cam.transform.rotation.z, cam.transform.rotation.w = -0.5, 0.5
    return cam


def test_a_camera_known_to_tf_still_reaches_the_robot(mapper):
    mapper.tf_buffer.set_transform(tf('map', 'odom', 0.0, 0.0, 0.0), 'test')
    mapper.tf_buffer.set_transform(tf('odom', 'base_link', 0.0, 0.0, 0.0), 'test')
    mapper.tf_buffer.set_transform(camera_tf(), 'test')
    mapper.cb_detection_objects(seen([280.0, 200.0, 360.0, 300.0], rotation=0))
    for_page = [{k: v for k, v in o.items() if k != 'last_seen_s'} for o in mapper.sent['page'][-1]]
    assert mapper.sent['robot'][-1] and mapper.sent['robot'][-1] == for_page


def test_sightings_that_are_only_shown_never_add_up_to_an_object_for_the_robot(mapper):
    mapper.marker_manager.min_hits = 5
    mapper.display_manager.min_hits = 5
    for child in ('base_footprint', 'base_link'):
        mapper.tf_buffer.set_transform(tf('odom', child, 0.0, 0.0, 0.0), 'test')
    mapper.tf_buffer.set_transform(tf('map', 'odom', 0.0, 0.0, 0.0), 'test')
    for _ in range(4):
        mapper.cb_detection_objects(seen(person_box(1.0, 0.0)))
    mapper.tf_buffer.set_transform(camera_tf(), 'test')          # now a camera in TF appears
    straight = seen([280.0, 200.0, 360.0, 300.0], rotation=0)
    mapper.cb_detection_objects(straight)
    assert all(objects == [] for objects in mapper.sent['robot'])
    for _ in range(4):
        mapper.cb_detection_objects(straight)
    assert [o['hits'] for o in mapper.sent['robot'][-1]] == [5]


def test_the_scan_is_turned_to_the_moment_of_the_picture(mapper):
    """The robot turned 0.1 rad between the scan and the picture; the person 1.2 m straight ahead must stay there."""
    from sensor_msgs.msg import LaserScan
    mapper.tf_buffer.set_transform(tf('map', 'odom', 0.0, 0.0, 0.0), 'test')
    mapper.tf_buffer.set_transform_static(tf('base_footprint', 'base_scan', -0.032, 0.0, 0.0, z=0.182), 'test')
    for t, yaw in ((9.0, -0.1), (9.9, -0.1), (10.0, 0.0), (11.0, 0.0)):
        mapper.tf_buffer.set_transform(tf('odom', 'base_footprint', 0.0, 0.0, yaw, t), 'test')
    scan = LaserScan()
    scan.header.stamp.sec, scan.header.stamp.nanosec, scan.header.frame_id = 9, 900000000, 'base_scan'
    scan.angle_increment, scan.range_min, scan.range_max = math.radians(1.0), 0.12, 3.5
    x, y = apply_pose(back(then((0.0, 0.0, -0.1), LIDAR)), 1.2, 0.0)       # the person, for the LiDAR that was turned
    ahead = 360 + round(math.degrees(math.atan2(y, x)))
    scan.ranges = [math.hypot(x, y) if min(abs(k - ahead), abs(k + 360 - ahead)) <= 6 else 0.0 for k in range(360)]
    mapper.cb_scan(scan)
    mapper.cb_detection_objects(seen(person_box(1.2, 0.0)))
    got = mapper.sent['page'][-1][0]
    assert (got['x'], got['y']) == pytest.approx((1.2, 0.0), abs=0.03)


def test_an_old_map_transform_keeps_its_correction_while_the_robot_turns(mapper):
    """Cartographer has stopped, and TF remembers the robot for 15 s only (#142)."""
    mapper.tf_buffer.set_transform_static(tf('base_footprint', 'base_scan', -0.032, 0.0, 0.0, z=0.182), 'test')
    mapper.tf_buffer.set_transform(tf('map', 'odom', 0.0, 0.0, 0.0, 10.0), 'test')
    mapper.tf_buffer.set_transform(tf('odom', 'base_footprint', 0.0, 0.0, 0.0, 10.0), 'test')
    first = mapper._map_from_odom_now()
    assert abs(first[0, 3]) > 0.05, 'the LiDAR sits elsewhere than the URDF says'
    for t in (20.0, 30.0, 40.0):
        mapper.tf_buffer.set_transform(tf('odom', 'base_footprint', 0.0, 0.0, math.pi, t), 'test')
    assert mapper._map_from_odom_now() == pytest.approx(first)


def test_objects_are_not_sent_in_the_wrong_frame(mapper):
    """Without map->odom the old code sent map coordinates under the name odom."""
    mapper.active_target_frame = 'map'
    mapper.marker_manager.register_event('GAS_HAZARD', 3.0, 0.0, 0.0, stamp_sec=1.0)
    mapper.publish_cached_objects(source_frame='map')
    assert mapper.sent == {'robot': [], 'page': []}
    mapper.tf_buffer.set_transform(tf('map', 'odom', 1.0, 0.0, 0.0), 'test')
    mapper.publish_cached_objects(source_frame='map')
    assert mapper.sent['robot'][-1][0]['x'] == pytest.approx(2.0)


def test_only_the_page_is_told_when_an_object_was_last_seen(mapper):
    from disaster_recovery.semantic_mapper_core import SemanticObservation
    mapper.display_manager.add_observation(SemanticObservation(
        class_id=0, class_name='person', x=1.0, y=0.0, z=0.0, conf=0.7, stamp_sec=12.5))
    mapper.marker_manager.add_observation(SemanticObservation(
        class_id=56, class_name='chair', x=2.0, y=0.0, z=0.0, conf=0.7, stamp_sec=11.0))
    mapper.publish_cached_objects(source_frame=mapper.odom_frame)
    assert [(o['class_name'], o['last_seen_s']) for o in mapper.sent['page'][-1]] == [('chair', 11.0), ('person', 12.5)]
    assert [o['class_name'] for o in mapper.sent['robot'][-1]] == ['chair']
    assert 'last_seen_s' not in mapper.sent['robot'][-1][0]


def test_the_page_shows_an_object_once(web):
    from std_msgs.msg import String

    def objects(*ids):
        found = [{'marker_id': i, 'class_name': 'person', 'x': i, 'y': 0} for i in ids]
        return String(data=json.dumps({'objects': found}))
    web._cb_semantic_objects(objects(1))
    web._cb_display_objects(objects(1, 2))
    web._cb_semantic_objects(objects())                          # what the robot gets is empty, the page keeps its own
    web._cb_semantic_objects(objects(90001))
    shown = json.loads(web.snapshot_json())['semantic_objects']
    assert [o['marker_id'] for o in shown] == [1, 2, 90001]


def test_known_objects_are_carried_over_to_a_new_map(mapper):
    """Cartographer starts again after 3 m of driving: its new map begins at the robot, the objects must not move."""
    mapper.tf_buffer.set_transform(tf('map', 'odom', 0.0, 0.0, 0.0, 10.0), 'test')
    mapper.latest_odom_xy = (3.0, 0.0)
    mapper.marker_manager.register_event('GAS_HAZARD', 2.0, 0.5, 0.0, stamp_sec=1.0)
    mapper.publish_markers()
    before = mapper.sent['robot'][-1][0]
    mapper.tf_buffer.set_transform(tf('map', 'odom', 0.0, 3.0, -math.pi / 2, 11.0), 'test')
    mapper.publish_markers()
    after = mapper.sent['robot'][-1][0]
    assert (after['x'], after['y']) == pytest.approx((before['x'], before['y']), abs=1e-3)
    marker = mapper.marker_manager.perm_markers[0]
    assert (marker.x, marker.y) == pytest.approx((0.5, 1.0), abs=1e-3)


def test_a_gas_alarm_before_the_first_tf_is_not_taken_for_a_place_in_the_map(mapper):
    """Only /odom has told where the robot is: that is a place in odom. Later the map must not move it."""
    from std_msgs.msg import String
    mapper.latest_odom_xy = (1.0, 0.0)
    mapper.cb_audio_alert(String(data='help'))
    assert (mapper.sent['robot'][-1][0]['x'], mapper.sent['robot'][-1][0]['y']) == (1.0, 0.0)
    mapper.tf_buffer.set_transform(tf('map', 'odom', 0.0, 3.0, 0.0), 'test')
    mapper.tf_buffer.set_transform(tf('odom', 'base_link', 1.0, 0.0, 0.0), 'test')
    mapper._lookup_robot_position()
    mapper.publish_markers()
    marker = mapper.marker_manager.perm_markers[0]
    assert (marker.x, marker.y) == pytest.approx((1.0, 3.0))
    assert mapper.sent['robot'][-1][0]['y'] == pytest.approx(0.0)


def test_a_call_for_help_reaches_the_robot_at_the_place_where_it_was_heard(mapper):
    """Into the map with one transform and back with another, it came back 5.7 cm away (#134)."""
    from std_msgs.msg import String
    for m in (tf('map', 'odom', 1.7, -3.5, 1.2), tf('odom', 'base_footprint', 3.0, 1.0, -2.9),
              tf('base_footprint', 'base_link', 0.0, 0.0, 0.0, z=0.01), tf('base_link', 'base_scan', -0.032, 0.0, 0.0)):
        mapper.tf_buffer.set_transform(m, 'test')
    mapper.cb_audio_alert(String(data='help'))
    heard = mapper.sent['robot'][-1][0]
    assert (heard['x'], heard['y']) == pytest.approx((3.0, 1.0), abs=2e-3)


def test_objects_seen_before_the_first_map_are_carried_into_it(mapper):
    mapper.tf_buffer.set_transform(tf('odom', 'base_link', 1.0, 0.0, 0.0), 'test')
    mapper._lookup_robot_position()                              # no map yet: positions are kept in odom
    assert mapper.active_target_frame == 'odom'
    mapper.marker_manager.register_event('GAS_HAZARD', 1.0, 0.0, 0.0, stamp_sec=1.0)
    mapper.tf_buffer.set_transform(tf('map', 'odom', 0.0, 0.3, 0.0), 'test')
    mapper._lookup_robot_position()
    marker = mapper.marker_manager.perm_markers[0]
    assert (mapper.active_target_frame, marker.x, marker.y) == ('map', pytest.approx(1.0), pytest.approx(0.3))
