"""Exercise status snapshots and the existing SSE event queue without starting ROS or the HTTP server."""

import importlib.util
import sys
import threading
from types import SimpleNamespace as N


def test_route_events_survive_an_unchanged_state_and_expire(monkeypatch):
    # The package's ROS dependencies are not needed by the parser or this callback.
    for name in ('rclpy', 'rclpy.node', 'rclpy.qos', 'rclpy.duration', 'rclpy.time', 'tf2_ros',
                 'ament_index_python.packages', 'geometry_msgs.msg',
                 'nav_msgs.msg', 'sensor_msgs.msg', 'std_msgs.msg'):
        monkeypatch.setitem(sys.modules, name, N(
            Node=object, QoSProfile=N, ReliabilityPolicy=N, HistoryPolicy=N, DurabilityPolicy=N,
            get_package_share_directory=None, Twist=N, OccupancyGrid=N, Odometry=N, Image=N, LaserScan=N,
            CompressedImage=N, Time=N, Duration=N, Bool=N, Float32=N, Header=N, String=N))
    spec = importlib.util.find_spec('disaster_recovery.web_telemetry_node')
    assert spec is not None and spec.loader is not None
    web = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(web)
    node = web.WebTelemetryNode.__new__(web.WebTelemetryNode)
    node._last_rx, node._lock = {}, threading.Lock()
    node._state, node._event_seq, node._event_queue = {'state': 'BACKTRACKING_HYBRID'}, 0, []
    msg = 'STATE:BACKTRACKING_HYBRID|FAULTS:HEARTBEAT_TIMEOUT'
    for k, code in enumerate(['LOST_SEARCH', 'LOST_HOLD', 'HOME_UNCONFIRMED'], 1):
        for _ in range(2):
            node._cb_status(N(data=f'{msg}|ROUTE:{code}'))
        assert node._state['route_hold'] == code and node._state['fault'] == 'HEARTBEAT_TIMEOUT'
        assert node.current_event_seq() == k
        assert code in node.pending_events_after(k - 1)[0][1]['msg']
    node._cb_status(N(data=msg))
    assert node._state['route_hold'] == '' and node.current_event_seq() == 4
