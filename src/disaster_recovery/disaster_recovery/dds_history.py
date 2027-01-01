"""Bounded, read-only sensor recording for MATLAB. Never replay into the live topics."""
from base64 import b64encode
import json
from typing import Callable, List
import uuid

SOURCES = ('/odom', '/scan', '/imu')
DATA_TOPIC = '/_matlab_dds/v1/pages'
STATUS_TOPIC = '/_matlab_dds/v1/status'
PAGES = 256
ROWS = 32
RAW_LIMIT = 40960
FLUSH_SECONDS = 0.5


class Journal:
    """A single ROS executor calls add and flush. The DDS writer retains the sealed pages."""

    def __init__(self, send: Callable[[str], None]):
        self._session = uuid.uuid4().hex
        self._send = send
        self._rows: List[str] = []
        self._size = self._through = self._errors = 0

    def status(self):
        return dict(v=1, session=self._session, through=self._through, errors=self._errors)

    def add(self, topic: str, raw: bytes) -> None:
        if topic not in SOURCES:
            raise ValueError(topic)
        if self._size + len(raw) > RAW_LIMIT:
            self.flush()
        if not raw or len(raw) > RAW_LIMIT:
            self.flush()
            self._through += 1
            self._errors += 1
            return
        self._rows.append(topic + ':' + b64encode(raw).decode('ascii'))
        self._size += len(raw)
        if len(self._rows) == ROWS:
            self.flush()

    def flush(self) -> None:
        if self._rows:
            page = dict(v=1, session=self._session, first=self._through + 1, rows=self._rows)
            self._send(json.dumps(page, separators=(',', ':')))
            self._through += len(self._rows)
            self._rows.clear()
            self._size = 0


def create_recorder(node):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    for name in (*SOURCES, DATA_TOPIC, STATUS_TOPIC):
        if node.resolve_topic_name(name) != name:
            raise ValueError('Unexpected recorder remap for ' + name)

    def writer(topic, depth):
        return node.create_publisher(String, topic, QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST, depth=depth))

    pages = writer(DATA_TOPIC, PAGES)
    status = writer(STATUS_TOPIC, 1)
    journal = Journal(lambda text: pages.publish(String(data=text)))
    inputs = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE)

    def take(topic):
        def receive(raw):
            journal.add(topic, raw)
        return receive

    for topic, kind in zip(SOURCES, (Odometry, LaserScan, Imu)):
        node.create_subscription(kind, topic, take(topic), inputs, raw=True)

    def checkpoint():
        journal.flush()
        status.publish(String(data=json.dumps(journal.status(), separators=(',', ':'))))

    node.create_timer(FLUSH_SECONDS, checkpoint)
    return journal


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=args)
    node = rclpy.create_node('dds_history')
    try:
        journal = create_recorder(node)
        node.get_logger().info('DDS sensor history session ' + journal.status()['session'])
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
