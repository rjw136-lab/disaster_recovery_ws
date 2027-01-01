"""Verify the private numerical stack and ROS child processes without driving hardware."""

import json
from importlib.metadata import version
import os
from pathlib import Path
import shutil
import site
import subprocess
import sys
import tempfile
import warnings


def require(ok, detail):
    if not ok:
        raise RuntimeError(detail)


def probe():
    warnings.simplefilter('error')
    import cv2
    from cv_bridge import CvBridge
    from geometry_msgs.msg import Twist
    import numpy as np
    import rclpy
    from rclpy.serialization import deserialize_message, serialize_message
    import scipy
    from scipy import linalg, optimize
    from sensor_msgs.msg import Image

    env = Path(os.environ['VIRTUAL_ENV']).resolve()
    require(sys.version_info[:2] == (3, 10) and os.path.samefile(sys.executable, '/usr/bin/python3'),
            (sys.version, sys.executable))
    require(not site.ENABLE_USER_SITE, 'user site enabled')
    info = {'python': sys.executable, 'prefix': sys.prefix, 'rclpy': rclpy.__file__,
            'version': sys.version.split()[0], 'user_site': site.ENABLE_USER_SITE}
    for mod, name, expected in ((np, 'numpy', '1.26.4'), (scipy, 'scipy', '1.15.3'),
                                (cv2, 'opencv-python', '4.9.0.80')):
        path = Path(mod.__file__).resolve()
        require(path.is_relative_to(env) and version(name) == expected, (name, path, version(name)))
        require(mod.__version__ == (expected if mod != cv2 else '4.9.0'), mod.__version__)
        info[name] = [version(name), str(path)]

    a = np.array([[4., 1.], [1., 3.]])
    b = np.array([1., 2.])
    for lib in (np.linalg, linalg):
        np.testing.assert_allclose(a @ lib.solve(a, b), b, atol=1e-12, rtol=0)
        u, s, vt = lib.svd(a)
        np.testing.assert_allclose((u * s) @ vt, a, atol=1e-12, rtol=0)
    sol = optimize.minimize(
        lambda z: (z[0] - 1)**2 + 2 * z[1]**2, [0., 0.], method='SLSQP',
        constraints=[{'type': 'ineq', 'fun': lambda z: z[1] - z[0]},
                     {'type': 'ineq', 'fun': lambda z: z[1]}], options={'ftol': 1e-12})
    require(sol.success and np.max(abs(sol.x - 1 / 3)) < 1e-7, sol)
    x, y = sol.x
    require(abs(sol.fun - 2 / 3) <= 1e-10 and max(x - y, -y) <= 1e-9, sol)
    require(max(abs(2 * (x - 1) + 4 / 3), abs(4 * y - 4 / 3), abs(4 * (x - y) / 3)) <= 1e-6, sol)

    pixels = np.arange(72, dtype=np.uint8).reshape(4, 6, 3)
    bridge = CvBridge()
    msg = bridge.cv2_to_imgmsg(pixels, encoding='bgr8')
    image = deserialize_message(serialize_message(msg), Image)
    rgb = bridge.imgmsg_to_cv2(image, desired_encoding='rgb8')
    np.testing.assert_array_equal(rgb, cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB))
    twist = Twist()
    twist.linear.x = 0.125
    require(deserialize_message(serialize_message(twist), Twist) == twist, 'Twist CDR')
    print('TB3_PROBE ' + json.dumps(info, sort_keys=True), flush=True)


def ros_children(tmp):
    # Only this temporary, inert package is executed. No rclpy.init, topics or robot nodes.
    package = 'tb3_numeric_probe'
    share = tmp / 'share'
    marker = share / 'ament_index/resource_index/packages' / package
    marker.parent.mkdir(parents=True)
    marker.touch()
    cli = Path(shutil.which('ros2'))
    nodes = Path(__file__).resolve().parents[2] / 'install/disaster_recovery/lib/disaster_recovery'
    entries = [cli] + sorted(p for p in nodes.glob('*') if p.is_file() and os.access(p, os.X_OK))
    if len(entries) == 1:
        print('No installed project entries. Only the ROS CLI and inert children can be checked.', flush=True)
    else:
        require(nodes / 'recovery_controller' in entries, 'incomplete project install')
    for entry in entries:
        with entry.open('rb') as stream:
            header = stream.readline(128)
        print(entry, header.strip(), flush=True)
        require(header == b'#!/usr/bin/python3\n', f'Check interpreter manually for {entry}')
    child = tmp / 'lib' / package / 'probe'
    child.parent.mkdir(parents=True)
    child.write_bytes(header + Path(__file__).read_bytes())
    child.chmod(0o700)
    launch = share / package / 'probe.launch.py'
    launch.parent.mkdir(parents=True)
    launch.write_text(
        'from launch import LaunchDescription\nfrom launch_ros.actions import Node\n'
        'def generate_launch_description():\n'
        f'    return LaunchDescription([Node(package="{package}", executable="probe", output="screen")])\n')
    env = dict(os.environ, AMENT_PREFIX_PATH=f"{tmp}:{os.environ['AMENT_PREFIX_PATH']}",
               ROS_LOG_DIR=str(tmp / 'logs'), ROS_LOCALHOST_ONLY='1')
    for mode, target in [('run', child.name), ('launch', launch.name)]:
        proc = subprocess.run([str(cli), mode, package, target], env=env, text=True,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=45)
        print(proc.stdout, end='')
        lines = [line.split('TB3_PROBE ', 1)[1] for line in proc.stdout.splitlines() if 'TB3_PROBE ' in line]
        require(proc.returncode == 0 and len(lines) == 1, (mode, proc.returncode))
        require(json.loads(lines[0])['python'] == '/usr/bin/python3', lines)


if __name__ == '__main__':
    probe()
    if Path(__file__).name != 'probe':
        require(Path(sys.prefix).resolve() == Path(os.environ['VIRTUAL_ENV']).resolve(), sys.prefix)
        with tempfile.TemporaryDirectory() as folder:
            ros_children(Path(folder))
