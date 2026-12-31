from setuptools import Extension, find_packages, setup
from setuptools.command.build_ext import build_ext
import os
from glob import glob

package_name = 'disaster_recovery'

# colcon develop runs the setup.py link in build/, without linking the sibling native/
# directory. Keep the source-distribution paths relative for ordinary builds.
native_dir = 'native'
if os.path.islink(__file__):
    native_dir = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'native')


class OptionalBuildExt(build_ext):
    """Humble setuptools 59 copies missing optional modules during --symlink-install."""

    def run(self):
        # An incremental build must not silently keep an earlier binary when relinking fails.
        for ext in self.extensions:
            if ext.name in (package_name + '._yolo_input', package_name + '._tb3_http'):
                filename = self.get_ext_filename(self.get_ext_fullname(ext.name))
                if (os.path.isfile(os.path.join(self.build_lib, filename))
                        or os.path.isfile(self.get_ext_fullpath(ext.name))):
                    ext.optional = False
        super().run()

    def copy_extensions_to_source(self):
        original = self.extensions
        try:
            self.extensions = [
                ext for ext in original
                if not ext.optional or os.path.isfile(os.path.join(
                    self.build_lib, self.get_ext_filename(self.get_ext_fullname(ext.name))))
            ]
            super().copy_extensions_to_source()
        finally:
            self.extensions = original


setup(
    cmdclass={'build_ext': OptionalBuildExt},
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.lua') + glob('config/*.rviz') + glob('config/*.sdf')
            + glob('config/*.onnx') + glob('config/*.pth'),
        ),
        (os.path.join('share', package_name, 'models', 'turtlebot3_burger'), glob('models/turtlebot3_burger/*')),
        (os.path.join('share', package_name, 'web'), glob('web/*.html') + glob('web/*.css') + glob('web/*.js')),
    ],
    # Same results as the Python versions, which the node uses when there was no compiler (recovery_math.py)
    ext_modules=[Extension(
        package_name + '.' + name, [package_name + '/' + source],
        extra_compile_args=['-O2', '-ffp-contract=off'], libraries=['m'], optional=True,
    ) for name, source in (('_fast_paths', 'fast_paths.c'), ('_safe_intervals', 'safe_intervals.c'),
                           ('_route_kernels', 'route_kernels.c'))] + [
        Extension(package_name + '._yolo_input', [package_name + '/yolo_input.cpp'],
                  language='c++', extra_compile_args=['-O3', '-std=c++17', '-fno-fast-math'], optional=True),
        Extension(package_name + '._tb3_http', [os.path.join(native_dir, 'tb3_http.cpp')],
                  depends=[os.path.join(native_dir, 'picture_wire.hpp')],
                  language='c++', libraries=['crypto'], optional=True,
                  extra_compile_args=['-std=c++17', '-O2', '-fvisibility=hidden', '-DBOOST_ERROR_CODE_HEADER_ONLY',
                                      '-pthread'], extra_link_args=['-pthread']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jong Woo Ro',
    maintainer_email='rjw13@knu.ac.kr',
    description='Autonomous Disaster Recovery and Waypoint Backtracking System for TurtleBot3 Burger',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'recovery_controller = disaster_recovery.recovery_controller:main',
            'aruco_docking = disaster_recovery.aruco_docking:main',
            'cmd_vel_watchdog = disaster_recovery.cmd_vel_watchdog:main',
            'dds_history = disaster_recovery.dds_history:main',
            'host_ai_pipeline = disaster_recovery.host_ai_pipeline:main',
            'semantic_map_node = disaster_recovery.semantic_map_node:main',
            'gas_sensor_node = disaster_recovery.gas_sensor_node:main',
            'audio_capture_node = disaster_recovery.audio_capture_node:main',
            'blackbox_recorder = disaster_recovery.blackbox_recorder:main',
            'stream_gate_node = disaster_recovery.stream_gate_node:main',
            'low_box_node = disaster_recovery.low_box_node:main',
            'onboard_yolo_ncnn_node = disaster_recovery.onboard_yolo_ncnn_node:main',
            'web_telemetry_node = disaster_recovery.web_telemetry_node:main',
        ],
    },
)
