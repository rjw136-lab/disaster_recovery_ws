#!/usr/bin/env python3
"""
Launch file for physical TurtleBot3 Burger onboard nodes (Raspberry Pi 4).
Defaults to Phase 4 Track B (real_tb3_policy_student_phase4.onnx + 2-Circle Soft CBF-QP
+ CV+Harmonic IMM, cbf_v_min=-0.08). Pass enable_phase4:=false to
fall back to the conservative Phase 2-B 1-Ch Track B profile.
"""

import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# The cores of the Pi share one cache and the memory. While YOLO infers, control ticks in which the robot looks for its
# place took up to 197 ms. So the controller goes first on the core of YOLO's first thread (#158). On cores of their own
# both compute at once, and nothing is gained.
_PI_CORES = hasattr(os, 'sched_getaffinity') and os.sched_getaffinity(0) == {0, 1, 2, 3}


def _build_low_box_node(context, *_args, **_kwargs):
    model = LaunchConfiguration('low_box_model').perform(context).strip()
    if not model:
        return []
    return [Node(
        package='disaster_recovery', executable='low_box_node', name='low_box_node',
        prefix='env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 taskset -c 1 nice -n 9' if _PI_CORES else None,
        parameters=[{'model_path': model,
                     'camera_params': LaunchConfiguration('onboard_yolo_params_file')}],
        output='screen', emulate_tty=True,
    )]


def _build_onboard_yolo_node(context, *_args, **_kwargs):
    params_file = LaunchConfiguration('onboard_yolo_params_file').perform(context)
    model_dir = LaunchConfiguration('onboard_yolo_model_dir').perform(context).strip()
    dual = _PI_CORES and bool(LaunchConfiguration('low_box_model').perform(context).strip())
    native = dual or IfCondition(LaunchConfiguration('onboard_yolo_native')).evaluate(context)
    env = {'TB3_YOLO_NATIVE': '1' if native else '0'}
    if native:
        env['OMP_WAIT_POLICY'] = 'PASSIVE'
    node_params = [params_file]
    if model_dir:
        node_params.append({'model_dir': model_dir})
    if dual:
        # The camera and recovery executor must not queue behind the general detector.
        node_params.append({'deadline_dispatch': True})
    return [
        Node(
            package='disaster_recovery',
            executable='onboard_yolo_ncnn_node',
            name='onboard_yolo_ncnn_node',
            prefix=f"env GOMP_CPU_AFFINITY='2 3' nice -n {17 if dual else 9}" if _PI_CORES else None,
            additional_env=env,
            output='screen',
            parameters=node_params,
            emulate_tty=True,
            condition=IfCondition(LaunchConfiguration('enable_onboard_yolo')),
        )
    ]


def _build_stream_gate(context, *_args, **_kwargs):
    pinned = _PI_CORES and bool(LaunchConfiguration('low_box_model').perform(context).strip())
    return [Node(
        package='disaster_recovery', executable='stream_gate_node', name='stream_gate_node',
        prefix='taskset -c 0' if pinned else None, output='screen',
        parameters=[LaunchConfiguration('params_file'), {'camera_forward_hz': ParameterValue(
            LaunchConfiguration('camera_forward_hz'), value_type=float)}],
        emulate_tty=True,
    )]


def _build_aruco_docking_node(context, *_args, **_kwargs):
    """Only with use_aruco_docking on: the node takes a quarter of a Pi 4 core for the camera images alone (#118)."""
    params_file = LaunchConfiguration('params_file').perform(context)
    with open(params_file, encoding='utf-8') as f:
        controller = yaml.safe_load(f)['recovery_controller']['ros__parameters']
    if not controller['use_aruco_docking']:
        return []
    return [
        Node(
            package='disaster_recovery',
            executable='aruco_docking',
            name='aruco_docking',
            output='screen',
            parameters=[params_file],
            emulate_tty=True,
        )
    ]


def generate_launch_description():
    pkg_dir = get_package_share_directory('disaster_recovery')
    default_param_file = os.path.join(pkg_dir, 'config', 'recovery_params_real.yaml')
    default_onboard_yolo_param_file = os.path.join(pkg_dir, 'config', 'onboard_yolo_params.yaml')
    default_blackbox_dir = os.path.join(os.path.expanduser('~'), 'blackbox_logs')

    param_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_param_file,
        description='Full path to physical-robot ROS2 parameters YAML file.',
    )
    history_arg = DeclareLaunchArgument(
        'enable_dds_history',
        default_value='true',
        description='Keep bounded DDS sensor history for reconnecting research observers.',
    )
    enable_phase4_arg = DeclareLaunchArgument(
        'enable_phase4',
        default_value='true',
        description='Enable Phase 4 Track B (4-Ch ONNX + CBF-QP + CV+Harmonic IMM).',
    )
    enable_onboard_yolo_arg = DeclareLaunchArgument(
        'enable_onboard_yolo',
        default_value='false',
        description='Enable RPi 4 onboard YOLO26n NCNN failover detector (#56/#59).',
    )
    native_yolo_arg = DeclareLaunchArgument(
        'onboard_yolo_native', default_value='false',
        description='Use optional C++ YOLO input conversion and passive OpenMP waits for this detector only.',
    )
    onboard_yolo_params_arg = DeclareLaunchArgument(
        'onboard_yolo_params_file',
        default_value=default_onboard_yolo_param_file,
        description='Full path to onboard_yolo_ncnn_node ROS2 parameters YAML file.',
    )
    onboard_yolo_model_dir_arg = DeclareLaunchArgument(
        'onboard_yolo_model_dir',
        default_value='',
        description='Optional NCNN model directory (with export_manifest.json) overriding YAML model_dir.',
    )
    param_file = LaunchConfiguration('params_file')
    enable_phase4 = ParameterValue(LaunchConfiguration('enable_phase4'), value_type=bool)

    recovery_controller_node = Node(
        package='disaster_recovery',
        executable='recovery_controller',
        name='recovery_controller',
        prefix=IfElseSubstitution(
            LaunchConfiguration('enable_onboard_yolo'), 'env OPENBLAS_NUM_THREADS=1 taskset -c 2'
        ) if _PI_CORES else None,
        output='screen',
        parameters=[
            param_file,
            {
                'physical_robot': True,
                'use_semantic_rl_policy': enable_phase4,
                'enable_dynamic_tracker': enable_phase4,
                'enable_cbf_safety_shield': enable_phase4,
            },
        ],
        emulate_tty=True,
    )

    # A process of its own, started again if it dies: stops the wheels when their commander was killed or hangs
    cmd_vel_watchdog_node = Node(
        package='disaster_recovery',
        executable='cmd_vel_watchdog',
        name='cmd_vel_watchdog',
        output='screen',
        parameters=[param_file],
        respawn=True,
        respawn_delay=1.0,
        emulate_tty=True,
    )

    history_node = Node(
        package='disaster_recovery',
        executable='dds_history',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_dds_history')),
    )

    gas_sensor_node = Node(
        package='disaster_recovery',
        executable='gas_sensor_node',
        name='gas_sensor_node',
        output='screen',
        parameters=[param_file],
        emulate_tty=True,
    )

    blackbox_node = Node(
        package='disaster_recovery',
        executable='blackbox_recorder',
        name='blackbox_recorder',
        output='screen',
        parameters=[{'log_base_dir': default_blackbox_dir}],
        emulate_tty=True,
    )

    audio_node = Node(
        package='disaster_recovery',
        executable='audio_capture_node',
        name='audio_capture_node',
        output='screen',
        parameters=[param_file],
        emulate_tty=True,
    )

    return LaunchDescription([
        param_file_arg,
        DeclareLaunchArgument('low_box_model', default_value='',
                              description='Optional private ONNX model for local low-box avoidance.'),
        DeclareLaunchArgument('camera_forward_hz', default_value='0.0',
                              description='Cap outbound video only. Zero forwards every eligible frame.'),
        enable_phase4_arg,
        history_arg,
        enable_onboard_yolo_arg,
        native_yolo_arg,
        onboard_yolo_params_arg,
        onboard_yolo_model_dir_arg,
        recovery_controller_node,
        OpaqueFunction(function=_build_aruco_docking_node),
        cmd_vel_watchdog_node,
        history_node,
        gas_sensor_node,
        blackbox_node,
        audio_node,
        OpaqueFunction(function=_build_stream_gate),
        OpaqueFunction(function=_build_onboard_yolo_node),
        OpaqueFunction(function=_build_low_box_node),
    ])
