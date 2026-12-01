"""Whole pipeline with one command: detection simulator + tracker (+ RViz2).

    ros2 launch tracker_ros tracking.launch.py scene:=scene-0103 seed:=1 \
        sigma_xy:=0.3 p_miss:=0.1 loop:=true

The dataset path comes from NUSC_ROOT (read by the simulator). Use
rviz:=false without a display (e.g. headless runs). Tracks file for the
nuScenes export (one run per scene, then nusc_tools export_results):

    ros2 launch tracker_ros tracking.launch.py scene:=scene-0103 rviz:=false \
        output_path:=results/scene-0103.jsonl exit_at_end:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Simulator noise (nusc_tools.noise.NoiseConfig fields); defaults = no noise,
# the same as the node's.
NOISE_ARGS = {
    'sigma_xy': '0.0',
    'sigma_yaw': '0.0',
    'p_flip': '0.0',
    'p_miss': '0.0',
    'fp_rate': '0.0',
}
# Tracker parameters; defaults = TrackManagerParams (keep them in sync).
TRACKER_FLOAT_ARGS = {'max_distance': '5.0', 'max_age': '5.0'}
TRACKER_INT_ARGS = {'min_hits': '2'}


def typed(name, value_type):
    """Launch argument as a typed ROS parameter.

    Launch arguments are strings, and ROS guesses the type from the text:
    sigma_xy:=1 would become an int, which a node that declared a double
    rejects at startup. value_type forces the declared type.
    """
    return ParameterValue(LaunchConfiguration(name), value_type=value_type)


def generate_launch_description():
    args = [
        DeclareLaunchArgument('scene', default_value='scene-0103',
                              description='nuScenes scene name'),
        DeclareLaunchArgument('version', default_value='v1.0-mini',
                              description='nuScenes version (dataset in NUSC_ROOT)'),
        DeclareLaunchArgument('seed', default_value='0', description='simulator seed (>= 0)'),
        DeclareLaunchArgument('loop', default_value='false',
                              description='restart the scene after the last keyframe'),
        DeclareLaunchArgument('rviz', default_value='true', description='start RViz2'),
        DeclareLaunchArgument('output_path', default_value='',
                              description='tracks file for export_results (empty = none); '
                                          'use with loop:=false'),
        DeclareLaunchArgument('exit_at_end', default_value='false',
                              description='shut everything down when the simulator has '
                                          'published the last keyframe (loop:=false)'),
    ]
    for name, default in {**NOISE_ARGS, **TRACKER_FLOAT_ARGS, **TRACKER_INT_ARGS}.items():
        args.append(DeclareLaunchArgument(name, default_value=default))

    simulator = Node(
        package='nusc_tools',
        executable='gt_publisher',
        name='gt_publisher',
        output='screen',
        parameters=[{
            'scene': LaunchConfiguration('scene'),
            'version': LaunchConfiguration('version'),
            'seed': typed('seed', int),
            'loop': typed('loop', bool),
            **{name: typed(name, float) for name in NOISE_ARGS},
        }],
    )

    tracker = Node(
        package='tracker_ros',
        executable='tracker_node',
        name='tracker_node',
        output='screen',
        parameters=[{
            'output_path': typed('output_path', str),
            **{name: typed(name, float) for name in TRACKER_FLOAT_ARGS},
            **{name: typed(name, int) for name in TRACKER_INT_ARGS},
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', PathJoinSubstitution(
            [FindPackageShare('tracker_ros'), 'rviz', 'tracking.rviz'])],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # With loop:=false the simulator exits one tick after the last keyframe,
    # so the tracker has already processed it when everything shuts down.
    exit_at_end = RegisterEventHandler(
        OnProcessExit(target_action=simulator, on_exit=[EmitEvent(event=Shutdown())]),
        condition=IfCondition(LaunchConfiguration('exit_at_end')),
    )

    return LaunchDescription(args + [simulator, tracker, rviz, exit_at_end])
