"""Whole pipeline with one command: detection simulator + tracker (+ RViz2).

    ros2 launch tracker_ros tracking.launch.py scene:=scene-0103 seed:=1 \
        sigma_xy:=0.3 p_miss:=0.1 loop:=true

The dataset path comes from NUSC_ROOT (read by the simulator). Use
rviz:=false without a display (e.g. headless runs).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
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
# Tracker parameters; defaults = TrackManagerParams.
TRACKER_FLOAT_ARGS = {'max_distance': '2.0', 'max_age': '1.5'}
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
        DeclareLaunchArgument('seed', default_value='0', description='simulator seed (>= 0)'),
        DeclareLaunchArgument('loop', default_value='false',
                              description='restart the scene after the last keyframe'),
        DeclareLaunchArgument('rviz', default_value='true', description='start RViz2'),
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

    return LaunchDescription(args + [simulator, tracker, rviz])
