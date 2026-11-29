"""Everything the companion computer runs, started with one command.

    ros2 launch drone_offboard companion.launch.py                  # agent only
    ros2 launch drone_offboard companion.launch.py mission:=true    # agent + circle mission

The XRCE-DDS agent is restarted if it dies (respawn), the way systemd would
restart a service. The mission starts 10 s after the agent so PX4 has time to
connect and publish its topics.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value='false',
                              description='also fly the circle mission'),
        DeclareLaunchArgument('agent_port', default_value='8888'),

        ExecuteProcess(cmd=['MicroXRCEAgent', 'udp4', '-p', LaunchConfiguration('agent_port')],
                       name='xrce_agent', output='screen', respawn=True, respawn_delay=2.0),

        TimerAction(period=10.0, actions=[
            Node(package='drone_offboard', executable='circle_offboard', name='circle_offboard',
                 output='screen', condition=IfCondition(LaunchConfiguration('mission')),
                 # ~60 s of circling: long enough to pull the plug mid-flight
                 parameters=[{'altitude': 5.0, 'radius': 5.0, 'speed': 1.5, 'laps': 3.0}]),
        ]),
    ])
