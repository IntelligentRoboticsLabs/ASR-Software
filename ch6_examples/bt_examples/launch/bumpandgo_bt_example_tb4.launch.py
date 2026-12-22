# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""bumpandgo_bt_example.launch.py for the TurtleBot 4 (Jazzy).

The TurtleBot 4 takes geometry_msgs/Twist on /cmd_vel_unstamped (/cmd_vel is TwistStamped),
publishes its laser on /scan and its own /battery_state, so the simulated battery goes apart.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use simulation time')
    charger_x_arg = DeclareLaunchArgument(
        'charger_x', default_value='0.0', description='Charger X coordinate')
    charger_y_arg = DeclareLaunchArgument(
        'charger_y', default_value='0.0', description='Charger Y coordinate')

    bumpandgo_node = Node(
        package='bt_examples',
        executable='bumpandgo_bt_example',
        name='bumpandgo_bt',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'charger_x': LaunchConfiguration('charger_x'),
            'charger_y': LaunchConfiguration('charger_y'),
        }],
        remappings=[
            ('/cmd_vel', '/cmd_vel_unstamped'),
            ('/battery_state', '/battery_state_sim'),
        ]
    )

    battery_sim_node = Node(
        package='bt_examples',
        executable='battery_simulator',
        name='battery_simulator',
        output='screen',
        parameters=[{'drain_time': 120.0}],
        remappings=[
            ('/battery_state', '/battery_state_sim'),
        ]
    )

    return LaunchDescription([
        use_sim_time_arg,
        charger_x_arg,
        charger_y_arg,
        battery_sim_node,
        bumpandgo_node
    ])
