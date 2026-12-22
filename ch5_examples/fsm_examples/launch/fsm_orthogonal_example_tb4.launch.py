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

"""fsm_orthogonal_example.launch.py for the TurtleBot 4 (Jazzy).

The TurtleBot 4 takes geometry_msgs/Twist on /cmd_vel_unstamped (/cmd_vel is TwistStamped)
and publishes its laser on /scan.
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    example = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('fsm_examples'), 'launch', 'fsm_orthogonal_example.launch.py'])),
        launch_arguments={
            'cmd_vel_topic': '/cmd_vel_unstamped',
            'scan_topic': '/scan',
            # The TurtleBot 4 publishes its own /battery_state: the simulated one goes apart
            'battery_topic': '/battery_state_sim',
        }.items()
    )

    return LaunchDescription([example])
