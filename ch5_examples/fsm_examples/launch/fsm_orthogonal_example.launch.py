"""
Launch file for fsm_orthogonal_example with configurable remappings
Includes a battery simulator with a configurable drain time
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Launch arguments
    cmd_vel_topic_arg = DeclareLaunchArgument(
        'cmd_vel_topic',
        default_value='/cmd_vel',
        description='Topic to publish velocity commands'
    )
    
    scan_topic_arg = DeclareLaunchArgument(
        'scan_topic',
        default_value='/scan_raw',
        description='Topic to receive laser data'
    )
    
    battery_topic_arg = DeclareLaunchArgument(
        'battery_topic',
        default_value='/battery_state',
        description='Topic to receive the battery state'
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    drain_time_arg = DeclareLaunchArgument(
        'drain_time',
        default_value='60.0',
        description='Time in seconds to drain the battery from 100% to 0%'
    )
    
    # Configuration
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    scan_topic = LaunchConfiguration('scan_topic')
    battery_topic = LaunchConfiguration('battery_topic')
    use_sim_time = LaunchConfiguration('use_sim_time')
    drain_time = LaunchConfiguration('drain_time')
    
    # Battery simulator
    battery_simulator_node = Node(
        package='fsm_examples',
        executable='battery_simulator',
        name='battery_simulator',
        output='screen',
        remappings=[
            ('/battery_state', battery_topic),
        ],
        parameters=[{
            'use_sim_time': use_sim_time,
            'drain_time': drain_time,
        }]
    )
    
    # Orthogonal example node with remappings
    orthogonal_fsm_node = Node(
        package='fsm_examples',
        executable='fsm_orthogonal_example',
        name='orthogonal_robot',
        output='screen',
        remappings=[
            ('/cmd_vel', cmd_vel_topic),
            ('/scan', scan_topic),
            ('/battery_state', battery_topic),
        ],
        parameters=[{
            'use_sim_time': use_sim_time,
        }]
    )
    
    return LaunchDescription([
        cmd_vel_topic_arg,
        scan_topic_arg,
        battery_topic_arg,
        use_sim_time_arg,
        drain_time_arg,
        battery_simulator_node,
        orthogonal_fsm_node,
    ])
