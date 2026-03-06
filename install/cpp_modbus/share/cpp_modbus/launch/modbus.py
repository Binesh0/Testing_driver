import launch
import os
import launch_ros.actions

from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
    ld = LaunchDescription()
    node=Node(
        package = 'cpp_modbus',
        output='screen',
        executable = 'cpp_modbus',
        parameters =  [{"baudrate":115200},
                       {"pubrate":20},
                       {"port":"/dev/ttyUSB0"}
                       ]
    )
    ld.add_action(node)
    return ld
