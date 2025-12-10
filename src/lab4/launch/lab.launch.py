#!/usr/bin/env python3

"""
This program is free software: you can redistribute it and/or modify it 
under the terms of the GNU General Public License as published by the Free Software Foundation, 
either version 3 of the License, or (at your option) any later version.

This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; 
without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. 
See the GNU General Public License for more details.

You should have received a copy of the GNU General Public License along with this program. 
If not, see <https://www.gnu.org/licenses/>.

created by Thanacha Choopojcharoen at CoXsys Robotics (2022)
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import os
import xacro    
    
def generate_launch_description():
    
    pkg = get_package_share_directory('lab4')
    rviz_path = os.path.join(pkg,'config','display_mod.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=['-d', rviz_path],
        output='screen')
    
    path_description = os.path.join(pkg,'robot','visual','my-robot.xacro')
    robot_desc_xml = xacro.process_file(path_description).toxml()
    
    parameters = [{'robot_description':robot_desc_xml}]
    robot_state_publisher = Node(package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=parameters
    )

    random_pose = Node(
        package='lab4',
        executable='random_pose.py'
    )
    
    auto_node = Node(
        package='lab4',
        executable='auto.py'
    )
    
    scheduler_node = Node(
        package='lab4',
        executable='scheduler.py'
    )
    
    ike_node = Node(
        package='lab4',
        executable='inverse_kine_node.py'
    )
    
    end_effector_node = Node(
        package='lab4',
        executable='end_effector.py'
    )
    
    teleop_node = Node(
        package='lab4',
        executable='teleop.py'
    )
    launch_description = LaunchDescription()
    
    launch_description.add_action(rviz)
    launch_description.add_action(robot_state_publisher)
    launch_description.add_action(random_pose)
    launch_description.add_action(auto_node)
    launch_description.add_action(scheduler_node)
    launch_description.add_action(ike_node)
    launch_description.add_action(end_effector_node)
    launch_description.add_action(teleop_node)
    # launch_description.add_action(joint_state_publisher_gui)
    return launch_description