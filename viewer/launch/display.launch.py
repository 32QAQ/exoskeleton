from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def nodes(context):
    root=Path(get_package_share_directory('exoskeleton_180_description'))
    dual=LaunchConfiguration('dual').perform(context).lower() in ('true','1','yes')
    model=root/'urdf'/('dual_arm_180.urdf' if dual else 'single_arm_180.urdf')
    return [Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':model.read_text(encoding='utf8')}]),
            Node(package='joint_state_publisher_gui',executable='joint_state_publisher_gui'),
            Node(package='rviz2',executable='rviz2',arguments=['-d',str(root/'config/display.rviz')])]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('dual',default_value='false'),OpaqueFunction(function=nodes)])
