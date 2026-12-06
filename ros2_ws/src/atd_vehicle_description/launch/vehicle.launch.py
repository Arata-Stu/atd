from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode


def start(context):
    parameters = [LaunchConfiguration('config'), {'profile_path': LaunchConfiguration('profile')}]
    target = LaunchConfiguration('target_container').perform(context)
    if target:
        return [LoadComposableNodes(target_container=target, composable_node_descriptions=[
            ComposableNode(package='atd_vehicle_description', plugin='atd_vehicle_description::VehicleDescriptionNode',
                           name='atd_vehicle_description_node', namespace='/', parameters=parameters,
                           extra_arguments=[{'use_intra_process_comms': True}])])]
    return [Node(package='atd_vehicle_description', executable='atd_vehicle_description_node',
                 output='screen', parameters=parameters)]


def generate_launch_description():
    share = Path(get_package_share_directory('atd_vehicle_description'))
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(share / 'config/vehicle.yaml')),
        DeclareLaunchArgument('profile', default_value='/data/results/runs/vehicle/layout.yaml'),
        DeclareLaunchArgument('target_container', default_value=''),
        OpaqueFunction(function=start),
    ])
