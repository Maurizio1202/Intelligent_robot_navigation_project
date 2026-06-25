import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():

    """
    Genera la descrizione del launch per il progetto di navigazione intelligente del TurtleBot4.
    Include i lanci per la localizzazione, la navigazione, la visualizzazione e i nodi specifici del pacchetto behavioral_trees_pkg.
    """

    pkg_share = get_package_share_directory('behavioral_trees_pkg')

    workspace_root = os.path.abspath(os.path.join(pkg_share, '../../../..'))

    map_file_path = os.path.join(workspace_root, 'src', 'map', 'diem_map.yaml')
    nav2_params_path = os.path.join(workspace_root, 'src', 'behavioral_trees_pkg', 'configs', 'nav2_custom.yaml')

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('turtlebot4_navigation'), 'launch', 'localization.launch.py')
        ),
        launch_arguments={'map': map_file_path}.items() 
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('turtlebot4_navigation'), 'launch', 'nav2.launch.py')
        ),
        launch_arguments={'params_file': nav2_params_path}.items()
    )

    viz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('turtlebot4_viz'), 'launch', 'view_robot.launch.py')
        )
    )

    aruco_node = Node(
        package='behavioral_trees_pkg',
        executable='aruco_tf_bridge',
        name='aruco_tf_bridge_node',
        output='screen'
    )

    main_tree_node = Node(
        package='behavioral_trees_pkg',
        executable='main_tree',
        name='main_tree_node',
        output='screen'
    )

    return LaunchDescription([
        localization_launch,
        nav2_launch,
        viz_launch,
        aruco_node,
        main_tree_node
    ])