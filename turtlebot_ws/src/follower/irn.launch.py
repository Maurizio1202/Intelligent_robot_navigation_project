from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Nodo per il rilevamento dell'ArUco
        Node(
            package='irn_project',
            executable='target_detector',
            name='target_detector',
            output='screen',
            emulate_tty=True # Aiuta a visualizzare i log colorati correttamente
        ),
        
        # Nodo per l'inseguimento
        Node(
            package='irn_project',
            executable='target_follower',
            name='target_follower',
            output='screen',
            emulate_tty=True
        ),
        Node(
            package='irn_project',
            executable='autonomous_hunter',
            name='autonomous_hunter',
            output='screen',
            emulate_tty=True
        )
    ])
