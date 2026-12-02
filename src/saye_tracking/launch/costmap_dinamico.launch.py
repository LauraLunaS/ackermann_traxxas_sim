"""Sobe o no do costmap dinamico (Fase 5, experimento isolado)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arg_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Usar /clock da simulacao.')
    arg_horizonte = DeclareLaunchArgument(
        'horizonte_predicao_s', default_value='0.0',
        description='Segundos no futuro pra tambem marcar a posicao prevista (0 desliga).')

    costmap_dinamico = Node(
        package='saye_tracking',
        executable='costmap_dinamico_node',
        name='costmap_dinamico_node',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'horizonte_predicao_s': LaunchConfiguration('horizonte_predicao_s'),
        }],
    )

    return LaunchDescription([arg_sim_time, arg_horizonte, costmap_dinamico])
