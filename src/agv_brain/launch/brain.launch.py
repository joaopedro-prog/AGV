import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_brain = get_package_share_directory('agv_brain')
    default_params_file = os.path.join(pkg_brain, 'config', 'brain_params.yaml')
    default_maps_dir = os.path.join(pkg_brain, 'config', 'maps')

    use_sim_time = LaunchConfiguration('use_sim_time')
    auto_start = LaunchConfiguration('auto_start')
    params_file = LaunchConfiguration('params_file')
    map_name = LaunchConfiguration('map_name')
    maps_dir = LaunchConfiguration('maps_dir')

    line_detector_node = Node(
        package='agv_brain',
        executable='line_detector',
        name='line_detector',
        output='screen',
        parameters=[
            params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    line_follower_node = Node(
        package='agv_brain',
        executable='line_follower',
        name='line_follower',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'auto_start': auto_start,
            },
        ],
    )

    agv_localizer_node = Node(
        package='agv_brain',
        executable='agv_localizer',
        name='agv_localizer',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'map_name': map_name,
                'maps_dir': maps_dir,
            },
        ],
    )

    mission_manager_node = Node(
        package='agv_brain',
        executable='mission_manager',
        name='mission_manager',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='True quando rodando no Gazebo, False na Raspberry Pi real',
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='false',
            description='Se true, comeca a seguir linha imediatamente sem aguardar comando START',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Caminho para o arquivo brain_params.yaml',
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value=PythonExpression([
                "'armazem_logistico' if '", use_sim_time, "'.lower() == 'true' else 'pista_real'"
            ]),
            description='Nome do mapa topológico inicial (armazem_logistico ou pista_real)',
        ),
        DeclareLaunchArgument(
            'maps_dir',
            default_value=default_maps_dir,
            description='Diretório contendo os arquivos YAML de mapas topológicos',
        ),
        line_detector_node,
        line_follower_node,
        agv_localizer_node,
        mission_manager_node,
    ])
