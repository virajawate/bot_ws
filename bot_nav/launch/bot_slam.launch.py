import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    bot_nav = get_package_share_directory('bot_nav')
    nav_config = os.path.join(bot_nav, 'config', 'nav2_params.yaml')
    default_world_file = os.path.join(bot_nav, 'config', 'Maze.sdf')
    frontier_rviz_config = os.path.join(bot_nav, 'config', 'FrontNav.rviz')
    nav_rviz_config = os.path.join(bot_nav, 'config', 'nav.rviz')

    use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
    params_file = DeclareLaunchArgument('params_file', default_value=nav_config)
    frontier_rviz = DeclareLaunchArgument('frontier_rviz', default_value='false')
    rviz_file = DeclareLaunchArgument(
        'rviz_file',
        default_value=PythonExpression([
            "'", frontier_rviz_config, "' if '", LaunchConfiguration('frontier_rviz'), "'.lower() == 'true' else '", nav_rviz_config, "'"
        ]),
    )
    world_file = DeclareLaunchArgument('world_file', default_value=default_world_file)

    sim_pkg = get_package_share_directory('bot_sim')
    sim_launch = os.path.join(sim_pkg, 'launch', 'bot_sim.launch.py')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments=[
            ('use_sim_time', LaunchConfiguration('use_sim_time'),), 
            ('rviz_config_file', LaunchConfiguration('rviz_file')),
            ('world_arg', LaunchConfiguration('world_file'))
        ],
    )

    nav2_pkg = get_package_share_directory('nav2_bringup')
    nav2_launch = os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments=[
            ('slam', 'True'),
            ('map', ''),
            ('use_sim_time', LaunchConfiguration('use_sim_time')),
            ('params_file', LaunchConfiguration('params_file')),
            ('use_composition', 'False'),
        ],
    )
    return LaunchDescription([use_sim_time, params_file, frontier_rviz, rviz_file, world_file, sim, navigation])
