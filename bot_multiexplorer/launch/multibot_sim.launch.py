import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
	ld = LaunchDescription()
	pkg_bringup = get_package_share_directory('bot_bringup')
	
	world_file = os.path.join(pkg_bringup, 'worlds', 'testingMap.sdf')
	rviz_config = os.path.join(pkg_bringup, 'config', 'bot.rviz')
	use_rviz = DeclareLaunchArgument('use_rviz', default_value='false', description="Use Legacy Bringup Rviz")
	n_bots = DeclareLaunchArgument('n_bots', default_value=2, description="Number of bots to spawn in GzSim")
	use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
	world_arg = DeclareLaunchArgument('world_arg', default_value=world_file)
	rviz_config_file = DeclareLaunchArgument('rviz_config_file', default_value=rviz_config)
	ld.add_action(world_arg)
	ld.add_action(use_rviz)
	ld.add_action(n_bots)
	ld.add_action(use_sim_time)
	ld.add_action(rviz_config_file)
	bringup_launch = os.path.join(pkg_bringup, 'launch', 'bot_bringup.launch.py')
	bringup = IncludeLaunchDescription(
		PythonLaunchDescriptionSource(bringup_launch),
		launch_arguments=[
			('use_sim_time', LaunchConfiguration('use_sim_time')),
			('world_arg', LaunchConfiguration('world_arg')),
			('rviz_config_file', LaunchConfiguration('rviz_config_file')),
		],
	)
	ld.add_action(bringup)

	bot_two_spawn = Node(
		package='ros_gz_sim',
		executable='create',
		output='screen',
		arguments=[
			'-topic', '/bot_two/robot_description',
			'-name', 'bot_two',
			'-x', '2.0',
			'-y', '0',
			'-z', '0.1',
		],
		parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
	)
	ld.add_action(bot_two_spawn)

	drive_bridge = Node(
		package='ros_gz_bridge',
		executable='parameter_bridge',
		arguments=[
			'/model/bot_one/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
			'/model/bot_one/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
			'/model/bot_two/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
			'/model/bot_two/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
			'/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
		],
		remappings=[
			('/model/bot_one/cmd_vel', '/bot_one/cmd_vel'),
			('/model/bot_one/odometry', '/bot_one/odom'),
			('/model/bot_two/cmd_vel', '/bot_two/cmd_vel'),
			('/model/bot_two/odometry', '/bot_two/odom'),
		],
		output='screen',
	)
	ld.add_action(drive_bridge)

	for bot in LaunchConfiguration('n_bots'):
		rviz = Node(name='rviz_bot', package='rviz2', executable='rviz2')
		ld.add_action(rviz)
		

	return ld
