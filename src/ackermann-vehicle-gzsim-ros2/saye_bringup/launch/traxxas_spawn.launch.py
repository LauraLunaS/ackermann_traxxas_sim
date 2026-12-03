import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node


def generate_launch_description():
    # Setup project paths
    pkg_project_bringup = get_package_share_directory('saye_bringup')
    pkg_project_description = get_package_share_directory('saye_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    

    # Load the SDF file from "description" package
    sdf_file  = os.path.join(pkg_project_description, 'models', 'traxxas', 'model.sdf')
    urdf_file = os.path.join(pkg_project_description, 'models', 'traxxas', 'traxxas.urdf')
    with open(sdf_file, 'r') as infp:
    	robot_desc = infp.read()
    with open(urdf_file, 'r') as infp:
    	robot_desc_urdf = infp.read()

    # Setup to launch the simulator and Gazebo world
    # '-r': sem essa flag o gz sim sobe PAUSADO (precisa clicar em "play" na
    # GUI) - sem ninguem dar play, nada que depende do tempo de simulacao
    # avanca (odom, scan, tf), e por consequencia os costmaps do Nav2 nunca
    # publicam. Isso foi confundido com um bug do Nav2 na Fase 5.2 (ver
    # README do saye_tracking) antes de isolarmos a causa real.
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [PathJoinSubstitution([
            pkg_project_description,
            'worlds',
            'simple_world.sdf'
        ]), ' -r']}.items(),
    )

    # Takes the description and joint angles as inputs and publishes the 3D poses of the robot links
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[
            {'use_sim_time': True},
            {'robot_description':  robot_desc_urdf},
        ]
    )
    # Visualize in RViz
   # rviz = Node(
    #   package='rviz2',
    #   executable='rviz2',
    #   arguments=['-d', os.path.join(pkg_project_bringup, 'rviz', 'saye.rviz')],
    #   condition=IfCondition(LaunchConfiguration('rviz'))
    #)

    bridge = Node(
    # Bridge ROS topics and Gazebo messages for establishing communication
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_project_bringup, 'config', 'ros_gz_bridge_traxxas.yaml'),
            'qos_overrides./tf_static.publisher.durability': 'transient_local',
        }],
        output='screen'
    )
    odom_to_tf = Node(
    	package='ros_gz_bridge',
    	executable='parameter_bridge',
    	name='odom_tf_bridge',
    	arguments=[
        	'/model/traxxas/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'
    	],
    	remappings=[
           	('/model/traxxas/odometry', '/odom')
    	],
    	output='screen'
    )
    odom_to_tf = Node(
        package='tf2_ros',
        executable='tf2_ros',
        name='odom_tf_bridge',
        arguments=[
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'
        ],
        remappings=[
            ('/odom', '/odom')
        ],
        output='screen'
    )
    # Liga o frame "traxxas" (child_frame_id publicado em /odom, usado como
    # robot_base_frame no Nav2/slam_toolbox) ao frame "traxxas/base_link"
    # (pai dos sensores publicado pelo gz-sim-pose-publisher-system). São a
    # mesma origem física, só com nomes diferentes por causa do gz_frame_id
    # do model.sdf — sem essa ponte o /scan nunca é transformável para
    # "traxxas" e o Nav2/SLAM travam sem publicar cmd_vel.
    static_tf_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='traxxas_base_link_static_tf',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'traxxas',
            '--child-frame-id', 'traxxas/base_link',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-file', sdf_file,     # ← usa o SDF para física
            '-name', 'traxxas',
            '-allow_renaming', 'true',
            '-x', '-1.0',          # ← Move o spawn para o canto esquerdo (comprimento)
            '-y', '1.0',          # ← Move o spawn para baixo (largura)
            '-z', '0.15'          # ← acima do ponto mais alto do relevo visual (dune_terrain.obj, amplitude 7cm)
        ]
    )
	
    return LaunchDescription([
        gz_sim,
        gz_spawn_entity,
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz.'),
        bridge,
        static_tf_base_link,
        #robot_state_publisher,
        #rviz
    ])
