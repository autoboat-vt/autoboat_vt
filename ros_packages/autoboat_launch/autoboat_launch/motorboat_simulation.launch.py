
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    ros_gz_sim_pkg_path = get_package_share_directory('ros_gz_sim')
    gz_launch_path = PathJoinSubstitution([ros_gz_sim_pkg_path, 'launch','gz_sim.launch.py'])

    simulation_models_pkg_path = get_package_share_directory('simulation_models')
    model_path = PathJoinSubstitution([simulation_models_pkg_path, 'models', 'motorboat_model.sdf'])

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch_path),
            launch_arguments={
                'gz_args': ["-s --headless-rendering -r ", model_path],
                'on_exit_shutdown': 'True'
            }.items(),
        ),

        Node(
            package='simulation_transform',
            executable='simulation_transform',
            name='simulation_transform',
            respawn=True,
            respawn_delay=2.0,
        ),
        
        # Node(
        #     package='simulation_camera_engine',
        #     executable='simulation_camera_engine',
        #     name='simulation_camera_engine',
        #     respawn=True,
        #     respawn_delay=2.0,
        # ),


        Node(
            package='autopilot',
            executable='telemetry',
            name='telemetry',

            respawn=True,
            respawn_delay=2.0,
            output="log"
        ),

         Node(
            package='autopilot',
            executable='motorboat_autopilot',
            name='motorboat_autopilot',

            respawn=True,
            respawn_delay=2.0,
            output="screen"
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/motorboat_simulation/desired_propeller_rpm@std_msgs/msg/Float64]gz.msgs.Double',
                '/motorboat_simulation/desired_rudder_angle@std_msgs/msg/Float64]gz.msgs.Double',
                '/motorboat_simulation/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/motorboat_simulation/position@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
                '/world/motorboat_model/model/my_ship/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model'
            ],
            remappings=[('/motorboat_simulation/position', '/position')],

            output='screen'
        ),
        Node(
            package='autopilot',
            executable='pathfinding',
            name='pathfinding',

            respawn=True,
            respawn_delay=2.0,
            output="screen"
        )
    ])
