import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory("warehouse_robot")
    robot_name = LaunchConfiguration("robot_name").perform(context)
    lidar_noise = LaunchConfiguration("lidar_noise").perform(context)
    use_slam = LaunchConfiguration("slam").perform(context).lower() == "true"
    k = LaunchConfiguration("noise_level")

    # carrega o URDF e injeta o nível de ruído do LiDAR
    urdf_path = os.path.join(pkg, "models", "my_robot", "model.urdf")
    with open(urdf_path, "r", encoding="utf-8") as f:
        urdf_desc = f.read().replace("${LIDAR_NOISE}", lidar_noise)

    # publica as transformações (TF) do robô a partir do URDF
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": urdf_desc, "use_sim_time": True}],
    )

    # spawna o robô no Gazebo na posição inicial
    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic", "robot_description",
            "-entity", robot_name,
            "-x", "-0.65",
            "-y", "0.0",
            "-z", "0.11",
        ],
        output="screen",
    )

    # injeta ruído simulado em odometria e IMU escalado por noise_level (k)
    noise = Node(
        package="warehouse_robot",
        executable="noise_injector.py",
        parameters=[{
            "odom_pos_std": ParameterValue(PythonExpression([k, " * 0.05"]), value_type=float),
            "odom_yaw_std": ParameterValue(PythonExpression([k, " * 0.03"]), value_type=float),
            "odom_v_std": ParameterValue(PythonExpression([k, " * 0.05"]), value_type=float),
            "odom_w_std": ParameterValue(PythonExpression([k, " * 0.05"]), value_type=float),
            "imu_yaw_std": 0.05,
            "imu_w_std": 0.05,
            "use_sim_time": True,
        }],
    )

    # EKF para gerar /odometry/filtered
    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        parameters=[
            os.path.join(pkg, "config", "ekf_warehouse.yaml"),
            {"use_sim_time": True},
        ],
        remappings=[("odometry/filtered", "/odometry/filtered")],
    )

    nodes = [rsp, spawn, noise, ekf]
    # opcionalmente sobe o SLAM Toolbox se slam:=true
    if use_slam:
        nodes.append(
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                parameters=[
                    os.path.join(pkg, "config", "slam_toolbox.yaml"),
                    {"use_sim_time": True},
                ],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", default_value="student_robot"),
        DeclareLaunchArgument("lidar_noise", default_value="0.01"),
        DeclareLaunchArgument("noise_level", default_value="1.0"),
        DeclareLaunchArgument("slam", default_value="false"),
        OpaqueFunction(function=launch_setup),
    ])
