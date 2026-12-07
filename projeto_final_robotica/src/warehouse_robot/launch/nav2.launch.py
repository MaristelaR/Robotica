import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory("warehouse_robot")
    nav2_dir = get_package_share_directory("nav2_bringup")
    params_file = os.path.join(pkg, "config", "nav2_warehouse.yaml")
    default_map = os.path.join(pkg, "maps", "galpao.yaml")  # mapa padrão do galpão

    # parâmetros compartilhados por localização e navegação
    common = {
        "use_sim_time": "True",
        "params_file": params_file,
        "autostart": "True",
        "use_composition": "False",
    }

    # sobe AMCL e map_server
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, "launch", "localization_launch.py")),
        launch_arguments={**common, "map": LaunchConfiguration("map")}.items(),
    )
    # sobe planejador, controlador e BT navigator
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, "launch", "navigation_launch.py")),
        launch_arguments=common.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=default_map),
        localization,
        navigation,
    ])
