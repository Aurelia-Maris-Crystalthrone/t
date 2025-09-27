import os
import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    # 获取包路径 - 使用更安全的路径拼接方式
    test_navigation2_dir = get_package_share_directory('test_navigation2')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    # 使用PathJoinSubstitution进行路径拼接，提高安全性
    default_rviz_config = PathJoinSubstitution([
        nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz'
    ])
    default_map_path = PathJoinSubstitution([
        test_navigation2_dir, 'maps', 'room.yaml'
    ])
    default_param_path = PathJoinSubstitution([
        test_navigation2_dir, 'config', 'nav2_params.yaml'
    ])
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    map_yaml_path = LaunchConfiguration('map', default=default_map_path)
    nav2_param_path = LaunchConfiguration('params_file', default=default_param_path)
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    rviz_config_file = LaunchConfiguration('rviz_config', default=default_rviz_config)
    
    def check_file_exists(file_path):
        if not os.path.isfile(file_path):
            raise FileNotFoundError(f"配置文件不存在: {file_path}")
    
    try:
        check_file_exists(get_package_share_directory('test_navigation2') + '/maps/room.yaml')
        check_file_exists(get_package_share_directory('test_navigation2') + '/config/nav2_params.yaml')
    except FileNotFoundError as e:
        print(f"警告: {e}")

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='使用仿真时间(Gazebo)时钟'
        ),
        launch.actions.DeclareLaunchArgument(
            'map',
            default_value=default_map_path,
            description='地图文件完整路径'
        ),
        launch.actions.DeclareLaunchArgument(
            'params_file',
            default_value=default_param_path,
            description='参数文件完整路径'
        ),
        launch.actions.DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='是否启动RViz'
        ),
        launch.actions.DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz_config,
            description='RViz配置文件路径'
        ),
        launch.actions.LogInfo(
            msg=f"启动Navigation2导航系统\n地图文件: {map_yaml_path}\n参数文件: {nav2_param_path}"
        ),
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'map': map_yaml_path,
                'use_sim_time': use_sim_time,
                'params_file': nav2_param_path,
                'slam': 'False',  
                'autostart': 'true'  
            }.items(),
        ),
        launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
            condition=IfCondition(use_rviz), 
            on_exit=launch.actions.Shutdown(),  
        ),
        
        launch.actions.TimerAction(
            period=3.0,  
            actions=[
                launch.actions.LogInfo(
                    msg="Navigation2系统启动完成,RViz即将启动"
                ),
            ]
        ),
    ])