from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
import os
def generate_launch_description():
    # 创建节点描述
    chc_gps_driver = Node(
        package = 'chc_gps_driver',          #包名
        executable = 'tag_serial_driver'
        )
    
    gps_analyse = Node(
        package = 'gps_analyse',          #包名
        executable = 'analyse_array'
        )
    
    frame_motion_track = Node(
        package = 'frame_motion_track',    #包名
        executable = 'motion_track',
        name= 'motion_track',
        output='screen'
    )
    
    # 加载rviz配置
    package_name="frame_motion_track"
    pkg_share = FindPackageShare(package = package_name).find(package_name)
    rviz_config_path = os.path.join(pkg_share, f'rviz/rviz.rviz')#
    # 启动rviz
    start_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path]
    )
    
    serial_talk = Node(
        package = 'serial_talk',          #包名
        executable = 'serial_talk',
        name= 'serial_talk',
        output='screen'
    )

    delay_gps_analyse_after_chc_gps_driver = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=chc_gps_driver,
            on_exit=[gps_analyse],
        )
    )

    delay_frame_motion_track_after_gps_analyse = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gps_analyse,
            on_exit=[frame_motion_track],
        )
    )

    delay_serial_talk_after_gps_analyse = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gps_analyse,
            on_exit=[serial_talk],
        )
    )

    delay_start_rviz_after_gps_analyse = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gps_analyse,
            on_exit=[start_rviz],
        )
    )

    # 生成launch文件
    launch_d = LaunchDescription([
        chc_gps_driver,
        delay_gps_analyse_after_chc_gps_driver,
        delay_frame_motion_track_after_gps_analyse,
        delay_serial_talk_after_gps_analyse,
        delay_start_rviz_after_gps_analyse,

        gps_analyse,
        frame_motion_track,
        start_rviz,
        serial_talk
    ])
    return launch_d