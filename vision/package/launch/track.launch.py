from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera_index", default_value="1"),
        DeclareLaunchArgument("camera_device", default_value=""),
        DeclareLaunchArgument("image_width", default_value="640"),
        DeclareLaunchArgument("enable_capture_cv", default_value="true"),
        DeclareLaunchArgument("roi_top", default_value="50"),
        DeclareLaunchArgument("s_max", default_value="60"),
        DeclareLaunchArgument("v_min", default_value="90"),
        DeclareLaunchArgument("enable_serial", default_value="false"),
        DeclareLaunchArgument("serial_device", default_value=""),
        # 2026-12-02 现场事故：跑一段时间后"上位机离线 + 舵机不受控"。
        # 根因不是板子重启，而是 capture_cv 进程死了以后 **ros2 launch 不复活它**：
        #   · 上位机的 8080/8081/8082/8083 四个端口全部由 capture_cv 自己监听 →
        #     进程一死，网页/图传/接口立刻"离线"；
        #   · 舵机指令也是 capture_cv 发给 serial_bridge 的 → 断了以后
        #     serial_bridge 只会打印 "Steer command invalid (data stale >200ms);
        #     holding centered steering (0)"，车就没有转向控制；
        #   · 而 track-robot.service 的 MainPID 是 ros2 launch 父进程，子进程死它不知道，
        #     所以 systemctl 一直显示 active、NRestarts=0，看起来"服务好好的"。
        # 修法：respawn=True —— 子进程不管因为什么退出（崩溃/被杀/相机掉线），
        #       2 秒后由 launch 重新拉起，恢复时间从"永远不回来"变成约 3 秒。
        Node(
            package="track_robot",
            executable="capture_cv",
            name="capture_cv",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(LaunchConfiguration("enable_capture_cv")),
            arguments=[
                "--roi-top", LaunchConfiguration("roi_top"),
                "--s-max", LaunchConfiguration("s_max"),
                "--v-min", LaunchConfiguration("v_min"),
            ],
        ),
        Node(
            package="track_robot",
            executable="serial_bridge_node",
            name="serial_bridge",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(LaunchConfiguration("enable_serial")),
            parameters=[{
                "device": LaunchConfiguration("serial_device"),
            }],
        ),
    ])
