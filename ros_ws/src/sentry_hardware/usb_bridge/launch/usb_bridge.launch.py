from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('usb_bridge'), 'config', 'usb_bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('enable_motion', default_value='false',
                              description='Allow /cmd_vel to drive the chassis'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('odom_publish_tf', default_value='false',
                              description='Publish odom_wheel -> base_footprint TF'),
        DeclareLaunchArgument('wz_gain', default_value='0.80',
                              description='Scale applied to /cmd_vel wz before the chassis'),
        DeclareLaunchArgument('speed_scale', default_value='1.7',
                              description='Linear speed compensation scale in cmd_vel_to_unified'),
        DeclareLaunchArgument('max_vx', default_value='1.4',
                              description='Maximum chassis vx command (m/s)'),
        DeclareLaunchArgument('max_vy', default_value='1.2',
                              description='Maximum chassis vy command (m/s)'),
        DeclareLaunchArgument('max_wz', default_value='1.3',
                              description='Maximum yaw rate command (rad/s)'),
        DeclareLaunchArgument('auto_lift_roll', default_value='false',
                              description='起栈后若检测到 roll 未抬起，自动发送一次抬起请求'),
        DeclareLaunchArgument('auto_nav_ready', default_value='false',
                              description='起栈自动就绪：抬 roll → 大 yaw 到 +90° → 切模式 4'),
        DeclareLaunchArgument('host_mode', default_value='1',
                              description='初始主机模式：1=FOLLOW, 4=CRUISE, 5=TUNNEL, 6=TUNNEL_ALIGN'),
        DeclareLaunchArgument('nav_mode', default_value='4',
                              description='auto_nav_ready 就绪后进入的主机模式：3=HOLD(哨兵，小陀螺+扫描)，4=CRUISE(只平移)'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='干跑：发往 MCU 的底盘平移量清零（云台/模式照常），用于不动车录包验证'),
        DeclareLaunchArgument('gimbal_spin_rate', default_value='3.14',
                              description='CRUISE/HOLD 模式下大 yaw 绕世界 yaw 的扫描角速度，rad/s（物理逆时针为正；3.14=180°/s，2 s/圈，与北极熊默认一致）'),
        Node(
            package='usb_bridge',
            executable='usb_bridge',
            name='usb_bridge',
            output='screen',
            parameters=[config, {
                'wheel_odom_publish_tf': ParameterValue(
                    LaunchConfiguration('odom_publish_tf'), value_type=bool),
                'dry_run': ParameterValue(
                    LaunchConfiguration('dry_run'), value_type=bool),
            }],
        ),
        Node(
            package='usb_bridge',
            executable='cmd_vel_to_unified',
            name='cmd_vel_to_unified',
            output='screen',
            parameters=[{
                'enable_motion': ParameterValue(
                    LaunchConfiguration('enable_motion'), value_type=bool),
                'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
                # 2026-11-22 阶段50：V1(1.4) 实车 A/B。只抬纵向；横移仍 0.6
                # （smoother）→ max_vy 1.2 不构成新约束。
                'max_vx': ParameterValue(
                    LaunchConfiguration('max_vx'), value_type=float),
                # 逐轴钳位作用在 frame_yaw 旋转之后的固件车体系上：一条沿 ROS +x
                # 的直行指令在这里会变成 (±0.707v, ±0.707v)，max_vy 0.6 会把
                # 0.85 m/s 以上的直行指令截掉并带偏方向（2026-11-13 round05b 实测：
                # /cmd_vel 1.20 → 下位机 (−0.87,−0.60)，方向偏 10°）。与 max_vx 对称。
                'max_vy': ParameterValue(
                    LaunchConfiguration('max_vy'), value_type=float),
                'max_wz': ParameterValue(
                    LaunchConfiguration('max_wz'), value_type=float),
                # 2026-11-22 底盘标定：稳态增益 0.62–0.69（2.0 指令不饱和）。
                # speed_scale 在旋转之后、钳位之前生效，补偿中低指令的实速；
                # 顶部仍受 max_vx/vy=1.2 钳位（实速上限 ~0.78 不变）。
                'speed_scale': ParameterValue(
                    LaunchConfiguration('speed_scale'), value_type=float),
                # 2026-11-12 实测（~/bags/wz_sweep_1725）：固件把自转放大
                # 实际 = 1.70*wz + 0.0（wz 0.3->0.65，1.2->1.88 rad/s）。
                # 这里压回 1/1.70；平移增益 1.08 未补偿。
                'wz_gain': ParameterValue(
                    LaunchConfiguration('wz_gain'), value_type=float),
                'auto_lift_roll': ParameterValue(
                    LaunchConfiguration('auto_lift_roll'), value_type=bool),
                'auto_nav_ready': ParameterValue(
                    LaunchConfiguration('auto_nav_ready'), value_type=bool),
                'host_mode': ParameterValue(
                    LaunchConfiguration('host_mode'), value_type=int),
                'nav_mode': ParameterValue(
                    LaunchConfiguration('nav_mode'), value_type=int),
                'gimbal_spin_rate': ParameterValue(
                    LaunchConfiguration('gimbal_spin_rate'), value_type=float),
            }],
        ),
    ])
