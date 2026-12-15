"""Launch only the verified Snap7/S7 PLC bridge for the real cart."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Build a real-PLC bridge launch with Qt-compatible handshake defaults."""
    launch_args = [
        DeclareLaunchArgument(
            "plc_ip", default_value="192.168.1.1", description="PLC IP 地址"
        ),
        DeclareLaunchArgument("plc_rack", default_value="0"),
        DeclareLaunchArgument("plc_slot", default_value="1"),
        DeclareLaunchArgument(
            "completion_poll_ms",
            default_value="100",
            description="旧 Qt 完成状态轮询周期(ms)",
        ),
        DeclareLaunchArgument(
            "motion_timeout_sec",
            default_value="100.0",
            description="等待 PLC 最终运动完成的超时(s)",
        ),
    ]

    # cmd: [label, area, db, byte, bit]
    # 23 读整个 MB600；24 只把 M600.0 清 0。
    addr_defaults = {
        6: ["绑扎钢筋", 0x83, 0, 62, 0],
        7: ["历史Q3.1命令(不能中断运动段)", 0x82, 0, 3, 1],
        8: ["横移前进(左)", 0x83, 0, 60, 3],
        9: ["横移后退(右)", 0x83, 0, 60, 5],
        10: ["纵移前进", 0x83, 0, 50, 4],
        11: ["纵移后退", 0x83, 0, 50, 5],
        12: ["前进距离 MD80 REAL", 0x83, 0, 80, 0],
        13: ["横移钢筋根数 MD150 DWORD", 0x83, 0, 150, 0],
        14: ["前进速度 MD100 DWORD", 0x83, 0, 100, 0],
        15: ["横移速度 MD120 DWORD", 0x83, 0, 120, 0],
        23: ["读取横移最终完成 MB600", 0x83, 0, 600, 0],
        24: ["复位横移完成 M600.0", 0x83, 0, 600, 0],
        25: ["读取纵移最终完成 MB610", 0x83, 0, 610, 0],
        26: ["复位纵移完成 MB610", 0x83, 0, 610, 0],
    }

    node_params = {
        "plc_ip": LaunchConfiguration("plc_ip"),
        "plc_rack": ParameterValue(LaunchConfiguration("plc_rack"), value_type=int),
        "plc_slot": ParameterValue(LaunchConfiguration("plc_slot"), value_type=int),
        "completion_poll_ms": ParameterValue(
            LaunchConfiguration("completion_poll_ms"), value_type=int
        ),
        "motion_timeout_sec": ParameterValue(
            LaunchConfiguration("motion_timeout_sec"), value_type=float
        ),
    }

    for cmd, (label, area, db, byte, bit) in addr_defaults.items():
        for field, default_value in (
            ("area", area),
            ("db", db),
            ("byte", byte),
            ("bit", bit),
        ):
            arg_name = f"cmd_{cmd}_{field}"
            launch_args.append(
                DeclareLaunchArgument(
                    arg_name,
                    default_value=str(default_value),
                    description=f"{label} ({cmd}) — S7 {field}",
                )
            )
            node_params[arg_name] = ParameterValue(
                LaunchConfiguration(arg_name), value_type=int
            )

    return LaunchDescription(
        launch_args
        + [
            Node(
                package="cart_control",
                executable="s7_plc_bridge",
                name="s7_plc_bridge",
                parameters=[node_params],
                output="screen",
                emulate_tty=True,
            )
        ]
    )
