"""
仅启动 Modbus TCP bridge 节点（不启动 S7 桥接和键盘）。
用于直接通过 Modbus TCP 控制执行机构（伺服驱动器等）。

用法:
  ros2 launch cart_control modbus_bridge.launch.py modbus_ip:=192.168.1.100

根据 PLC地址功能对照表.md 第五节:
  执行机构（1#/2#/3# 伺服、左/右电机、送丝/转台伺服、绑扎机、急停）
  通过 Modbus TCP 协议直接控制，而非通过 S7 协议。

  ★ 线圈/寄存器地址需要通过抓包或源码确认！当前为占位值。
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    modbus_ip_arg = DeclareLaunchArgument(
        'modbus_ip', default_value='192.168.1.10',
        description='Modbus TCP 服务器 IP 地址'
    )
    modbus_port_arg = DeclareLaunchArgument(
        'modbus_port', default_value='502',
        description='Modbus TCP 端口号'
    )
    modbus_unit_arg = DeclareLaunchArgument(
        'modbus_unit_id', default_value='1',
        description='Modbus 单元 ID (从站地址)'
    )

    modbus_bridge_node = Node(
        package='cart_control',
        executable='modbus_bridge',
        name='modbus_bridge',
        parameters=[{
            'modbus_ip': LaunchConfiguration('modbus_ip'),
            'modbus_port': LaunchConfiguration('modbus_port'),
            'modbus_unit_id': LaunchConfiguration('modbus_unit_id'),
            'modbus_timeout_ms': 1000,
            # ★ 线圈地址 — 待确认！请根据实际情况修改
            'modbus_cmd_1_fc': 5, 'modbus_cmd_1_addr': 0,   # 横移前进(左) FC05 线圈0
            'modbus_cmd_2_fc': 5, 'modbus_cmd_2_addr': 1,   # 横移后退(右) FC05 线圈1
            'modbus_cmd_3_fc': 5, 'modbus_cmd_3_addr': 2,   # 纵移前进     FC05 线圈2
            'modbus_cmd_4_fc': 5, 'modbus_cmd_4_addr': 3,   # 纵移后退     FC05 线圈3
            'modbus_cmd_5_fc': 5, 'modbus_cmd_5_addr': 10,  # 急停        FC05 线圈10
            'modbus_cmd_8_fc': 5, 'modbus_cmd_8_addr': 20,  # 绑扎        FC05 线圈20
            # ★ 寄存器地址 — 待确认！
            'modbus_cmd_6_fc': 6, 'modbus_cmd_6_addr': 0,   # 距离 FC06 寄存器0
            'modbus_cmd_7_fc': 6, 'modbus_cmd_7_addr': 1,   # 速度 FC06 寄存器1
        }],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        modbus_ip_arg,
        modbus_port_arg,
        modbus_unit_arg,
        modbus_bridge_node,
    ])
