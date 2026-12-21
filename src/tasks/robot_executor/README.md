# robot_executor

真机执行器按段下发钢筋覆盖路线。`robot_bringup` 的 `real_robot.launch.py` 启动可执行程序 `execute_real`，节点名为 `real_executor`。现场参数集中在 [real_robot.yaml](../../system/robot_bringup/config/real_robot.yaml) 的 `real_executor.ros__parameters` 下。

- `stepped_motion.py` 使用 `rebar_coverage` 的路线和 `robot_navigation` 的外廓与绕障算法，安排纵移、按钢筋根数横移和回归路线。
- `real_executor_node.py` 默认检查 `/scan` 与 `/odom_lidar`，调用 `/chassis_ready` 确认桥接状态，向 `/plc/chassis_command` 发布 `robot_interfaces/msg/ChassisCommand`。
- 每条指令带有非零请求编号。执行器通过 `/chassis_command_ack` 接收指令应答，运动完成还需核对 `/plc_motion_complete` 的请求编号与运动轴。
- 节点发布 `/odom`、`/coverage_state`、`/coverage_active_segment`、`/coverage_original_segment` 和 `/coverage_detour_path`。RViz 通过 `/robot_navigation/body_footprint` 和 `/robot_navigation/footprint` 显示实际外廓和带余量的外廓。

默认模式用激光里程计核对实际位移。启用 `stationary_scan_mode` 后，执行器按 PLC 完成反馈和停稳后的扫描更新名义位置，此时 `/odom` 无法表示实测位移。

任务服务包括 `/coverage_start`、`/coverage_pause`、`/coverage_resume` 和 `/coverage_stop`。**暂停和停止只阻止下一段下发，无法中断 PLC 已接受的运动段。** 真机与仿真须分开 ROS 域，真机运行时不得同时开启手动桥或第二个 S7 桥。通信约定见 [chassis_control](../../control/chassis_control/README.md)。
