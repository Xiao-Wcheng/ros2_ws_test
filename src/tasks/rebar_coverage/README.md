# rebar_coverage 仿真执行与机械臂 HOME 互锁

本包的 `execute_path` 使用 `/joint_states` 判断仿真机械臂姿态，向 `/chassis_command` 发布仿真命令。实机底盘使用独立的 `robot_executor` 和 PLC 通道。这里的互锁不会读取实机机械臂的 `/arm/joint_states`，也不会向 PLC 发停止命令。

## HOME 放行条件

`require_arm_home` 默认关闭，整机 `gazebo_avoidance.launch.py` 开启。启用时，节点从已安装的 `robot_description/config/arm_home.yaml` 读取关节名和 HOME 角度。自定义配置中的 `arm_home_joint_names` 和 `arm_home_positions` 仍可覆盖默认值。请确保仿真运行时启用相应的关节反馈，发布器和执行节点使用同一 ROS 时钟。

| 参数 | 默认值 | 判断 |
|---|---|---|
| `arm_home_tolerance_rad` | 0.03 | 每个指定关节与目标角度的最大差值 |
| `arm_home_confirm_duration_sec` | 0.5 | 需要连续满足 HOME 的关节消息时间跨度 |
| `arm_home_feedback_timeout_sec` | 0.5 | ROS 时钟和本机单调时钟的反馈有效期，必须为有限正数 |

控制器管理器配置为 100 Hz，执行节点每 0.1 秒仿真时间检查一次命令。反馈时间戳必须有效且在时限内。重复时间戳不会刷新许可。缺少关节、同名关节重复、反馈越界、数据过期或 ROS 时钟回退都会清除原有连续确认记录。即使新一帧已到达，断流前的确认时间也不会累积。

## 断流与恢复

执行中失去 HOME 会暂停新命令，并通过现有 `/sim_stop` 请求仿真停车。服务尚未就绪时节点会重试。暂停 Gazebo 后，依赖 ROS 时钟的命令定时器也会暂停。在恢复运行、接收新帧或处理启动与继续请求时，节点还会检查本机单调时间，拒绝沿用过期状态。仿真速度极低时可根据实际收到的反馈间隔调整超时。

先恢复包含所有指定关节的反馈并重新连续确认 HOME。已经暂停的任务还需完成仿真停车并通过原有继续流程，单独恢复反馈不会自动恢复运动。
