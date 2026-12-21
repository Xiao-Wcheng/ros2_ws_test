# YDLIDAR ROS 2 驱动

G-Robot 使用仓库中的 `third_party/YDLidar-SDK`。按[工作空间说明](../../../README.md)构建项目并加载 `setup.bash`。驱动的原始资料见[厂商仓库](https://github.com/YDLIDAR/ydlidar_ros2_driver)和[各型号参数](details.md)。

## 整机与单独调试

整机入口 [real_robot.launch.py](../../system/robot_bringup/launch/real_robot.launch.py) 直接创建雷达节点。它使用 [real_robot.yaml](../../system/robot_bringup/config/real_robot.yaml) 中的 X2 参数和 `laser_link`，把扫描发到 `/scan_raw`。过滤器再发布 `/scan`。整机运行时不要再启动下表中的独立驱动，否则会重复占用串口、发布扫描或坐标变换。

| 独立入口 | 默认参数 | RViz |
|---|---|---|
| [ydlidar_launch.py](launch/ydlidar_launch.py) | [ydlidar.yaml](params/ydlidar.yaml)，默认端口 `/dev/ttyUSB0` | 默认关闭，可传 `rviz:=true` |
| [ydlidar_launch_view.py](launch/ydlidar_launch_view.py) | 同上，转发到主入口 | 默认加载 [ydlidar.rviz](config/ydlidar.rviz) |
| [ydlidar.py](launch/ydlidar.py) | 旧文件名，默认使用 C++ 内置参数和 `/dev/ydlidar` | 默认关闭 |

三个入口均使用 `ros2 launch ydlidar_ros2_driver 文件名`，支持 `params_file` 指定 YAML。若路径不存在，启动入口将报错。独立入口使用静态变换 `base_link → laser_frame`，平移 0.02 m 沿 Z 轴，默认话题为 `/scan` 和 `/point_cloud`。自定义 YAML 应保留 `ydlidar_ros2_driver_node` 节点名和 `frame_id: laser_frame`。

以下操作只检查参数声明和源码，无需连接设备。在完成构建并加载环境后的工作区根目录执行。

```bash
ros2 launch ydlidar_ros2_driver ydlidar_launch.py --show-args
python3 -B -m pytest -p no:cacheprovider -q src/perception/ydlidar_ros2_driver/test
```

以下独立调试命令会访问雷达。先核对设备型号、串口和参数文件。以 [X2 配置](params/X2.yaml)为例，它与整机配置分开维护。若需 RViz，可追加 `rviz:=true`。

```bash
ros2 launch ydlidar_ros2_driver ydlidar_launch.py \
  params_file:="$(ros2 pkg prefix --share ydlidar_ros2_driver)/params/X2.yaml"
```

在同一 ROS 域的另一个终端可用 `ros2 topic echo /scan --once --qos-reliability best_effort` 检查扫描，或用 `ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_client` 查看每帧数据。驱动提供 `start_scan` 和 `stop_scan` 两个 `std_srvs/srv/Empty` 服务。

## 参数

下表记录 C++ 节点的内置值，加载 YAML 时以文件内容为准。其他型号的预设见 [params](params/)。

| Parameter name | Data Type | detail                                                       |
| -------------- | ------- | ------------------------------------------------------------ |
| port         | string | Set Lidar the serial port or IP address <br/>it can be set to `/dev/ttyUSB0`, `192.168.1.11`, etc. <br/>default: `/dev/ydlidar` |
| frame_id     | string | Lidar TF coordinate system name. <br/>default: `laser_frame` |
| ignore_array | string | LiDAR filtering angle area<br/>eg: `-90, -80, 30, 40` |
| baudrate     | int | Lidar baudrate or network port. <br/>default: `230400` |
| lidar_type     | int | Set lidar type <br/>0 -- TYPE_TOF<br/>1 -- TYPE_TRIANGLE<br/>2 -- TYPE_TOF_NET <br/>default: `1` |
| device_type     | int | Set device type <br/>0 -- YDLIDAR_TYPE_SERIAL<br/>1 -- YDLIDAR_TYPE_TCP<br/>2 -- YDLIDAR_TYPE_UDP <br/>default: `0` |
| sample_rate     | int | Set Lidar Sample Rate. <br/>default: `9` |
| abnormal_check_count     | int | Set the number of abnormal startup data attempts. <br/>default: `4` |
| fixed_resolution     | bool | Fixed angular resolution. <br/>default: `false` |
| reversion     | bool | Reversion LiDAR. <br/>default: `true` |
| inverted     | bool | Inverted LiDAR.<br/>false -- ClockWise.<br/>true -- CounterClockWise  <br/>default: `true` |
| auto_reconnect     | bool | Automatically reconnect the LiDAR.<br/>true -- hot plug. <br/>default: `true` |
| isSingleChannel     | bool | Whether LiDAR is a single-channel.<br/>default: `false` |
| intensity     | bool | Whether LiDAR has intensity.<br/>true -- G2 LiDAR.<br/>default: `false` |
| support_motor_dtr     | bool | Whether the Lidar can be started and stopped by Serial DTR.<br/>default: `false` |
| angle_min     | float | Minimum Valid Angle.<br/>default: `-180` |
| angle_max     | float | Maximum Valid Angle.<br/>default: `180` |
| range_min     | float | Minimum Valid range.<br/>default: `0.1` |
| range_max     | float | Maximum valid range.<br/>default: `64.0` |
| frequency     | float | Set Scanning Frequency.<br/>default: `10.0` |
| invalid_range_is_inf     | bool | Invalid Range is inf.<br/>true -- inf.<br/>false -- 0.0.<br/>default: `false` |
