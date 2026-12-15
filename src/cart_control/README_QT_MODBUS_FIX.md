# 小车移动控制说明（S7 / Snap7 真机验证版）

## 当前结论

真实小车已经用 `keyboard_control + s7_plc_bridge` 验证可以驱动轮子和导轨。当前有效通信是 Siemens S7 / Snap7，不使用旧 Modbus 执行层。

2026-10-08 现场确认：PLC 发出的一段必须走完，CMD7 不能中途停车。自动避障只能在每段发送前检查雷达，完成后再发送下一段；暂停、通信故障或超时只禁止后续段，不代表当前段已停下。

桥接节点以 `/cart_command_ack` 的 `cmd=N;ok=0/1` 确认每条参数/动作写入；实际完成通过 MB600/MB610 回读、复位后发布 `/plc_motion_complete`（`horizontal` 或 `longitudinal`）。`/cart_ready` 是只读连接与空闲检查；`/plc_motion_fault` 表示禁止后续运动，需现场确认当前段结束后处理并重启。运动中不接受新参数或新动作，不提供伪造停车服务。

## 已确认接口

| 功能 | cmd | S7 地址 | 类型 |
|---|---:|---|---|
| 绑扎钢筋 | 6 | M62.0 | BIT |
| 历史 Q3.1 命令（不能中断当前段） | 7 | Q3.1 | BIT |
| 横移前进/左 | 8 | M60.3 | BIT |
| 横移后退/右 | 9 | M60.5 | BIT |
| 纵移前进 | 10 | M50.4 | BIT |
| 纵移后退 | 11 | M50.5 | BIT |
| 纵移距离 | 12 | MD80 | REAL |
| **横移钢筋根数** | **13** | **MD150** | **DWORD** |
| 纵移速度 | 14 | MD100 | DWORD |
| 横移速度 | 15 | MD120 | DWORD |

CMD13 的 Qt 真机日志已经证明：`value=3` 会原样写成 `0x00000003` 到 MD150，不做 `3 × 150 mm` 换算。因此自动 coverage 发送的是钢筋根数。

## 2026-08-11 安全改版

`keyboard_control` 不再在启动时写入任何测试参数。历史的 `400 / 50 / 50 / 400` 已从活动启动链路删除。

```text
启动 cart_control
    ↓
只连接 PLC + 等待人工按键
    ↓
不会自动写 CMD12/13/14/15
```

自动 coverage 的任务输入是：

```text
width_m
length_m
longitudinal_speed_m_s
lateral_speed_m_s
```

纵移 CMD12 距离由区域尺寸和蛇形路径自动计算；CMD13 由路径的横移钢筋根数自动生成。

## 人工单步诊断

如果要手动测试某一条动作，所有设定值都必须由操作者明确发送；不要依赖旧 PLC 寄存器残值。

```bash
# 示例格式；请把尖括号内容替换成本次测试值
ros2 topic pub --once /cart_command cart_control/msg/CartCommand \
  "{cmd: 12, value: <纵移距离_mm>}"
ros2 topic pub --once /cart_command cart_control/msg/CartCommand \
  "{cmd: 14, value: <纵移速度_mm_s>}"
ros2 topic pub --once /cart_command cart_control/msg/CartCommand \
  "{cmd: 10, value: 0.0}"
```

横移测试：

```bash
ros2 topic pub --once /cart_command cart_control/msg/CartCommand \
  "{cmd: 13, value: <钢筋根数>}"
ros2 topic pub --once /cart_command cart_control/msg/CartCommand \
  "{cmd: 15, value: <横移速度_mm_s>}"
ros2 topic pub --once /cart_command cart_control/msg/CartCommand \
  "{cmd: 8, value: 0.0}"
```

## 只读查看运动位

`plc_scanner` 现在不会把 MD80/100/120/150 当成 odom；它们只是已知设定寄存器。

用于验证 PLC 动作位是否在执行完成后自动清零：

```bash
ros2 run cart_control plc_scanner <PLC_IP> 0 1 --watch-motion
```

它只读取：

```text
M50.4 纵移前进
M50.5 纵移后退
M60.3 横移前进
M60.5 横移后退
```

理想现场现象是 `0 → 1 → 0`。这可以作为“PLC 已完成该动作”的候选反馈，但它不能代替真实位置 `/odom`。
