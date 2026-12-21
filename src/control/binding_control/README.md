# MOD880 绑扎控制

当前现场只有触发位 **M62.0**。上层控制程序决定发起时刻，PLC 定时将该位清零。ROS 不定时发枪，不清零，也不将信号回落当作绑扎成功。系统没有枪的忙、完成或故障回授。没有上层请求时，读取到低电平不会触发动作。

## 接入位置

- `binding_control` 提供状态机、ROS 接口和内存模拟器。实机逻辑嵌入已有的 `chassis_control/s7_plc_bridge`，与底盘共用同一 Snap7 客户端和串行执行器。不要并行启动第二个桥。
- [配置模板](config/binding.yaml) 默认关闭。全量构建提供该接口。仅底盘构建关闭绑扎支持，手动和自动底盘通道均拒绝旧 `cmd=6`，避免绕过绑扎检查。
- 独立手动桥的 `binding_config` 启动参数可读取单独的 YAML。整机使用原有 `real_robot.yaml` 时，将模板中的 `binding` 子树放在同一个 `s7_plc_bridge.ros__parameters` 下。不要将底盘及相机的 IP 当作机械臂的 IP。
- 当前设备对应 `mode=trigger_only`、`protocol=plc_timed_reset`。仅在核实设备地址、置位逻辑、回落时序、机械动作与独立联锁后允许启用 `verified`。请保持共用地址表中的命令 6 为 M62.0。两个启用条件缺一时不会写枪。型号、许可和位址是启动期配置，重启桥才会重新读取。

## 单点模式

通过 `/binding/state` 订阅 [BindingState](../../system/robot_interfaces/msg/BindingState.msg)，通过 `/binding/command` 调用 [Bind](../../system/robot_interfaces/srv/Bind.srv)。请求必须带当前状态的 `mode` 作为 `target`，并原样带回 `session_id`。实机和模拟器目标不同。单点操作必须有当次人工核对，不能将 `operator_confirmed` 固定为真或用定时器代填。

| 操作 | 请求号与前提 | 结果 |
|---|---|---|
| INITIALIZE = 4 | 桥启动、读数失效或独占权丢失后，编号 0，核实上次结果、机构已停、区域清空且 M62.0 为低 | 解除初始锁定，无 PLC 写入 |
| START = 1 | 本会话内递增的非零编号。人工确认底盘停稳、臂已到位及作业许可。桥空闲、没有未用完的底盘设定值且触发位为低 | 仅调用一次 S7WLBit 置位，进入 UNCONFIRMED |
| CONFIRM = 2 | 使用本次编号。现场确认实际结果、工具已离开危险位置且触发位已回落 | 记为 OPERATOR_CONFIRMED 并解除本次占用，不代表 PLC 回报成功 |
| ACKNOWLEDGE = 3 | 仅处理本次编号的本机锁存故障。先查明故障、确认现场状态和低电平 | 只解除上位机故障锁，不写 PLC |

`accepted` 表示本次请求受理结果。断线或写入应答丢失时，实际动作未知，禁止自动补发。服务超时后先按原编号核对状态。等待人工检查、动作未确认或故障锁定时，桥拒绝底盘新命令。底盘已有运动或待执行的设定值时，桥拒绝发枪。异常退出后重新启动单点模式必须重复初始确认。不要通过关闭绑扎模块或改为仅底盘模式绕过未结事项。

### 单点模式恢复

M62.0 可能在通信空档内经历置位和回落。读失败、断线、丢失桥独占权或写入应答未知时，原有初始核对立即失效。恢复通信并确认只有一个桥后，按以下顺序处理。

1. 若 `phase=FAULT`，先查明动作结果和机构状态。确认安全、触发位已回落后，以原故障编号发出 `ACKNOWLEDGE`。此阶段 `needs_initial_check=false`，故障锁优先，不能用初始化跳过故障确认。空闲时失联且没有故障可跳过本步。
2. 等待 `feedback_valid=true` 和 `needs_initial_check=true`。人工重新核对机构、底盘、工具和区域，确认触发位为低，以编号 0 发出 `INITIALIZE`。核对完成前底盘和绑扎命令均被阻止。
3. 这两步都不会写 PLC。桥进程未重启时，会话和已使用编号保留，后续新请求编号必须增加，不能重放上次命令。

`trigger_only=true` 时，`feedback_valid` 只表明本次触发位采样有效，其余反馈布尔字段均无现场数据。此时 `ready` 仅表示软件能够受理请求，不能证明机械臂、底盘和人员安全。仅凭一个触发位无法实现物理互锁、急停或绑扎质量判断。机械臂许可及整机任务调度应由独立的现场控制逻辑管理。

## 未来有完整点表时

预留的 `observe` 和 `hardware` 模式要求协议 `plc_self_clear_busy_done` 以及 6 个不同的高有效输入。分别为忙、完成、故障、底盘已停、机械臂到位和持续许可。允许 M、I 和 DBX 绝对位地址。不得与其他底盘寄存器占用同一字节。不同字节的读数可能跨 PLC 扫描周期。`observe` 仅读取绑扎输入，不建立绑扎命令服务。底盘桥仍按自身模式运行。

只有经过低电平预检、一个新的忙信号、忙结束、触发位复位和完成信号，才报告 SUCCEEDED。故障、超时、许可撤销等会锁定。轮询周期应与 PLC 信号保持时间一并核对。当前 PLC 不能使用此模式。不得将 MB600、MB610 底盘反馈或 Q3.1 挪作绑扎反馈。

## 模拟验证

全量构建后在工作空间根目录运行。第一条测试脚本在隔离的本机 ROS 域和随机命名空间下测试两个模拟器，不访问实机。

```bash
source ./setup.bash
python3 -B tools/check_control_mocks.py
```

单独观察模拟触发信号可启动 `ros2 launch binding_control binding_mock.launch.py`。默认模式为 `mock_trigger_only`，触发位回落由测试程序模拟，时长不代表 PLC 参数。另有 `trigger_only:=false` 的反馈模拟，可选 `outcome:=success`、`timeout`、`fault`、`disconnect` 或 `interlock`。
