# RML63-B 六轴几何复核

## 对照依据

[睿尔曼 RML63 参数](https://develop.realman-robotics.com/robot/robotParameter/RML63OntologyParameters/) 给出 II 型的 d1 为 172 mm，III 型为 162.5 mm。B 型标准法兰的 d6 为 115.1 mm。旧 BZ-00 装配引用了 `RML63II-B_robot_model.step`。现场铭牌为 RML63-B，示教器版本页显示 RML63III-BI，控制器软件 V1.7.0，算法 V1.5.2，动力学模型版本 2。与同一时刻六轴角度和工具位姿的核算结果一致，采用 III-B 公称模型。铭牌本体质量 10.2 kg，有效负载 3.0 kg。这两个数不能确定各连杆惯量或当前工具的实际质量与质心。

[示教器静止样本](../../src/system/robot_description/test/data/rml63_iii_b.json) 用于离线复核。工作系为机械臂 Base，工具为 Abc。关节角单位为度，位姿用毫米和弧度。参考姿态为固定轴 RPY，旋转矩阵为 Rz Ry Rx。仅在比较时假设 `tool0` 与 `Arm_Tip` 重合，再右乘 [Abc 变换](../../src/system/robot_description/config/assembly_calibration.yaml)。工具偏移在法兰局部坐标系中，不能沿底盘轴直接相加。

| 对照项 | X / mm | Y / mm | Z / mm | 与示教器位置差 / mm |
|---|---:|---:|---:|---:|
| 示教器 Base 下的 Abc | −589.450 | −37.054 | 142.042 | — |
| II-B 公称 MDH | −589.458 | −37.047 | 151.545 | 9.503 |
| III-B 公称 MDH | −589.458 | −37.047 | 142.045 | 0.011 |
| 修正前 CAD，按 III 型对齐 | −589.287 | −37.337 | 143.638 | 1.629 |
| 现行 URDF，直接使用关节角 | −589.458 | −37.047 | 142.045 | 0.011 |

修正后姿态角差约 0.049°。这一组数字衡量模型相对于示教器显示值的一致性。它不能确定实机定位精度、绑扎点、底盘到控制器的真实安装变换或 J6 圈数。未修改控制器、硬件限位或实机标定开关。

## 坐标约定

- 实机已确认底座直接贴合托板，未加垫片。底盘 `base` 下的 `rml63_base_nominal` 原点为 (220.5, 0, −114.2) mm，偏航 π。J1 仍在原孔轴上。J2 肩高为 −114.2 + 162.5 = 48.3 mm。相对保留旧肩高的版本，整臂和末端整体下移 9.2 mm。该位移只在安装基准处计入一次。
- 采用[睿尔曼官方 Humble 模型](https://github.com/RealManRobot/ros2_rm_robot/blob/5f6c295d4f181c8428302e211e9cb53a4c3983bf/rm_description/urdf/rml_63.urdf.xacro)的 `base_link_III` 和标准 `Link6`。网格采用官方连杆局部坐标。见[来源和哈希](../../src/system/robot_description/meshes/rml63/realman-source.json)及[授权与分色说明](../../src/system/robot_description/meshes/rml63/RealMan-NOTICE.md)。
- 整机中用 `rml63_base_nominal` 表示机械臂安装座，避免和移动平台的 `base_link` 混淆。第一轴直接连接该固定座。所有关节使用官方零位、弧度、局部 +Z 和父子关系，π 和 π/2 使用双精度值，避免厂商 Xacro 中四位小数的累计舍入差。d4 为 405 mm，d6 为 115.1 mm。
- SDK 驱动发布的六轴位置与 URDF 数值一致。旧项目以 CAD 导出姿态为零位，迁移外部记录或轨迹时，仅替换名称会导致姿态错误。请使用厂商坐标重新核对全部轨迹。硬件地址、权限和限位仍由原驱动及控制器管理。

| 关节 | 子连杆 | 父坐标系中的原点 / mm | 官方 Xacro 范围 / rad |
|---|---|---|---|
| joint1 | link1 | 0, 0, 162.5 | −3.106 ～ 3.106 |
| joint2 | link2 | −86, 0, 0 | −3.106 ～ 3.106 |
| joint3 | link3 | 380, 0, 0 | −3.106 ～ 2.5307 |
| joint4 | link4 | 69, −405, 0 | −3.106 ～ 3.106 |
| joint5 | link5 | 0, 0, 0 | −3.106 ～ 3.106 |
| joint6 | link6 | 0, 115.1, 0 | −6.28 ～ 6.28 |

## 动力学与适用范围

采用[官方 RML63III 连杆动力学参数表](https://develop.realman-robotics.com/robot/robotParameter/RML63OntologyParameters/)中标准 B 末端一列。六个运动连杆依次为 1.598、2.990、1.357、1.864、1.023、0.107 kg，合计 8.939 kg。固定底座、相机、安装板和枪体另计。未用铭牌 10.2 kg 减去活动连杆质量来推算底座，也未把示教器的 3 kg 重复添加到末端。

官方 Xacro 对第四连杆质心 Z 写为正 0.2362 m，参数表为负 236.2 mm，官方第四连杆网格 Z 范围约为 −345.8 至 +29.6 mm。本项目采用与几何一致的负值。表中惯量关于 MDH 局部原点，以 kg·mm² 计。先用平行轴定理移到各自质心，在原有 MDH 轴向上换成 kg·m²。完整过程和原始数值见[惯量复核脚本](../../tools/diagnostics/rml63_inertials.py)。

Gazebo Classic 转换会裁掉无惯量中间座下的活动分支。固定座使用官方 III 型 Xacro 的 1.1 kg 和惯量，按平行轴定理从旧底盘集总惯量扣除该项。两者合计仍为 16.52333768 kg，重心与合成惯量不变。该拆分仅为仿真参数，未实测称重。

预览和静态模型采用官方 Xacro 的 3.14 rad/s 与上述角度范围。启用仿真控制或固定座物理检查时限速至 1 rad/s。关节 effort 依次取 60、60、30、30、10、10 N·m。只读 `arm_joint_profile:=controller` 按未舍入的公称角度显示，允许 J6 达到 ±360°，该模式禁用仿真运动控制。安装角与工具姿态见[末端装配](RML63-D435i.md)。

如需单独检查固定底座模型，可在已加载工作区的终端生成带重力、自碰和碰撞体的文件。该命令仅生成文件。

```bash
share=$(ros2 pkg prefix --share robot_description)
xacro "$share/urdf/robot.urdf.xacro" arm_physics:=true use_robot_collision:=true > /tmp/grobot-arm-check.urdf
check_urdf /tmp/grobot-arm-check.urdf
gz sdf -p /tmp/grobot-arm-check.urdf > /tmp/grobot-arm-check.sdf
```

诊断模式将底盘固定到 world，在六个臂段上启用重力和自碰。默认导航仿真沿用运动学模式。碰撞体包住外形，可能产生保守的碰撞报告。关节在限位内仍有可能与机箱发生碰撞。未验证全关节空间或实机运动轨迹。末端附件惯量、关节阻尼和摩擦仍待实测。

## 验证和复现

[检查脚本](../../tools/diagnostics/rml63_model_check.py) 读取 URDF 的名义基准，直接使用同一组关节角对照公称 III-B。模型零位、显示 HOME 与固定随机种子的 1,000 组姿态下，法兰位置差均低于 1e−7 mm，角度差均低于 1e−7°。这些数字仅用于检验坐标变换的数学一致性。随机姿态没有进行碰撞筛选。

[结果文件](RML63-model-audit.json) 还包括官方 III-B Xacro 各轴局部变换对照。原点一致，单轴旋转最大差约 0.000666°。以下命令在项目根目录执行，依赖 NumPy、SciPy 和 PyYAML。模型检查脚本的第二个路径可省略，提供时需要 Xacro 和官方 Humble 的 rm_description 目录。

```bash
python3 -B tools/diagnostics/rml63_model_check.py src/system/robot_description
python3 -B tools/diagnostics/rml63_inertials.py src/system/robot_description
python3 -B tools/diagnostics/rml63_model_check.py src/system/robot_description /path/to/rm_description
python3 -B -m pytest -p no:cacheprovider -q src/system/robot_description/test
```

[回归测试](../../src/system/robot_description/test/test_rml63_kinematics.py) 独立使用闭式 MDH 矩阵，核验展开后的 Xacro 和示教器样本。机械臂安装与工具标定需另行核对多个姿态下的同步关节角、Base 位姿和有效工具，确认安装基准和标定结果后才可设置 verified。
