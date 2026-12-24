# BZ-00 移动底盘装配与联动

[整机 Xacro](../../src/system/robot_description/urdf/robot.urdf.xacro) 以 `base` 为根。两侧滑架同步横移，四个电动推杆同步升降。沿用原关节名和模型零位。文中方位沿用 STEP 的装配视角，前方为 +X，左侧和右侧分别在 −Y 和 +Y。Studio 和 Gazebo 的行走命令约定为沿 +Y 前进、沿 +X 右移。实机正负方向仍需核对。

| 组件 | 模型约束 | 文件 |
|---|---|---|
| 平台、承托板、横梁、轮架、电机、减速器及固定传动件 | 固定在底盘，`bz_platform` 汇总固定件 | [chassis_equipment.xacro](../../src/system/robot_description/urdf/components/chassis_equipment.xacro) |
| 3 个 PM-T45-P、3 个 CX-441 | 各自保留固定的安装坐标系和朝向，未模拟电信号 | [chassis_equipment.xacro](../../src/system/robot_description/urdf/components/chassis_equipment.xacro) |
| 4 个滚轮 | `J-lun1` 至 `J-lun4` 分别带动对应的轴和从动带轮，皮带和电机端带轮固定显示 | [base.xacro](../../src/system/robot_description/urdf/components/base.xacro) |
| 2 个滑架、带夹、挡片和 4 个推杆外壳 | 共享 `J-DG1`，沿 +X 横移，仿真范围 −100 至 +100 mm | [binding_mechanism.xacro](../../src/system/robot_description/urdf/components/binding_mechanism.xacro) |
| 4 根活动杆、2 块脚板和 4 块延伸板 | 随滑架横移，共享 `J-qigang`，沿 −Z 伸出，仿真范围 0 至 100 mm。模型零位露杆约 20 mm | [binding_mechanism.xacro](../../src/system/robot_description/urdf/components/binding_mechanism.xacro) |

## 默认钢筋板与运动

Gazebo 和 Studio 均采用直径 6 mm、间距 150 mm 的两层钢筋，下层钢筋底面离地 25 mm。两个短轮的槽中心在底盘系 X = 221.5 mm，沿 Y 相距 300 mm，共用同一根纵筋。Gazebo 初始底盘 X = 378.5 mm，槽中心落在世界系 X = 600 mm 的钢筋上。落轮时底盘高度约 346.251 mm。

前进时两个短轮按约 25.101 mm 的等效半径转动，两个长轮按 25 mm 转动。整根横移按根数重复支撑循环，每次滑架先预移 75 mm，推杆伸出约 52.3 mm，车体抬升 24 mm 并横移 150 mm，随后落轮并收回机构。每个循环换一根纵筋。停止时保留当前机构姿态。Studio 提供「就近落轮」，Gazebo 整根横移停在两筋之间时可按剩余距离继续或退回原筋。绕障用的小数根步仍为算法仿真。

两套仿真共享装配与名义尺寸，采用运动学演示。钢筋是场景视觉几何，未验证轮槽接触、打滑、负载或 PLC 步态。

## 整机配色

[公共材质](../../src/system/robot_description/urdf/common/materials.xacro)定义底盘和机械臂的配色。顶板与臂身共用瓷白，侧裙与关节共用石墨灰，把手与关节环共用橙色。侧面 G 标识仅作装饰。RViz 与 Studio 读取同一套颜色，光照效果由各自的渲染器决定。

在项目根目录修改材质后，使用已具备 Xacro、NumPy 和 SciPy 的环境依次更新两份 URDF 和 Studio。

```bash
python3 src/system/robot_description/tools/update_urdf.py
python3 src/system/robot_hmi/tools/rebuild_model.py
```

仅当底盘 CAD 更新时，才需要先复核 `tools/chassis_finish.py` 中的分色位置和标识区域，再运行 `python3 src/system/robot_description/tools/chassis_finish.py`。该工具从原始 `meshes/base.STL` 生成 `meshes/chassis/base_*.STL`。所有原始三角面保留在底盘坐标系中。侧标在侧板外 0.1 mm，位于原碰撞盒内。

原始 `base.STL` 含 4 根握杆、7 块耳板。左后把手外端缺少的 BZ-07 左耳板取自 STEP 第 755 号网格，作为 `bz_rear_left_handle_bracket.STL` 单独装在 `base` 上。该耳板与其他支座共用合金材质，左后把手的碰撞盒覆盖至 X = −320.1 mm。若新 CAD 已包含第 8 块耳板，应移除相应补件，避免重复。

## 查看与复现

在已构建的工作空间中选择一条显示命令。默认模式可调节底盘关节，后两种模式固定横移和升降关节，只用于观察装配。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robot_description display.launch.py
ros2 launch robot_description display.launch.py chassis_pose:=snapshot chassis_slide_mm:=-75 chassis_lift_mm:=30
ros2 launch robot_description display.launch.py chassis_pose:=step
```

`snapshot` 的示例为横移 −75 mm、向下伸出 30 mm。零位与 STEP 装配姿态有区别。仅 `step` 模式将滑架固定到 +129.175 mm、升降固定到 0 mm，复现底盘 STEP 姿态。这个位置比当前仿真上限多 29.175 mm，不能用来确定机械极限。两种固定模式都拒绝启用 `use_arm_control`。Gazebo 的 [spawn_robot.launch.py](../../src/simulation/rebar_gazebo/launch/spawn_robot.launch.py) 接受相同的三个参数。

## 与 PLC 对照

[现有 PLC 通信地址表](../../src/control/chassis_control/include/chassis_control/s7_address.h) 中，MD80 为前进距离，MD100 和 MD120 为前进与横移速度，MD150 为横移钢筋根数。MB600 和 MB610 用于横移与纵移完成握手。没有从这些字段取得滑架机械原点、正负行程或推杆行程，保留原仿真值。详见[现场核对表](../现场核对.md)。

按 CAD 尺寸，三个 PM 槽中心的 X 约为 −125.6、−0.6、124.4 mm，挡片中心在模型零位约为 +7.13 mm。对中时的理论位移分别为 −132.73、−7.73、+117.27 mm，两端对中点都超出现有仿真范围。对中位置不能直接当成开关触发位置或机械限位。

## 几何来源与范围

- 原始文件为 `BZ-00 钢筋绑扎机.STEP`，SHA-256 为 `c6f87eed5725f8088a19f662ba10306b97a5af2e8744a02e0cb7e8ab5f3a66bb`。OCCT 三角化参数为 0.07 mm 和 0.30 rad。STEP 坐标按毫米变换为 `(x, -z, y - 144.2)`。随滑架移动的 STEP 零件再沿 X 减去 129.175 mm 对齐原模型零位。导出的 STL 单位为米。
- [46 个网格的来源清单](BZ00-meshes.csv) 中 `occt_indices` 为从 0 开始的导入网格序号。25 个固定与轮组网格取自 STEP，21 个运动机构网格来自原模型分件和 STEP 补件。原 `DG1.STL`、`qigang.STL` 留作源文件，显示时只加载分件。4 个重复的紧固件仅随脚板运动。
- 原装配中两侧 CX-441 线尾与支架约有 2.7 mm 的局部重叠。简化杆半径 10 mm，套筒出口内半径约 9.16 mm，模型中有内部重叠。需结合实物复核。没有逐件复原所有螺栓、轴承内部或柔性线缆。
- 保留原集总质量和惯量。碰撞体为简化几何。底盘关节在现有 ros2_control 配置中只提供状态接口，Gazebo 整机位移仍由原有仿真逻辑处理。这些几何变更不提供真实步态、受力或防碰撞验证。
- [离线测试](../../src/system/robot_description/test/test_bz00_chassis.py) 检查 9 组横移与升降组合、固定预览、非法输入、传感器位置、轮轴和网格。装有 Gazebo Classic 命令行时还会核对 SDF 导出后的网格与活动关节。
