# Studio 视觉中心

在其他电脑完成训练并导出兼容的 ONNX 文件。Studio 只做本地推理，无需训练源码。源码仓库不附带生产模型。若根目录含有 `runtime/` 和 `DELIVERY.sha256`，已随交付包提供推理环境和模型，请直接使用根目录的启动脚本，无需执行下方的独立安装步骤。

## 专用 RebarPose 推理

在「离线仿真 → 视觉中心」可选择「RebarPose · 钢筋交点」。「真机控制 → 视觉中心」固定使用 RebarPose 和 D435i 腕部相机。随附 FoundationStereo 许可第 3.3 节将用途限定为**非商业研究或评估**。请保留算法包中的 `LICENSE` 和 `licenses/`。双目识别输出候选工具位姿。只有仿真相机的有效点可手动选择并执行离线绑扎，识别和仿真均不向实机下发运动或写入 PLC。

| 来源 | 输入与输出 |
|---|---|
| 本地双目 · 6D | 在离线仿真中一次选中同一场景的四个文件，计算深度和六维位姿 |
| D435i 腕部相机 | 真机控制下可查看实时彩色预览。单次识别自动获取时间匹配的彩色图、左右红外图及工具位姿，输出深度与六维位姿 |
| 本地图片 | 离线仿真中读取 1280 × 720 彩色图，输出二维交点和状态。支持 PNG 或 JPEG 本地图片，最大 12 MiB |
| 仿真相机 · 双目 6D | 离线仿真的默认专用来源。同一仿真姿态下生成彩色图、左右红外图与拍摄位姿，计算深度和六维位姿 |

`two_class.onnx` 与 `single_class.onnx` 提供交点候选，后处理融合并修正中心，`local_conv.onnx` 判断绑扎状态。类别 0 表示未绑扎，类别 1 表示已绑扎。双目模式另用 `foundationstereo.onnx` 估计左右红外视差，按焦距和基线换算深度，反投影点云并配准到彩色图。随后估计交点三维位置、拟合两根钢筋方向，在基座水平面上求角平分方向并保留示教倾角。

### 仿真双目与手眼标定

点「单次识别与位姿解算」时，Studio 固定当前关节和底盘姿态，渲染 RGB（1280 × 720，焦距 900 px）与左右红外图（各 640 × 480，焦距 381 px，基线 50 mm）。这组虚拟镜头参数仅用于仿真。Studio 把三幅图、标定和拍摄位姿交给原包的 FoundationStereo 与 RebarPose 三维解算流程。输入不含渲染器深度缓冲、钢筋高度或交点真值。无有效深度时不会用预设平面补算。

「手眼标定」默认采用 URDF 相机安装位姿。要测试自己的外参，可粘贴按行排列的 4 × 4 JSON 数组，或读取含所选矩阵键的 JSON 对象。平移放在最后一列，末行为 `[0,0,0,1]`。选择 `mm` 或 `m`，对象中的可选 `unit` 必须与界面一致。

| 导入键 | 变换方向 |
|---|---|
| `T_F_C` | RGB 光学系 → 法兰 |
| `T_G_C` | RGB 光学系 → 示教器工具 Abc。Studio 根据 Abc 相对法兰的偏移换算法兰外参 |

对象可另含 `R_taught`，即机械臂 `Base` 下的 3 × 3 示教旋转矩阵，省略时使用仿真 HOME 的末端方向。单帧 `T_B_C` 随姿态变化，不能作为固定手眼外参导入。Studio 根据拍摄时的法兰位姿计算 `T_B_C = T_B_F × T_F_C`。修改标定只作用于当前页面的仿真解算，不移动虚拟镜头，也不更改 ROS 现场配置。应用后重新识别。

仿真输出的工具 `G` 原点取 CAD 钳口中心，轴向与法兰一致。`base_tcp_mm` 和 `R_B_G` 分别给出它在机械臂 `Base` 下的位置和方向。选中有效未绑扎点后，可按[仿真相机选点绑扎](../../system/robot_hmi/README.md#仿真相机选点绑扎)检查离线逆解、钳口误差及出丝结果。

### 本地双目文件组

点击「选择文件」并同时选中以下四个原始文件。不得混用不同采集的图像、标定或位姿。交付目录不带个人采集文件或现场标定值。

| 文件 | 要求 |
|---|---|
| `rgb.png` | 1280 × 720 RGB，最多 6 MiB |
| `left_ir.png`、`right_ir.png` | 各 640 × 480、8 位灰度、已经极线校正，最多各 1 MiB。核对左右顺序 |
| `geometry.json` | UTF-8，最多 256 KiB。应包含下述场景参数 |

场景参数包含 `camera`、`stereo`、`source_metadata`、`depth_settings`、`engineering_axes` 和示教姿态 `R_taught`，并须提供**拍摄时**的彩色光学坐标系到机械臂基座的齐次变换 `T_B_C` 及工具旋转 `capture_state.R_B_G`。平移用米，旋转用 3 × 3 正交矩阵。基座为 `Base`，工具可标记为 `G` 或 `Abc`，省略时按 `G` 记录。不要把现场静态标定文件直接当作场景文件。

### 现场采集

按[现场六维标定说明](../../system/robot_hmi/config/README.md)填写本机 `src/system/robot_hmi/config/pose_calibration.json`。确认 `Base` 和 `Abc`，使用 Studio 启动相机与机械臂反馈，在底盘和机械臂静止时点击「单次识别与位姿解算」。深度来自红外视差，采集不依赖 D435i 自带的深度流。

三幅图的消息时间跨度不得超过 12 ms，且须由间隔不超过 120 ms 的两次机械臂反馈包围。还要通过设备、标定、时效、工具偏移和静止检查。程序插值得到拍摄时的工具位姿 `T_B_G`。使用法兰手眼矩阵时按 `T_B_C = T_B_G × inverse(T_F_G) × T_F_C` 计算，使用工具手眼矩阵时按 `T_B_C = T_B_G × T_G_C` 计算。若标定缺失、未核验或采集条件不满足，现场六维识别不可用，不回退到二维检测，也不使用 HOME、CAD 或预存场景补算。时间窗用于筛选数据，不能证明硬件同步精度或设备已安全停稳。

### 双目结果

- 点击「深度图」查看配准后的伪彩深度，近处偏红，远处偏蓝，黑色表示无测量值。「深度 PNG」导出彩色光学坐标系 Z 值，16 位无符号毫米，0 表示缺测。算法用原始浮点深度解算。
- 点击交点或列表行查看位姿。`AVAILABLE` 为通过几何筛选的未绑扎点，`TIED` 为已绑扎点，`REJECTED` 为筛除点。只有 `AVAILABLE` 才有目标位姿并进入「位姿 CSV」。
- JSON 保留交点编号、状态、筛除原因、帧信息和有效点的 `camera_xyz_mm`、`base_tcp_mm`、`rpy_deg`、`rpy_rad`、`R_B_G`。目标 XYZ 相对机械臂基座 `Base`，姿态为 `Rz(RZ) × Ry(RY) × Rx(RX)`。CSV 同时给出度和弧度。图像请单独导出。
- `offline_only=true` 和 `physical_accuracy_verified=false` 表示结果仅适用于离线分析或模拟，包含从 ROS 真机画面计算的结果。实物枪口对准误差仍需独立验证。

### 部署位置

交付版从 `runtime/rebarpose/package/` 加载四模型和推理代码，使用 `runtime/vision-runtime-gpu/bin/python`。请使用工程根目录的 `bash start_studio.sh` 或 `bash start_studio.sh --ros`。

以下独立部署说明适用于源码版。专用包由主机管理员独立部署，默认目录为 `~/.local/share/G-Robot/rebarpose`。其中 `package/` 只放可信发行包的 `SHA256SUMS` 和清单列出的文件，`approved.sha256` 保存从可信来源核对的清单 SHA-256 值。用 `runtime/bin/python` 提供独立的 Python 3.11 和包所需的推理依赖。启动推理进程前会逐项验证文件。包中有可执行代码，不接受网页安装或替换。设置 `G_ROBOT_REBARPOSE` 可指定专用目录。若设置了自定义 `G_ROBOT_MODELS`，则也需显式指定专用目录才能启用。

## 通用 ONNX 检测模型

单个通用 ONNX 只提供二维检测，无法单独生成 6D 工具位姿或执行视觉单点绑扎。

1. 在运行服务的电脑打开 [Studio](http://127.0.0.1:8765/)，进入「离线仿真 → 视觉中心」，点击「导入独立 YOLO」。仅导入来源可信的单个 `.onnx` 文件，最大 200 MiB。
2. 在「类别映射」里按模型类别逐项选择「未绑扎」「已绑扎」「待确认」或「忽略」。确认前所有目标均计入待确认。忽略的类别从界面和 JSON 中排除。
3. 选择图像来源，点击「单次识别」。同一帧的标注、统计和目标列表会一起更新。仿真相机支持「连续识别」，停止后可导出最后一帧。

| 来源 | 使用方法 |
|---|---|
| 本地图片 | 选择单帧 PNG 或 JPEG，最大 12 MiB、1200 万像素。 |
| 仿真相机 | 在「离线仿真」进入视觉中心，使用虚拟腕部相机的 640 × 360 原图，图中不含引导标记。 |

后端为旧客户端保留 `source=ros` 彩色单帧二维接口。真机控制页面只发送 `source=ros6` 的现场识别请求。

可通过下拉框切换模型。调整置信度或 IoU 后点「应用参数」。接收模型的主机按模型保存阈值与类别映射。删除操作移除 Studio 中的模型副本与配置，保留导入前的源文件。

## 二维结果阅读与导出

默认显示小圆点，红色代表未绑扎，绿色代表已绑扎，黄色代表待确认。点击圆点或表格行可定位目标。「精简框」只在中心附近绘制角标，「完整框」显示检测范围、类别和置信度。切换样式只改变绘图方式。

- 选择「原图」后导出原图 PNG，选择标注样式后导出标注图 PNG。
- JSON 包含图像宽高、模型与来源、阈值、耗时和 `detections`。每个目标含模型类别、`state`、`score`、`box = [左, 上, 右, 下]` 和 `center = [u, v]`。坐标相对原图左上角，向右为 u 正向，向下为 v 正向，单位为像素。
- 框中心是二维位置估计。需要机械臂坐标时，请使用 RebarPose 双目流程，并核对相机内参和手眼标定。视觉中心不会自动生成运动指令或触发 PLC。

## 通用检测模型交付要求

支持符合以下接口的 YOLOv8 / YOLO11 Detect 目标检测模型。改进网络也需满足同一接口。

| 项目 | 格式 |
|---|---|
| 输入 | 单张 RGB，float32，`[1, 3, H, W]`，宽高各不超过 2048。动态宽或高按 640 处理。 |
| 输出 | 单个 float32 张量，`[1, 4+C, N]` 或 `[1, N, 4+C]`。前四项依次为输入像素下的中心横坐标、中心纵坐标、宽和高，后接 C 个类别概率。 |
| 导出 | 保留 `names` 类别元数据，类别编号从 0 连续排列。关闭内置 NMS，由 Studio 处理去重。使用标准 ONNX 算子，权重包含在同一文件内。 |

不能直接导入 `.pt`、分割或姿态模型、带外部权重或依赖自定义算子的模型。模型通过导入检查仅说明接口可用，仍需用现场图片核对类别和定位精度。

## 源码版 NVIDIA GPU 推理

使用 Linux x86_64、Python 3.11 和兼容 CUDA 12.8 的 NVIDIA 驱动时，在 G-Robot 根目录创建独立的推理环境。保留原有的 CPU 环境以便回退。仅在新环境中安装下列依赖。同一个环境不能同时安装 `onnxruntime` 和 `onnxruntime-gpu`。

```bash
gpu="$HOME/.local/share/G-Robot/vision-runtime-gpu"
python3.11 -m venv "$gpu"
"$gpu/bin/python" -m pip install -r src/perception/robot_vision/requirements-gpu.txt
"$gpu/bin/python" -m pip check
```

RebarPose 和通用检测器默认优先使用该环境，NVIDIA 库的搜索路径只在推理子进程内设置。为通用检测器显式指定的 `G_ROBOT_VISION_PYTHON` 仍然优先。仅在 Studio 没有接管硬件时重启服务。首次识别包含模型校验、创建会话等耗时，之后复用会话。关闭工作进程或切换模型会释放已加载的会话。替换专用包后应重启服务，重新校验文件。

工作进程按实际加载的执行提供程序和本次推理结果上报设备。选择 CUDA 时保留 FP32 精度，部分算子和图像后处理仍可能使用 CPU。发生 CUDA 会话加载或推理异常时，对同一帧使用 CPU 重试一次，后续帧保持 CPU 直到重新加载。查看界面设备标签的提示或导出 JSON 的 `fallback_reason`。无 GPU 环境的主机使用原有 CPU 解释器。模型、输入尺寸或校验错误仍直接报错。

## 源码版 CPU 环境安装与启动

已配置好的开发主机可直接使用现有服务。新电脑从工程根目录执行以下命令，将依赖安装到独立环境。示例适用于 Linux 或 macOS，建议使用 Python 3.11。

```bash
runtime="$HOME/.local/share/G-Robot/vision-runtime"
python3 -m venv "$runtime"
"$runtime/bin/python" -m pip install -r src/perception/robot_vision/requirements.txt
"$runtime/bin/python" src/system/robot_hmi/studio_bridge.py --offline
```

Windows PowerShell 可用以下命令启动离线服务。

```powershell
$runtime = "$HOME\.local\share\G-Robot\vision-runtime"
py -3.11 -m venv $runtime
& "$runtime\Scripts\python.exe" -m pip install -r src/perception/robot_vision/requirements.txt
& "$runtime\Scripts\python.exe" src/system/robot_hmi/studio_bridge.py --offline
```

`--offline` 支持仿真、本地图片以及配置好四模型后的仿真双目和本地双目文件组，浏览器访问上方本机地址。使用 ROS 腕部相机时请按 [Studio 说明](../../system/robot_hmi/README.md) 启动 ROS 服务。两种服务共用 8765 端口，同一时间只启动一个。

推理进程自动选择运行环境支持的设备，界面显示实际后端。随附依赖使用 CPU 版 ONNX Runtime。已有兼容的独立环境时，可在启动 Studio 前将 `G_ROBOT_VISION_PYTHON` 指向其 Python 可执行文件。模型与配置默认保存在 `~/.local/share/G-Robot/models/`，可用 `G_ROBOT_MODELS` 指定其他目录。

## 离线验证

在工程根目录用推理环境执行以下命令。测试使用合成模型验证处理流程，固定框不能用来评估实际识别效果。

```bash
"$runtime/bin/python" -B src/perception/robot_vision/test/test_vision_detector.py
"$runtime/bin/python" -B -m unittest discover -s src/system/robot_hmi/test -p test_vision.py
```
