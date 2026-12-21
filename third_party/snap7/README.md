# Snap7 项目副本

`chassis_control` 的通信桥和诊断工具使用 Snap7 的 `Cli_*` 接口。项目复用系统 ROS 2 Humble，Snap7 保留在工作空间内。无需访问最初的 `~/snap7`、安装 Python 包或修改系统库目录。

本目录选取自 [Snap7 官方源码 30f37da](https://github.com/davenardella/snap7/tree/30f37da3114024a71ba93f7fd855c680b97a406f)，保留上游源码布局、版权声明、[LGPL](lgpl-3.0.txt) 和 [GPL](gpl.txt) 文本。上游版本记录见 [HISTORY.txt](HISTORY.txt)。`COLCON_IGNORE` 避免 colcon 将 SDK 识别为 ROS 包。

| 相对路径 | 内容 |
|---|---|
| `src/` | 构建 Snap7 的核心、系统和接口源码 |
| `release/wrappers/c-cpp/snap7.h` | 两个程序引用的 C 接口头文件 |
| `build/linux/makefile` | 上游 Linux 构建规则 |
| `build/bin/linux/libsnap7.so` | 本机动态库，编译产物由 Git 忽略 |

## 何时需要重建

初次整理时复制的是 Ubuntu 22.04 x86_64 上已编译的动态库。Git 克隆不包含此文件。在新机器或新架构上请使用目标机的编译器。以下命令均从工作空间根目录执行。

```bash
# 仅在缺少动态库或需要重新构建时执行
make -C third_party/snap7/build/linux all

# 仅读取依赖信息
bash build_real.sh --check --s7-only
```

跨架构迁移时应使用没有旧目标文件与动态库的源码副本，以免 make 复用旧文件。请勿在此目录执行系统级安装。

## 构建和加载

构建脚本优先使用项目内成对的头文件和动态库。目录存在但文件不全时，脚本会指出缺失路径。只有整个目录缺失时才回退到系统路径。直接配置 CMake 时可成对指定 `SNAP7_INCLUDE_DIR` 和 `SNAP7_LIBRARY`。

选择项目副本时，CMake 将动态库安装到 `chassis_control` 安装前缀的 `lib/`，应用程序位于 `lib/chassis_control/`。普通安装通过 `$ORIGIN/..` 查找动态库。使用 `--symlink-install` 时需保留源码和构建目录。迁移项目后应在新路径重新生成 ROS 工作空间。
