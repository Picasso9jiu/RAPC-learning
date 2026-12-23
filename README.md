# RAPC-learning(Robotic Arm Planning and Control Learning)

本仓库用于记录机械臂规划控制的学习过程，基础工程来自 PlaCo 的车臂协同项目。

前期用小实验认识正运动学、逆运动学、限位、碰撞检测和扰动补偿。现在沿 PlaCo 原工程复现整套任务，再用自编仿真验证各环节。

## 目录说明

| 路径 | 内容 |
| --- | --- |
| `Placo/` | PlaCo 源码、文档、URDF 模型和车臂实验 |
| [demos/basics/](demos/basics) | 逆运动学、球盒碰撞检测、底盘偏移补偿和连续跟踪四个基础练习 |
| [demos/workflows/](demos/workflows) | L 形轨迹练习，串起目标生成、逆解、误差检查和回放 |
| [机械臂基础概念与小实验笔记](机械臂基础概念与小实验笔记.md) | 按知识点查找基础练习、参数和实验现象 |
| [机械臂任务流程复现笔记](机械臂任务流程复现笔记.md) | 按场景记录原工程复现、自编仿真和后续学习路线 |

运行脚本会在仓库根目录的 `.cache/` 生成 JSON 轨迹和回放文件。基础练习中的碰撞、扰动和连续跟踪读取逆解脚本生成的 `.cache/arm_ik_trajectory.json`。L 形轨迹可以独立生成。`Placo/` 自带的示例轨迹也可以直接用于回放。

两个作为背景资料的 Word 文档不放入仓库。

## 运行环境

当前流程分为两个部分：

- WSL 2 Ubuntu 用于运行 Pinocchio 逆解脚本和编译 PlaCo C++ 实验
- Windows Python 和 Meshcat 用于浏览器回放

学习脚本使用的机器人模型是：

```text
Placo/experiments/vehicle_arm/vehicle_arm.urdf
```

请保留这个相对路径。脚本会根据仓库根目录定位 URDF。

主要依赖包括：

- WSL 中的 Python 3.10
- Pinocchio
- NumPy
- SciPy
- Windows 端的 Meshcat
- CMake、Ninja、C++17 编译器、Eigen、eiquadprog、JSONCPP、Boost 和 PlaCo 的其他编译依赖

### WSL 中配置学习脚本的 Python 环境

如果已经有 `placo_rpc` 环境，可以直接运行下方的实验。首次配置时，在已安装 Conda 的 WSL Ubuntu 中创建环境。

```bash
conda create -n placo_rpc -c conda-forge python=3.10 pinocchio=3.8 numpy scipy
```

下方命令假定 Conda 安装在 WSL 用户目录的 `~/miniconda3`。安装在其他位置时，替换命令中的 Python 路径即可。

## Windows 端安装 Meshcat 依赖

如果工作区已有 `.venv-meshcat`，可以直接使用。没有时可以创建一个 Windows 虚拟环境：

```powershell
py -3.12 -m venv .venv-meshcat
.\.venv-meshcat\Scripts\python.exe -m pip install numpy meshcat scipy
```

## 运行学习脚本

先在 Windows PowerShell 中进入克隆后的仓库根目录，再执行下面的命令。WSL 命令中的脚本路径也相对于这个目录。

### 1. 生成固定底盘的逆解轨迹

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B demos/basics/arm_ik_demo.py'
```

脚本会生成 `.cache/arm_ik_trajectory.json`。

### 2. 用 Meshcat 回放逆解轨迹

```powershell
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\.cache\arm_ik_trajectory.json --speed 0.5
```

打开终端打印的 `Viewer URL`。

### 3. 运行碰撞检测练习

先生成 `.cache/arm_ik_trajectory.json`，再运行：

```powershell
.\.venv-meshcat\Scripts\python.exe -X utf8 .\demos\basics\arm_collision_demo.py --view
```

### 4. 运行单帧扰动补偿练习

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B demos/basics/arm_disturbance_demo.py --export-replay'
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\.cache\arm_disturbance_replay.json
```

脚本会生成 `.cache/arm_disturbance_replay.json`。

### 5. 运行连续跟踪和反馈延迟练习

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B demos/basics/arm_tracking_demo.py'
```

导出指定回放时，例如：

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B demos/basics/arm_tracking_demo.py --export-replay bounded'
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\.cache\arm_tracking_bounded_replay.json
```

### 6. 运行自编的 L 形轨迹

底盘固定，枪尖先抬高 5 cm，再沿世界坐标系 `+Y` 横移 5 cm。枪身默认保持初始朝向，可以用 `TOOL_TILT_DEGREES` 做偏角对照。脚本直接加载 URDF 和设定的初始关节角，生成 `.cache/arm_l_path_trajectory.json`。

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B demos/workflows/arm_l_path_demo.py'
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py --trajectory .\.cache\arm_l_path_trajectory.json --speed 0.5
```

在终端比较拐角和终点的枪尖位移，再打开 `Viewer URL` 看枪尖怎样换方向。 [练习与阅读顺序](机械臂任务流程复现笔记.md#自编仿真枪尖走一条-l-形轨迹)

## 复跑原 PlaCo 车臂直线实验

原工程实验需要先在 WSL 中配置 PlaCo 的 C++ 依赖。项目自带的一般说明见：

```text
Placo/README.md
Placo/experiments/vehicle_arm/README.md
```

当前本机已经验证过一套独立编译环境，使用 Eigen 3.4 和 Pinocchio 3.8。以下命令使用本机已有的构建目录和依赖目录。编译完成后，在 WSL 中进入仓库根目录执行。

```bash
mkdir -p .cache
export LD_LIBRARY_PATH="$HOME/.cache/placo-rpc-env/lib"
"$HOME/.cache/placo-rpc-build-eigen3/vehicle_arm_experiment" \
  Placo/experiments/vehicle_arm/vehicle_arm.urdf \
  .cache/placo_vehicle_arm_baseline.json
```

程序会生成 `.cache/placo_vehicle_arm_baseline.json`。

然后在 Windows 端回放：

```powershell
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\.cache\placo_vehicle_arm_baseline.json --speed 0.25
```

该实验内部每 1 ms 求解一次，每 10 个求解步导出一帧。程序会检查统一车臂模型、车轮运动、机械臂补偿、TCP 跟踪、底盘平面运动和车轮约束闭合。

## 学习进度

已生成车臂直线、圆柱内壁和 L 形实验的基线轨迹，也完成了 L 形轨迹的枪尖净空、用时和偏角对照。下一步在同一条 L 形轨迹上验证工件偏移补偿，再用 PlaCo 搭建平面喷涂场景。 [任务流程学习路线](机械臂任务流程复现笔记.md#学习路线)

