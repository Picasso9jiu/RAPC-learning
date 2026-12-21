# RAPC-learning

RAPC-learning 是 **Robotic Arm Planning and Control Learning** 的缩写。本仓库用于记录机械臂规划控制的学习过程，基础工程来自 PlaCo 的车臂协同项目。

当前学习方式是先用小实验理解基础概念，再回到 PlaCo 原工程阅读实现。学习内容包括末端目标、正运动学、雅可比、数值逆运动学、关节约束、轨迹时间参数化、碰撞检测、姿态选择和扰动补偿。后续会继续分析 PlaCo 的 `KinematicsSolver`、车轮任务、末端任务和二次规划实现。

## 目录说明

| 路径 | 内容 |
| --- | --- |
| `Placo/` | PlaCo 源码、文档、URDF 模型和车臂实验 |
| `arm_ik_demo.py` | 固定底盘的末端逆运动学练习 |
| `arm_collision_demo.py` | TCP 保护球和盒子的碰撞检测练习 |
| `arm_disturbance_demo.py` | 单帧底盘偏移补偿练习 |
| `arm_tracking_demo.py` | 连续底盘运动、反馈延迟、位置预测和关节限速练习 |
| `机械臂仿真学习笔记.md` | 学习路线、实验过程、知识点和源码阅读记录 |

根目录下由脚本生成的 JSON 轨迹和回放文件没有纳入 Git。运行对应脚本后会在本地重新生成。`Placo` 目录中原项目自带的示例轨迹文件属于工程样例，仍保留在仓库中。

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

## Windows 端安装 Meshcat 依赖

如果工作区已有 `.venv-meshcat`，可以直接使用。没有时可以创建一个 Windows 虚拟环境：

```powershell
cd D:\EAI\RPC
py -3.12 -m venv .venv-meshcat
.\.venv-meshcat\Scripts\python.exe -m pip install numpy meshcat scipy
```

## 运行学习脚本

### 1. 生成固定底盘的逆解轨迹

```powershell
cd D:\EAI\RPC
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B /mnt/d/EAI/RPC/arm_ik_demo.py'
```

脚本会生成 `arm_ik_trajectory.json`。

### 2. 用 Meshcat 回放逆解轨迹

```powershell
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\arm_ik_trajectory.json --speed 0.5
```

打开终端打印的 `Viewer URL`。

### 3. 运行碰撞检测练习

先生成 `arm_ik_trajectory.json`，再运行：

```powershell
.\.venv-meshcat\Scripts\python.exe -X utf8 .\arm_collision_demo.py --view
```

### 4. 运行单帧扰动补偿练习

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B /mnt/d/EAI/RPC/arm_disturbance_demo.py --export-replay'
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\arm_disturbance_replay.json
```

脚本会生成 `arm_disturbance_replay.json`。

### 5. 运行连续跟踪和反馈延迟练习

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B /mnt/d/EAI/RPC/arm_tracking_demo.py'
```

导出指定回放时，例如：

```powershell
wsl.exe -d Ubuntu -- bash -lc '~/miniconda3/envs/placo_rpc/bin/python -B /mnt/d/EAI/RPC/arm_tracking_demo.py --export-replay bounded'
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\arm_tracking_bounded_replay.json
```

## 复跑原 PlaCo 车臂直线实验

原工程实验需要先在 WSL 中配置 PlaCo 的 C++ 依赖。项目自带的一般说明见：

```text
Placo/README.md
Placo/experiments/vehicle_arm/README.md
```

当前本机已经验证过一套独立编译环境，使用 Eigen 3.4 和 Pinocchio 3.8。编译完成后，可以这样运行：

```bash
export LD_LIBRARY_PATH="$HOME/.cache/placo-rpc-env/lib"
"$HOME/.cache/placo-rpc-build-eigen3/vehicle_arm_experiment" \
  /mnt/d/EAI/RPC/Placo/experiments/vehicle_arm/vehicle_arm.urdf \
  /mnt/d/EAI/RPC/placo_vehicle_arm_baseline.json
```

程序会生成 `placo_vehicle_arm_baseline.json`。

然后在 Windows 端回放：

```powershell
.\.venv-meshcat\Scripts\python.exe -u .\Placo\experiments\vehicle_arm\visualize.py `
  --trajectory .\placo_vehicle_arm_baseline.json --speed 0.25
```

该实验内部每 1 ms 求解一次，每 10 个求解步导出一帧。程序会检查统一车臂模型、车轮运动、机械臂补偿、TCP 跟踪、底盘平面运动和车轮约束闭合。

## 学习进度

学习路线和实验记录在[机械臂仿真学习笔记](机械臂仿真学习笔记.md)中维护。

第一周主要通过小实验了解基础概念和基本仿真流程。下一阶段从 PlaCo 车臂直线实验开始，沿主循环阅读目标更新、`WheelTask`、`FrameTask`、`KinematicsSolver`、关节限位、速度限位和二次规划。

