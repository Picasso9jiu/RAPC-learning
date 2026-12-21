# 实验二：圆柱空间内的车臂协同焊接

本实验复用实验一的统一车臂模型：

- 四轮伺服差速小车；
- 六自由度机械臂；
- torch 和显式 TCP；
- PlaCo 自动添加的六自由度 floating base。

## 场景

圆柱轴线沿世界坐标 `X` 轴：

- 长度：`30 m`；
- 内壁半径：`4 m`；
- 轴线高度：`z = 4 m`；
- 目标焊缝：`x = 0` 截面上的完整圆周；
- TCP 目标圆离内壁保持 `100 mm`，目标圆半径为 `3.9 m`。

小车从 `x = -3 m` 的圆柱底部出发。运动分成四个阶段：

1. `approach`：沿圆柱轴向接近焊缝，但停在焊缝截面的 `-X` 一侧；
2. `align`：在同侧用 `1.2 s` 原地转向，使车头与圆周切向一致；
3. `engage`：取消中间绕行点，TCP 在 `1.5 s` 内从车体右侧直接平滑到达目标圆；
4. `weld`：小车沿偏置支撑圆爬壁，TCP 在车体右侧同步跟踪完整焊缝。

四个 `WheelTask` 在每个控制周期分别使用当前轮点处的圆柱切平面。
由于刚性底盘前后轮距为 `0.68 m`，程序会根据当前圆柱半径自动计算
弦高补偿，避免把平底盘直接压入曲面。

TCP 与车体采用不同轨迹：

- 小车从 `x=-3 m` 接近到 `x=-0.55 m`，全程不跨越 `x=0` 目标截面；
- 对准后，车体局部右侧 `-Y` 指向世界 `+X`，目标焊缝始终位于车体右侧；
- 小车中心沿 `x=-0.55 m`、半径约 `3.636 m` 的支撑圆运动；
- TCP 沿半径 `3.9 m` 的目标圆运动；
- 小车与 TCP 的圆周角相同，不再跨过焊缝后回转，也不让 TCP 从右侧摆到车体中间；
- TCP 的车体局部 `Y` 坐标始终小于 `-0.325 m`，即始终在底盘右边界之外；
- `arm_link4` 和 `arm_link5` 也使用右侧引导目标，避免机械臂穿越车体；
- 程序对机械臂中心线与带 `50 mm` 连杆裕量的底盘包围盒执行逐帧净空检查。
- 肩、肘、腕三个有效弯曲位置每 `1 ms` 检查一次，距共线状态至少保持 `15°`；
- `joint5` 在伸向焊缝时平滑偏置到弯曲姿态，避免腕部两根滚转轴重合。

`joint4` 和 `joint6` 是沿连杆轴布置的滚转关节，其相邻几何段按模型设计本来
共线，不能把滚转角为零直接当作奇异。实验检查的是会导致肩部伸直、肘部
伸直/折叠和腕部滚转轴重合的三个有效弯曲角。

采用当前实验一的后置机械臂安装位置时，`20 mm` 离壁目标会迫使腕部穿过
车头上角，因此本实验默认使用 `100 mm`。若需要真实焊接距离，应前移机械臂
安装座或修改臂型，而不是只减小该参数。

## 圆柱与轨迹参数调整

参数集中在
[`vehicle_arm_volume_experiment.cpp`](vehicle_arm_volume_experiment.cpp)
文件顶部的 `Cylinder and seam parameters` 和
`Vehicle geometry and phase timing` 两组常量中：

| 参数 | 当前值 | 作用 |
|---|---:|---|
| `kCylinderLength` | `30.0` | 圆柱轴向长度，单位 m |
| `kCylinderRadius` | `4.0` | 圆柱内壁半径，单位 m |
| `kSeamX` | `0.0` | 目标圆所在的径向截面，即世界 X 坐标 |
| `kStartX` | `-3.0` | 小车初始世界 X 坐标 |
| `kVehicleToSeamRightOffset` | `0.55` | 小车支撑圆与焊缝截面的轴向距离；对准后即焊缝在车体右侧的横向距离 |
| `kTcpStandOff` | `0.10` | TCP 目标圆相对内壁向圆心方向的距离 |
| `kWeldAngularSpeed` | `0.28` | TCP 绕圆柱轴运动的角速度，单位 rad/s |
| `kTcpStartLeadAngle` | `0.0` | 焊接开始时 TCP 相对小车的圆周超前角；默认同角度以保持纯右侧关系 |
| `kTcpEndLeadAngle` | `0.0` | 焊接结束时的超前角；默认同上 |
| `kNominalBaseSurfaceClearance` | `0.35` | 平面条件下底盘中心到轮接触面的高度 |
| `kHalfWheelbase` | `0.34` | 半轴距，用于自动计算圆柱弦高补偿 |
| `kArmChassisMargin` | `0.05` | 底盘包围盒外扩量，近似机械臂连杆半径 |
| `kMinimumArmBendAngle` | `15°` | 肩、肘、腕相对共线状态的最小安全夹角 |
| `kApproachDuration` | `4.0` | 接近阶段时间 |
| `kAlignDuration` | `1.2` | 转向对准时间 |
| `kEngageDuration` | `1.5` | TCP 从右侧准备位直接到达焊缝的时间 |

圆柱底部固定在 `z=0`，因此轴线高度自动等于 `kCylinderRadius`。修改半径后，
圆柱轴线、目标圆、底盘支撑圆和轮距弦高补偿都会自动重新计算。

若修改 `kVehicleToSeamRightOffset`、`kTcpStandOff` 或超前角，应重新运行程序并确认
两项 `[side]`、`[clearance]`、TCP、底盘和轮接触检查全部为 `PASS`。

## 构建和运行

从仓库根目录执行：

```bash
cmake -S . -B build -DPLACO_BUILD_EXPERIMENTS=ON
cmake --build build --target vehicle_arm_volume_experiment -j8
./build/vehicle_arm_volume_experiment \
  experiments/vehicle_arm/vehicle_arm.urdf \
  experiments/vehicle_arm_volume/vehicle_arm_volume_trajectory.json
```

程序只有在以下检查全部通过时才返回零：

- 小车到达焊缝同侧的偏置支撑轨迹；
- 小车全程不跨越目标焊缝截面；
- TCP 全程保持在车体右侧；
- 小车到达圆柱顶部，证明发生爬壁；
- TCP 跟随完整圆形焊缝；
- 底盘完成完整内壁圆周；
- 四轮圆柱接触残差合格；
- 机械臂确实进行了补偿运动；
- 肩、肘、腕三个有效弯曲角全程不小于安全阈值；
- 机械臂和 TCP 全程位于底盘保护包围盒之外。

## 可视化

一键构建、仿真和播放：

```bash
./experiments/vehicle_arm_volume/run_visualization.sh
```

默认以四倍速度循环播放。只播放一次或修改速度：

```bash
./experiments/vehicle_arm_volume/run_visualization.sh --once --speed 8
```

仅验证 URDF 和轨迹文件，不启动 Meshcat：

```bash
/home/jh/miniconda3/envs/placo_env/bin/python -B \
  experiments/vehicle_arm_volume/visualize.py \
  --trajectory experiments/vehicle_arm_volume/vehicle_arm_volume_trajectory.json \
  --check
```

显示内容包括：

- 半透明圆柱、两端圆环和纵向参考线；
- 橙色完整目标焊缝；
- 紫色偏置小车支撑圆；
- 小车实际/目标路径；
- TCP 实际/目标路径和移动目标点；
- 完整车体、车轮、机械臂、焊枪和 TCP。

## 当前边界

这是理想运动学实验：爬壁能力由 floating base 和轮约束表达，尚未加入
吸附力、重力裕量、轮胎摩擦、驱动力矩、焊接速度、激光传感器噪声及硬件延迟。
这些内容应在后续动力学和闭环跟踪实验中单独验收。
