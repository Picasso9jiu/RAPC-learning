# 双目标截面圆：车臂连续焊接任务 A 与 B

本项目基于 `experiments/vehicle_arm_volume`，复用统一车臂 URDF、PlaCo
floating base、四个圆柱切平面 `WheelTask`、机械臂任务、逐毫秒运动学求解、
JSON 轨迹导出和 Meshcat 回放框架。

## 场景

圆柱轴线沿世界坐标 `X` 轴：

- 圆柱范围：`x = -2 ~ 28 m`，半径 `4 m`，底部为 `z = 0`；
- 目标轨迹 A：`x = 5 m` 的截面圆；
- 目标轨迹 B：`x = 15 m` 的截面圆；
- A、B 轴向间隔严格为 `10 m`；
- TCP 与内壁保持 `100 mm`，焊接圆半径为 `3.9 m`；
- 小车轮接触区域从圆柱底部原点开始，`base_link` 初始为
  `(0, 0, base_surface_clearance)`，其 X/Y 投影严格位于原点。

## 任务阶段

1. `approach_a`：小车从 `x = 0` 沿圆柱底部前进到
   `x = 4.45 m`，位于 A 的低 X 一侧；
2. `align_a`：原地转到圆周切向；
3. `engage_a`：TCP 从运输姿态到达 A 的圆周；
4. `weld_a`：TCP 完成 A 的一整圈，小车同时沿浅螺旋支撑轨迹爬壁，
   车体中心从 `x = 4.45 m` 单调移动到 `x = 5.55 m`；
5. `lift_tcp`：小车静止，TCP 沿圆柱内法向抬升 `0.35 m`，先离开
   A 的焊缝和喷料区域；
6. `transfer_b`：小车先从 A 结束时的圆周切向转到世界 `+X`，转向和随后
   行驶期间都保持 `lift_tcp` 结束时的车体相对 TCP 位姿及抬升高度；机械臂
   关节保持不变，小车携带高位 TCP 从 `x = 5.55 m` 直驶到 B 低 X 侧
   `x = 14.45 m`；接近 B 后底盘携带左侧高位机械臂顺时针转 `90°`，TCP
   因此直接到达 B 截面的正上方，整个转场不下放 TCP；
7. `engage_b`：底盘保持顺时针切向姿态和静止，TCP 从 B 正上方直接下降到
   焊接起点，不再执行额外换侧或大圈后绕；
8. `weld_b`：从顺时针切向连续起焊，沿与 A 相反的圆周方向完成 B 一整圈，
   车体仍从 `x = 14.45 m` 单调移动到 `x = 15.55 m`。

原 `retract_a`、`restore_arm`、`turn_to_b`、`prepare_b` 和 `align_b`
均已删除，不只是隐藏或改名。A 到 B 的实际轨迹为：

```text
lift_tcp
  -> 底盘转向 +X（保持抬升后的相对 TCP）
  -> 固定抬升高度和车体相对 TCP 直驶到 B
  -> 接近 B 后顺时针转 90°（机械臂仍固定在车体左侧）
  -> TCP 被直接带到 B 正上方
  -> engage_b：垂直接近 B 焊缝
  -> weld_b
```

### 后侧换边策略

若小车直接跨过目标截面，TCP 会从底盘正下方穿过。A、B 两次焊接都在中段
让车体圆周角短暂领先 TCP。A、B 使用互为反向的局部换侧路径：

```text
A：右侧 (local Y < 0) -> 后侧 (local X < -0.5 m) -> 左侧 (local Y > 0)
B：左侧 (local Y > 0) -> 后侧 (local X < -0.5 m) -> 右侧 (local Y < 0)
```

机械臂肘部和腕部引导点同步换侧。B 起焊前复用 A 焊接终点构型的等价连续
关节分支，避免冗余 IK 在滚转关节的 `±π` 边界跳变。程序逐 `1 ms` 检查全部阶段
中机械臂中心线、焊枪和 TCP 对外扩 `50 mm` 底盘包围盒的净空，并检查肩、
肘、腕的有效弯曲角不低于 `15°`。

## 构建与运行

从仓库根目录执行：

```bash
cmake -S . -B build -DPLACO_BUILD_EXPERIMENTS=ON
cmake --build build --target multi_tasks_experiment -j8
./build/multi_tasks_experiment \
  experiments/vehicle_arm/vehicle_arm.urdf \
  experiments/multi_tasks/multi_tasks_trajectory.json
```

一键构建、仿真并回放：

```bash
./experiments/multi_tasks/run_visualization.sh
```

只做 C++ 仿真和 Python 独立验收，不启动 Meshcat：

```bash
./experiments/multi_tasks/run_visualization.sh --check
```

播放一次或调整速度：

```bash
./experiments/multi_tasks/run_visualization.sh --once --speed 8
```

## 自动验收

程序只有在下列检查全部通过时才返回零：

- A、B 间隔为 `10 m`；
- 小车从原点接近 A 的低 X 一侧；
- TCP 分别跟随 A、B 的完整圆周；
- A 完成后 TCP 先抬升 `0.35 m`，且抬升期间小车保持静止；
- 抬升后小车转到 `+X`，TCP 保持抬升后的车体相对位姿；
- 小车从 A 高 X 侧直驶到 B 低 X 侧，途中 TCP 保持抬升高度，车体相对
  位姿保持固定；
- 接近 B 后小车顺时针转 `90°`，固定在车体左侧的 TCP 被直接带到 B
  截面正上方，无额外大圈后绕；
- TCP 在到达 B 前不会下降；到达 B 后才在 `engage_b` 中下降约 `0.35 m`
  到达起焊点，随后直接进入 `weld_b`；
- 两次焊接中小车都由低 X 一侧单调移动到高 X 一侧；
- A 焊接中 TCP 从右侧经后侧到左侧，B 焊接中从左侧经后侧到右侧；
- 全部阶段中机械臂、焊枪和 TCP 均不进入底盘保护盒，防止碰撞和穿模；
- 实际焊接期间继续保持喷料避车净空；
- 四轮保持圆柱切面接触，允许刚性四轮底盘在浅螺旋上的小量无滑移残差；
- 肩、肘、腕保持奇异位形裕量。

这是理想运动学任务，未建模重力、吸附力、轮胎摩擦、热输入、真实喷料锥、
传感器误差和执行器延迟。
