"""用球和盒子学习碰撞检测。

读取已保存的 TCP 实际位置，对每一帧求球心到盒子的最近距离。
判定完成后输出接触帧，使用 --view 可以查看其中一帧。
"""

import argparse
import json
from pathlib import Path

import numpy as np


# 输入是同目录下由逆解脚本保存的轨迹，坐标和长度的单位都是米。
TRAJECTORY = Path(__file__).resolve().with_name("arm_ik_trajectory.json")
TCP_RADIUS_METERS = 0.02
BOX_SIZE = np.array([0.10, 0.10, 0.08])  # 盒子沿世界 X、Y、Z 方向的全长。
OBSTACLE_X_OFFSET_METERS = 0.06999  # 0.0 把盒子放在竖直路径上，0.15 将盒子沿 X 移开。


def show_scene(positions, box_center, collisions):
    # 只有 --view 才加载 Meshcat。这里用已算出的检测结果来选画面和颜色。
    import meshcat
    import meshcat.geometry as geometry
    from meshcat.transformations import translation_matrix

    viewer = meshcat.Visualizer()
    viewer["obstacle"].set_object(
        geometry.Box(BOX_SIZE),
        geometry.MeshLambertMaterial(color=0xE59A37, opacity=0.55),
    )
    viewer["obstacle"].set_transform(translation_matrix(box_center))
    # positions 每行是一个 [x, y, z]。Meshcat 的画线接口需要把每个点放在一列。
    viewer["tcp_path"].set_object(
        geometry.Line(
            geometry.PointsGeometry(positions.T),
            geometry.LineBasicMaterial(color=0x307DD8),
        )
    )

    # 有接触时从接触帧列表中取中间一帧，否则取整条轨迹的中间一帧。
    # 蓝线画出完整路径，球的位置和颜色只描述选中的这一帧。
    sample = collisions[len(collisions) // 2] if len(collisions) else len(positions) // 2
    color = 0xD93838 if len(collisions) else 0x269B60
    viewer["tcp"].set_object(geometry.Sphere(TCP_RADIUS_METERS), geometry.MeshLambertMaterial(color=color))
    viewer["tcp"].set_transform(translation_matrix(positions[sample]))
    input(f"打开 {viewer.url()} 查看场景。按 Enter 停止。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--view", action="store_true", help="在 Meshcat 中显示轨迹、枪尖保护球和障碍物。")
    args = parser.parse_args()

    # tcp_xyz 是用逆解得到的关节角再做正运动学算出的实际枪尖位置。
    # 第 i 行位置就是第 i 帧的球心。
    frames = json.loads(TRAJECTORY.read_text(encoding="utf-8"))["frames"]
    positions = np.array([frame["tcp_xyz"] for frame in frames])
    # 以第一帧的枪尖为参照，将盒子中心抬高 15 cm，再沿 X 偏移。
    # 每个轴上的最小和最大坐标分别是中心减半长、中心加半长。
    box_center = positions[0] + [OBSTACLE_X_OFFSET_METERS, 0.0, 0.15]
    half_size = BOX_SIZE / 2

    # 盒子的边与世界坐标轴平行，可以逐轴找最近点。
    # 球心坐标在范围内就保留，在范围外就取离它最近的边界。
    # 例如 X 小于盒子最小的 X 坐标时，最近点的 X 就取盒子的最小值。
    closest_points = np.clip(positions, box_center - half_size, box_center + half_size)
    # axis=1 表示对每一帧的三个坐标差求欧氏距离。
    # 球心在盒内时，最近点就是球心本身，距离为 0。
    center_distances = np.linalg.norm(positions - closest_points, axis=1)
    # 球半径能覆盖这段距离时，两者发生接触或重叠。等号对应刚好接触。
    # touches_box 每帧一个布尔值，flatnonzero 取出判定为 True 的帧索引。
    touches_box = center_distances <= TCP_RADIUS_METERS
    collisions = np.flatnonzero(touches_box)

    print(f"轨迹抬升 {positions[-1, 2] - positions[0, 2]:.3f} m，共 {len(frames)} 帧")
    print(f"起点接触盒子 {bool(touches_box[0])}，终点接触盒子 {bool(touches_box[-1])}")
    print(f"接触或重叠的采样帧 {len(collisions)}")
    if len(collisions):
        # 直接读取采样帧的时间，所以输出的是首次和末次检测到接触的时刻。
        first, last = collisions[0], collisions[-1]
        print(f"首次接触 t = {frames[first]['t']:.2f} s，最后一次 t = {frames[last]['t']:.2f} s")

    if args.view:
        show_scene(positions, box_center, collisions)


if __name__ == "__main__":
    main()
