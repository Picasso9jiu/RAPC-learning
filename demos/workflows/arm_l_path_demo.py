"""固定底盘，先抬升枪尖，再横移，最后导出 Meshcat 回放。

从 main() 开始阅读。每一帧先用 target_position() 算目标位置，
再用 compensate() 求关节角，最后用正运动学核对枪尖位姿。
"""

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin


# 从仓库根目录定位机器人模型和 .cache 下的输出文件。
ROOT = Path(__file__).resolve().parents[2]
URDF = ROOT / "Placo" / "experiments" / "vehicle_arm" / "vehicle_arm.urdf"
OUTPUT = ROOT / ".cache" / "arm_l_path_trajectory.json"

# 修改这组参数可以调整枪尖走多远、走多快，以及保存多少帧。
LIFT_METERS = 0.05        # 第一段沿世界 +Z 的抬升距离，单位是米。
SIDE_SHIFT_METERS = 0.05  # 第二段沿世界 +Y 的横移距离，单位是米。
SEGMENT_SECONDS = 1.0     # 每段的用时，单位是秒。
STEPS_PER_SEGMENT = 100   # 每段的时间间隔数，段首和段末都取样。
TOOL_TILT_DEGREES = 0.0  # 抬升时逐渐绕枪尖初始坐标系的 Y 轴倾斜，横移时保持该角度。


def smoothstep(u):
    """把 0 到 1 的时间比例变成两端变化率为零的进度。"""
    return u * u * (3.0 - 2.0 * u)


def target_position(t, start, corner, end):
    """接收整段运动的时刻和三个路径点，返回这一帧的世界坐标。"""
    # 先选抬升段或横移段。u 表示本段已经过去的时间比例。
    if t <= SEGMENT_SECONDS:
        u = t / SEGMENT_SECONDS
        leg_start, leg_end = start, corner
    else:
        u = (t - SEGMENT_SECONDS) / SEGMENT_SECONDS
        leg_start, leg_end = corner, end

    # 每段的起止目标速度都为零，枪尖在拐角处减速到零后换方向。
    progress = smoothstep(u)
    return leg_start + progress * (leg_end - leg_start)


def compensate(model, data, tcp_id, arm_v, target, q):
    """从传入的构型 q 出发，求使枪尖接近固定目标位姿的新构型。

    target 包含本帧的位置和朝向。arm_v 指定允许调整的六个臂关节，
    其余自由度的增量为零。调用方在取得新构型后检查跟踪误差和限位。
    """
    # 内层循环的目标始终是同一帧，最多修正 12 次。误差够小就提前结束。
    for _ in range(12):
        pin.framesForwardKinematics(model, data, q)
        actual = data.oMf[tcp_id]
        position_error = target.translation - actual.translation
        # log3 将「当前朝向转到目标朝向」的旋转差换成三维旋转向量，单位是弧度。
        orientation_error = pin.log3(target.rotation @ actual.rotation.T)
        error = np.concatenate((position_error, orientation_error))
        if np.linalg.norm(error) < 1e-9:
            break

        # 取六个臂关节对应的雅可比列。J @ Δq 近似表示枪尖的小位移和小转动，
        # 这些量用世界坐标轴表示，可以和上面的误差直接比较。
        jacobian = pin.computeFrameJacobian(
            model, data, q, tcp_id, pin.LOCAL_WORLD_ALIGNED
        )[:, arm_v]
        # 阻尼最小二乘让 J @ Δq 尽量补上误差。1e-6 对应抑制过大增量的阻尼项。
        delta = np.zeros(model.nv)
        delta[arm_v] = jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + 1e-6 * np.eye(6), error
        )
        # integrate 把增量应用到机器人的构型。下一轮用新的 q 重算枪尖误差。
        q = pin.integrate(model, q, delta)
    return q


def main():
    # 1. 加载模型并设置初始构型。
    # model 保存机器人结构和限位，data 保存正运动学和雅可比的中间结果。
    model = pin.buildModelFromUrdf(str(URDF), pin.JointModelFreeFlyer())
    data = model.createData()
    arm_joints = [model.joints[model.getJointId(f"joint{i}")] for i in range(1, 7)]
    # q 存整车构型。arm_q 用来读写臂关节角，arm_v 用来选增量分量和雅可比列。
    arm_q = [joint.idx_q for joint in arm_joints]
    arm_v = [joint.idx_v for joint in arm_joints]
    q = pin.neutral(model)
    q[2] = 0.35  # 底盘在世界坐标系中的起始高度，单位是米。
    # 六个初始关节角用弧度表示。从弯曲姿态开始，给后续移动留出余量。
    q[arm_q] = [-np.pi / 2, -0.55, 1.10, 0.0, -0.55, 0.0]

    # 2. 用正运动学找出枪尖起点，再定义抬升的拐角和横移的终点。
    tcp_id = model.getFrameId("tcp")
    base_id = model.getFrameId("base_link")
    pin.framesForwardKinematics(model, data, q)
    # 后续会反复更新 data，复制一份起始位姿供整条轨迹使用。
    start = data.oMf[tcp_id].copy()
    corner = start.translation + np.array([0.0, 0.0, LIFT_METERS])
    end = corner + np.array([0.0, SIDE_SHIFT_METERS, 0.0])

    # 回放需要连杆名称和它们的世界位姿。顺序与 JSON 的 link_poses 对应。
    links = [
        link.attrib["name"]
        for link in ET.parse(URDF).findall("link")
        if link.find("visual") is not None
    ]
    link_ids = [model.getFrameId(name) for name in links]
    # 两段共用拐角处的一帧，所以总帧数等于总间隔数加 1。
    samples = np.linspace(0.0, 2 * SEGMENT_SECONDS, 2 * STEPS_PER_SEGMENT + 1)
    lower = model.lowerPositionLimit[arm_q]
    upper = model.upperPositionLimit[arm_q]
    speed_limits = model.velocityLimit[arm_v]
    frames = []
    max_position_error = 0.0
    max_orientation_error = 0.0
    tilt_radians = np.deg2rad(TOOL_TILT_DEGREES)

    for t in samples:
        # 3. 生成本帧目标并求逆解。位置沿 L 形路径变化，朝向由偏角参数决定。
        # 入口的 q 来自上一帧，第一帧使用初始构型。返回的新 q 也用于下一帧。
        goal_xyz = target_position(t, start.translation, corner, end)
        # 从初始朝向平滑过渡到设定偏角，在拐角处达到该角度，横移时保持。
        tilt_progress = smoothstep(min(t / SEGMENT_SECONDS, 1.0))
        tilt = tilt_radians * tilt_progress
        # 右乘表示绕初始枪尖坐标系的 Y 轴转。位置仍由 goal_xyz 单独给定。
        goal_rotation = start.rotation @ pin.exp3(np.array([0.0, tilt, 0.0]))
        goal = pin.SE3(goal_rotation, goal_xyz)
        q = compensate(model, data, tcp_id, arm_v, goal, q)

        # 4. 用逆解返回的 q 重算实际枪尖位姿，核对目标并记录这一帧。
        pin.framesForwardKinematics(model, data, q)
        actual = data.oMf[tcp_id]
        position_error = np.linalg.norm(goal_xyz - actual.translation)
        orientation_error = np.linalg.norm(pin.log3(goal_rotation @ actual.rotation.T))
        max_position_error = max(max_position_error, position_error)
        max_orientation_error = max(max_orientation_error, orientation_error)
        # 求解完成后检查这一帧的关节角。速度用下方相邻两帧的变化量检查。
        if np.any(q[arm_q] < lower) or np.any(q[arm_q] > upper):
            raise RuntimeError(f"t = {t:.2f} s 时关节角超限")

        # 每个连杆的世界位姿保存为 [x, y, z, qx, qy, qz, qw]，供 Meshcat 摆放模型。
        link_poses = []
        for link_id in link_ids:
            pose = data.oMf[link_id]
            quaternion = pin.Quaternion(pose.rotation).coeffs()
            link_poses.append(np.concatenate((pose.translation, quaternion)).tolist())

        # 同时保存目标和实际 TCP 位置，播放器用它们画出两条路径。
        frames.append({
            "t": float(t),
            "q": q.tolist(),
            "base_xyz": data.oMf[base_id].translation.tolist(),
            "tcp_xyz": actual.translation.tolist(),
            "tcp_target_xyz": goal_xyz.tolist(),
            "link_poses": link_poses,
        })

    # 5. 检查整段轨迹，达标后导出 JSON。
    # 用相邻两帧的角度差除以时间差，得到各采样区间的平均关节速度。
    angles = np.array([frame["q"] for frame in frames])[:, arm_q]
    speeds = np.diff(angles, axis=0) / np.diff(samples)[:, None]
    peak_speed_ratio = np.max(np.abs(speeds) / speed_limits)
    if max_position_error > 1e-4 or max_orientation_error > 1e-4:
        raise RuntimeError(f"跟踪误差超过阈值：{max_position_error:.3g} m，{max_orientation_error:.3g} rad")
    if peak_speed_ratio > 1.0:
        raise RuntimeError(f"采样关节速度超限，峰值达到上限的 {peak_speed_ratio:.1%}")

    # frames 包含每个采样时刻的构型、枪尖路径和连杆位姿，回放时按时间读取。
    trajectory = {"format": "placo.vehicle_arm.trajectory.v2", "links": links, "frames": frames}
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(trajectory, allow_nan=False), encoding="utf-8")
    corner_displacement_mm = 1000 * (np.array(frames[STEPS_PER_SEGMENT]["tcp_xyz"]) - start.translation)
    end_displacement_mm = 1000 * (np.array(frames[-1]["tcp_xyz"]) - start.translation)
    print("拐角处枪尖位移 [mm]", np.round(corner_displacement_mm, 3))
    print("终点处枪尖位移 [mm]", np.round(end_displacement_mm, 3))
    print(
        f"最大位置误差 {max_position_error * 1000:.6g} mm，"
        f"最大姿态误差 {np.rad2deg(max_orientation_error):.6g}°"
    )
    print(f"采样关节速度峰值占上限的最大比例 {peak_speed_ratio:.1%}")
    print(f"已导出 {len(frames)} 帧到 {OUTPUT}")


if __name__ == "__main__":
    main()
