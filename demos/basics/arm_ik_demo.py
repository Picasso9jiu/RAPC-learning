"""固定底盘，让焊枪尖端竖直抬升，并导出 Meshcat 回放轨迹。

读代码时可以顺着数据走：URDF 和初始关节角 → TCP 目标轨迹
→ 逐点求逆解 → 检查关节角和跟踪误差 → 导出 JSON。
"""

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin


# 从仓库根目录定位模型，生成的轨迹放在 .cache，便于其他练习读取。
ROOT = Path(__file__).resolve().parents[2]
URDF = ROOT / "Placo" / "experiments" / "vehicle_arm" / "vehicle_arm.urdf"
OUTPUT = ROOT / ".cache" / "arm_ik_trajectory.json"
# LIFT_METERS 是沿世界坐标系 +Z 的抬升距离，单位是米。
# DURATION_SECONDS 是轨迹上从起点到终点的用时，会影响关节所需的速度。
# SAMPLE_COUNT 包含起点和终点，101 个采样点之间有 100 个时间间隔。
LIFT_METERS = 0.30
DURATION_SECONDS = 2.0
SAMPLE_COUNT = 101


def main():
    # model 保存从 URDF 读取的结构和限位，data 保存每次计算的中间结果。
    # 自由底座关节让模型能表示底盘位姿。后续求逆解时，底盘增量保持为零。
    model = pin.buildModelFromUrdf(str(URDF), pin.JointModelFreeFlyer())
    data = model.createData()
    arm = [model.joints[model.getJointId(f"joint{i}")] for i in range(1, 7)]
    # q 存放底盘位姿、车轮状态和机械臂角度。arm_q 对应其中六个臂关节的位置。
    # arm_v 对应速度和增量向量的索引，也用于选雅可比矩阵的列。
    # 例如底盘的朝向在构型中用四元数表示，在速度向量中用三个分量表示角速度。
    arm_q = [joint.idx_q for joint in arm]
    # 取消下一行注释，可在本次仿真收紧第 2 轴下限，数值从度换算成弧度。
    # model.lowerPositionLimit[arm_q[1]] = np.deg2rad(-35.0)
    arm_v = [joint.idx_v for joint in arm]
    q = pin.neutral(model)
    q[2] = 0.35  # 底盘的初始高度，使车轮落在地面上。
    # 从弯曲的姿态开始求解。代码里的关节角使用弧度。
    q[arm_q] = [-np.pi / 2, -0.55, 1.1, 0.0, -0.55, 0.0]
    # 保留初始构型用于比较。掩码为 True 的分量属于底盘或车轮。
    q_start = q.copy()
    fixed_coordinates = np.ones(model.nq, dtype=bool)
    fixed_coordinates[arm_q] = False

    # TCP 是焊枪尖端的坐标系。读取并复制它在世界坐标系中的初始位姿，
    # 作为整条轨迹的参考。后续正运动学会反复更新 data 中的位姿。
    tcp_id = model.getFrameId("tcp")
    pin.framesForwardKinematics(model, data, q)
    start = data.oMf[tcp_id].copy()
    lift = np.array([0.0, 0.0, LIFT_METERS])
    target_rotation = start.rotation.copy()
    # 记录 URDF 中有可视几何的连杆，供最后导出给 Meshcat。
    visual_links = [link.attrib["name"] for link in ET.parse(URDF).findall("link") if link.find("visual") is not None]
    visual_frames = [model.getFrameId(name) for name in visual_links]

    frames = []
    max_position_error = 0.0
    max_orientation_error = 0.0
    # 外层循环为每个时刻生成一组目标。位置沿世界 +Z 抬升，
    # 朝向绕初始 TCP 坐标系的 Y 轴逐渐旋转，终点转角由 angle 那一行设定。
    for t in np.linspace(0.0, DURATION_SECONDS, SAMPLE_COUNT):
        # target = start.translation + (t / DURATION_SECONDS) * lift
        # 上方保留了匀速的位置公式。本实验用三次 smoothstep，让起止目标速度为零。
        u = t / DURATION_SECONDS
        progress = u * u * (3.0 - 2.0 * u)
        target = start.translation + progress * lift
        angle = np.deg2rad(15.0) * progress
        target_rotation = start.rotation @ pin.exp3(np.array([0.0, angle, 0.0]))
        # 内层循环从上一帧的关节角出发，针对同一个目标位姿最多修正 12 次。
        for _ in range(12):
            # 正运动学用当前构型 q 算出 TCP 在世界坐标系中的位置和朝向。
            pin.framesForwardKinematics(model, data, q)
            actual = data.oMf[tcp_id]
            # 位置误差是目标减当前位置，单位是米。
            # log3 把「从当前转到目标」的相对旋转变成三维旋转向量，单位是弧度。
            # 两个向量拼在一起，组成逆解使用的 6 维误差。
            position_error = target - actual.translation
            orientation_error = pin.log3(target_rotation @ actual.rotation.T)
            error = np.concatenate((position_error, orientation_error))
            if np.linalg.norm(error) < 1e-9:
                break

            # 雅可比描述每个自由度动一小步时，TCP 的位置和朝向会怎样变。
            # LOCAL_WORLD_ALIGNED 以 TCP 为参考点，并用世界坐标轴表示变化。
            # 只选择六个臂关节对应的列，再把求出的增量放回全模型的向量。
            full_jacobian = pin.computeFrameJacobian(model, data, q, tcp_id, pin.LOCAL_WORLD_ALIGNED)
            jacobian = full_jacobian[:, arm_v]
            delta = np.zeros(model.nv)
            # J @ delta[arm_v] 是雅可比预测的末端变化，目标是尽量补上 error。
            # 1e-6 是阻尼系数的平方。在某个方向很难带动末端时，
            # 阻尼会抑制为消除那一点误差而算出的过大关节增量。
            delta[arm_v] = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-6 * np.eye(6), error)
            # integrate 将这一步的构型增量应用到 q。下一轮按更新后的 q 重算误差。
            q = pin.integrate(model, q, delta)

        # 内层循环退出后，用最终构型计算这一帧的实际位姿并记录误差。
        pin.framesForwardKinematics(model, data, q)
        actual = data.oMf[tcp_id]
        max_position_error = max(max_position_error, np.linalg.norm(target - actual.translation))
        max_orientation_error = max(max_orientation_error, np.linalg.norm(pin.log3(target_rotation @ actual.rotation.T)))
        # 这一帧的逆解完成后才检查关节角。越界会中止本次轨迹导出。
        if np.any(q[arm_q] < model.lowerPositionLimit[arm_q]) or np.any(q[arm_q] > model.upperPositionLimit[arm_q]):
            raise RuntimeError(f"Arm position limit exceeded at {t:.2f} s")

        # 每个连杆用位置和四元数 [x, y, z, qx, qy, qz, qw] 记录世界位姿。
        link_poses = []
        for frame_id in visual_frames:
            pose = data.oMf[frame_id]
            quaternion = pin.Quaternion(pose.rotation).coeffs()
            link_poses.append(np.concatenate((pose.translation, quaternion)).tolist())

        # q 记录求解结果，两个 TCP 字段用于对照目标和实际路径。
        # link_poses 的顺序与 visual_links 一致，供 Meshcat 按帧显示。
        frames.append({
            "t": float(t),
            "q": q.tolist(),
            "base_xyz": data.oMf[model.getFrameId("base_link")].translation.tolist(),
            "tcp_xyz": actual.translation.tolist(),
            "tcp_target_xyz": target.tolist(),
            "link_poses": link_poses,
        })

    # 导出之前检查底盘和车轮的最终构型，以及整段轨迹的最大跟踪误差。
    if not np.array_equal(q[fixed_coordinates], q_start[fixed_coordinates]):
        raise RuntimeError("A base or wheel coordinate changed")
    if max_position_error > 1e-4 or max_orientation_error > 1e-4:
        raise RuntimeError("IK did not track the target within 0.1 mm and 0.1 mrad")

    # 速度统计使用已保存的相邻采样点，和内层逆解的迭代步是两回事。
    # 角度差除以时间差，得到每段的平均角速度。每列取绝对值最大值，
    # 脚本把峰值和 URDF 上限一起打印，供读数比较。
    sample_times = np.array([frame["t"] for frame in frames])
    joint_angles = np.array([frame["q"] for frame in frames])[:, arm_q]
    joint_speeds = np.diff(joint_angles, axis=0) / np.diff(sample_times)[:, None]
    peak_joint_speeds = np.max(np.abs(joint_speeds), axis=0)

    trajectory = {"format": "placo.vehicle_arm.trajectory.v2", "links": visual_links, "frames": frames}
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(trajectory, allow_nan=False), encoding="utf-8")
    print("Initial joint angles [deg]", np.degrees(q_start[arm_q]).round(2))
    print("Final joint angles [deg]  ", np.degrees(q[arm_q]).round(2))
    print("Peak sampled speeds, joint1 to joint6 [rad/s]", peak_joint_speeds.round(3))
    print("URDF speed limits, joint1 to joint6 [rad/s]  ", model.velocityLimit[arm_v])
    print(f"TCP lift {frames[-1]['tcp_xyz'][2] - frames[0]['tcp_xyz'][2]:.5f} m")
    print(f"Maximum errors {max_position_error:.3g} m, {max_orientation_error:.3g} rad")
    print(f"Saved {OUTPUT}")


if __name__ == "__main__":
    main()
