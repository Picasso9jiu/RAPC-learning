"""在轨迹中点比较逆解补偿前后的枪尖误差，可导出 Meshcat 回放。"""

import argparse
import json

import numpy as np
import pinocchio as pin

from arm_ik_demo import OUTPUT as TRAJECTORY, URDF

# 输入是 arm_ik_demo.py 生成的轨迹。从中间一帧取参考构型。
REPLAY = TRAJECTORY.with_name("arm_disturbance_replay.json")
BASE_SHIFT_METERS = -0.01  # 世界 X 向偏移量，单位是米。负值表示沿 −X 移动。
REPLAY_FPS = 60           # 回放的帧率，用于给构型序列安排时间。


def export_replay(model, data, links, tcp_id, target_xyz, configurations):
    # 依次展示原状态、底盘偏移、机械臂补偿和复位。插值用来安排回放中的过渡。
    nominal, shifted, compensated = configurations
    phases = (
        (nominal, shifted, 24),
        (shifted, shifted, 9),  # 首尾构型相同，停在偏移后的画面供观察。
        (shifted, compensated, 36),
        (compensated, compensated, 12),
        (compensated, nominal, 30),
        (nominal, nominal, 6),
    )
    samples = [nominal]
    for start, end, steps in phases:
        for step in range(1, steps + 1):
            u = step / steps
            progress = u * u * (3.0 - 2.0 * u)
            samples.append(pin.interpolate(model, start, end, progress))

    write_replay(model, data, links, tcp_id, target_xyz, samples, REPLAY)


def write_replay(model, data, links, tcp_id, target_xyz, samples, output, fps=REPLAY_FPS):
    link_ids = [model.getFrameId(name) for name in links]  # 让每帧位姿和 links 中的名称一一对应。
    base_id = model.getFrameId("base_link")
    frames = []
    for configuration in samples:
        pin.framesForwardKinematics(model, data, configuration)  # 从每帧 q 算出可直接播放的连杆位姿。
        link_poses = []
        for link_id in link_ids:
            pose = data.oMf[link_id]
            quaternion = pin.Quaternion(pose.rotation).coeffs()
            link_poses.append(np.concatenate((pose.translation, quaternion)).tolist())
        frames.append({
            "t": len(frames) / fps,
            "q": configuration.tolist(),
            "base_xyz": data.oMf[base_id].translation.tolist(),
            "tcp_xyz": data.oMf[tcp_id].translation.tolist(),
            "tcp_target_xyz": target_xyz.tolist(),  # 全部帧共用同一个世界坐标目标。
            "link_poses": link_poses,
        })

    replay = {
        "format": "placo.vehicle_arm.trajectory.v2",
        "links": links,
        "frames": frames,
        "disturbance_replay_fps": fps,
    }
    output.write_text(json.dumps(replay, allow_nan=False), encoding="utf-8")
    print(f"已导出回放 {output}")


def compensate(model, data, tcp_id, arm_v, target, q):
    # 输入目标 TCP 位姿和初始 q，返回修正后的 q。只填六个臂关节的增量。
    # 调用方负责给定底盘位姿，并检查返回构型的限位与最终误差。
    for _ in range(12):
        pin.framesForwardKinematics(model, data, q)
        actual = data.oMf[tcp_id]
        position_error = target.translation - actual.translation
        orientation_error = pin.log3(target.rotation @ actual.rotation.T)
        error = np.concatenate((position_error, orientation_error))
        if np.linalg.norm(error) < 1e-9:
            break

        # 用世界坐标轴表示 TCP 的小运动，使雅可比预测的变化和上面的误差可以比较。
        jacobian = pin.computeFrameJacobian(model, data, q, tcp_id, pin.LOCAL_WORLD_ALIGNED)[:, arm_v]
        # 阻尼最小二乘选出六轴的增量。其余分量保持为零，再由 integrate 更新构型。
        delta = np.zeros(model.nv)
        delta[arm_v] = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-6 * np.eye(6), error)
        q = pin.integrate(model, q, delta)
    return q


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export-replay", action="store_true", help="导出底盘偏移和逆解补偿的连续回放。")
    args = parser.parse_args()

    # 用同一帧的原构型做对照，后面分别计算沿用原关节角和重新求逆解的效果。
    trajectory = json.loads(TRAJECTORY.read_text(encoding="utf-8"))
    frames = trajectory["frames"]
    frame = frames[len(frames) // 2]
    nominal_q = np.array(frame["q"])

    model = pin.buildModelFromUrdf(str(URDF), pin.JointModelFreeFlyer())
    data = model.createData()
    tcp_id = model.getFrameId("tcp")
    arm = [model.joints[model.getJointId(f"joint{i}")] for i in range(1, 7)]
    arm_q = [joint.idx_q for joint in arm]
    arm_v = [joint.idx_v for joint in arm]

    # 先算出底盘偏移前的 TCP 位姿，并把它固定为世界坐标系中的目标。
    pin.framesForwardKinematics(model, data, nominal_q)
    target = data.oMf[tcp_id].copy()

    # 这个自由底座模型中 q[0] 是底盘在世界坐标系里的 X 位置。
    # 只改底盘位置，先让机械臂沿用这一帧原来的关节角。
    shifted_q = nominal_q.copy()
    shifted_q[0] += BASE_SHIFT_METERS
    pin.framesForwardKinematics(model, data, shifted_q)
    uncompensated_error = data.oMf[tcp_id].translation - target.translation

    # 以偏移后的底盘位姿重新求逆解。和抬升练习一样，
    # 只填入六个臂关节的增量，让底盘留在偏移后的位置。
    q = compensate(model, data, tcp_id, arm_v, target, shifted_q)

    # 补偿后用新构型重算实际位姿，再和之前保留的世界目标比较。
    pin.framesForwardKinematics(model, data, q)
    actual = data.oMf[tcp_id]
    compensated_error = actual.translation - target.translation
    orientation_error = np.linalg.norm(pin.log3(target.rotation @ actual.rotation.T))
    joint_angles = q[arm_q]
    inside_limits = np.all(
        (joint_angles >= model.lowerPositionLimit[arm_q])
        & (joint_angles <= model.upperPositionLimit[arm_q])
    )

    # 误差向量用毫米展示，正负号表示偏差方向。
    print(f"取样时刻 {frame['t']:.3f} s，底盘 X 偏移 {BASE_SHIFT_METERS * 1000:+.1f} mm")
    print("补偿前 TCP 位置偏差 XYZ [mm]", np.round(1000 * uncompensated_error, 6))
    print("补偿后 TCP 位置偏差 XYZ [mm]", np.round(1000 * compensated_error, 6))
    print(f"补偿后位置误差 {1000 * np.linalg.norm(compensated_error):.3g} mm")
    print(f"补偿后姿态误差 {np.rad2deg(orientation_error):.3g} deg")
    print("六轴相对原轨迹的角度调整 [deg]", np.round(np.rad2deg(joint_angles - nominal_q[arm_q]), 4))
    print("补偿后的关节角在模型限位内", bool(inside_limits))

    if args.export_replay:
        export_replay(model, data, trajectory["links"], tcp_id, target.translation, (nominal_q, shifted_q, q))


if __name__ == "__main__":
    main()
