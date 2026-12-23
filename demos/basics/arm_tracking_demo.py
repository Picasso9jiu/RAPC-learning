"""比较底盘持续摆动时，不同补偿方法对 TCP 位置误差的影响。"""

import argparse
import json

import numpy as np
import pinocchio as pin
from scipy.optimize import lsq_linear

from arm_disturbance_demo import REPLAY_FPS, TRAJECTORY, URDF, compensate, write_replay


BASE_AMPLITUDE_METERS = 0.01  # 底盘沿世界 X 往返摆动的振幅，单位是米。
BASE_FREQUENCY_HZ = 1.0  # 每秒的摆动次数。
DELAY_SECONDS = 0.1  # 延迟组读取的底盘位置比当前时刻早多少秒。
# 用 URDF 速度上限的一部分来观察限速对跟踪的影响。
JOINT_SPEED_SCALE = 0.20
REPLAY = TRAJECTORY.with_name("arm_tracking_replay.json")
REPLAY_BY_MODE = {
    "predicted": TRAJECTORY.with_name("arm_tracking_predicted_replay.json"),
    "limited": TRAJECTORY.with_name("arm_tracking_limited_replay.json"),
    "bounded": TRAJECTORY.with_name("arm_tracking_bounded_replay.json"),
}
MODES = {
    "off": "无补偿",
    "current": "使用当前底盘位置",
    "delayed": "使用延迟的底盘位置",
    "predicted": "用两次旧测量预测当前位置",
    "limited": "使用当前位置，关节按限速执行",
    "bounded": "使用当前位置，在速度限制内求解",
}


def bounded_step(model, data, tcp_id, arm_v, target, q, max_joint_step):
    pin.framesForwardKinematics(model, data, q)  # 用当前构型算枪尖位姿，作为这一步的求解起点。
    actual = data.oMf[tcp_id]
    error = np.concatenate((
        target.translation - actual.translation,
        pin.log3(target.rotation @ actual.rotation.T),
    ))
    jacobian = pin.computeFrameJacobian(model, data, q, tcp_id, pin.LOCAL_WORLD_ALIGNED)[:, arm_v]

    # 最小化 ||J Δq - error||² + 1e-6 ||Δq||²，尽量补上枪尖误差并抑制过大的增量。
    # 在求解时就限制各轴的单步增量。允许增量为零的轴直接留在原位。
    movable = max_joint_step > 0
    delta = np.zeros(model.nv)
    if np.any(movable):
        matrix = np.vstack((jacobian, 1e-3 * np.eye(len(arm_v))))  # 额外的行对应阻尼项。
        bound = max_joint_step[movable]
        solution = lsq_linear(
            matrix[:, movable], np.r_[error, np.zeros(len(arm_v))],
            bounds=(-bound, bound), method="bvls",
        )
        if not solution.success:
            raise RuntimeError(f"带限速的逆解失败: {solution.message}")
        delta[np.asarray(arm_v)[movable]] = solution.x
    return pin.integrate(model, q, delta)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export-replay", choices=MODES, help="选择要导出的回放方案。")
    args = parser.parse_args()

    trajectory = json.loads(TRAJECTORY.read_text(encoding="utf-8"))
    frames = trajectory["frames"]
    nominal_q = np.array(frames[len(frames) // 2]["q"])  # 从抬升轨迹中段取共同的参考构型。
    model = pin.buildModelFromUrdf(str(URDF), pin.JointModelFreeFlyer())
    data = model.createData()
    tcp_id = model.getFrameId("tcp")
    arm = [model.joints[model.getJointId(f"joint{i}")] for i in range(1, 7)]
    arm_q = [joint.idx_q for joint in arm]
    arm_v = [joint.idx_v for joint in arm]
    pin.framesForwardKinematics(model, data, nominal_q)
    target = data.oMf[tcp_id].copy()  # 所有方案都跟踪这个固定在世界坐标系里的枪尖位姿。

    # 用两个周期做比较。正弦波在 t=0 之前也已存在，所以可以取到较早的测量。
    duration = 2.0 / BASE_FREQUENCY_HZ
    intervals = max(2, round(duration * REPLAY_FPS))
    sample_period = duration / intervals
    max_joint_step = model.velocityLimit[arm_v] * JOINT_SPEED_SCALE * sample_period  # 限速换算为每步转角。
    times = np.linspace(0.0, duration, intervals + 1)
    omega = 2 * np.pi * BASE_FREQUENCY_HZ
    true_shifts = BASE_AMPLITUDE_METERS * np.sin(omega * times)  # 仿真中的真实底盘偏移，用于评估误差。
    delayed_shifts = BASE_AMPLITUDE_METERS * np.sin(omega * (times - DELAY_SECONDS))  # 延迟组可见的偏移。

    # 取再早一帧的测量。位置差除以采样间隔，估计那段时间的底盘速度。
    previous_shifts = BASE_AMPLITUDE_METERS * np.sin(omega * (times - DELAY_SECONDS - sample_period))
    estimated_velocity = (delayed_shifts - previous_shifts) / sample_period
    # 假设底盘从最近一次测量到执行时刻保持这个速度，向前推一个延迟时长。
    predicted_shifts = delayed_shifts + estimated_velocity * DELAY_SECONDS

    print(f"底盘摆幅 ±{BASE_AMPLITUDE_METERS * 1000:g} mm，频率 {BASE_FREQUENCY_HZ:g} Hz，反馈延迟 {DELAY_SECONDS * 1000:g} ms")
    for mode, measured_shifts in (
        ("off", np.zeros_like(true_shifts)),
        ("current", true_shifts),
        ("delayed", delayed_shifts),
        ("predicted", predicted_shifts),
        ("limited", true_shifts),
        ("bounded", true_shifts),
    ):
        q = nominal_q.copy()  # 各组从同一个参考构型独立开始。
        executed_angles = nominal_q[arm_q]  # 仅供 limited 组记录实际执行到的六轴角度。
        limited_intervals = 0
        errors = []
        orientation_errors = []
        samples = []
        warmup_samples = intervals if mode in ("limited", "bounded") else 0
        for index in range(-warmup_samples, intervals + 1):
            # 两个限速组先预跑两个摆动周期，让后面的统计少受启动过程影响。
            sample_index = index % intervals if index < 0 else index
            true_shift = true_shifts[sample_index]
            measured_shift = measured_shifts[sample_index]
            # 补偿组用本组掌握的底盘位置和上一次的关节角求解。off 组沿用参考关节角。
            if mode != "off":
                q[0] = nominal_q[0] + measured_shift
                if mode == "bounded":
                    # q 的关节角就是上一步实际执行的角度。本帧只应用一次有限增量。
                    q = bounded_step(model, data, tcp_id, arm_v, target, q, max_joint_step)
                else:
                    q = compensate(model, data, tcp_id, arm_v, target, q)

            # actual_q 用真实底盘位置和实际执行的关节角，统一评估各组的枪尖误差。
            actual_q = q.copy()
            actual_q[0] = nominal_q[0] + true_shift
            if mode == "limited":
                # q 是逆解给出的目标角度。实际关节从上一次执行到的位置出发。
                # 每个关节在这一帧最多能转「速度上限 × 采样间隔」。
                remaining = q[arm_q] - executed_angles
                if 0 < index <= intervals:
                    limited_intervals += bool(np.any(np.abs(remaining) > max_joint_step))
                executed_angles += np.clip(remaining, -max_joint_step, max_joint_step)
                actual_q[arm_q] = executed_angles

            if index < 0:
                continue
            pin.framesForwardKinematics(model, data, actual_q)
            actual = data.oMf[tcp_id]
            errors.append(np.linalg.norm(actual.translation - target.translation))
            if mode in ("limited", "bounded"):
                orientation_errors.append(np.linalg.norm(pin.log3(target.rotation @ actual.rotation.T)))
            if mode == args.export_replay:
                # 终端比较所有方案，回放只保存命令行选中的那一组。
                samples.append(actual_q)

        # 末帧与起点在同一周期相位，统计时只算一次。
        errors_mm = 1000 * np.asarray(errors[:-1])
        rms = np.sqrt(np.mean(errors_mm**2))
        print(f"{MODES[mode]} | 最大误差 {errors_mm.max():.3f} mm | 均方根误差 {rms:.3f} mm")
        if mode == "limited":
            print(f"  执行速度上限取 URDF 的 {JOINT_SPEED_SCALE:.0%}，{intervals} 步中触发限速 {limited_intervals} 次")
        if orientation_errors:
            print(f"  最大姿态误差 {np.rad2deg(max(orientation_errors[:-1])):.3f} deg")

        if samples:
            output = REPLAY_BY_MODE.get(mode, REPLAY)
            write_replay(model, data, trajectory["links"], tcp_id, target.translation, samples, output, fps=intervals / duration)


if __name__ == "__main__":
    main()
