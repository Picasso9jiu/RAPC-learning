#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "placo/kinematics/kinematics_solver.h"
#include "placo/model/robot_wrapper.h"

#ifndef VEHICLE_ARM_VOLUME_URDF_PATH
#define VEHICLE_ARM_VOLUME_URDF_PATH "../vehicle_arm/vehicle_arm.urdf"
#endif

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.001;

// ── Cylinder and seam parameters (edit these for future scenarios) ──────────
constexpr double kCylinderLength = 30.0;
constexpr double kCylinderRadius = 4.0;
constexpr double kSeamX = 0.0;
constexpr double kStartX = -3.0;
// After aligning with the circular path, vehicle local right (-Y) points
// toward world +X. Keeping the vehicle this far on -X leaves the seam on its right.
constexpr double kVehicleToSeamRightOffset = 0.55;
constexpr double kTcpStandOff = 0.10;
constexpr double kWeldAngularSpeed = 0.28;
constexpr double kTcpStartLeadAngle = 0.0;
constexpr double kTcpEndLeadAngle = 0.0;

// ── Vehicle geometry and phase timing ───────────────────────────────────────
constexpr double kNominalBaseSurfaceClearance = 0.35;
constexpr double kHalfWheelbase = 0.34;
constexpr double kArmChassisMargin = 0.05;
constexpr double kMinimumArmBendAngle = 15.0 * kPi / 180.0;
constexpr double kApproachDuration = 4.0;
constexpr double kAlignDuration = 1.2;
constexpr double kEngageDuration = 1.5;
constexpr double kWeldDuration = 2.0 * kPi / kWeldAngularSpeed;
constexpr double kTotalDuration =
    kApproachDuration + kAlignDuration + kEngageDuration + kWeldDuration;
constexpr int kTrajectoryStride = 20;

constexpr std::array<const char*, 14> kVisualLinks = {
  "base_link",     "wheel_LF_link", "wheel_RF_link", "wheel_LR_link", "wheel_RR_link",
  "arm_base",      "arm_link1",     "arm_link2",      "arm_link3",     "arm_link4",
  "arm_link5",     "arm_link6",     "torch",          "tcp",
};

struct DesiredState
{
  Eigen::Affine3d T_world_base = Eigen::Affine3d::Identity();
  Eigen::Affine3d T_world_tcp = Eigen::Affine3d::Identity();
  Eigen::Vector3d elbow_target_world = Eigen::Vector3d::Zero();
  Eigen::Vector3d wrist_target_world = Eigen::Vector3d::Zero();
  double base_angle = 0.0;
  double tcp_angle = 0.0;
  std::string phase;
};

struct TrajectorySample
{
  double t;
  std::string phase;
  Eigen::VectorXd q;
  Eigen::Vector3d base_xyz;
  Eigen::Vector3d base_target_xyz;
  Eigen::Vector3d tcp_xyz;
  Eigen::Vector3d tcp_target_xyz;
  std::vector<std::array<double, 7>> link_poses;
};

double clamp01(double value)
{
  return std::clamp(value, 0.0, 1.0);
}

double smoothstep(double value)
{
  const double u = clamp01(value);
  return u * u * (3.0 - 2.0 * u);
}

constexpr double vehicle_track_x()
{
  return kSeamX - kVehicleToSeamRightOffset;
}

void validate_configuration()
{
  if (kCylinderLength <= 0.0)
  {
    throw std::runtime_error("Cylinder length must be positive");
  }
  if (kCylinderRadius <= kHalfWheelbase)
  {
    throw std::runtime_error("Cylinder radius must be larger than the vehicle half-wheelbase");
  }
  if (kTcpStandOff < 0.0 || kTcpStandOff >= kCylinderRadius)
  {
    throw std::runtime_error("TCP standoff must be in [0, cylinder radius)");
  }
  const double half_length = 0.5 * kCylinderLength;
  if (std::abs(kStartX) > half_length || std::abs(kSeamX) > half_length ||
      std::abs(vehicle_track_x()) > half_length)
  {
    throw std::runtime_error(
        "Start, seam, and vehicle-track X positions must lie inside the cylinder length");
  }
}

double base_surface_clearance()
{
  if (kCylinderRadius <= kHalfWheelbase)
  {
    throw std::runtime_error("Cylinder radius must be larger than the vehicle half-wheelbase");
  }

  // A flat wheelbase bridges the curved wall. Add the chord sagitta so the
  // front and rear wheel contacts lie on the cylinder instead of penetrating it.
  return kNominalBaseSurfaceClearance + kCylinderRadius -
         std::sqrt(kCylinderRadius * kCylinderRadius - kHalfWheelbase * kHalfWheelbase);
}

Eigen::Vector3d cylinder_outward(double angle)
{
  return Eigen::Vector3d(0.0, std::sin(angle), -std::cos(angle));
}

Eigen::Vector3d cylinder_inward(double angle)
{
  return -cylinder_outward(angle);
}

Eigen::Vector3d cylinder_tangent(double angle)
{
  return Eigen::Vector3d(0.0, std::cos(angle), std::sin(angle));
}

Eigen::Vector3d cylinder_surface_point(double x, double angle)
{
  return Eigen::Vector3d(x, kCylinderRadius * std::sin(angle),
                         kCylinderRadius * (1.0 - std::cos(angle)));
}

Eigen::Affine3d cylinder_base_pose(double x, double angle, double heading_blend)
{
  const Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
  const Eigen::Vector3d tangent = cylinder_tangent(angle);
  const Eigen::Vector3d up = cylinder_inward(angle);
  const Eigen::Vector3d forward =
      (std::cos(heading_blend) * axis + std::sin(heading_blend) * tangent).normalized();
  const Eigen::Vector3d left = up.cross(forward).normalized();

  Eigen::Affine3d T = Eigen::Affine3d::Identity();
  T.linear().col(0) = forward;
  T.linear().col(1) = left;
  T.linear().col(2) = up;
  T.translation() =
      cylinder_surface_point(x, angle) + base_surface_clearance() * cylinder_inward(angle);
  return T;
}

Eigen::Affine3d weld_tcp_pose(double angle)
{
  const Eigen::Vector3d tool_x = cylinder_outward(angle);
  const Eigen::Vector3d tool_z = Eigen::Vector3d::UnitX();
  const Eigen::Vector3d tool_y = tool_z.cross(tool_x).normalized();

  Eigen::Affine3d T = Eigen::Affine3d::Identity();
  T.linear().col(0) = tool_x;
  T.linear().col(1) = tool_y;
  T.linear().col(2) = tool_z;
  T.translation() =
      cylinder_surface_point(kSeamX, angle) + kTcpStandOff * cylinder_inward(angle);
  return T;
}

Eigen::Affine3d interpolate_transform(const Eigen::Affine3d& from, const Eigen::Affine3d& to, double ratio)
{
  const double u = smoothstep(ratio);
  Eigen::Affine3d result = Eigen::Affine3d::Identity();
  result.translation() = (1.0 - u) * from.translation() + u * to.translation();
  result.linear() =
      Eigen::Quaterniond(from.linear()).slerp(u, Eigen::Quaterniond(to.linear())).normalized().toRotationMatrix();
  return result;
}

double rotation_error(const Eigen::Matrix3d& target, const Eigen::Matrix3d& actual)
{
  return Eigen::AngleAxisd(target.transpose() * actual).angle();
}

double signed_point_box_clearance(const Eigen::Vector3d& point,
                                  const Eigen::Vector3d& half_extents)
{
  const Eigen::Vector3d q = point.cwiseAbs() - half_extents;
  const Eigen::Vector3d outside = q.cwiseMax(0.0);
  if (outside.squaredNorm() > 0.0)
  {
    return outside.norm();
  }
  return q.maxCoeff();
}

double arm_chassis_clearance(placo::model::RobotWrapper& robot)
{
  // arm_link2 is above the pedestal. From there onward, every sampled arm
  // centerline point must remain outside the chassis box plus a link-radius margin.
  constexpr std::array<const char*, 7> arm_chain = {
    "arm_link2", "arm_link3", "arm_link4", "arm_link5",
    "arm_link6", "torch",     "tcp",
  };
  const Eigen::Vector3d protected_half_extents(
      0.50 + kArmChassisMargin,
      0.325 + kArmChassisMargin,
      0.125 + kArmChassisMargin);

  double minimum_clearance = std::numeric_limits<double>::infinity();
  for (std::size_t segment = 0; segment + 1 < arm_chain.size(); ++segment)
  {
    const Eigen::Vector3d start =
        robot.get_T_a_b("base_link", arm_chain[segment]).translation();
    const Eigen::Vector3d end =
        robot.get_T_a_b("base_link", arm_chain[segment + 1]).translation();
    for (int sample = 0; sample <= 20; ++sample)
    {
      const double ratio = static_cast<double>(sample) / 20.0;
      const Eigen::Vector3d point = (1.0 - ratio) * start + ratio * end;
      minimum_clearance =
          std::min(minimum_clearance,
                   signed_point_box_clearance(point, protected_half_extents));
    }
  }
  return minimum_clearance;
}

double arm_bend_clearance(placo::model::RobotWrapper& robot,
                          const char* previous_frame,
                          const char* joint_frame,
                          const char* next_frame)
{
  const Eigen::Vector3d previous =
      robot.get_T_world_frame(previous_frame).translation();
  const Eigen::Vector3d joint =
      robot.get_T_world_frame(joint_frame).translation();
  const Eigen::Vector3d next =
      robot.get_T_world_frame(next_frame).translation();
  const Eigen::Vector3d incoming = previous - joint;
  const Eigen::Vector3d outgoing = next - joint;
  if (incoming.norm() < 1e-9 || outgoing.norm() < 1e-9)
  {
    throw std::runtime_error("Cannot evaluate arm bend angle from zero-length segment");
  }

  const double cosine =
      std::clamp(incoming.normalized().dot(outgoing.normalized()), -1.0, 1.0);
  const double angle = std::acos(cosine);
  return std::min(angle, kPi - angle);
}

std::vector<std::array<double, 7>> capture_link_poses(placo::model::RobotWrapper& robot)
{
  std::vector<std::array<double, 7>> poses;
  poses.reserve(kVisualLinks.size());
  for (const char* link_name : kVisualLinks)
  {
    const Eigen::Affine3d T = robot.get_T_world_frame(link_name);
    const Eigen::Quaterniond quaternion(T.linear());
    poses.push_back({ T.translation().x(), T.translation().y(), T.translation().z(),
                      quaternion.x(), quaternion.y(), quaternion.z(), quaternion.w() });
  }
  return poses;
}

void update_wheel_surfaces(placo::model::RobotWrapper& robot,
                           const std::vector<placo::kinematics::WheelTask*>& wheel_tasks)
{
  const Eigen::Vector3d cylinder_axis_point(0.0, 0.0, kCylinderRadius);
  const Eigen::Vector3d vehicle_forward = robot.get_T_world_frame("base_link").linear().col(0);

  for (auto* wheel_task : wheel_tasks)
  {
    const Eigen::Vector3d wheel = robot.get_T_world_frame(wheel_task->joint).translation();
    Eigen::Vector3d radial = wheel - cylinder_axis_point;
    radial.x() = 0.0;
    radial.normalize();

    const Eigen::Vector3d inward = -radial;
    Eigen::Vector3d surface_forward = vehicle_forward - inward * inward.dot(vehicle_forward);
    if (surface_forward.norm() < 1e-9)
    {
      surface_forward = Eigen::Vector3d::UnitX();
    }
    surface_forward.normalize();
    const Eigen::Vector3d surface_left = inward.cross(surface_forward).normalized();

    wheel_task->T_world_surface = Eigen::Affine3d::Identity();
    wheel_task->T_world_surface.linear().col(0) = surface_forward;
    wheel_task->T_world_surface.linear().col(1) = surface_left;
    wheel_task->T_world_surface.linear().col(2) = inward;
    wheel_task->T_world_surface.translation() =
        Eigen::Vector3d(wheel.x(), kCylinderRadius * radial.y(),
                        kCylinderRadius + kCylinderRadius * radial.z());
  }
}

template <typename Derived>
void write_vector(std::ostream& stream, const Eigen::MatrixBase<Derived>& vector)
{
  stream << "[";
  for (Eigen::Index i = 0; i < vector.size(); ++i)
  {
    stream << (i == 0 ? "" : ",") << vector[i];
  }
  stream << "]";
}

void save_trajectory(const std::string& path, const std::string& urdf_path,
                     const std::vector<TrajectorySample>& samples)
{
  std::ofstream stream(path);
  if (!stream)
  {
    throw std::runtime_error("Unable to open trajectory output: " + path);
  }

  stream << std::setprecision(17)
         << "{\n"
         << "  \"format\": \"placo.vehicle_arm_volume.trajectory.v1\",\n"
         << "  \"urdf\": \"" << urdf_path << "\",\n"
         << "  \"dt\": " << kDt << ",\n"
         << "  \"duration\": " << kTotalDuration << ",\n"
         << "  \"cylinder_length\": " << kCylinderLength << ",\n"
         << "  \"cylinder_radius\": " << kCylinderRadius << ",\n"
         << "  \"seam_x\": " << kSeamX << ",\n"
         << "  \"vehicle_track_x\": " << vehicle_track_x() << ",\n"
         << "  \"vehicle_to_seam_right_offset\": " << kVehicleToSeamRightOffset << ",\n"
         << "  \"tcp_standoff\": " << kTcpStandOff << ",\n"
         << "  \"base_surface_clearance\": " << base_surface_clearance() << ",\n"
         << "  \"minimum_arm_bend_angle\": " << kMinimumArmBendAngle << ",\n"
         << "  \"tcp_start_lead_angle\": " << kTcpStartLeadAngle << ",\n"
         << "  \"tcp_end_lead_angle\": " << kTcpEndLeadAngle << ",\n"
         << "  \"phase_times\": [" << kApproachDuration << ","
         << kApproachDuration + kAlignDuration << ","
         << kApproachDuration + kAlignDuration + kEngageDuration << ","
         << kTotalDuration << "],\n"
         << "  \"links\": [";
  for (std::size_t i = 0; i < kVisualLinks.size(); ++i)
  {
    stream << (i == 0 ? "\"" : ",\"") << kVisualLinks[i] << "\"";
  }
  stream << "],\n  \"frames\": [\n";

  for (std::size_t i = 0; i < samples.size(); ++i)
  {
    const auto& sample = samples[i];
    stream << "    {\"t\":" << sample.t << ",\"phase\":\"" << sample.phase << "\",\"q\":";
    write_vector(stream, sample.q);
    stream << ",\"base_xyz\":";
    write_vector(stream, sample.base_xyz);
    stream << ",\"base_target_xyz\":";
    write_vector(stream, sample.base_target_xyz);
    stream << ",\"tcp_xyz\":";
    write_vector(stream, sample.tcp_xyz);
    stream << ",\"tcp_target_xyz\":";
    write_vector(stream, sample.tcp_target_xyz);
    stream << ",\"link_poses\":[";
    for (std::size_t pose_index = 0; pose_index < sample.link_poses.size(); ++pose_index)
    {
      const auto& pose = sample.link_poses[pose_index];
      stream << (pose_index == 0 ? "[" : ",[");
      for (std::size_t value_index = 0; value_index < pose.size(); ++value_index)
      {
        stream << (value_index == 0 ? "" : ",") << pose[value_index];
      }
      stream << "]";
    }
    stream << "]}" << (i + 1 < samples.size() ? "," : "") << "\n";
  }
  stream << "  ]\n}\n";
}
}  // namespace

int main(int argc, char** argv)
{
  try
  {
    validate_configuration();
    const std::string urdf_path = argc > 1 ? argv[1] : VEHICLE_ARM_VOLUME_URDF_PATH;
    const std::string trajectory_path =
        argc > 2 ? argv[2] : "vehicle_arm_volume_trajectory.json";

    std::cout << "Loading vehicle-arm model for cylindrical-volume experiment:\n  "
              << urdf_path << "\n";
    std::cout << "Cylinder: length=" << kCylinderLength << " m, radius="
              << kCylinderRadius << " m, axis=world X\n";

    placo::model::RobotWrapper robot(
        urdf_path, placo::model::RobotWrapper::IGNORE_COLLISIONS);

    const std::array<std::string, 4> wheel_names = {
      "wheel_LF", "wheel_RF", "wheel_LR", "wheel_RR",
    };
    const std::array<std::string, 6> arm_names = {
      "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
    };
    const std::array<std::array<const char*, 3>, 3> arm_bend_frames = {{
      { "arm_link1", "arm_link2", "arm_link3" },
      { "arm_link2", "arm_link3", "arm_link4" },
      { "arm_link4", "arm_link5", "arm_link6" },
    }};
    const std::array<const char*, 3> arm_bend_names = {
      "shoulder", "elbow", "wrist",
    };

    robot.set_T_world_fbase(cylinder_base_pose(kStartX, 0.0, 0.0));
    robot.set_joint("joint1", -0.5 * kPi);
    robot.set_joint("joint2", -0.55);
    robot.set_joint("joint3", 1.10);
    robot.set_joint("joint4", 0.0);
    robot.set_joint("joint5", -0.55);
    robot.set_joint("joint6", 0.0);
    robot.update_kinematics();

    const Eigen::Affine3d T_base_tcp_transport =
        robot.get_T_world_frame("base_link").inverse() * robot.get_T_world_frame("tcp");
    Eigen::Affine3d T_base_tcp_right_ready = T_base_tcp_transport;
    T_base_tcp_right_ready.translation() = Eigen::Vector3d(0.0, -0.45, 0.60);
    const Eigen::Affine3d T_base_at_seam =
        cylinder_base_pose(vehicle_track_x(), 0.0, 0.5 * kPi);
    const Eigen::Affine3d T_tcp_transport_at_seam =
        T_base_at_seam * T_base_tcp_right_ready;
    const Eigen::Affine3d T_tcp_engage_target =
        weld_tcp_pose(kTcpStartLeadAngle);
    const Eigen::Vector3d P_base_elbow_transport =
        robot.get_T_a_b("base_link", "arm_link4").translation();
    const Eigen::Vector3d P_base_elbow_ready(0.0, -0.35, 0.45);
    const Eigen::Vector3d P_base_elbow_weld(0.0, -0.42, 0.27);
    const Eigen::Vector3d P_base_wrist_transport =
        robot.get_T_a_b("base_link", "arm_link5").translation();
    const Eigen::Vector3d P_base_wrist_ready(0.0, -0.42, 0.35);
    const Eigen::Vector3d P_base_wrist_weld(0.0, -0.47, 0.08);

    placo::kinematics::KinematicsSolver solver(robot);
    solver.dt = kDt;
    solver.enable_joint_limits(true);
    solver.enable_velocity_limits(true);

    std::vector<placo::kinematics::WheelTask*> wheel_tasks;
    wheel_tasks.reserve(wheel_names.size());
    for (const auto& wheel_name : wheel_names)
    {
      auto& task = solver.add_wheel_task(wheel_name, 0.15, false);
      task.configure(wheel_name + "_cylinder_contact", "soft", 1e8);
      wheel_tasks.push_back(&task);
    }

    auto base_task =
        solver.add_frame_task("base_link", robot.get_T_world_frame("base_link"));
    base_task.configure("vehicle_surface_path", "soft", 2e10, 2e10);

    auto& tcp_task =
        solver.add_position_task("tcp", robot.get_T_world_frame("tcp").translation());
    tcp_task.configure("welding_tcp_path", "soft", 5e10);

    auto& elbow_task =
        solver.add_position_task("arm_link4", robot.get_T_world_frame("arm_link4").translation());
    elbow_task.mask.set_axises("yz", "custom");
    elbow_task.configure("arm_outside_chassis", "soft", 5e8);

    auto& wrist_task =
        solver.add_position_task("arm_link5", robot.get_T_world_frame("arm_link5").translation());
    wrist_task.mask.set_axises("y", "custom");
    wrist_task.configure("wrist_right_of_chassis", "soft", 2e9);

    auto& posture_task = solver.add_joints_task();
    for (const auto& arm_name : arm_names)
    {
      posture_task.set_joint(arm_name, robot.get_joint(arm_name));
    }
    posture_task.configure("arm_posture_regularization", "soft", 1e4);

    auto& bend_task = solver.add_joints_task();
    bend_task.set_joint("joint5", -0.55);
    bend_task.configure("wrist_singularity_margin", "soft", 1e8);
    solver.add_regularization_task(1e-9);

    auto desired_at = [&](double t) {
      DesiredState desired;
      if (t <= kApproachDuration)
      {
        const double progress = clamp01(t / kApproachDuration);
        const double u = smoothstep(progress);
        desired.T_world_base =
            cylinder_base_pose(kStartX + (vehicle_track_x() - kStartX) * u, 0.0, 0.0);
        desired.T_world_tcp =
            desired.T_world_base *
            interpolate_transform(T_base_tcp_transport, T_base_tcp_right_ready, progress);
        desired.elbow_target_world =
            desired.T_world_base *
            ((1.0 - u) * P_base_elbow_transport + u * P_base_elbow_ready);
        desired.wrist_target_world =
            desired.T_world_base *
            ((1.0 - u) * P_base_wrist_transport + u * P_base_wrist_ready);
        desired.phase = "approach";
      }
      else if (t <= kApproachDuration + kAlignDuration)
      {
        const double local_t = t - kApproachDuration;
        const double heading = 0.5 * kPi * smoothstep(local_t / kAlignDuration);
        desired.T_world_base = cylinder_base_pose(vehicle_track_x(), 0.0, heading);
        desired.T_world_tcp = desired.T_world_base * T_base_tcp_right_ready;
        desired.elbow_target_world = desired.T_world_base * P_base_elbow_ready;
        desired.wrist_target_world = desired.T_world_base * P_base_wrist_ready;
        desired.phase = "align";
      }
      else if (t <= kApproachDuration + kAlignDuration + kEngageDuration)
      {
        const double local_t = t - kApproachDuration - kAlignDuration;
        const double progress = clamp01(local_t / kEngageDuration);
        const double u = smoothstep(progress);
        desired.T_world_base = T_base_at_seam;
        desired.T_world_tcp =
            interpolate_transform(T_tcp_transport_at_seam,
                                  T_tcp_engage_target, progress);
        desired.elbow_target_world =
            T_base_at_seam *
            ((1.0 - u) * P_base_elbow_ready + u * P_base_elbow_weld);
        desired.wrist_target_world =
            T_base_at_seam *
            ((1.0 - u) * P_base_wrist_ready + u * P_base_wrist_weld);
        desired.tcp_angle = kTcpStartLeadAngle;
        desired.phase = "engage";
      }
      else
      {
        const double local_t =
            t - kApproachDuration - kAlignDuration - kEngageDuration;
        const double weld_progress = clamp01(local_t / kWeldDuration);
        desired.tcp_angle = kTcpStartLeadAngle + 2.0 * kPi * weld_progress;
        const double lead_angle =
            kTcpStartLeadAngle +
            (kTcpEndLeadAngle - kTcpStartLeadAngle) * smoothstep(weld_progress);
        desired.base_angle = desired.tcp_angle - lead_angle;
        desired.T_world_base =
            cylinder_base_pose(vehicle_track_x(), desired.base_angle, 0.5 * kPi);
        desired.T_world_tcp = weld_tcp_pose(desired.tcp_angle);
        desired.elbow_target_world = desired.T_world_base * P_base_elbow_weld;
        desired.wrist_target_world = desired.T_world_base * P_base_wrist_weld;
        desired.phase = "weld";
      }
      return desired;
    };

    const int steps = static_cast<int>(std::ceil(kTotalDuration / kDt));
    std::vector<TrajectorySample> trajectory;
    trajectory.reserve(2 + steps / kTrajectoryStride);
    const DesiredState initial_desired = desired_at(0.0);

    double max_base_position_error = 0.0;
    double max_base_orientation_error = 0.0;
    double max_tcp_weld_position_error = 0.0;
    double max_tcp_cylinder_radius_error = 0.0;
    double max_weld_wheel_residual = 0.0;
    double max_base_height = 0.0;
    double max_arm_joint_change = 0.0;
    double minimum_arm_chassis_clearance = std::numeric_limits<double>::infinity();
    double minimum_clearance_time = 0.0;
    std::string minimum_clearance_phase;
    double minimum_base_to_seam_offset = std::numeric_limits<double>::infinity();
    double maximum_tcp_local_y = -std::numeric_limits<double>::infinity();
    std::array<double, 3> minimum_arm_bend_angles = {
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(),
    };
    std::array<double, 3> minimum_arm_bend_times = { 0.0, 0.0, 0.0 };
    std::array<std::string, 3> minimum_arm_bend_phases;
    double weld_base_distance = 0.0;
    Eigen::Vector3d previous_base_position =
        robot.get_T_world_frame("base_link").translation();
    std::string previous_phase = initial_desired.phase;
    double joint5_engage_start = robot.get_joint("joint5");
    std::array<double, 6> initial_arm{};
    for (std::size_t i = 0; i < arm_names.size(); ++i)
    {
      initial_arm[i] = robot.get_joint(arm_names[i]);
    }
    for (std::size_t bend = 0; bend < arm_bend_frames.size(); ++bend)
    {
      const auto& frames = arm_bend_frames[bend];
      minimum_arm_bend_angles[bend] =
          arm_bend_clearance(robot, frames[0], frames[1], frames[2]);
      minimum_arm_bend_phases[bend] = initial_desired.phase;
    }

    trajectory.push_back({
      0.0,
      initial_desired.phase,
      robot.state.q,
      robot.get_T_world_frame("base_link").translation(),
      initial_desired.T_world_base.translation(),
      robot.get_T_world_frame("tcp").translation(),
      initial_desired.T_world_tcp.translation(),
      capture_link_poses(robot),
    });

    for (int step = 0; step < steps; ++step)
    {
      const double next_t = std::min(kTotalDuration, (step + 1) * kDt);
      const DesiredState desired = desired_at(next_t);

      robot.update_kinematics();
      update_wheel_surfaces(robot, wheel_tasks);
      if (desired.phase == "approach" || desired.phase == "align")
      {
        // Do not force a wrist configuration while the arm is being carried
        // beside the approaching vehicle. Activate the bend bias only when
        // reaching for the seam, where the wrist would otherwise straighten.
        bend_task.set_joint("joint5", robot.get_joint("joint5"));
      }
      else if (desired.phase == "engage")
      {
        if (previous_phase != "engage")
        {
          joint5_engage_start = robot.get_joint("joint5");
        }
        const double engage_progress =
            clamp01((next_t - kApproachDuration - kAlignDuration) /
                    kEngageDuration);
        const double u = smoothstep(engage_progress);
        bend_task.set_joint(
            "joint5", (1.0 - u) * joint5_engage_start + u * -0.55);
      }
      else
      {
        bend_task.set_joint("joint5", -0.55);
      }
      if (desired.phase == "weld" && previous_phase != "weld")
      {
        // Freeze the safe, engaged branch of the redundant IK solution. Without
        // this anchor, unconstrained wrist rotation can accumulate over a full turn.
        for (const auto& arm_name : arm_names)
        {
          posture_task.set_joint(arm_name, robot.get_joint(arm_name));
        }
      }
      base_task.set_T_world_frame(desired.T_world_base);
      tcp_task.target_world = desired.T_world_tcp.translation();
      elbow_task.target_world = desired.elbow_target_world;
      elbow_task.mask.R_custom_world = desired.T_world_base.linear().transpose();
      wrist_task.target_world = desired.wrist_target_world;
      wrist_task.mask.R_custom_world = desired.T_world_base.linear().transpose();

      Eigen::VectorXd dq;
      try
      {
        dq = solver.solve(true);
      }
      catch (const std::exception& error)
      {
        throw std::runtime_error(
            "Kinematics solve failed at t=" + std::to_string(next_t) +
            " s during phase '" + desired.phase + "': " + error.what());
      }
      if (!dq.allFinite())
      {
        throw std::runtime_error("Kinematics solver returned a non-finite increment");
      }

      if (desired.phase == "weld")
      {
        for (auto* wheel_task : wheel_tasks)
        {
          max_weld_wheel_residual =
              std::max(max_weld_wheel_residual,
                       (wheel_task->A * dq - wheel_task->b).norm());
        }
      }

      robot.update_kinematics();
      const Eigen::Affine3d T_world_base = robot.get_T_world_frame("base_link");
      const Eigen::Affine3d T_world_tcp = robot.get_T_world_frame("tcp");

      if (desired.phase == "weld" && previous_phase == "weld")
      {
        weld_base_distance +=
            (T_world_base.translation() - previous_base_position).norm();
      }
      previous_base_position = T_world_base.translation();
      previous_phase = desired.phase;

      max_base_position_error =
          std::max(max_base_position_error,
                   (T_world_base.translation() - desired.T_world_base.translation()).norm());
      max_base_orientation_error =
          std::max(max_base_orientation_error,
                   rotation_error(desired.T_world_base.linear(), T_world_base.linear()));
      max_base_height = std::max(max_base_height, T_world_base.translation().z());
      minimum_base_to_seam_offset =
          std::min(minimum_base_to_seam_offset,
                   kSeamX - T_world_base.translation().x());
      const Eigen::Vector3d P_base_tcp =
          T_world_base.inverse() * T_world_tcp.translation();
      maximum_tcp_local_y = std::max(maximum_tcp_local_y, P_base_tcp.y());
      const double current_arm_clearance = arm_chassis_clearance(robot);
      if (current_arm_clearance < minimum_arm_chassis_clearance)
      {
        minimum_arm_chassis_clearance = current_arm_clearance;
        minimum_clearance_time = next_t;
        minimum_clearance_phase = desired.phase;
      }
      for (std::size_t bend = 0; bend < arm_bend_frames.size(); ++bend)
      {
        const auto& frames = arm_bend_frames[bend];
        const double angle =
            arm_bend_clearance(robot, frames[0], frames[1], frames[2]);
        if (angle < minimum_arm_bend_angles[bend])
        {
          minimum_arm_bend_angles[bend] = angle;
          minimum_arm_bend_times[bend] = next_t;
          minimum_arm_bend_phases[bend] = desired.phase;
        }
      }

      if (desired.phase == "weld")
      {
        max_tcp_weld_position_error =
            std::max(max_tcp_weld_position_error,
                     (T_world_tcp.translation() - desired.T_world_tcp.translation()).norm());
        const double tcp_radius =
            std::hypot(T_world_tcp.translation().y(),
                       T_world_tcp.translation().z() - kCylinderRadius);
        max_tcp_cylinder_radius_error =
            std::max(max_tcp_cylinder_radius_error,
                     std::abs(tcp_radius - (kCylinderRadius - kTcpStandOff)));
      }

      for (std::size_t i = 0; i < arm_names.size(); ++i)
      {
        max_arm_joint_change =
            std::max(max_arm_joint_change,
                     std::abs(robot.get_joint(arm_names[i]) - initial_arm[i]));
      }

      if ((step + 1) % kTrajectoryStride == 0 || step + 1 == steps)
      {
        trajectory.push_back({
          next_t,
          desired.phase,
          robot.state.q,
          T_world_base.translation(),
          desired.T_world_base.translation(),
          T_world_tcp.translation(),
          desired.T_world_tcp.translation(),
          capture_link_poses(robot),
        });
      }
    }

    const DesiredState final_desired = desired_at(kTotalDuration);
    const Eigen::Affine3d final_base = robot.get_T_world_frame("base_link");
    const Eigen::Affine3d final_tcp = robot.get_T_world_frame("tcp");
    const double final_base_position_error =
        (final_base.translation() - final_desired.T_world_base.translation()).norm();
    const double final_tcp_position_error =
        (final_tcp.translation() - final_desired.T_world_tcp.translation()).norm();
    const double expected_top_height =
        2.0 * kCylinderRadius - base_surface_clearance();
    const double expected_weld_base_distance =
        (kCylinderRadius - base_surface_clearance()) *
        (2.0 * kPi + kTcpStartLeadAngle - kTcpEndLeadAngle);
    const double saved_base_distance =
        2.0 * kPi * kCylinderRadius - expected_weld_base_distance;

    std::cout << std::fixed << std::setprecision(9)
              << "\nValidation metrics\n"
              << "  simulated duration             : " << kTotalDuration << " s\n"
              << "  simulated control steps        : " << steps << "\n"
              << "  target seam circumference      : " << 2.0 * kPi * kCylinderRadius << " m\n"
              << "  TCP weld speed                 : "
              << kWeldAngularSpeed * (kCylinderRadius - kTcpStandOff) << " m/s\n"
              << "  expected base weld distance    : " << expected_weld_base_distance << " m\n"
              << "  actual base weld distance      : " << weld_base_distance << " m\n"
              << "  base distance saved vs seam    : " << saved_base_distance << " m\n"
              << "  final base position error      : " << final_base_position_error << " m\n"
              << "  max base position error        : " << max_base_position_error << " m\n"
              << "  max base orientation error     : " << max_base_orientation_error << " rad\n"
              << "  final TCP position error       : " << final_tcp_position_error << " m\n"
              << "  max TCP weld position error    : " << max_tcp_weld_position_error << " m\n"
              << "  max TCP cylinder radius error  : " << max_tcp_cylinder_radius_error << " m\n"
              << "  max weld wheel residual        : " << max_weld_wheel_residual << "\n"
              << "  maximum base height            : " << max_base_height << " m\n"
              << "  expected top base height       : " << expected_top_height << " m\n"
              << "  max arm joint compensation     : " << max_arm_joint_change << " rad\n"
              << "  min vehicle/seam side offset   : "
              << minimum_base_to_seam_offset << " m\n"
              << "  max TCP local Y (right is -Y)  : "
              << maximum_tcp_local_y << " m\n"
              << "  min arm/chassis clearance      : "
              << minimum_arm_chassis_clearance << " m\n"
              << "  minimum clearance occurrence   : t=" << minimum_clearance_time
              << " s (" << minimum_clearance_phase << ")\n"
              << "  required arm bend angle        : "
              << kMinimumArmBendAngle * 180.0 / kPi << " deg\n";
    for (std::size_t bend = 0; bend < arm_bend_names.size(); ++bend)
    {
      std::cout << "  min " << std::setw(8) << std::left << arm_bend_names[bend]
                << " bend angle        : " << std::right
                << minimum_arm_bend_angles[bend] * 180.0 / kPi
                << " deg at t=" << minimum_arm_bend_times[bend]
                << " s (" << minimum_arm_bend_phases[bend] << ")\n";
    }

    const bool approached_seam = max_base_position_error < 2e-3;
    const bool climbed_wall = max_base_height > expected_top_height - 0.05;
    const bool tcp_followed_circle =
        max_tcp_weld_position_error < 2e-3 &&
        max_tcp_cylinder_radius_error < 2e-3 &&
        final_tcp_position_error < 2e-3;
    const bool base_followed_circle =
        max_base_orientation_error < 2e-3 && final_base_position_error < 2e-3;
    const bool wheel_contact_closed = max_weld_wheel_residual < 2e-3;
    const bool arm_moved = max_arm_joint_change > 1e-3;
    const bool arm_outside_chassis = minimum_arm_chassis_clearance > 0.0;
    const bool vehicle_never_crossed_seam =
        minimum_base_to_seam_offset > 0.0;
    const bool tcp_stayed_on_vehicle_right =
        maximum_tcp_local_y < -0.325;
    const bool arm_avoided_singular_bends =
        std::all_of(minimum_arm_bend_angles.begin(),
                    minimum_arm_bend_angles.end(),
                    [](double angle) {
                      return angle >= kMinimumArmBendAngle;
                    });

    std::cout << "\nChecks\n"
              << "  [approach] vehicle reached side track : "
              << (approached_seam ? "PASS" : "FAIL") << "\n"
              << "  [side] vehicle never crossed seam     : "
              << (vehicle_never_crossed_seam ? "PASS" : "FAIL") << "\n"
              << "  [side] TCP stayed on vehicle right    : "
              << (tcp_stayed_on_vehicle_right ? "PASS" : "FAIL") << "\n"
              << "  [climb] vehicle reached cylinder top  : "
              << (climbed_wall ? "PASS" : "FAIL") << "\n"
              << "  [TCP] circular seam followed          : "
              << (tcp_followed_circle ? "PASS" : "FAIL") << "\n"
              << "  [base] full wall circle followed      : "
              << (base_followed_circle ? "PASS" : "FAIL") << "\n"
              << "  [wheel] cylindrical contact closed    : "
              << (wheel_contact_closed ? "PASS" : "FAIL") << "\n"
              << "  [arm] arm compensated wall motion     : "
              << (arm_moved ? "PASS" : "FAIL") << "\n"
              << "  [singularity] arm bend margin respected: "
              << (arm_avoided_singular_bends ? "PASS" : "FAIL") << "\n"
              << "  [clearance] arm stayed outside chassis: "
              << (arm_outside_chassis ? "PASS" : "FAIL") << "\n";

    // Keep the trajectory available for geometric diagnosis even when one of
    // the validation checks fails.
    save_trajectory(trajectory_path, urdf_path, trajectory);

    if (!(approached_seam && climbed_wall && tcp_followed_circle &&
          base_followed_circle && wheel_contact_closed && arm_moved &&
          arm_outside_chassis && vehicle_never_crossed_seam &&
          tcp_stayed_on_vehicle_right && arm_avoided_singular_bends))
    {
      std::cerr << "Cylindrical-volume experiment validation failed.\n";
      return 2;
    }

    std::cout << "\nTrajectory saved: " << trajectory_path << " ("
              << trajectory.size() << " frames)\n"
              << "Experiment 2 completed successfully.\n";
    return 0;
  }
  catch (const std::exception& error)
  {
    std::cerr << "Experiment failed with exception: " << error.what() << "\n";
    return 1;
  }
}
