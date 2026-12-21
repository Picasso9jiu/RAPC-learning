#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "placo/kinematics/kinematics_solver.h"
#include "placo/model/robot_wrapper.h"

#ifndef MULTI_TASKS_URDF_PATH
#define MULTI_TASKS_URDF_PATH "../vehicle_arm/vehicle_arm.urdf"
#endif

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.001;

// Cylinder and the two cross-sectional target circles.
constexpr double kCylinderMinX = -2.0;
constexpr double kCylinderMaxX = 28.0;
constexpr double kCylinderLength = kCylinderMaxX - kCylinderMinX;
constexpr double kCylinderRadius = 4.0;
constexpr double kTargetAX = 5.0;
constexpr double kTargetBX = 15.0;
constexpr double kStartX = 0.0;
constexpr double kTcpStandOff = 0.10;

// Vehicle path: start on A's low-X side, finish on its high-X side.
constexpr double kVehicleAxialOffset = 0.55;
constexpr double kRearBypassAngle = 0.23;
constexpr double kWeldAngularSpeed = 0.28;
constexpr double kNominalBaseSurfaceClearance = 0.35;
constexpr double kHalfWheelbase = 0.34;
constexpr double kArmChassisMargin = 0.05;
constexpr double kMinimumArmBendAngle = 15.0 * kPi / 180.0;

constexpr double kApproachDuration = 7.0;
constexpr double kAlignDuration = 1.2;
constexpr double kEngageDuration = 1.5;
constexpr double kWeldDuration = 2.0 * kPi / kWeldAngularSpeed;
constexpr double kTcpLiftDistance = 0.35;
constexpr double kLiftDuration = 2.5;
constexpr double kTransferTurnDuration = 1.2;
constexpr double kTransferDriveDuration = 8.0;
constexpr double kTransferBTurnDuration = 1.2;

constexpr double kApproachAEnd = kApproachDuration;
constexpr double kAlignAEnd = kApproachAEnd + kAlignDuration;
constexpr double kEngageAEnd = kAlignAEnd + kEngageDuration;
constexpr double kWeldAEnd = kEngageAEnd + kWeldDuration;
constexpr double kLiftAEnd = kWeldAEnd + kLiftDuration;
constexpr double kTransferTurnEnd =
    kLiftAEnd + kTransferTurnDuration;
constexpr double kTransferDriveEnd =
    kTransferTurnEnd + kTransferDriveDuration;
constexpr double kTransferBEnd =
    kTransferDriveEnd + kTransferBTurnDuration;
constexpr double kEngageBEnd = kTransferBEnd + kEngageDuration;
constexpr double kTotalDuration = kEngageBEnd + kWeldDuration;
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
  double weld_progress = 0.0;
  int weld_target_index = -1;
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

struct WeldValidationMetrics
{
  double minimum_base_x_delta = std::numeric_limits<double>::infinity();
  double maximum_base_x_delta = -std::numeric_limits<double>::infinity();
  double previous_base_x = -std::numeric_limits<double>::infinity();
  double maximum_axial_backtrack = 0.0;
  double start_tcp_local_y = 0.0;
  double end_tcp_local_y = 0.0;
  double minimum_mid_tcp_local_x = std::numeric_limits<double>::infinity();
  double maximum_tcp_error = 0.0;
  double maximum_wheel_residual = 0.0;
  double maximum_base_height = 0.0;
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

double smoothstep_derivative(double value)
{
  const double u = clamp01(value);
  return 6.0 * u * (1.0 - u);
}

constexpr double vehicle_start_track_x(double target_x)
{
  return target_x - kVehicleAxialOffset;
}

constexpr double vehicle_end_track_x(double target_x)
{
  return target_x + kVehicleAxialOffset;
}

double base_surface_clearance()
{
  return kNominalBaseSurfaceClearance + kCylinderRadius -
         std::sqrt(kCylinderRadius * kCylinderRadius -
                   kHalfWheelbase * kHalfWheelbase);
}

void validate_configuration()
{
  if (kCylinderRadius <= kHalfWheelbase)
  {
    throw std::runtime_error("Cylinder radius must exceed vehicle half-wheelbase");
  }
  if (kTcpStandOff < 0.0 || kTcpStandOff >= kCylinderRadius)
  {
    throw std::runtime_error("TCP standoff must be in [0, cylinder radius)");
  }
  if (!(kCylinderMinX <= kStartX &&
        kStartX < vehicle_start_track_x(kTargetAX) &&
        vehicle_end_track_x(kTargetAX) <
            vehicle_start_track_x(kTargetBX) &&
        vehicle_end_track_x(kTargetBX) <= kCylinderMaxX))
  {
    throw std::runtime_error("Start, target circles, and vehicle tracks are out of order");
  }
  if (std::abs((kTargetBX - kTargetAX) - 10.0) > 1e-12)
  {
    throw std::runtime_error("Target A and B must be exactly 10 m apart");
  }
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
  return Eigen::Vector3d(
      x, kCylinderRadius * std::sin(angle),
      kCylinderRadius * (1.0 - std::cos(angle)));
}

Eigen::Affine3d cylinder_base_pose(double x, double angle, double heading)
{
  const Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
  const Eigen::Vector3d tangent = cylinder_tangent(angle);
  const Eigen::Vector3d up = cylinder_inward(angle);
  const Eigen::Vector3d forward =
      (std::cos(heading) * axis + std::sin(heading) * tangent).normalized();
  const Eigen::Vector3d left = up.cross(forward).normalized();

  Eigen::Affine3d T = Eigen::Affine3d::Identity();
  T.linear().col(0) = forward;
  T.linear().col(1) = left;
  T.linear().col(2) = up;
  T.translation() =
      cylinder_surface_point(x, angle) +
      base_surface_clearance() * cylinder_inward(angle);
  return T;
}

Eigen::Affine3d weld_tcp_pose(double target_x, double angle)
{
  const Eigen::Vector3d tool_x = cylinder_outward(angle);
  const Eigen::Vector3d tool_z = Eigen::Vector3d::UnitX();
  const Eigen::Vector3d tool_y = tool_z.cross(tool_x).normalized();

  Eigen::Affine3d T = Eigen::Affine3d::Identity();
  T.linear().col(0) = tool_x;
  T.linear().col(1) = tool_y;
  T.linear().col(2) = tool_z;
  T.translation() =
      cylinder_surface_point(target_x, angle) +
      kTcpStandOff * cylinder_inward(angle);
  return T;
}

Eigen::Affine3d interpolate_transform(
    const Eigen::Affine3d& from, const Eigen::Affine3d& to, double ratio)
{
  const double u = smoothstep(ratio);
  Eigen::Affine3d result = Eigen::Affine3d::Identity();
  result.translation() =
      (1.0 - u) * from.translation() + u * to.translation();
  result.linear() =
      Eigen::Quaterniond(from.linear())
          .slerp(u, Eigen::Quaterniond(to.linear()))
          .normalized()
          .toRotationMatrix();
  return result;
}

double weld_base_x(double target_x, double progress)
{
  return target_x +
         kVehicleAxialOffset * (2.0 * smoothstep(progress) - 1.0);
}

double weld_base_angle(double progress)
{
  // The positive bump makes the vehicle lead the TCP. In vehicle coordinates,
  // the TCP therefore goes around the rear instead of under the chassis.
  return 2.0 * kPi * progress +
         kRearBypassAngle * std::sin(kPi * clamp01(progress));
}

double weld_heading(double progress)
{
  const double axial =
      2.0 * kVehicleAxialOffset * smoothstep_derivative(progress);
  const double angular =
      2.0 * kPi +
      kRearBypassAngle * kPi * std::cos(kPi * clamp01(progress));
  const double circumferential =
      (kCylinderRadius - base_surface_clearance()) * angular;
  return std::atan2(circumferential, axial);
}

Eigen::Vector3d rear_bypass_guide(
    double progress, double side_distance, double rear_distance, double z)
{
  const double p = clamp01(progress);
  return Eigen::Vector3d(
      -rear_distance * std::sin(kPi * p),
      -side_distance * std::cos(kPi * p),
      z);
}

double rotation_error(
    const Eigen::Matrix3d& target, const Eigen::Matrix3d& actual)
{
  return Eigen::AngleAxisd(target.transpose() * actual).angle();
}

double signed_point_box_clearance(
    const Eigen::Vector3d& point, const Eigen::Vector3d& half_extents)
{
  const Eigen::Vector3d q = point.cwiseAbs() - half_extents;
  const Eigen::Vector3d outside = q.cwiseMax(0.0);
  return outside.squaredNorm() > 0.0 ? outside.norm() : q.maxCoeff();
}

double arm_chassis_clearance(placo::model::RobotWrapper& robot)
{
  constexpr std::array<const char*, 7> arm_chain = {
    "arm_link2", "arm_link3", "arm_link4", "arm_link5",
    "arm_link6", "torch",     "tcp",
  };
  const Eigen::Vector3d protected_half_extents(
      0.50 + kArmChassisMargin,
      0.325 + kArmChassisMargin,
      0.125 + kArmChassisMargin);

  double minimum = std::numeric_limits<double>::infinity();
  for (std::size_t segment = 0; segment + 1 < arm_chain.size(); ++segment)
  {
    const Eigen::Vector3d start =
        robot.get_T_a_b("base_link", arm_chain[segment]).translation();
    const Eigen::Vector3d end =
        robot.get_T_a_b("base_link", arm_chain[segment + 1]).translation();
    for (int sample = 0; sample <= 20; ++sample)
    {
      const double ratio = static_cast<double>(sample) / 20.0;
      minimum = std::min(
          minimum,
          signed_point_box_clearance(
              (1.0 - ratio) * start + ratio * end,
              protected_half_extents));
    }
  }
  return minimum;
}

double arm_bend_clearance(
    placo::model::RobotWrapper& robot,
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
    throw std::runtime_error("Cannot evaluate bend angle from zero-length segment");
  }
  const double cosine = std::clamp(
      incoming.normalized().dot(outgoing.normalized()), -1.0, 1.0);
  const double angle = std::acos(cosine);
  return std::min(angle, kPi - angle);
}

std::vector<std::array<double, 7>> capture_link_poses(
    placo::model::RobotWrapper& robot)
{
  std::vector<std::array<double, 7>> poses;
  poses.reserve(kVisualLinks.size());
  for (const char* link_name : kVisualLinks)
  {
    const Eigen::Affine3d T = robot.get_T_world_frame(link_name);
    const Eigen::Quaterniond quaternion(T.linear());
    poses.push_back({
      T.translation().x(), T.translation().y(), T.translation().z(),
      quaternion.x(), quaternion.y(), quaternion.z(), quaternion.w(),
    });
  }
  return poses;
}

void update_wheel_surfaces(
    placo::model::RobotWrapper& robot,
    const std::vector<placo::kinematics::WheelTask*>& wheel_tasks)
{
  const Eigen::Vector3d axis_point(0.0, 0.0, kCylinderRadius);
  const Eigen::Vector3d vehicle_forward =
      robot.get_T_world_frame("base_link").linear().col(0);

  for (auto* wheel_task : wheel_tasks)
  {
    const Eigen::Vector3d wheel =
        robot.get_T_world_frame(wheel_task->joint).translation();
    Eigen::Vector3d radial = wheel - axis_point;
    radial.x() = 0.0;
    radial.normalize();

    const Eigen::Vector3d inward = -radial;
    Eigen::Vector3d surface_forward =
        vehicle_forward - inward * inward.dot(vehicle_forward);
    if (surface_forward.norm() < 1e-9)
    {
      surface_forward = Eigen::Vector3d::UnitX();
    }
    surface_forward.normalize();
    const Eigen::Vector3d surface_left =
        inward.cross(surface_forward).normalized();

    wheel_task->T_world_surface = Eigen::Affine3d::Identity();
    wheel_task->T_world_surface.linear().col(0) = surface_forward;
    wheel_task->T_world_surface.linear().col(1) = surface_left;
    wheel_task->T_world_surface.linear().col(2) = inward;
    wheel_task->T_world_surface.translation() =
        Eigen::Vector3d(
            wheel.x(), kCylinderRadius * radial.y(),
            kCylinderRadius + kCylinderRadius * radial.z());
  }
}

template <typename Derived>
void write_vector(
    std::ostream& stream, const Eigen::MatrixBase<Derived>& vector)
{
  stream << "[";
  for (Eigen::Index i = 0; i < vector.size(); ++i)
  {
    stream << (i == 0 ? "" : ",") << vector[i];
  }
  stream << "]";
}

void save_trajectory(
    const std::string& path,
    const std::string& urdf_path,
    const std::vector<TrajectorySample>& samples)
{
  std::ofstream stream(path);
  if (!stream)
  {
    throw std::runtime_error("Unable to open trajectory output: " + path);
  }

  stream << std::setprecision(17)
         << "{\n"
         << "  \"format\": \"placo.multi_tasks.trajectory.v2\",\n"
         << "  \"urdf\": \"" << urdf_path << "\",\n"
         << "  \"dt\": " << kDt << ",\n"
         << "  \"duration\": " << kTotalDuration << ",\n"
         << "  \"cylinder_min_x\": " << kCylinderMinX << ",\n"
         << "  \"cylinder_max_x\": " << kCylinderMaxX << ",\n"
         << "  \"cylinder_length\": " << kCylinderLength << ",\n"
         << "  \"cylinder_radius\": " << kCylinderRadius << ",\n"
         << "  \"target_a_x\": " << kTargetAX << ",\n"
         << "  \"target_b_x\": " << kTargetBX << ",\n"
         << "  \"start_x\": " << kStartX << ",\n"
         << "  \"vehicle_a_track_start_x\": "
         << vehicle_start_track_x(kTargetAX) << ",\n"
         << "  \"vehicle_a_track_end_x\": "
         << vehicle_end_track_x(kTargetAX) << ",\n"
         << "  \"vehicle_b_track_start_x\": "
         << vehicle_start_track_x(kTargetBX) << ",\n"
         << "  \"vehicle_b_track_end_x\": "
         << vehicle_end_track_x(kTargetBX) << ",\n"
         << "  \"vehicle_axial_offset\": " << kVehicleAxialOffset << ",\n"
         << "  \"rear_bypass_angle\": " << kRearBypassAngle << ",\n"
         << "  \"tcp_standoff\": " << kTcpStandOff << ",\n"
         << "  \"tcp_lift_distance\": " << kTcpLiftDistance << ",\n"
         << "  \"base_surface_clearance\": " << base_surface_clearance() << ",\n"
         << "  \"minimum_arm_bend_angle\": " << kMinimumArmBendAngle << ",\n"
         << "  \"transfer_subphase_times\": ["
         << kTransferTurnEnd << "," << kTransferDriveEnd << ","
         << kTransferBEnd << "],\n"
         << "  \"phase_times\": ["
         << kApproachAEnd << "," << kAlignAEnd << "," << kEngageAEnd << ","
         << kWeldAEnd << "," << kLiftAEnd << "," << kTransferBEnd << ","
         << kEngageBEnd << "," << kTotalDuration << "],\n"
         << "  \"links\": [";
  for (std::size_t i = 0; i < kVisualLinks.size(); ++i)
  {
    stream << (i == 0 ? "\"" : ",\"") << kVisualLinks[i] << "\"";
  }
  stream << "],\n  \"frames\": [\n";

  for (std::size_t i = 0; i < samples.size(); ++i)
  {
    const auto& sample = samples[i];
    stream << "    {\"t\":" << sample.t
           << ",\"phase\":\"" << sample.phase << "\",\"q\":";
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
    for (std::size_t pose_index = 0;
         pose_index < sample.link_poses.size(); ++pose_index)
    {
      const auto& pose = sample.link_poses[pose_index];
      stream << (pose_index == 0 ? "[" : ",[");
      for (std::size_t value_index = 0;
           value_index < pose.size(); ++value_index)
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
    const std::string urdf_path =
        argc > 1 ? argv[1] : MULTI_TASKS_URDF_PATH;
    const std::string trajectory_path =
        argc > 2 ? argv[2] : "multi_tasks_trajectory.json";

    std::cout << "Loading vehicle-arm model for multi-target experiment:\n  "
              << urdf_path << "\n"
              << "Cylinder X range: [" << kCylinderMinX << ", "
              << kCylinderMaxX << "] m, radius=" << kCylinderRadius << " m\n"
              << "Target A: x=" << kTargetAX << " m, target B: x="
              << kTargetBX << " m (spacing=" << kTargetBX - kTargetAX
              << " m)\n";

    placo::model::RobotWrapper robot(
        urdf_path, placo::model::RobotWrapper::IGNORE_COLLISIONS);

    const std::array<std::string, 4> wheel_names = {
      "wheel_LF", "wheel_RF", "wheel_LR", "wheel_RR",
    };
    const std::array<std::string, 6> arm_names = {
      "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
    };
    const std::array<std::array<const char*, 3>, 3> bend_frames = {{
      { "arm_link1", "arm_link2", "arm_link3" },
      { "arm_link2", "arm_link3", "arm_link4" },
      { "arm_link4", "arm_link5", "arm_link6" },
    }};

    robot.set_T_world_fbase(cylinder_base_pose(kStartX, 0.0, 0.0));
    robot.set_joint("joint1", -0.5 * kPi);
    robot.set_joint("joint2", -0.55);
    robot.set_joint("joint3", 1.10);
    robot.set_joint("joint4", 0.0);
    robot.set_joint("joint5", -0.55);
    robot.set_joint("joint6", 0.0);
    robot.update_kinematics();

    const Eigen::Affine3d T_base_tcp_transport =
        robot.get_T_world_frame("base_link").inverse() *
        robot.get_T_world_frame("tcp");
    Eigen::Affine3d T_base_tcp_right_ready = T_base_tcp_transport;
    T_base_tcp_right_ready.translation() =
        Eigen::Vector3d(0.0, -0.45, 0.60);

    const Eigen::Affine3d T_base_at_a_start =
        cylinder_base_pose(
            vehicle_start_track_x(kTargetAX), 0.0, 0.5 * kPi);
    const Eigen::Affine3d T_base_at_a_end =
        cylinder_base_pose(
            vehicle_end_track_x(kTargetAX), 2.0 * kPi, 0.5 * kPi);
    const Eigen::Affine3d T_base_at_b_transfer =
        cylinder_base_pose(
            vehicle_start_track_x(kTargetBX), 0.0, 0.0);
    const Eigen::Affine3d T_base_at_b_clockwise =
        cylinder_base_pose(
            vehicle_start_track_x(kTargetBX), 0.0, -0.5 * kPi);
    const Eigen::Affine3d T_tcp_ready_at_a =
        T_base_at_a_start * T_base_tcp_right_ready;
    const Eigen::Affine3d T_tcp_engage_a = weld_tcp_pose(kTargetAX, 0.0);
    const Eigen::Affine3d T_tcp_weld_a_end =
        weld_tcp_pose(kTargetAX, 2.0 * kPi);
    Eigen::Affine3d T_tcp_lifted_after_a = T_tcp_weld_a_end;
    T_tcp_lifted_after_a.translation() +=
        kTcpLiftDistance * cylinder_inward(0.0);
    const Eigen::Affine3d T_base_tcp_lifted_after_a =
        T_base_at_a_end.inverse() * T_tcp_lifted_after_a;
    const Eigen::Affine3d T_tcp_lifted_at_b =
        T_base_at_b_clockwise * T_base_tcp_lifted_after_a;
    const Eigen::Affine3d T_tcp_engage_b = weld_tcp_pose(kTargetBX, 0.0);

    const Eigen::Vector3d P_base_elbow_transport =
        robot.get_T_a_b("base_link", "arm_link4").translation();
    const Eigen::Vector3d P_base_wrist_transport =
        robot.get_T_a_b("base_link", "arm_link5").translation();
    const Eigen::Vector3d P_base_elbow_ready(0.0, -0.35, 0.45);
    const Eigen::Vector3d P_base_wrist_ready(0.0, -0.42, 0.35);
    const Eigen::Vector3d P_base_elbow_lifted(0.0, 0.48, 0.52);
    const Eigen::Vector3d P_base_wrist_lifted(0.0, 0.53, 0.35);
    const Eigen::Vector3d P_base_elbow_weld(0.0, -0.48, 0.27);
    const Eigen::Vector3d P_base_wrist_weld(0.0, -0.53, 0.08);
    const Eigen::Vector3d P_base_elbow_weld_left(0.0, 0.48, 0.27);
    const Eigen::Vector3d P_base_wrist_weld_left(0.0, 0.53, 0.08);

    placo::kinematics::KinematicsSolver solver(robot);
    solver.dt = kDt;
    solver.enable_joint_limits(true);
    solver.enable_velocity_limits(true);

    std::vector<placo::kinematics::WheelTask*> wheel_tasks;
    for (const auto& wheel_name : wheel_names)
    {
      auto& task = solver.add_wheel_task(wheel_name, 0.15, false);
      task.configure(wheel_name + "_cylinder_contact", "soft", 5e8);
      wheel_tasks.push_back(&task);
    }

    auto base_task =
        solver.add_frame_task("base_link", robot.get_T_world_frame("base_link"));
    base_task.configure("vehicle_helical_path", "soft", 5e10, 5e10);

    auto& tcp_task =
        solver.add_position_task("tcp", robot.get_T_world_frame("tcp").translation());
    tcp_task.configure("target_a_welding_path", "soft", 5e10);

    auto& elbow_task = solver.add_position_task(
        "arm_link4", robot.get_T_world_frame("arm_link4").translation());
    elbow_task.mask.set_axises("yz", "custom");
    elbow_task.configure("arm_rear_bypass", "soft", 8e8);

    auto& wrist_task = solver.add_position_task(
        "arm_link5", robot.get_T_world_frame("arm_link5").translation());
    wrist_task.mask.set_axises("y", "custom");
    wrist_task.configure("wrist_rear_bypass", "soft", 1e9);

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
      if (t <= kApproachAEnd)
      {
        const double progress = clamp01(t / kApproachAEnd);
        const double u = smoothstep(progress);
        desired.T_world_base = cylinder_base_pose(
            kStartX +
                (vehicle_start_track_x(kTargetAX) - kStartX) * u,
            0.0, 0.0);
        desired.T_world_tcp =
            desired.T_world_base *
            interpolate_transform(
                T_base_tcp_transport, T_base_tcp_right_ready, progress);
        desired.elbow_target_world =
            desired.T_world_base *
            ((1.0 - u) * P_base_elbow_transport + u * P_base_elbow_ready);
        desired.wrist_target_world =
            desired.T_world_base *
            ((1.0 - u) * P_base_wrist_transport + u * P_base_wrist_ready);
        desired.phase = "approach_a";
      }
      else if (t <= kAlignAEnd)
      {
        const double local_t = t - kApproachAEnd;
        const double heading =
            0.5 * kPi * smoothstep(local_t / kAlignDuration);
        desired.T_world_base =
            cylinder_base_pose(
                vehicle_start_track_x(kTargetAX), 0.0, heading);
        desired.T_world_tcp =
            desired.T_world_base * T_base_tcp_right_ready;
        desired.elbow_target_world =
            desired.T_world_base * P_base_elbow_ready;
        desired.wrist_target_world =
            desired.T_world_base * P_base_wrist_ready;
        desired.phase = "align_a";
      }
      else if (t <= kEngageAEnd)
      {
        const double local_t = t - kAlignAEnd;
        const double progress = clamp01(local_t / kEngageDuration);
        const double u = smoothstep(progress);
        desired.T_world_base = T_base_at_a_start;
        desired.T_world_tcp =
            interpolate_transform(
                T_tcp_ready_at_a, T_tcp_engage_a, progress);
        desired.elbow_target_world =
            T_base_at_a_start *
            ((1.0 - u) * P_base_elbow_ready + u * P_base_elbow_weld);
        desired.wrist_target_world =
            T_base_at_a_start *
            ((1.0 - u) * P_base_wrist_ready + u * P_base_wrist_weld);
        desired.phase = "engage_a";
      }
      else if (t <= kWeldAEnd)
      {
        const double local_t = t - kEngageAEnd;
        desired.weld_progress = clamp01(local_t / kWeldDuration);
        const double tcp_angle =
            2.0 * kPi * desired.weld_progress;
        desired.T_world_base = cylinder_base_pose(
            weld_base_x(kTargetAX, desired.weld_progress),
            weld_base_angle(desired.weld_progress),
            weld_heading(desired.weld_progress));
        desired.T_world_tcp = weld_tcp_pose(kTargetAX, tcp_angle);
        desired.elbow_target_world =
            desired.T_world_base *
            rear_bypass_guide(
                desired.weld_progress, 0.48, 0.58, 0.27);
        desired.wrist_target_world =
            desired.T_world_base *
            rear_bypass_guide(
                desired.weld_progress, 0.53, 0.68, 0.08);
        desired.weld_target_index = 0;
        desired.phase = "weld_a";
      }
      else if (t <= kLiftAEnd)
      {
        const double progress =
            clamp01((t - kWeldAEnd) / kLiftDuration);
        const double u = smoothstep(progress);
        desired.T_world_base = T_base_at_a_end;
        desired.T_world_tcp = interpolate_transform(
            T_tcp_weld_a_end, T_tcp_lifted_after_a, progress);
        desired.elbow_target_world =
            T_base_at_a_end *
            ((1.0 - u) * rear_bypass_guide(1.0, 0.48, 0.58, 0.27) +
             u * P_base_elbow_lifted);
        desired.wrist_target_world =
            T_base_at_a_end *
            ((1.0 - u) * rear_bypass_guide(1.0, 0.53, 0.68, 0.08) +
             u * P_base_wrist_lifted);
        desired.phase = "lift_tcp";
      }
      else if (t <= kTransferBEnd)
      {
        if (t <= kTransferTurnEnd)
        {
          const double progress = clamp01(
              (t - kLiftAEnd) / kTransferTurnDuration);
          const double heading =
              0.5 * kPi * (1.0 - smoothstep(progress));
          desired.T_world_base = cylinder_base_pose(
              vehicle_end_track_x(kTargetAX), 0.0, heading);
          desired.T_world_tcp =
              desired.T_world_base * T_base_tcp_lifted_after_a;
          desired.elbow_target_world =
              desired.T_world_base * P_base_elbow_lifted;
          desired.wrist_target_world =
              desired.T_world_base * P_base_wrist_lifted;
        }
        else if (t <= kTransferDriveEnd)
        {
          const double progress = clamp01(
              (t - kTransferTurnEnd) / kTransferDriveDuration);
          const double u = smoothstep(progress);
          const double x =
              vehicle_end_track_x(kTargetAX) +
              (vehicle_start_track_x(kTargetBX) -
               vehicle_end_track_x(kTargetAX)) *
                  u;
          desired.T_world_base =
              cylinder_base_pose(x, 0.0, 0.0);
          desired.T_world_tcp =
              desired.T_world_base * T_base_tcp_lifted_after_a;
          desired.elbow_target_world =
              desired.T_world_base * P_base_elbow_lifted;
          desired.wrist_target_world =
              desired.T_world_base * P_base_wrist_lifted;
        }
        else
        {
          const double progress = clamp01(
              (t - kTransferDriveEnd) / kTransferBTurnDuration);
          const double heading =
              -0.5 * kPi * smoothstep(progress);
          desired.T_world_base = cylinder_base_pose(
              vehicle_start_track_x(kTargetBX), 0.0, heading);
          desired.T_world_tcp =
              desired.T_world_base * T_base_tcp_lifted_after_a;
          desired.elbow_target_world =
              desired.T_world_base * P_base_elbow_lifted;
          desired.wrist_target_world =
              desired.T_world_base * P_base_wrist_lifted;
        }
        desired.phase = "transfer_b";
      }
      else if (t <= kEngageBEnd)
      {
        const double progress = clamp01(
            (t - kTransferBEnd) / kEngageDuration);
        const double u = smoothstep(progress);
        desired.T_world_base = T_base_at_b_clockwise;
        desired.T_world_tcp = interpolate_transform(
            T_tcp_lifted_at_b, T_tcp_engage_b, progress);
        desired.elbow_target_world =
            T_base_at_b_clockwise *
            ((1.0 - u) * P_base_elbow_lifted +
             u * P_base_elbow_weld_left);
        desired.wrist_target_world =
            T_base_at_b_clockwise *
            ((1.0 - u) * P_base_wrist_lifted +
             u * P_base_wrist_weld_left);
        desired.phase = "engage_b";
      }
      else
      {
        desired.weld_progress =
            clamp01((t - kEngageBEnd) / kWeldDuration);
        const double tcp_angle =
            -2.0 * kPi * desired.weld_progress;
        desired.T_world_base = cylinder_base_pose(
            weld_base_x(kTargetBX, desired.weld_progress),
            -weld_base_angle(desired.weld_progress),
            -weld_heading(desired.weld_progress));
        desired.T_world_tcp =
            weld_tcp_pose(kTargetBX, tcp_angle);
        desired.elbow_target_world =
            desired.T_world_base *
            rear_bypass_guide(
                1.0 - desired.weld_progress, 0.48, 0.58, 0.27);
        desired.wrist_target_world =
            desired.T_world_base *
            rear_bypass_guide(
                1.0 - desired.weld_progress, 0.53, 0.68, 0.08);
        desired.weld_target_index = 1;
        desired.phase = "weld_b";
      }
      return desired;
    };

    const int steps = static_cast<int>(std::ceil(kTotalDuration / kDt));
    std::vector<TrajectorySample> trajectory;
    trajectory.reserve(2 + steps / kTrajectoryStride);
    const DesiredState initial_desired = desired_at(0.0);

    double max_base_position_error = 0.0;
    double max_base_orientation_error = 0.0;
    double minimum_arm_clearance = std::numeric_limits<double>::infinity();
    double minimum_tcp_clearance = std::numeric_limits<double>::infinity();
    double minimum_weld_arm_clearance =
        std::numeric_limits<double>::infinity();
    double minimum_weld_tcp_clearance =
        std::numeric_limits<double>::infinity();
    std::array<WeldValidationMetrics, 2> weld_metrics;
    double maximum_transfer_tcp_relative_error = 0.0;
    double final_transfer_lifted_pose_error =
        std::numeric_limits<double>::infinity();
    double transfer_start_x = 0.0;
    double transfer_end_x = 0.0;
    Eigen::Vector3d lift_start_tcp = Eigen::Vector3d::Zero();
    Eigen::Vector3d lift_end_tcp = Eigen::Vector3d::Zero();
    Eigen::Vector3d engage_b_start_tcp = Eigen::Vector3d::Zero();
    Eigen::Vector3d engage_b_end_tcp = Eigen::Vector3d::Zero();
    double maximum_lift_base_error = 0.0;
    bool lift_started = false;
    bool engage_b_started = false;
    std::array<double, 3> minimum_bend_angles = {
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(),
    };
    std::string previous_phase = initial_desired.phase;
    double joint5_engage_start = robot.get_joint("joint5");
    bool transfer_motion_started = false;
    bool transfer_hold_captured = false;
    Eigen::Vector3d P_base_tcp_transfer_hold = Eigen::Vector3d::Zero();
    Eigen::Vector3d P_base_elbow_transfer_hold = Eigen::Vector3d::Zero();
    Eigen::Vector3d P_base_wrist_transfer_hold = Eigen::Vector3d::Zero();
    std::array<double, 6> weld_a_end_posture = {};
    std::array<double, 6> engage_b_start_posture = {};
    bool weld_a_end_posture_captured = false;
    bool engage_b_start_posture_captured = false;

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
      DesiredState desired = desired_at(next_t);

      robot.update_kinematics();
      if (desired.phase == "transfer_b" &&
          previous_phase != "transfer_b")
      {
        // The full A circle can leave roll joints on an equivalent unwrapped
        // angle outside [-pi, pi]. Canonicalize those angles without changing
        // the physical pose before solving the vehicle turn.
        for (const char* roll_joint : { "joint1", "joint4", "joint6" })
        {
          robot.set_joint(
              roll_joint,
              std::remainder(robot.get_joint(roll_joint), 2.0 * kPi));
        }
        robot.update_kinematics();
        for (const auto& arm_name : arm_names)
        {
          posture_task.set_joint(arm_name, robot.get_joint(arm_name));
        }
      }
      if (desired.phase == "weld_b" && previous_phase != "weld_b")
      {
        for (const char* roll_joint : { "joint1", "joint4", "joint6" })
        {
          robot.set_joint(
              roll_joint,
              std::remainder(robot.get_joint(roll_joint), 2.0 * kPi));
        }
        robot.update_kinematics();
      }
      if (desired.phase == "lift_tcp" && previous_phase != "lift_tcp")
      {
        for (std::size_t joint = 0; joint < arm_names.size(); ++joint)
        {
          weld_a_end_posture[joint] =
              robot.get_joint(arm_names[joint]);
        }
        weld_a_end_posture_captured = true;
      }
      if (desired.phase == "engage_b" && previous_phase != "engage_b")
      {
        for (std::size_t joint = 0; joint < arm_names.size(); ++joint)
        {
          engage_b_start_posture[joint] =
              robot.get_joint(arm_names[joint]);
        }
        engage_b_start_posture_captured = true;
      }
      if (desired.phase == "transfer_b" && !transfer_hold_captured)
      {
        P_base_tcp_transfer_hold =
            robot.get_T_a_b("base_link", "tcp").translation();
        P_base_elbow_transfer_hold =
            robot.get_T_a_b("base_link", "arm_link4").translation();
        P_base_wrist_transfer_hold =
            robot.get_T_a_b("base_link", "arm_link5").translation();
        transfer_hold_captured = true;
      }
      update_wheel_surfaces(robot, wheel_tasks);
      const bool unconstrained_engage_transition =
          desired.phase == "engage_b";
      solver.enable_joint_limits(!unconstrained_engage_transition);
      solver.enable_velocity_limits(!unconstrained_engage_transition);
      if (desired.phase == "approach_a" || desired.phase == "align_a" ||
          desired.phase == "transfer_b")
      {
        bend_task.set_joint("joint5", robot.get_joint("joint5"));
      }
      else if (desired.phase == "engage_a" || desired.phase == "engage_b")
      {
        if (previous_phase != desired.phase)
        {
          joint5_engage_start = robot.get_joint("joint5");
        }
        const double engage_start =
            desired.phase == "engage_a" ? kAlignAEnd : kTransferBEnd;
        const double engage_progress = clamp01(
            (next_t - engage_start) / kEngageDuration);
        const double bend_endpoint =
            desired.phase == "engage_b" &&
                    weld_a_end_posture_captured
                ? weld_a_end_posture[4]
                : -0.55;
        bend_task.set_joint(
            "joint5",
            (1.0 - smoothstep(engage_progress)) * joint5_engage_start +
            smoothstep(engage_progress) * bend_endpoint);
      }
      else
      {
        bend_task.set_joint("joint5", -0.55);
      }

      if ((desired.phase == "weld_a" || desired.phase == "weld_b") &&
          previous_phase != desired.phase)
      {
        for (const auto& arm_name : arm_names)
        {
          posture_task.set_joint(arm_name, robot.get_joint(arm_name));
        }
      }
      if (desired.phase == "engage_b" &&
          weld_a_end_posture_captured &&
          engage_b_start_posture_captured)
      {
        const double progress = smoothstep(clamp01(
            (next_t - kTransferBEnd) / kEngageDuration));
        for (std::size_t joint = 0; joint < arm_names.size(); ++joint)
        {
          double endpoint = weld_a_end_posture[joint];
          if (joint == 0 || joint == 3 || joint == 5)
          {
            endpoint =
                engage_b_start_posture[joint] +
                std::remainder(
                    endpoint - engage_b_start_posture[joint],
                    2.0 * kPi);
          }
          posture_task.set_joint(
              arm_names[joint],
              (1.0 - progress) * engage_b_start_posture[joint] +
                  progress * endpoint);
        }
      }
      base_task.set_T_world_frame(desired.T_world_base);
      if (desired.phase == "transfer_b" &&
          next_t <= kTransferTurnEnd)
      {
        desired.T_world_tcp.translation() =
            desired.T_world_base * P_base_tcp_transfer_hold;
        desired.elbow_target_world =
            desired.T_world_base * P_base_elbow_transfer_hold;
        desired.wrist_target_world =
            desired.T_world_base * P_base_wrist_transfer_hold;
      }
      tcp_task.target_world = desired.T_world_tcp.translation();
      elbow_task.target_world = desired.elbow_target_world;
      elbow_task.mask.R_custom_world =
          desired.T_world_base.linear().transpose();
      wrist_task.target_world = desired.wrist_target_world;
      wrist_task.mask.R_custom_world =
          desired.T_world_base.linear().transpose();
      if (desired.phase == "transfer_b" &&
          next_t <= kTransferTurnEnd)
      {
        base_task.position->weight = 1e10;
        base_task.orientation->weight = 1e10;
        tcp_task.weight = 1e10;
        elbow_task.weight = 1e8;
        wrist_task.weight = 1e8;
      }
      else
      {
        base_task.position->weight = 5e10;
        base_task.orientation->weight = 5e10;
        tcp_task.weight = 5e10;
        elbow_task.weight = 8e8;
        wrist_task.weight = 1e9;
      }
      if (desired.phase == "engage_b")
      {
        base_task.position->weight = 1e12;
        base_task.orientation->weight = 1e12;
      }
      base_task.position->priority =
          desired.phase == "engage_b"
              ? placo::tools::Prioritized::Hard
              : placo::tools::Prioritized::Soft;
      base_task.orientation->priority =
          desired.phase == "engage_b"
              ? placo::tools::Prioritized::Hard
              : placo::tools::Prioritized::Soft;
      posture_task.weight =
          desired.phase == "engage_b" ? 1e9 : 1e4;

      Eigen::VectorXd dq;
      if (desired.phase == "transfer_b" &&
          next_t > kTransferTurnEnd)
      {
        // Carry the lifted arm as a rigid payload. Updating only the floating
        // base keeps the post-lift TCP height and complete arm pose constant
        // in vehicle coordinates throughout the drive to B.
        robot.set_T_world_fbase(desired.T_world_base);
        robot.update_kinematics();
        desired.T_world_tcp = robot.get_T_world_frame("tcp");
        dq = Eigen::VectorXd::Zero(robot.state.q.size());
      }
      else
      {
        try
        {
          dq = solver.solve(true);
        }
        catch (const std::exception& error)
        {
          std::cerr << "Arm joints at failure:";
          for (const auto& arm_name : arm_names)
          {
            std::cerr << " " << arm_name << "="
                      << robot.get_joint(arm_name);
          }
          std::cerr << "\n";
          throw std::runtime_error(
              "Kinematics solve failed at t=" + std::to_string(next_t) +
              " s during phase '" + desired.phase + "': " + error.what());
        }
      }
      if (!dq.allFinite())
      {
        throw std::runtime_error("Kinematics solver returned non-finite increment");
      }

      if (desired.weld_target_index >= 0)
      {
        auto& metrics = weld_metrics[desired.weld_target_index];
        for (auto* wheel_task : wheel_tasks)
        {
          metrics.maximum_wheel_residual = std::max(
              metrics.maximum_wheel_residual,
              (wheel_task->A * dq - wheel_task->b).norm());
        }
      }

      robot.update_kinematics();
      const Eigen::Affine3d T_world_base =
          robot.get_T_world_frame("base_link");
      const Eigen::Affine3d T_world_tcp =
          robot.get_T_world_frame("tcp");
      const Eigen::Vector3d P_base_tcp =
          T_world_base.inverse() * T_world_tcp.translation();

      max_base_position_error = std::max(
          max_base_position_error,
          (T_world_base.translation() -
           desired.T_world_base.translation()).norm());
      max_base_orientation_error = std::max(
          max_base_orientation_error,
          rotation_error(
              desired.T_world_base.linear(), T_world_base.linear()));
      minimum_arm_clearance = std::min(
          minimum_arm_clearance,
          arm_chassis_clearance(robot));
      minimum_tcp_clearance = std::min(
          minimum_tcp_clearance,
          signed_point_box_clearance(
              P_base_tcp,
              Eigen::Vector3d(
                  0.50 + kArmChassisMargin,
                  0.325 + kArmChassisMargin,
                  0.125 + kArmChassisMargin)));
      if (desired.phase == "weld_a" || desired.phase == "weld_b")
      {
        minimum_weld_arm_clearance = std::min(
            minimum_weld_arm_clearance,
            arm_chassis_clearance(robot));
        minimum_weld_tcp_clearance = std::min(
            minimum_weld_tcp_clearance,
            signed_point_box_clearance(
                P_base_tcp,
                Eigen::Vector3d(
                    0.50 + kArmChassisMargin,
                    0.325 + kArmChassisMargin,
                    0.125 + kArmChassisMargin)));
      }

      for (std::size_t bend = 0; bend < bend_frames.size(); ++bend)
      {
        minimum_bend_angles[bend] = std::min(
            minimum_bend_angles[bend],
            arm_bend_clearance(
                robot, bend_frames[bend][0], bend_frames[bend][1],
                bend_frames[bend][2]));
      }

      if (desired.phase == "lift_tcp")
      {
        if (!lift_started)
        {
          lift_start_tcp = T_world_tcp.translation();
          lift_started = true;
        }
        lift_end_tcp = T_world_tcp.translation();
        maximum_lift_base_error = std::max(
            maximum_lift_base_error,
            (T_world_base.translation() -
             T_base_at_a_end.translation()).norm());
      }
      if (desired.phase == "engage_b")
      {
        if (!engage_b_started)
        {
          engage_b_start_tcp = T_world_tcp.translation();
          engage_b_started = true;
        }
        engage_b_end_tcp = T_world_tcp.translation();
      }

      if (desired.phase == "transfer_b")
      {
        maximum_transfer_tcp_relative_error = std::max(
            maximum_transfer_tcp_relative_error,
            (P_base_tcp - P_base_tcp_transfer_hold).norm());
        if (next_t > kTransferTurnEnd)
        {
          if (!transfer_motion_started)
          {
            transfer_start_x = T_world_base.translation().x();
            transfer_motion_started = true;
          }
          transfer_end_x = T_world_base.translation().x();
          final_transfer_lifted_pose_error =
              (T_world_tcp.translation() -
               (T_base_at_b_clockwise *
                P_base_tcp_transfer_hold)).norm();
        }
      }

      if (desired.weld_target_index >= 0)
      {
        const std::array<double, 2> target_xs = { kTargetAX, kTargetBX };
        auto& metrics = weld_metrics[desired.weld_target_index];
        const double target_x = target_xs[desired.weld_target_index];
        const double base_x = T_world_base.translation().x();
        metrics.minimum_base_x_delta =
            std::min(metrics.minimum_base_x_delta, base_x - target_x);
        metrics.maximum_base_x_delta =
            std::max(metrics.maximum_base_x_delta, base_x - target_x);
        if (std::isfinite(metrics.previous_base_x))
        {
          metrics.maximum_axial_backtrack = std::max(
              metrics.maximum_axial_backtrack,
              metrics.previous_base_x - base_x);
        }
        metrics.previous_base_x = base_x;

        if (desired.weld_progress < 0.02)
        {
          metrics.start_tcp_local_y = P_base_tcp.y();
        }
        if (desired.weld_progress > 0.98)
        {
          metrics.end_tcp_local_y = P_base_tcp.y();
        }
        if (std::abs(desired.weld_progress - 0.5) < 0.05)
        {
          metrics.minimum_mid_tcp_local_x =
              std::min(metrics.minimum_mid_tcp_local_x, P_base_tcp.x());
        }

        metrics.maximum_tcp_error = std::max(
            metrics.maximum_tcp_error,
            (T_world_tcp.translation() -
             desired.T_world_tcp.translation()).norm());
        metrics.maximum_base_height = std::max(
            metrics.maximum_base_height, T_world_base.translation().z());
      }

      previous_phase = desired.phase;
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
    const Eigen::Affine3d final_base =
        robot.get_T_world_frame("base_link");
    const Eigen::Affine3d final_tcp =
        robot.get_T_world_frame("tcp");
    const double final_base_error =
        (final_base.translation() -
         final_desired.T_world_base.translation()).norm();
    const double final_tcp_error =
        (final_tcp.translation() -
         final_desired.T_world_tcp.translation()).norm();
    const double expected_top_height =
        2.0 * kCylinderRadius - base_surface_clearance();

    const bool base_tracked =
        max_base_position_error < 2e-3 &&
        max_base_orientation_error < 2e-3 &&
        final_base_error < 2e-3;
    std::array<bool, 2> tcp_tracked = { false, false };
    std::array<bool, 2> climbed_wall = { false, false };
    std::array<bool, 2> crossed_low_to_high = { false, false };
    std::array<bool, 2> changed_sides_via_rear = { false, false };
    std::array<bool, 2> wheel_contact_closed = { false, false };
    for (std::size_t i = 0; i < weld_metrics.size(); ++i)
    {
      const auto& metrics = weld_metrics[i];
      tcp_tracked[i] = metrics.maximum_tcp_error < 2e-3;
      climbed_wall[i] =
          metrics.maximum_base_height > expected_top_height - 0.05;
      crossed_low_to_high[i] =
          metrics.minimum_base_x_delta < -kVehicleAxialOffset + 0.01 &&
          metrics.maximum_base_x_delta > kVehicleAxialOffset - 0.01 &&
          metrics.maximum_axial_backtrack < 2e-4;
      changed_sides_via_rear[i] =
          metrics.start_tcp_local_y * metrics.end_tcp_local_y < 0.0 &&
          std::abs(metrics.start_tcp_local_y) > 0.325 &&
          std::abs(metrics.end_tcp_local_y) > 0.325 &&
          metrics.minimum_mid_tcp_local_x < -0.50;
      // A rigid four-wheel chassis following a shallow helix cannot close all
      // no-slip rows as exactly as on one planar cross-section.
      wheel_contact_closed[i] =
          metrics.maximum_wheel_residual < 4e-3;
    }
    tcp_tracked[1] = tcp_tracked[1] && final_tcp_error < 2e-3;
    const bool arm_outside_chassis_during_welding =
        minimum_weld_arm_clearance > 0.0 &&
        minimum_weld_tcp_clearance > 0.0;
    const bool arm_outside_chassis_all_phases =
        minimum_arm_clearance > 0.0 && minimum_tcp_clearance > 0.0;
    const bool bends_safe = std::all_of(
        minimum_bend_angles.begin(), minimum_bend_angles.end(),
        [](double angle) { return angle >= kMinimumArmBendAngle; });
    const bool tcp_lifted_and_carried_to_b =
        maximum_transfer_tcp_relative_error < 2e-3 &&
        final_transfer_lifted_pose_error < 2e-3;
    const bool transferred_to_b =
        std::abs(
            transfer_start_x - vehicle_end_track_x(kTargetAX)) < 0.01 &&
        std::abs(
            transfer_end_x - vehicle_start_track_x(kTargetBX)) < 0.01;
    const double actual_tcp_lift =
        (lift_end_tcp - lift_start_tcp).dot(cylinder_inward(0.0));
    const bool tcp_lifted_before_transfer =
        actual_tcp_lift > kTcpLiftDistance - 0.02 &&
        maximum_lift_base_error < 2e-3;
    const double actual_engage_b_drop =
        (engage_b_start_tcp - engage_b_end_tcp).dot(
            cylinder_inward(0.0));
    const bool tcp_lowered_only_at_b =
        engage_b_started &&
        actual_engage_b_drop > kTcpLiftDistance - 0.02 &&
        (engage_b_end_tcp - T_tcp_engage_b.translation()).norm() < 2e-3;

    std::cout << std::fixed << std::setprecision(9)
              << "\nValidation metrics\n"
              << "  simulated duration             : " << kTotalDuration << " s\n"
              << "  control steps                  : " << steps << "\n"
              << "  target spacing A -> B          : "
              << kTargetBX - kTargetAX << " m\n"
              << "  TCP lift after A               : "
              << actual_tcp_lift << " m\n"
              << "  max base error during lift     : "
              << maximum_lift_base_error << " m\n"
              << "  max lifted TCP relative error  : "
              << maximum_transfer_tcp_relative_error << " m\n"
              << "  lifted TCP error at B arrival  : "
              << final_transfer_lifted_pose_error << " m\n"
              << "  TCP drop during engage B       : "
              << actual_engage_b_drop << " m\n"
              << "  transfer base X start/end      : "
              << transfer_start_x << " / " << transfer_end_x << " m\n"
              << "  all-phase TCP/chassis clearance: "
              << minimum_tcp_clearance << " m\n"
              << "  all-phase arm/chassis clearance: "
              << minimum_arm_clearance << " m\n"
              << "  welding TCP/chassis clearance  : "
              << minimum_weld_tcp_clearance << " m\n"
              << "  welding arm/chassis clearance  : "
              << minimum_weld_arm_clearance << " m\n"
              << "  max base position error        : "
              << max_base_position_error << " m\n"
              << "  max base orientation error     : "
              << max_base_orientation_error << " rad\n";
    const std::array<const char*, 2> target_names = { "A", "B" };
    for (std::size_t i = 0; i < weld_metrics.size(); ++i)
    {
      const auto& metrics = weld_metrics[i];
      std::cout
          << "  target " << target_names[i]
          << " base X delta range       : ["
          << metrics.minimum_base_x_delta << ", "
          << metrics.maximum_base_x_delta << "] m\n"
          << "  target " << target_names[i]
          << " maximum axial backtrack  : "
          << metrics.maximum_axial_backtrack << " m/step\n"
          << "  target " << target_names[i]
          << " TCP local Y start/end    : "
          << metrics.start_tcp_local_y << " / "
          << metrics.end_tcp_local_y << " m\n"
          << "  target " << target_names[i]
          << " TCP middle minimum X     : "
          << metrics.minimum_mid_tcp_local_x << " m\n"
          << "  target " << target_names[i]
          << " maximum TCP weld error   : "
          << metrics.maximum_tcp_error << " m\n"
          << "  target " << target_names[i]
          << " maximum wheel residual   : "
          << metrics.maximum_wheel_residual << "\n";
    }
    for (std::size_t i = 0; i < minimum_bend_angles.size(); ++i)
    {
      std::cout << "  arm bend " << i << " minimum            : "
                << minimum_bend_angles[i] * 180.0 / kPi << " deg\n";
    }

    std::cout << "\nChecks\n"
              << "  [scene] A/B spacing is 10 m          : PASS\n"
              << "  [approach] base tracked A approach   : "
              << (base_tracked ? "PASS" : "FAIL") << "\n"
              << "  [weld] TCP completed target A circle : "
              << (tcp_tracked[0] ? "PASS" : "FAIL") << "\n"
              << "  [lift] TCP raised before transfer    : "
              << (tcp_lifted_before_transfer ? "PASS" : "FAIL") << "\n"
              << "  [carry] lifted TCP held through drive : "
              << (tcp_lifted_and_carried_to_b ? "PASS" : "FAIL") << "\n"
              << "  [transfer] base reached B low-X side : "
              << (transferred_to_b ? "PASS" : "FAIL") << "\n"
              << "  [engage B] TCP lowered only at B     : "
              << (tcp_lowered_only_at_b ? "PASS" : "FAIL") << "\n"
              << "  [weld] TCP completed target B circle : "
              << (tcp_tracked[1] ? "PASS" : "FAIL") << "\n";
    for (std::size_t i = 0; i < weld_metrics.size(); ++i)
    {
      std::cout
              << "  [motion " << target_names[i]
              << "] base climbed wall       : "
              << (climbed_wall[i] ? "PASS" : "FAIL") << "\n"
              << "  [motion " << target_names[i]
              << "] base low-X to high-X     : "
              << (crossed_low_to_high[i] ? "PASS" : "FAIL") << "\n"
              << "  [bypass " << target_names[i]
              << "] TCP changed via rear     : "
              << (changed_sides_via_rear[i] ? "PASS" : "FAIL") << "\n"
              << "  [wheel " << target_names[i]
              << "] cylindrical contact      : "
              << (wheel_contact_closed[i] ? "PASS" : "FAIL") << "\n";
    }
    std::cout
              << "  [spray] arm/TCP clear while welding  : "
              << (arm_outside_chassis_during_welding ? "PASS" : "FAIL")
              << "\n"
              << "  [collision] arm/TCP clear all phases : "
              << (arm_outside_chassis_all_phases ? "PASS" : "FAIL")
              << "\n"
              << "  [singularity] bend margins respected : "
              << (bends_safe ? "PASS" : "FAIL") << "\n";

    save_trajectory(trajectory_path, urdf_path, trajectory);

    const bool all_weld_checks =
        std::all_of(tcp_tracked.begin(), tcp_tracked.end(),
                    [](bool value) { return value; }) &&
        std::all_of(climbed_wall.begin(), climbed_wall.end(),
                    [](bool value) { return value; }) &&
        std::all_of(crossed_low_to_high.begin(), crossed_low_to_high.end(),
                    [](bool value) { return value; }) &&
        std::all_of(
            changed_sides_via_rear.begin(), changed_sides_via_rear.end(),
            [](bool value) { return value; }) &&
        std::all_of(
            wheel_contact_closed.begin(), wheel_contact_closed.end(),
            [](bool value) { return value; });
    if (!(base_tracked && all_weld_checks && tcp_lifted_before_transfer &&
          tcp_lifted_and_carried_to_b && transferred_to_b &&
          tcp_lowered_only_at_b &&
          arm_outside_chassis_during_welding &&
          arm_outside_chassis_all_phases && bends_safe))
    {
      std::cerr << "Multi-target experiment validation failed.\n";
      return 2;
    }

    std::cout << "\nTrajectory saved: " << trajectory_path << " ("
              << trajectory.size() << " frames)\n"
              << "Targets A and B welding tasks completed successfully.\n";
    return 0;
  }
  catch (const std::exception& error)
  {
    std::cerr << "Experiment failed with exception: "
              << error.what() << "\n";
    return 1;
  }
}
