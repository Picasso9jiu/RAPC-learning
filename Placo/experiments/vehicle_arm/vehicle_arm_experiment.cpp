#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "placo/kinematics/kinematics_solver.h"
#include "placo/model/robot_wrapper.h"

#ifndef VEHICLE_ARM_URDF_PATH
#define VEHICLE_ARM_URDF_PATH "vehicle_arm.urdf"
#endif

namespace
{
constexpr double kDt = 0.001;
constexpr double kDuration = 1.0;
constexpr double kWheelRadius = 0.15;
constexpr double kWheelSpeed = 10.0 / 3.0;
constexpr double kChassisHalfLength = 0.50;
constexpr double kChassisHalfWidth = 0.325;
constexpr int kTrajectoryStride = 10;
constexpr std::array<const char*, 14> kVisualLinks = {
  "base_link",     "wheel_LF_link", "wheel_RF_link", "wheel_LR_link", "wheel_RR_link",
  "arm_base",      "arm_link1",     "arm_link2",      "arm_link3",     "arm_link4",
  "arm_link5",     "arm_link6",     "torch",          "tcp",
};

struct TrajectorySample
{
  double t;
  Eigen::VectorXd q;
  Eigen::Vector3d base_xyz;
  Eigen::Vector3d tcp_xyz;
  Eigen::Vector3d tcp_target_xyz;
  std::vector<std::array<double, 7>> link_poses;
};

class WheelIncrementTask : public placo::kinematics::Task
{
public:
  WheelIncrementTask(std::array<std::string, 4> wheel_names, double increment)
    : wheel_names_(std::move(wheel_names)), increment_(increment)
  {
  }

  void update() override
  {
    A = Eigen::MatrixXd::Zero(wheel_names_.size(), solver->N);
    b = Eigen::VectorXd::Constant(wheel_names_.size(), increment_);

    for (std::size_t i = 0; i < wheel_names_.size(); ++i)
    {
      A(i, solver->robot.get_joint_v_offset(wheel_names_[i])) = 1.0;
    }
  }

  std::string type_name() override
  {
    return "wheel_increment";
  }

  std::string error_unit() override
  {
    return "rad";
  }

private:
  std::array<std::string, 4> wheel_names_;
  double increment_;
};

double rotation_error(const Eigen::Matrix3d& target, const Eigen::Matrix3d& actual)
{
  return Eigen::AngleAxisd(target.transpose() * actual).angle();
}

void print_transform(const std::string& label, const Eigen::Affine3d& T)
{
  const Eigen::Quaterniond q(T.linear());
  std::cout << label << "\n"
            << "  xyz  = [" << T.translation().transpose() << "] m\n"
            << "  quat = [x=" << q.x() << ", y=" << q.y() << ", z=" << q.z() << ", w=" << q.w() << "]\n";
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

template <typename Derived>
void write_vector(std::ostream& stream, const Eigen::MatrixBase<Derived>& vector)
{
  stream << "[";
  for (Eigen::Index i = 0; i < vector.size(); ++i)
  {
    if (i > 0)
    {
      stream << ",";
    }
    stream << vector[i];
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
         << "  \"format\": \"placo.vehicle_arm.trajectory.v2\",\n"
         << "  \"urdf\": \"" << urdf_path << "\",\n"
         << "  \"dt\": " << kDt << ",\n"
         << "  \"duration\": " << kDuration << ",\n"
         << "  \"wheel_radius\": " << kWheelRadius << ",\n"
         << "  \"wheel_speed\": " << kWheelSpeed << ",\n"
         << "  \"links\": [";
  for (std::size_t i = 0; i < kVisualLinks.size(); ++i)
  {
    stream << (i == 0 ? "\"" : ",\"") << kVisualLinks[i] << "\"";
  }
  stream << "],\n"
         << "  \"frames\": [\n";

  for (std::size_t i = 0; i < samples.size(); ++i)
  {
    const auto& sample = samples[i];
    stream << "    {\"t\":" << sample.t << ",\"q\":";
    write_vector(stream, sample.q);
    stream << ",\"base_xyz\":";
    write_vector(stream, sample.base_xyz);
    stream << ",\"tcp_xyz\":";
    write_vector(stream, sample.tcp_xyz);
    stream << ",\"tcp_target_xyz\":";
    write_vector(stream, sample.tcp_target_xyz);
    stream << ",\"link_poses\":[";
    for (std::size_t pose_index = 0; pose_index < sample.link_poses.size(); ++pose_index)
    {
      const auto& pose = sample.link_poses[pose_index];
      if (pose_index > 0)
      {
        stream << ",";
      }
      stream << "[";
      for (std::size_t value_index = 0; value_index < pose.size(); ++value_index)
      {
        stream << (value_index == 0 ? "" : ",") << pose[value_index];
      }
      stream << "]";
    }
    stream << "]";
    stream << "}" << (i + 1 < samples.size() ? "," : "") << "\n";
  }

  stream << "  ]\n}\n";
}
}  // namespace

int main(int argc, char** argv)
{
  try
  {
    const std::string urdf_path = argc > 1 ? argv[1] : VEHICLE_ARM_URDF_PATH;
    const std::string trajectory_path =
        argc > 2 ? argv[2] : "vehicle_arm_trajectory.json";
    std::cout << "Loading unified vehicle-arm model:\n  " << urdf_path << "\n";

    placo::model::RobotWrapper robot(urdf_path, placo::model::RobotWrapper::IGNORE_COLLISIONS);

    const std::array<std::string, 4> wheel_names = {
      "wheel_LF",
      "wheel_RF",
      "wheel_LR",
      "wheel_RR",
    };
    const std::array<std::string, 6> arm_names = {
      "joint1",
      "joint2",
      "joint3",
      "joint4",
      "joint5",
      "joint6",
    };

    // Place all four wheel contact points on z=0.
    Eigen::Affine3d T_world_base = Eigen::Affine3d::Identity();
    T_world_base.translation().z() = 0.35;
    robot.set_T_world_fbase(T_world_base);

    // Start away from the fully stretched singular configuration.
    // PlaCo joint values are radians. -pi/2 is clockwise when viewed from +Z
    // and makes the initial arm/TCP point toward the vehicle's -Y side.
    robot.set_joint("joint1", -0.5 * std::acos(-1.0));
    robot.set_joint("joint2", -0.55);
    robot.set_joint("joint3", 1.10);
    robot.set_joint("joint4", 0.0);
    robot.set_joint("joint5", -0.55);
    robot.set_joint("joint6", 0.0);
    robot.update_kinematics();

    std::cout << "Model dimensions: nq=" << robot.model.nq << ", nv=" << robot.model.nv << "\n";
    std::cout << "Expected velocity DoFs: 4 wheels + 6 arm + 6 free-flyer = 16\n";
    std::cout << "Continuous wheels use cos/sin pairs, so configuration size is 7 + 4*2 + 6 = 21\n";

    const Eigen::Affine3d T_world_tcp_initial = robot.get_T_world_frame("tcp");
    const Eigen::Affine3d T_world_base_initial = robot.get_T_world_frame("base_link");
    print_transform("Initial base FK", T_world_base_initial);
    print_transform("Initial TCP FK", T_world_tcp_initial);

    placo::kinematics::KinematicsSolver solver(robot);
    solver.dt = kDt;
    solver.enable_joint_limits(true);
    solver.enable_velocity_limits(true);

    std::vector<placo::kinematics::WheelTask*> wheel_tasks;
    wheel_tasks.reserve(wheel_names.size());
    for (const auto& wheel_name : wheel_names)
    {
      auto& wheel_task = solver.add_wheel_task(wheel_name, kWheelRadius, false);

      // Four ideal coplanar wheels create redundant no-slip equations. Keeping
      // them as strong soft constraints avoids rank-deficient hard equalities
      // while still making their residual directly measurable.
      wheel_task.configure(wheel_name + "_rolling", "soft", 1e9);
      wheel_tasks.push_back(&wheel_task);
    }

    auto& wheel_command =
        solver.add_task(new WheelIncrementTask(wheel_names, kWheelSpeed * kDt));
    wheel_command.configure("wheel_speed_command", "soft", 1e10);

    auto tcp_task = solver.add_frame_task("tcp", T_world_tcp_initial);
    tcp_task.configure("follow_tcp_line", "soft", 1e8, 1e8);

    auto& posture_task = solver.add_joints_task();
    for (const auto& arm_name : arm_names)
    {
      posture_task.set_joint(arm_name, robot.get_joint(arm_name));
    }
    posture_task.configure("arm_posture_regularization", "soft", 1e-4);

    solver.add_regularization_task(1e-8);

    const int steps = static_cast<int>(std::round(kDuration / kDt));
    double max_tcp_position_error = 0.0;
    double max_tcp_orientation_error = 0.0;
    double max_wheel_constraint_residual = 0.0;
    double max_wheel_speed_error = 0.0;
    double max_base_lateral_drift = 0.0;
    double max_base_height_error = 0.0;
    double max_base_roll_pitch = 0.0;

    std::array<double, 6> initial_arm{};
    for (std::size_t i = 0; i < arm_names.size(); ++i)
    {
      initial_arm[i] = robot.get_joint(arm_names[i]);
    }

    const Eigen::Vector3d tcp_commanded_displacement(0.5, 0.1, 0.2);

    std::vector<TrajectorySample> trajectory;
    trajectory.reserve(1 + steps / kTrajectoryStride);
    trajectory.push_back({ 0.0, robot.state.q, T_world_base_initial.translation(),
                           T_world_tcp_initial.translation(), T_world_tcp_initial.translation(),
                           capture_link_poses(robot) });

    for (int step = 0; step < steps; ++step)
    {
      robot.update_kinematics();

      // Vehicle follows world +X through the wheel constraints. Independently,
      // command the TCP along a non-parallel 3D line while keeping its initial
      // orientation.
      const double next_t = (step + 1) * kDt;
      Eigen::Affine3d T_world_tcp_target = T_world_tcp_initial;
      T_world_tcp_target.translation() +=
          tcp_commanded_displacement * next_t / kDuration;
      tcp_task.set_T_world_frame(T_world_tcp_target);

      // solve(true) integrates the solved configuration increment into robot.state.q.
      const Eigen::VectorXd dq = solver.solve(true);

      // A and b are the linearized wheel equations used for this solve.
      for (auto* wheel_task : wheel_tasks)
      {
        max_wheel_constraint_residual =
            std::max(max_wheel_constraint_residual, (wheel_task->A * dq - wheel_task->b).norm());
      }

      robot.update_kinematics();
      const Eigen::Affine3d T_world_tcp = robot.get_T_world_frame("tcp");
      const Eigen::Affine3d T_world_base_now = robot.get_T_world_frame("base_link");

      max_tcp_position_error =
          std::max(max_tcp_position_error,
                   (T_world_tcp.translation() - T_world_tcp_target.translation()).norm());
      max_tcp_orientation_error =
          std::max(max_tcp_orientation_error,
                   rotation_error(T_world_tcp_initial.linear(), T_world_tcp.linear()));

      max_base_lateral_drift =
          std::max(max_base_lateral_drift, std::abs(T_world_base_now.translation().y()));
      max_base_height_error =
          std::max(max_base_height_error, std::abs(T_world_base_now.translation().z() - 0.35));

      const Eigen::Vector3d base_z_world = T_world_base_now.linear().col(2);
      max_base_roll_pitch =
          std::max(max_base_roll_pitch, std::acos(std::clamp(base_z_world.z(), -1.0, 1.0)));

      for (const auto& wheel_name : wheel_names)
      {
        const double actual_speed = dq[robot.get_joint_v_offset(wheel_name)] / kDt;
        max_wheel_speed_error = std::max(max_wheel_speed_error, std::abs(actual_speed - kWheelSpeed));
      }

      if ((step + 1) % kTrajectoryStride == 0)
      {
        trajectory.push_back({ (step + 1) * kDt, robot.state.q, T_world_base_now.translation(),
                               T_world_tcp.translation(), T_world_tcp_target.translation(),
                               capture_link_poses(robot) });
      }
    }

    robot.update_kinematics();
    const Eigen::Affine3d T_world_base_final = robot.get_T_world_frame("base_link");
    const Eigen::Affine3d T_world_tcp_final = robot.get_T_world_frame("tcp");

    double max_arm_joint_change = 0.0;
    for (std::size_t i = 0; i < arm_names.size(); ++i)
    {
      max_arm_joint_change =
          std::max(max_arm_joint_change, std::abs(robot.get_joint(arm_names[i]) - initial_arm[i]));
    }

    const double base_forward_motion =
        T_world_base_final.translation().x() - T_world_base_initial.translation().x();
    const double ideal_forward_motion = kWheelRadius * kWheelSpeed * kDuration;
    Eigen::Affine3d T_world_tcp_final_target = T_world_tcp_initial;
    T_world_tcp_final_target.translation() += tcp_commanded_displacement;
    const double final_position_error =
        (T_world_tcp_final.translation() - T_world_tcp_final_target.translation()).norm();
    const double final_orientation_error =
        rotation_error(T_world_tcp_initial.linear(), T_world_tcp_final.linear());
    const Eigen::Vector3d tcp_actual_displacement =
        T_world_tcp_final.translation() - T_world_tcp_initial.translation();
    const double initial_tcp_x_clearance =
        std::abs(T_world_tcp_initial.translation().x() -
                 T_world_base_initial.translation().x()) -
        kChassisHalfLength;
    const double initial_tcp_y_clearance =
        std::abs(T_world_tcp_initial.translation().y() -
                 T_world_base_initial.translation().y()) -
        kChassisHalfWidth;
    const double initial_tcp_chassis_clearance =
        std::max(initial_tcp_x_clearance, initial_tcp_y_clearance);
    const Eigen::Vector3d tcp_line_direction = tcp_commanded_displacement.normalized();
    const double tcp_line_cross_track_error =
        tcp_actual_displacement.cross(tcp_line_direction).norm();
    const double tcp_line_along_track_error =
        tcp_actual_displacement.dot(tcp_line_direction) - tcp_commanded_displacement.norm();
    const double tcp_vehicle_angle =
        std::acos(std::clamp(tcp_line_direction.dot(Eigen::Vector3d::UnitX()), -1.0, 1.0));

    std::cout << std::fixed << std::setprecision(9);
    print_transform("Final base FK", T_world_base_final);
    print_transform("Final TCP target", T_world_tcp_final_target);
    print_transform("Final TCP FK", T_world_tcp_final);
    std::cout << "\nValidation metrics\n"
              << "  ideal base forward motion      : " << ideal_forward_motion << " m\n"
              << "  actual base forward motion     : " << base_forward_motion << " m\n"
              << "  commanded TCP displacement     : [" << tcp_commanded_displacement.transpose() << "] m\n"
              << "  actual TCP displacement        : [" << tcp_actual_displacement.transpose() << "] m\n"
              << "  TCP/vehicle path angle         : "
              << tcp_vehicle_angle * 180.0 / std::acos(-1.0) << " deg\n"
              << "  TCP line cross-track error     : " << tcp_line_cross_track_error << " m\n"
              << "  TCP line along-track error     : " << tcp_line_along_track_error << " m\n"
              << "  initial TCP X clearance        : " << initial_tcp_x_clearance << " m\n"
              << "  initial TCP Y clearance        : " << initial_tcp_y_clearance << " m\n"
              << "  initial TCP chassis clearance  : " << initial_tcp_chassis_clearance << " m\n"
              << "  final TCP position error       : " << final_position_error << " m\n"
              << "  max TCP position error         : " << max_tcp_position_error << " m\n"
              << "  final TCP orientation error    : " << final_orientation_error << " rad\n"
              << "  max TCP orientation error      : " << max_tcp_orientation_error << " rad\n"
              << "  max wheel constraint residual  : " << max_wheel_constraint_residual << "\n"
              << "  max wheel speed error          : " << max_wheel_speed_error << " rad/s\n"
              << "  max base lateral drift         : " << max_base_lateral_drift << " m\n"
              << "  max base height error          : " << max_base_height_error << " m\n"
              << "  max base roll/pitch            : " << max_base_roll_pitch << " rad\n"
              << "  max arm joint compensation     : " << max_arm_joint_change << " rad\n";

    const bool model_ok = robot.model.nq == 21 && robot.model.nv == 16;
    const bool vehicle_moved = std::abs(base_forward_motion) > 0.05;
    const bool arm_compensated = max_arm_joint_change > 1e-3;
    const bool tcp_starts_outside_chassis =
        initial_tcp_y_clearance > 0.05 && initial_tcp_chassis_clearance > 0.05;
    const bool tcp_line_followed =
        (tcp_actual_displacement - tcp_commanded_displacement).norm() < 1e-4 &&
        tcp_line_cross_track_error < 1e-4 && std::abs(tcp_line_along_track_error) < 1e-4 &&
        tcp_vehicle_angle > 1e-3 && final_position_error < 1e-4 &&
        max_tcp_position_error < 1e-4 && final_orientation_error < 1e-4;
    const bool planar_motion =
        max_base_lateral_drift < 1e-4 && max_base_height_error < 1e-4 && max_base_roll_pitch < 1e-4;
    const bool rolling_closed = max_wheel_constraint_residual < 1e-4;

    std::cout << "\nChecks\n"
              << "  [model] unified nq/nv layout       : " << (model_ok ? "PASS" : "FAIL") << "\n"
              << "  [wheel] vehicle moved              : " << (vehicle_moved ? "PASS" : "FAIL") << "\n"
              << "  [arm] arm compensated base motion  : " << (arm_compensated ? "PASS" : "FAIL") << "\n"
              << "  [TCP] initial pose outside chassis : "
              << (tcp_starts_outside_chassis ? "PASS" : "FAIL") << "\n"
              << "  [TCP] straight-line path followed  : " << (tcp_line_followed ? "PASS" : "FAIL") << "\n"
              << "  [base] planar motion maintained    : " << (planar_motion ? "PASS" : "FAIL") << "\n"
              << "  [chain] wheel constraint closed    : " << (rolling_closed ? "PASS" : "FAIL") << "\n";

    if (!(model_ok && vehicle_moved && arm_compensated && tcp_starts_outside_chassis &&
          tcp_line_followed && planar_motion && rolling_closed))
    {
      std::cerr << "Experiment validation failed.\n";
      return 2;
    }

    save_trajectory(trajectory_path, urdf_path, trajectory);
    std::cout << "\nTrajectory saved: " << trajectory_path << " (" << trajectory.size() << " frames)\n"
              << "Experiment 1 completed successfully.\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << "Experiment failed with exception: " << e.what() << "\n";
    return 1;
  }
}
