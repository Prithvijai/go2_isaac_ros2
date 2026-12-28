#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

#include <go2_msgs/msg/low_cmd.hpp>
#include <go2_msgs/msg/low_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace go2_sim
{

constexpr std::size_t kNumMotors = 12;
constexpr std::size_t kNumFeet = 4;

// Gazebo system plugin that plays the role of the Go2's motor drivers.
//
//   /lowcmd   (go2_msgs/LowCmd)       -> PD + feedforward torque on the 12 joints, every physics step
//   /lowstate (go2_msgs/LowState)     <- joint angles/speeds/torques, IMU, foot forces
//   /joint_states (sensor_msgs)       <- the same joints, for robot_state_publisher and RViz
//
// Motor order everywhere (index 0..11): FR, FL, RR, RL; each leg hip, thigh, calf.
class Go2GzBridge
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate
{
public:
  ~Go2GzBridge() override;

  void Configure(
    const gz::sim::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm,
    gz::sim::EventManager & event_mgr) override;

  // Before physics: process ROS messages, apply motor torques.
  void PreUpdate(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override;

  // After physics: read the new state, publish it.
  void PostUpdate(
    const gz::sim::UpdateInfo & info,
    const gz::sim::EntityComponentManager & ecm) override;

private:
  bool FindJoints(gz::sim::EntityComponentManager & ecm);
  bool FindBase(gz::sim::EntityComponentManager & ecm);
  void FindFeet(gz::sim::EntityComponentManager & ecm);
  void SetInitialPose(
    const std::shared_ptr<const sdf::Element> & sdf, gz::sim::EntityComponentManager & ecm);

  void ReadState(const gz::sim::EntityComponentManager & ecm);
  double FootForce(std::size_t foot, const gz::sim::EntityComponentManager & ecm) const;
  void PublishState(const builtin_interfaces::msg::Time & stamp);
  void PublishJointStates(const builtin_interfaces::msg::Time & stamp);

  void SetupRos(const std::shared_ptr<const sdf::Element> & sdf);
  void OnLowCmd(const go2_msgs::msg::LowCmd & msg);
  void ApplyMotorTorques(gz::sim::EntityComponentManager & ecm);

  bool ready_{false};

  // Simulation handles
  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::sim::Link base_{gz::sim::kNullEntity};
  std::array<gz::sim::Joint, kNumMotors> joints_;
  std::array<double, kNumMotors> torque_limit_{};          // [Nm] from the URDF <limit effort>
  std::array<std::vector<gz::sim::Entity>, kNumFeet> foot_collisions_;
  gz::math::Vector3d gravity_{0.0, 0.0, -9.81};

  // Latest values
  go2_msgs::msg::LowState state_;
  std::array<double, kNumMotors> tau_applied_{};           // [Nm] what we applied last step
  go2_msgs::msg::LowCmd cmd_;
  bool have_cmd_{false};
  std::chrono::steady_clock::duration sim_time_{0};
  std::chrono::steady_clock::duration last_cmd_time_{0};
  std::chrono::steady_clock::duration last_state_pub_{0};
  std::chrono::steady_clock::duration last_joint_state_pub_{0};

  // Settings, from the <plugin> tag (defaults in Configure)
  std::chrono::steady_clock::duration state_period_{};
  std::chrono::steady_clock::duration joint_state_period_{};
  std::chrono::steady_clock::duration cmd_timeout_{};
  double damping_kd_{1.0};

  // ROS
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  rclcpp::Subscription<go2_msgs::msg::LowCmd>::SharedPtr cmd_sub_;
  rclcpp::Publisher<go2_msgs::msg::LowState>::SharedPtr state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
};

}  // namespace go2_sim
