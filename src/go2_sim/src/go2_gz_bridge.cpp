#include "go2_sim/go2_gz_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Name.hh>

namespace go2_sim
{

namespace
{

// Index i in LowCmd/LowState <-> joint name in the URDF.
const std::array<std::string, kNumMotors> kJointNames = {
  "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
  "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
  "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
  "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
};

// Foot i in LowState.foot_force. Gazebo merges each fixed-jointed foot link
// into its calf, so we look for the foot's collision on the calf link.
const std::array<std::string, kNumFeet> kFootNames = {"FR_foot", "FL_foot", "RR_foot", "RL_foot"};
const std::array<std::string, kNumFeet> kCalfNames = {"FR_calf", "FL_calf", "RR_calf", "RL_calf"};

std::chrono::steady_clock::duration Seconds(double s)
{
  return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(s));
}

builtin_interfaces::msg::Time ToRosTime(std::chrono::steady_clock::duration t)
{
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t).count();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
  stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  return stamp;
}

// Read <name>value</name> from the plugin tag, or use the default.
double SdfDouble(const std::shared_ptr<const sdf::Element> & sdf, const std::string & name, double def)
{
  if (!sdf || !sdf->HasElement(name)) {
    return def;
  }
  return sdf->Get<double>(name);
}

}  // namespace

Go2GzBridge::~Go2GzBridge()
{
  if (executor_ && node_) {
    executor_->remove_node(node_);
  }
}

void Go2GzBridge::Configure(
  const gz::sim::Entity & entity,
  const std::shared_ptr<const sdf::Element> & sdf,
  gz::sim::EntityComponentManager & ecm,
  gz::sim::EventManager & /*event_mgr*/)
{
  model_ = gz::sim::Model(entity);
  if (!model_.Valid(ecm)) {
    gzerr << "[go2_gz_bridge] must be attached to a model\n";
    return;
  }

  if (!FindJoints(ecm) || !FindBase(ecm)) {
    return;  // the error is already printed; ready_ stays false
  }
  FindFeet(ecm);
  SetInitialPose(sdf, ecm);

  // World gravity, used to turn the base acceleration into an accelerometer reading.
  const gz::sim::World world(gz::sim::worldEntity(ecm));
  if (const auto g = world.Gravity(ecm)) {
    gravity_ = *g;
  }

  SetupRos(sdf);
  ready_ = true;
  gzmsg << "[go2_gz_bridge] ready on model [" << model_.Name(ecm) << "]\n";
}

bool Go2GzBridge::FindJoints(gz::sim::EntityComponentManager & ecm)
{
  for (std::size_t i = 0; i < kNumMotors; ++i) {
    const gz::sim::Entity e = model_.JointByName(ecm, kJointNames[i]);
    if (e == gz::sim::kNullEntity) {
      gzerr << "[go2_gz_bridge] joint [" << kJointNames[i] << "] not found\n";
      return false;
    }
    joints_[i] = gz::sim::Joint(e);

    // Gazebo only computes joint position/velocity for joints that ask for it.
    joints_[i].EnablePositionCheck(ecm, true);
    joints_[i].EnableVelocityCheck(ecm, true);

    // Torque limit from the URDF (<limit effort="..."/>), like a real motor's max torque.
    torque_limit_[i] = 0.0;
    if (const auto axes = joints_[i].Axis(ecm); axes && !axes->empty()) {
      torque_limit_[i] = axes->front().Effort();
    }
    if (!(torque_limit_[i] > 0.0) || std::isinf(torque_limit_[i])) {
      gzwarn << "[go2_gz_bridge] no effort limit on [" << kJointNames[i] << "], using 45 Nm\n";
      torque_limit_[i] = 45.0;
    }
  }
  return true;
}

bool Go2GzBridge::FindBase(gz::sim::EntityComponentManager & ecm)
{
  base_ = gz::sim::Link(model_.LinkByName(ecm, "base"));
  if (!base_.Valid(ecm)) {
    gzerr << "[go2_gz_bridge] link [base] not found\n";
    return false;
  }
  base_.EnableVelocityChecks(ecm, true);
  base_.EnableAccelerationChecks(ecm, true);
  return true;
}

void Go2GzBridge::FindFeet(gz::sim::EntityComponentManager & ecm)
{
  for (std::size_t f = 0; f < kNumFeet; ++f) {
    const gz::sim::Link calf(model_.LinkByName(ecm, kCalfNames[f]));
    for (const gz::sim::Entity c : calf.Collisions(ecm)) {
      const auto * name = ecm.Component<gz::sim::components::Name>(c);
      if (name && name->Data().find(kFootNames[f]) != std::string::npos) {
        // Asking for this component makes the Physics system report this collision's contacts.
        ecm.CreateComponent(c, gz::sim::components::ContactSensorData());
        foot_collisions_[f].push_back(c);
      }
    }
    if (foot_collisions_[f].empty()) {
      gzwarn << "[go2_gz_bridge] no collision found for [" << kFootNames[f]
             << "], its foot_force will stay 0\n";
    }
  }
}


void Go2GzBridge::SetInitialPose(
  const std::shared_ptr<const sdf::Element> & sdf, gz::sim::EntityComponentManager & ecm)
{
  std::array<double, kNumMotors> q0{};
  for (std::size_t leg = 0; leg < 4; ++leg) {  // default: standing pose
    q0[leg * 3 + 0] = 0.0;
    q0[leg * 3 + 1] = 0.67;
    q0[leg * 3 + 2] = -1.3;
  }
  if (sdf && sdf->HasElement("initial_q")) {
    std::istringstream in(sdf->Get<std::string>("initial_q"));
    for (std::size_t i = 0; i < kNumMotors; ++i) {
      if (!(in >> q0[i])) {
        gzerr << "[go2_gz_bridge] <initial_q> needs 12 numbers, using the default pose\n";
        break;
      }
    }
  }
  for (std::size_t i = 0; i < kNumMotors; ++i) {
    joints_[i].ResetPosition(ecm, {q0[i]});
    joints_[i].ResetVelocity(ecm, {0.0});
  }
}


void Go2GzBridge::SetupRos(const std::shared_ptr<const sdf::Element> & sdf)
{
  state_period_ = Seconds(1.0 / SdfDouble(sdf, "state_rate", 500.0));
  joint_state_period_ = Seconds(1.0 / SdfDouble(sdf, "joint_state_rate", 100.0));
  cmd_timeout_ = Seconds(SdfDouble(sdf, "cmd_timeout", 0.1));
  damping_kd_ = SdfDouble(sdf, "damping_kd", 1.0);

  if (!rclcpp::ok()) {
    // No signal handlers: Ctrl+C belongs to Gazebo, not to us.
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  }
  node_ = std::make_shared<rclcpp::Node>("go2_gz_bridge");
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  // Best effort + keep only the newest message: for control, an old message is a useless message.
  cmd_sub_ = node_->create_subscription<go2_msgs::msg::LowCmd>(
    "lowcmd", rclcpp::SensorDataQoS(),
    [this](const go2_msgs::msg::LowCmd & msg) {OnLowCmd(msg);});
  state_pub_ = node_->create_publisher<go2_msgs::msg::LowState>("lowstate", rclcpp::SensorDataQoS());
  joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
}

void Go2GzBridge::OnLowCmd(const go2_msgs::msg::LowCmd & msg)
{
  // Reject the whole message if any number is NaN/inf or a gain is negative.
  for (const auto & m : msg.motor_cmd) {
    const bool finite = std::isfinite(m.q) && std::isfinite(m.dq) && std::isfinite(m.tau) &&
      std::isfinite(m.kp) && std::isfinite(m.kd);
    if (!finite || m.kp < 0.0f || m.kd < 0.0f) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000, "Ignoring invalid /lowcmd");
      return;
    }
  }
  cmd_ = msg;
  have_cmd_ = true;
  last_cmd_time_ = sim_time_;
}

void Go2GzBridge::PreUpdate(
  const gz::sim::UpdateInfo & info,
  gz::sim::EntityComponentManager & ecm)
{
  if (!ready_ || info.paused) {
    return;
  }
  sim_time_ = info.simTime;

  // Run ROS callbacks (OnLowCmd) here, on Gazebo's thread: no locks needed.
  executor_->spin_some();

  ApplyMotorTorques(ecm);
}

void Go2GzBridge::ApplyMotorTorques(gz::sim::EntityComponentManager & ecm)
{
  const bool cmd_fresh = have_cmd_ && (sim_time_ - last_cmd_time_) <= cmd_timeout_;

  for (std::size_t i = 0; i < kNumMotors; ++i) {
    const auto pos = joints_[i].Position(ecm);
    const auto vel = joints_[i].Velocity(ecm);
    if (!pos || pos->empty() || !vel || vel->empty()) {
      continue;  // first step: Gazebo has not filled them in yet
    }
    const double q = pos->front();
    const double dq = vel->front();

    double tau = 0.0;
    if (cmd_fresh) {
      // The motor law: tau = kp (q_target - q) + kd (dq_target - dq) + tau_ff
      const auto & c = cmd_.motor_cmd[i];
      tau = c.kp * (c.q - q) + c.kd * (c.dq - dq) + c.tau;
    } else {
      // No command, or it stopped arriving: damping only, so the robot sinks down gently.
      tau = -damping_kd_ * dq;
    }

    tau = std::clamp(tau, -torque_limit_[i], torque_limit_[i]);
    joints_[i].SetForce(ecm, {tau});
    tau_applied_[i] = tau;
  }
}

void Go2GzBridge::PostUpdate(
  const gz::sim::UpdateInfo & info,
  const gz::sim::EntityComponentManager & ecm)
{
  if (!ready_ || info.paused) {
    return;
  }

  const auto stamp = ToRosTime(info.simTime);
  const bool state_due = info.simTime - last_state_pub_ >= state_period_;
  const bool joint_state_due = info.simTime - last_joint_state_pub_ >= joint_state_period_;
  if (!state_due && !joint_state_due) {
    return;
  }

  ReadState(ecm);
  if (state_due) {
    PublishState(stamp);
    last_state_pub_ = info.simTime;
  }
  if (joint_state_due) {
    PublishJointStates(stamp);
    last_joint_state_pub_ = info.simTime;
  }
}

void Go2GzBridge::ReadState(const gz::sim::EntityComponentManager & ecm)
{
  // Motors
  for (std::size_t i = 0; i < kNumMotors; ++i) {
    auto & m = state_.motor_state[i];
    const auto pos = joints_[i].Position(ecm);
    const auto vel = joints_[i].Velocity(ecm);
    m.q = (pos && !pos->empty()) ? static_cast<float>(pos->front()) : 0.0f;
    m.dq = (vel && !vel->empty()) ? static_cast<float>(vel->front()) : 0.0f;
    m.tau_est = static_cast<float>(tau_applied_[i]);
  }

  // IMU, computed from the base link: exact values, no noise or bias.
  const auto pose = base_.WorldPose(ecm);
  const auto ang_vel = base_.WorldAngularVelocity(ecm);
  const auto lin_acc = base_.WorldLinearAcceleration(ecm);
  if (pose) {
    const gz::math::Quaterniond & r = pose->Rot();
    auto & imu = state_.imu;
    imu.header.frame_id = "base";
    imu.orientation.w = r.W();
    imu.orientation.x = r.X();
    imu.orientation.y = r.Y();
    imu.orientation.z = r.Z();
    if (ang_vel) {
      // Gyroscope: rotation speed, expressed in the body frame.
      const auto w = r.RotateVectorReverse(*ang_vel);
      imu.angular_velocity.x = w.X();
      imu.angular_velocity.y = w.Y();
      imu.angular_velocity.z = w.Z();
    }
    if (lin_acc) {
      // Accelerometer: measures acceleration minus gravity (standing still reads +9.81 up).
      const auto a = r.RotateVectorReverse(*lin_acc - gravity_);
      imu.linear_acceleration.x = a.X();
      imu.linear_acceleration.y = a.Y();
      imu.linear_acceleration.z = a.Z();
    }
  }

  // Feet
  for (std::size_t f = 0; f < kNumFeet; ++f) {
    state_.foot_force[f] = static_cast<float>(FootForce(f, ecm));
  }
}

double Go2GzBridge::FootForce(std::size_t foot, const gz::sim::EntityComponentManager & ecm) const
{
  gz::math::Vector3d total;
  for (const gz::sim::Entity c : foot_collisions_[foot]) {
    const auto * data = ecm.Component<gz::sim::components::ContactSensorData>(c);
    if (!data) {
      continue;
    }
    for (const auto & contact : data->Data().contact()) {
      // A contact holds the force on both bodies; take the one acting on our foot.
      const bool foot_is_body1 = contact.collision1().id() == c;
      for (const auto & w : contact.wrench()) {
        const auto & f = foot_is_body1 ? w.body_1_wrench().force() : w.body_2_wrench().force();
        total += gz::math::Vector3d(f.x(), f.y(), f.z());
      }
    }
  }
  return total.Length();
}

void Go2GzBridge::PublishState(const builtin_interfaces::msg::Time & stamp)
{
  state_.header.stamp = stamp;
  state_.header.frame_id = "base";
  state_.imu.header.stamp = stamp;
  state_pub_->publish(state_);
}

void Go2GzBridge::PublishJointStates(const builtin_interfaces::msg::Time & stamp)
{
  sensor_msgs::msg::JointState js;
  js.header.stamp = stamp;
  js.name.assign(kJointNames.begin(), kJointNames.end());
  js.position.resize(kNumMotors);
  js.velocity.resize(kNumMotors);
  js.effort.resize(kNumMotors);
  for (std::size_t i = 0; i < kNumMotors; ++i) {
    js.position[i] = state_.motor_state[i].q;
    js.velocity[i] = state_.motor_state[i].dq;
    js.effort[i] = state_.motor_state[i].tau_est;
  }
  joint_state_pub_->publish(js);
}

}  // namespace go2_sim

GZ_ADD_PLUGIN(
  go2_sim::Go2GzBridge,
  gz::sim::System,
  go2_sim::Go2GzBridge::ISystemConfigure,
  go2_sim::Go2GzBridge::ISystemPreUpdate,
  go2_sim::Go2GzBridge::ISystemPostUpdate)
