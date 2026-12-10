// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
// Physics-only plant: actuator PD and sensor output. No base pose/velocity
// commands.
#include <algorithm>
#include <array>
#include <cmath>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/JointForceCmd.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointPositionReset.hh>
#include <ignition/gazebo/components/JointVelocity.hh>
#include <ignition/msgs/Utility.hh>
#include <ignition/msgs/imu.pb.h>
#include <ignition/msgs/model.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/msgs/odometry.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include <mutex>
#include <sstream>

namespace go2_sim {
class LocomotionSystem : public ignition::gazebo::System,
                         public ignition::gazebo::ISystemConfigure,
                         public ignition::gazebo::ISystemPreUpdate,
                         public ignition::gazebo::ISystemPostUpdate {
  ignition::gazebo::Model model{ignition::gazebo::kNullEntity};
  ignition::transport::Node transport;
  ignition::transport::Node::Publisher imu_pub, odom_pub, joint_pub;
  std::array<std::string, 12> names = {"FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
                                       "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                       "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
                                       "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"};
  std::array<ignition::gazebo::Entity, 12> joints;
  std::array<double, 12> rest = {.1, .8, -1.5, -.1, .8, -1.5, .1, 1., -1.5, -.1, 1., -1.5},
                         target = rest;
  std::mutex mutex;
  double kp = 20, kd = .5, stand_kp = 80, stand_kd = 3;
  bool walking = false;
  bool have_sensor_sample = false;
  ignition::math::Quaterniond previous_sensor_rotation;
  ignition::math::Vector3d previous_sensor_velocity;
  double time = 0, last_command = -1, last_sensor = -1, imu_rate = 250;

public:
  void Configure(const ignition::gazebo::Entity &e, const std::shared_ptr<const sdf::Element> &cfg,
                 ignition::gazebo::EntityComponentManager &ecm,
                 ignition::gazebo::EventManager &) override {
    model = ignition::gazebo::Model(e);
    if (cfg->HasElement("kp"))
      kp = cfg->Get<double>("kp");
    if (cfg->HasElement("kd"))
      kd = cfg->Get<double>("kd");
    if (cfg->HasElement("stand_kp"))
      stand_kp = cfg->Get<double>("stand_kp");
    if (cfg->HasElement("stand_kd"))
      stand_kd = cfg->Get<double>("stand_kd");
    if (cfg->HasElement("initial_joints")) {
      std::istringstream in(cfg->Get<std::string>("initial_joints"));
      for (auto &q : rest)
        if (!(in >> q))
          throw std::invalid_argument("initial_joints requires 12 values");
      target = rest;
    }
    if (cfg->HasElement("imu_rate"))
      imu_rate = cfg->Get<double>("imu_rate");
    if (imu_rate <= 0)
      throw std::invalid_argument("imu_rate must be positive");
    ignition::gazebo::Link base(model.CanonicalLink(ecm));
    base.EnableVelocityChecks(ecm);
    base.EnableAccelerationChecks(ecm);
    for (int i = 0; i < 12; ++i) {
      joints[i] = model.JointByName(ecm, names[i]);
      if (joints[i] == ignition::gazebo::kNullEntity)
        throw std::runtime_error("Missing joint " + names[i]);
      ecm.CreateComponent(joints[i], ignition::gazebo::components::JointPosition());
      ecm.CreateComponent(joints[i], ignition::gazebo::components::JointVelocity());
      // Initial stance only, before physics starts. There are no runtime
      // resets.
      ecm.SetComponentData<ignition::gazebo::components::JointPositionReset>(joints[i], {rest[i]});
    }
    transport.Subscribe("/go2/joint_targets", &LocomotionSystem::OnTarget, this);
    transport.Subscribe("/go2/control_mode", &LocomotionSystem::OnMode, this);
    imu_pub = transport.Advertise<ignition::msgs::IMU>("/go2/imu");
    odom_pub = transport.Advertise<ignition::msgs::Odometry>("/go2/ground_truth");
    joint_pub = transport.Advertise<ignition::msgs::Model>("/go2/joint_states");
  }

  void OnMode(const ignition::msgs::StringMsg &msg) {
    if (msg.data() != "standing" && msg.data() != "walking")
      return;
    std::lock_guard<std::mutex> lock(mutex);
    walking = msg.data() == "walking";
  }

  void OnTarget(const ignition::msgs::Model &msg) {
    std::array<double, 12> next;
    std::array<bool, 12> seen{};
    for (const auto &j : msg.joint())
      for (int i = 0; i < 12; i++)
        if (j.name() == names[i]) {
          if (!std::isfinite(j.axis1().position()))
            return;
          next[i] = j.axis1().position();
          seen[i] = true;
        }
    if (!std::all_of(seen.begin(), seen.end(), [](bool x) { return x; }))
      return;
    std::lock_guard<std::mutex> lock(mutex);
    target = next;
    last_command = time;
  }

  void PreUpdate(const ignition::gazebo::UpdateInfo &info,
                 ignition::gazebo::EntityComponentManager &ecm) override {
    if (info.paused)
      return;
    const double t = std::chrono::duration<double>(info.simTime).count();
    std::array<double, 12> qdes;
    double active_kp, active_kd;
    {
      std::lock_guard<std::mutex> lock(mutex);
      time = t;
      const bool fresh = t - last_command < .2 && t >= last_command;
      qdes = fresh ? target : rest;
      active_kp = fresh && walking ? kp : stand_kp;
      active_kd = fresh && walking ? kd : stand_kd;
    }
    for (int i = 0; i < 12; i++) {
      const auto *q = ecm.Component<ignition::gazebo::components::JointPosition>(joints[i]);
      const auto *dq = ecm.Component<ignition::gazebo::components::JointVelocity>(joints[i]);
      if (!q || !dq || q->Data().empty() || dq->Data().empty())
        continue;
      const double tau =
          std::clamp(active_kp * (qdes[i] - q->Data()[0]) - active_kd * dq->Data()[0], -23.5, 23.5);
      ecm.SetComponentData<ignition::gazebo::components::JointForceCmd>(joints[i], {tau});
    }
  }

  void PostUpdate(const ignition::gazebo::UpdateInfo &info,
                  const ignition::gazebo::EntityComponentManager &ecm) override {
    if (info.paused)
      return;
    const double t = std::chrono::duration<double>(info.simTime).count();
    if (t - last_sensor + 1e-9 < 1. / imu_rate)
      return;
    const double sensor_dt = t - last_sensor;
    ignition::gazebo::Link base(model.CanonicalLink(ecm));
    const auto pose = ignition::gazebo::worldPose(base.Entity(), ecm);
    const auto v = base.WorldLinearVelocity(ecm), w = base.WorldAngularVelocity(ecm),
               a = base.WorldLinearAcceleration(ecm);
    if (!v || !w || !a)
      return;
    // A 200 Hz instantaneous sample can alias the 1 kHz contact impulses.
    // Model an integrating IMU: interval delta rotation / delta velocity,
    // expressed and timestamped at the interval midpoint.
    auto sensor_rotation = pose.Rot();
    auto sensor_omega = pose.Rot().RotateVectorReverse(*w);
    auto sensor_accel = pose.Rot().RotateVectorReverse(*a - ignition::math::Vector3d(0, 0, -9.81));
    double sensor_time = t;
    if (have_sensor_sample && sensor_dt > 0 && sensor_dt < .1) {
      sensor_rotation =
          ignition::math::Quaterniond::Slerp(.5, previous_sensor_rotation, pose.Rot(), true);
      auto delta = previous_sensor_rotation.Inverse() * pose.Rot();
      delta.Normalize();
      if (delta.W() < 0)
        delta = -delta;
      const ignition::math::Vector3d vector(delta.X(), delta.Y(), delta.Z());
      const double norm = vector.Length();
      sensor_omega =
          vector * ((norm > 1e-12 ? 2. * std::atan2(norm, delta.W()) / norm : 2.) / sensor_dt);
      sensor_accel = sensor_rotation.RotateVectorReverse(
          (*v - previous_sensor_velocity) / sensor_dt - ignition::math::Vector3d(0, 0, -9.81));
      sensor_time = t - .5 * sensor_dt;
    }
    previous_sensor_rotation = pose.Rot();
    previous_sensor_velocity = *v;
    have_sensor_sample = true;
    last_sensor = t;
    ignition::msgs::IMU imu;
    auto *stamp = imu.mutable_header()->mutable_stamp();
    stamp->set_sec(static_cast<int64_t>(sensor_time));
    stamp->set_nsec(static_cast<int32_t>((sensor_time - std::floor(sensor_time)) * 1e9));
    auto *frame = imu.mutable_header()->add_data();
    frame->set_key("frame_id");
    frame->add_value("imu");
    ignition::msgs::Set(imu.mutable_orientation(), sensor_rotation);
    ignition::msgs::Set(imu.mutable_angular_velocity(), sensor_omega);
    ignition::msgs::Set(imu.mutable_linear_acceleration(), sensor_accel);
    imu_pub.Publish(imu);
    ignition::msgs::Model state;
    *state.mutable_header() = imu.header();
    state.mutable_header()->mutable_stamp()->set_sec(static_cast<int64_t>(t));
    state.mutable_header()->mutable_stamp()->set_nsec(
        static_cast<int32_t>((t - std::floor(t)) * 1e9));
    for (int i = 0; i < 12; i++) {
      const auto *q = ecm.Component<ignition::gazebo::components::JointPosition>(joints[i]);
      const auto *dq = ecm.Component<ignition::gazebo::components::JointVelocity>(joints[i]);
      if (!q || !dq || q->Data().empty() || dq->Data().empty())
        continue;
      auto *j = state.add_joint();
      j->set_name(names[i]);
      j->mutable_axis1()->set_position(q->Data()[0]);
      j->mutable_axis1()->set_velocity(dq->Data()[0]);
    }
    joint_pub.Publish(state);
    ignition::msgs::Odometry odom;
    *odom.mutable_header() = state.header();
    odom.mutable_header()->mutable_data(0)->set_value(0, "world");
    ignition::msgs::Set(odom.mutable_pose(), pose);
    ignition::msgs::Set(odom.mutable_twist()->mutable_linear(), pose.Rot().RotateVectorReverse(*v));
    ignition::msgs::Set(odom.mutable_twist()->mutable_angular(),
                        pose.Rot().RotateVectorReverse(*w));
    odom_pub.Publish(odom);
  }
};
} // namespace go2_sim
IGNITION_ADD_PLUGIN(go2_sim::LocomotionSystem, ignition::gazebo::System,
                    go2_sim::LocomotionSystem::ISystemConfigure,
                    go2_sim::LocomotionSystem::ISystemPreUpdate,
                    go2_sim::LocomotionSystem::ISystemPostUpdate)
