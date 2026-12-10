// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
// Nav-level planar motion; joint poses are animation, not a gait controller.
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/JointPositionReset.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include <ignition/msgs/twist.pb.h>
#include <ignition/msgs/imu.pb.h>
#include <ignition/msgs/odometry.pb.h>
#include <ignition/msgs/model.pb.h>
#include <ignition/msgs/Utility.hh>
#include <mutex>
#include <array>
#include "go2_sim/gait.hpp"
#include <algorithm>
#include <cmath>

namespace go2_sim {
class PlanarSystem : public ignition::gazebo::System,
                     public ignition::gazebo::ISystemConfigure,
                     public ignition::gazebo::ISystemPreUpdate {
  ignition::gazebo::Model model{ignition::gazebo::kNullEntity};
  ignition::transport::Node transport;
  ignition::transport::Node::Publisher imu_pub, odom_pub, joint_pub;
  std::mutex mutex;
  ignition::msgs::Twist command;
  double imu_rate = 250, last_imu_pub = -1;
  double gait_phase = 0;
  double previous_imu_vx = 0, previous_imu_vy = 0, previous_imu_yaw = 0;
  bool have_imu_sample = false;
  double x = -19, y = 1, z = .3, yaw = 0, vx = 0, vy = 0, wz = 0, last_command = -100, sim_time = 0,
         last_pub = -1;
  std::array<std::string, 12> names = {"FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
                                       "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                       "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
                                       "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"};

public:
  void Configure(const ignition::gazebo::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &config,
                 ignition::gazebo::EntityComponentManager &ecm,
                 ignition::gazebo::EventManager &) override {
    model = ignition::gazebo::Model(entity);
    if (config->HasElement("imu_rate"))
      imu_rate = config->Get<double>("imu_rate");
    if (imu_rate <= 0)
      throw std::invalid_argument("imu_rate must be positive");
    auto pose = config->HasElement("initial_pose")
                    ? config->Get<ignition::math::Pose3d>("initial_pose")
                    : ecm.Component<ignition::gazebo::components::Pose>(entity)->Data();
    x = pose.Pos().X();
    y = pose.Pos().Y();
    z = pose.Pos().Z();
    yaw = pose.Rot().Yaw();
    transport.Subscribe("/go2/cmd_vel", &PlanarSystem::OnCommand, this);
    imu_pub = transport.Advertise<ignition::msgs::IMU>("/go2/imu");
    odom_pub = transport.Advertise<ignition::msgs::Odometry>("/go2/ground_truth");
    joint_pub = transport.Advertise<ignition::msgs::Model>("/go2/joint_states");
  }

  void OnCommand(const ignition::msgs::Twist &msg) {
    std::lock_guard<std::mutex> lock(mutex);
    command = msg;
    last_command = sim_time;
  }

  void PreUpdate(const ignition::gazebo::UpdateInfo &info,
                 ignition::gazebo::EntityComponentManager &ecm) override {
    if (info.paused)
      return;
    double dt = std::chrono::duration<double>(info.dt).count();
    if (dt <= 0 || dt > .1)
      return;
    double t = std::chrono::duration<double>(info.simTime).count();
    ignition::msgs::Twist cmd;
    {
      std::lock_guard<std::mutex> lock(mutex);
      sim_time = t;
      if (t - last_command < .3 && t >= last_command)
        cmd = command;
    }
    // Physics owns planar position and collision response. Never integrate a
    // second pose or reject all command axes using a planner footprint.
    const auto actual = ignition::gazebo::worldPose(model.CanonicalLink(ecm), ecm);
    const double heading = actual.Rot().Yaw();
    const double wx = (actual.Pos().X() - x) / dt, wy = (actual.Pos().Y() - y) / dt;
    vx = std::cos(heading) * wx + std::sin(heading) * wy;
    vy = -std::sin(heading) * wx + std::cos(heading) * wy;
    wz = std::atan2(std::sin(heading - yaw), std::cos(heading - yaw)) / dt;
    x = actual.Pos().X();
    y = actual.Pos().Y();
    yaw = heading;
    ignition::gazebo::Link base(model.CanonicalLink(ecm));
    const double command_x = std::clamp(cmd.linear().x(), -.75, .75);
    const double command_y = std::clamp(cmd.linear().y(), -.35, .35);
    // Link::SetLinearVelocity expects link-frame velocity. cmd_vel already
    // uses base_link axes; rotating here applies yaw twice in the physics engine.
    base.SetLinearVelocity(ecm, {command_x, command_y, 0.});
    base.SetAngularVelocity(ecm, {0., 0., std::clamp(cmd.angular().z(), -1., 1.)});
    // Retain the requested planar navigation model and animated gait: only
    // height/roll/pitch are constrained; x/y/yaw come from contact-resolved physics.
    ignition::math::Pose3d pose(x, y, z, 0, 0, yaw);
    if (std::abs(actual.Pos().Z() - z) > 1e-6 || std::abs(actual.Rot().Roll()) > 1e-6 ||
        std::abs(actual.Rot().Pitch()) > 1e-6)
      model.SetWorldPoseCmd(ecm, pose);
    ignition::msgs::IMU imu;
    auto stamp = imu.mutable_header()->mutable_stamp();
    stamp->set_sec(static_cast<int64_t>(t));
    stamp->set_nsec(static_cast<int32_t>((t - std::floor(t)) * 1e9));
    auto frame = imu.mutable_header()->add_data();
    frame->set_key("frame_id");
    frame->add_value("imu");
    ignition::msgs::Set(imu.mutable_orientation(), pose.Rot());
    if (t - last_imu_pub + 1e-9 >= 1. / imu_rate) {
      // Integrate over the IMU interval, not one physics tick. Otherwise
      // sub-sampled velocity/contact impulses disappear from the IMU stream.
      const double sensor_dt = t - last_imu_pub;
      double sensor_time = t, sensor_yaw = yaw, ax = 0, ay = 0, omega = wz;
      if (have_imu_sample && sensor_dt > 0 && sensor_dt < .1) {
        const double dyaw =
            std::atan2(std::sin(yaw - previous_imu_yaw), std::cos(yaw - previous_imu_yaw));
        sensor_yaw = previous_imu_yaw + .5 * dyaw;
        omega = dyaw / sensor_dt;
        const double ax_world = (wx - previous_imu_vx) / sensor_dt;
        const double ay_world = (wy - previous_imu_vy) / sensor_dt;
        ax = std::cos(sensor_yaw) * ax_world + std::sin(sensor_yaw) * ay_world;
        ay = -std::sin(sensor_yaw) * ax_world + std::cos(sensor_yaw) * ay_world;
        sensor_time -= .5 * sensor_dt;
      }
      previous_imu_vx = wx;
      previous_imu_vy = wy;
      previous_imu_yaw = yaw;
      have_imu_sample = true;
      last_imu_pub = t;
      stamp->set_sec(static_cast<int64_t>(sensor_time));
      stamp->set_nsec(static_cast<int32_t>((sensor_time - std::floor(sensor_time)) * 1e9));
      ignition::msgs::Set(imu.mutable_orientation(), ignition::math::Quaterniond(0, 0, sensor_yaw));
      imu.mutable_angular_velocity()->set_z(omega);
      imu.mutable_linear_acceleration()->set_x(ax);
      imu.mutable_linear_acceleration()->set_y(ay);
      imu.mutable_linear_acceleration()->set_z(9.81);
      imu_pub.Publish(imu);
      // Joint and truth observations below describe the current physics state.
      stamp->set_sec(static_cast<int64_t>(t));
      stamp->set_nsec(static_cast<int32_t>((t - std::floor(t)) * 1e9));
    }
    ignition::msgs::Model joints;
    *joints.mutable_header() = imu.header();
    if (std::hypot(vx, vy) + .24 * std::abs(wz) > .001)
      gait_phase = std::fmod(gait_phase + 2.2 * dt, 1.);
    for (int leg = 0; leg < 4; leg++) {
      const auto pos = gaitLeg(leg, gait_phase, vx, vy, wz, z);
      for (int j = 0; j < 3; j++) {
        const auto entity = model.JointByName(ecm, names[3 * leg + j]);
        if (entity != ignition::gazebo::kNullEntity)
          ecm.SetComponentData<ignition::gazebo::components::JointPositionReset>(entity, {pos[j]});
        auto joint = joints.add_joint();
        joint->set_name(names[3 * leg + j]);
        joint->mutable_axis1()->set_position(pos[j]);
      }
    }
    if (t - last_pub >= .02) {
      ignition::msgs::Odometry odom;
      *odom.mutable_header() = imu.header();
      odom.mutable_header()->mutable_data(0)->set_value(0, "world");
      ignition::msgs::Set(odom.mutable_pose(), pose);
      odom.mutable_twist()->mutable_linear()->set_x(vx);
      odom.mutable_twist()->mutable_linear()->set_y(vy);
      odom.mutable_twist()->mutable_angular()->set_z(wz);
      odom_pub.Publish(odom);
      joint_pub.Publish(joints);
      last_pub = t;
    }
  }
};
} // namespace go2_sim
IGNITION_ADD_PLUGIN(go2_sim::PlanarSystem, ignition::gazebo::System,
                    go2_sim::PlanarSystem::ISystemConfigure,
                    go2_sim::PlanarSystem::ISystemPreUpdate)
