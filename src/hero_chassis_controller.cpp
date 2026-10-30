#include "hero_chassis_controller/hero_chassis_controller.h"

#include <algorithm>

#include <pluginlib/class_list_macros.hpp>

namespace hero_chassis_controller {

namespace {

constexpr int kFrontLeft = 0;
constexpr int kFrontRight = 1;
constexpr int kBackLeft = 2;
constexpr int kBackRight = 3;

const char* const kJointNames[4] = {
    "left_front_wheel_joint", "right_front_wheel_joint",
    "left_back_wheel_joint", "right_back_wheel_joint"};

const char* const kPidNames[4] = {
    "left_front_pid", "right_front_pid", "left_back_pid", "right_back_pid"};

}  // namespace

bool HeroChassisController::init(hardware_interface::EffortJointInterface* effort_joint_interface,
                                 ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh) {
  for (int i = 0; i < 4; ++i) {
    joints_[i] = effort_joint_interface->getHandle(kJointNames[i]);
  }

  controller_nh.param("wheel_radius", wheel_radius_, wheel_radius_);
  controller_nh.param("wheel_base", wheel_base_, wheel_base_);
  controller_nh.param("wheel_track", wheel_track_, wheel_track_);
  controller_nh.param("max_effort", max_effort_, max_effort_);

  for (int i = 0; i < 4; ++i) {
    if (!pid_[i].init(ros::NodeHandle(controller_nh, kPidNames[i]))) {
      ROS_ERROR("hero_chassis_controller: failed to init PID [%s]", kPidNames[i]);
      return false;
    }
  }

  cmd_vel_buffer_.writeFromNonRT(geometry_msgs::Twist());
  cmd_vel_sub_ = root_nh.subscribe<geometry_msgs::Twist>(
      "/cmd_vel", 1, &HeroChassisController::cmdVelCallback, this);

  target_velocity_pub_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64MultiArray>(
          controller_nh, "target_velocity", 1));
  current_velocity_pub_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64MultiArray>(
          controller_nh, "current_velocity", 1));

  return true;
}

void HeroChassisController::cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
  cmd_vel_buffer_.writeFromNonRT(*msg);
}

void HeroChassisController::starting(const ros::Time& /*time*/) {
  for (int i = 0; i < 4; ++i) {
    pid_[i].reset();
    joints_[i].setCommand(0.);
    target_velocity_[i] = 0.;
  }
  cmd_vel_buffer_.writeFromNonRT(geometry_msgs::Twist());
}

void HeroChassisController::update(const ros::Time& /*time*/, const ros::Duration& period) {
  const geometry_msgs::Twist* cmd = cmd_vel_buffer_.readFromRT();

  const double k = (wheel_base_ + wheel_track_) / 2.;
  const double vx = cmd->linear.x;
  const double vy = cmd->linear.y;
  const double wz = cmd->angular.z;

  target_velocity_[kFrontLeft] = (vx - vy - k * wz) / wheel_radius_;
  target_velocity_[kFrontRight] = (vx + vy + k * wz) / wheel_radius_;
  target_velocity_[kBackLeft] = (vx + vy - k * wz) / wheel_radius_;
  target_velocity_[kBackRight] = (vx - vy + k * wz) / wheel_radius_;

  double current_velocity[4];
  for (int i = 0; i < 4; ++i) {
    current_velocity[i] = joints_[i].getVelocity();
    const double error = target_velocity_[i] - current_velocity[i];
    double effort = pid_[i].computeCommand(error, period);
    effort = std::max(-max_effort_, std::min(max_effort_, effort));
    joints_[i].setCommand(effort);
  }

  if (target_velocity_pub_ && target_velocity_pub_->trylock()) {
    target_velocity_pub_->msg_.data.resize(4);
    for (int i = 0; i < 4; ++i) {
      target_velocity_pub_->msg_.data[i] = target_velocity_[i];
    }
    target_velocity_pub_->unlockAndPublish();
  }
  if (current_velocity_pub_ && current_velocity_pub_->trylock()) {
    current_velocity_pub_->msg_.data.resize(4);
    for (int i = 0; i < 4; ++i) {
      current_velocity_pub_->msg_.data[i] = current_velocity[i];
    }
    current_velocity_pub_->unlockAndPublish();
  }
}

void HeroChassisController::stopping(const ros::Time& /*time*/) {
  for (int i = 0; i < 4; ++i) {
    pid_[i].reset();
    joints_[i].setCommand(0.);
  }
}

}  // namespace hero_chassis_controller

PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController,
                       controller_interface::ControllerBase)
