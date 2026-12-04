// Copyright 2026 wsnb
#include "hero_chassis_controller/hero_chassis_controller.h"
#include <algorithm>
#include <cmath>
#include <string>
#include <pluginlib/class_list_macros.hpp>

namespace hero_chassis_controller
{
namespace
{
constexpr int kFrontLeft = 0;
constexpr int kFrontRight = 1;
constexpr int kBackLeft = 2;
constexpr int kBackRight = 3;

constexpr char kLeftFrontJoint[] = "left_front_wheel_joint";
constexpr char kRightFrontJoint[] = "right_front_wheel_joint";
constexpr char kLeftBackJoint[] = "left_back_wheel_joint";
constexpr char kRightBackJoint[] = "right_back_wheel_joint";
const char* const kJointNames[4] = { kLeftFrontJoint, kRightFrontJoint, kLeftBackJoint, kRightBackJoint };

const char* const kPidNames[4] = { "left_front_pid", "right_front_pid", "left_back_pid", "right_back_pid" };

}  // namespace

bool HeroChassisController::init(hardware_interface::EffortJointInterface* effort_joint_interface,
                                 ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh)
{
  for (int i = 0; i < 4; ++i)
  {
    joints_[i] = effort_joint_interface->getHandle(kJointNames[i]);
  }

  tf_buffer_.reset(new tf2_ros::Buffer());
  tf_listener_.reset(new tf2_ros::TransformListener(*tf_buffer_));
  controller_nh.param<std::string>("velocity_frame", velocity_frame_, "base_link");

  odom_pub_.reset(new realtime_tools::RealtimePublisher<nav_msgs::Odometry>(  // 初始化odom发布器
      root_nh, "/odom", 50));
  odom_pub_->msg_.header.frame_id = "odom";
  odom_pub_->msg_.child_frame_id = "base_link";

  tf_broadcaster_.reset(new tf2_ros::TransformBroadcaster());  // 初始化tf发布器

  controller_nh.param("wheel_radius", wheel_radius_, wheel_radius_);
  controller_nh.param("wheel_base", wheel_base_, wheel_base_);
  controller_nh.param("wheel_track", wheel_track_, wheel_track_);
  controller_nh.param("max_effort", max_effort_, max_effort_);
  controller_nh.param("cmd_vel_timeout", cmd_vel_timeout_, cmd_vel_timeout_);
  controller_nh.param("max_linear_acceleration", max_linear_acceleration_, max_linear_acceleration_);
  controller_nh.param("max_angular_acceleration", max_angular_acceleration_, max_angular_acceleration_);

  VelocityCommand init_cmd;
  init_cmd.stamp = ros::Time::now();
  cmd_vel_buffer_.writeFromNonRT(init_cmd);

  for (int i = 0; i < 4; ++i)
  {
    if (!pid_[i].init(ros::NodeHandle(controller_nh, kPidNames[i])))
    {
      ROS_ERROR("hero_chassis_controller: failed to init PID [%s]", kPidNames[i]);
      return false;
    }
  }

  cmd_vel_sub_ = root_nh.subscribe<geometry_msgs::Twist>("/cmd_vel", 1, &HeroChassisController::cmdVelCallback, this);

  target_velocity_pub_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64MultiArray>(controller_nh, "target_velocity", 1));
  current_velocity_pub_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64MultiArray>(controller_nh, "current_velocity", 1));

  return true;
}

void HeroChassisController::cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg)
{
  VelocityCommand cmd;
  cmd.twist = *msg;
  cmd.stamp = ros::Time::now();
  cmd_vel_buffer_.writeFromNonRT(cmd);
}

void HeroChassisController::starting(const ros::Time&)
{
  last_vx_ = last_vy_ = last_wz_ = 0.0;
  odom_x_ = odom_y_ = odom_theta_ = 0.0;
  publish_accumulator_ = 0;

  for (int i = 0; i < 4; ++i)
  {
    pid_[i].reset();
    joints_[i].setCommand(0.);
    target_velocity_[i] = 0.;
  }
  VelocityCommand cmd;
  cmd.stamp = ros::Time::now();
  cmd_vel_buffer_.writeFromNonRT(cmd);
}

void HeroChassisController::update(const ros::Time& time, const ros::Duration& period)
{
  const VelocityCommand* cmd_rt = cmd_vel_buffer_.readFromRT();
  geometry_msgs::Twist cmd = cmd_rt->twist;

  if (cmd_vel_timeout_ > 0.0 && (time - cmd_rt->stamp).toSec() > cmd_vel_timeout_)
  {
    cmd = geometry_msgs::Twist();
  }

  double vx = cmd.linear.x;
  double vy = cmd.linear.y;
  double wz = cmd.angular.z;

  if (velocity_frame_ != "base_link")
  {
    try
    {
      geometry_msgs::TransformStamped t = tf_buffer_->lookupTransform("base_link", velocity_frame_, ros::Time(0));

      geometry_msgs::Vector3Stamped v_in, v_out;
      v_in.header.frame_id = velocity_frame_;
      v_in.header.stamp = time;
      v_in.vector.x = vx;
      v_in.vector.y = vy;
      v_in.vector.z = 0.0;

      tf2::doTransform(v_in, v_out, t);

      vx = v_out.vector.x;
      vy = v_out.vector.y;
    }
    catch (const tf2::TransformException& ex)
    {
      vx = vy = wz = 0;  // 没接收到就不动
      // ROS_WARN_THROTTLE(1.0, "hero_chassis_controller: tf转换失败: %s", ex.what());
    }
  }

  const double cycle_dt = period.toSec();
  const double max_dv = max_linear_acceleration_ * cycle_dt;
  if (max_dv > 0)
  {
    const double dvx = vx - last_vx_;
    const double dvy = vy - last_vy_;
    const double dv = std::hypot(dvx, dvy);

    if (dv > max_dv)
    {
      vx = last_vx_ + dvx / dv * max_dv;
      vy = last_vy_ + dvy / dv * max_dv;
    }
  }
  const double max_dw = max_angular_acceleration_ * cycle_dt;
  if (max_dw > 0)
  {
    wz = std::max(last_wz_ - max_dw, std::min(last_wz_ + max_dw, wz));  // 考虑正负
  }
  last_vx_ = vx;
  last_vy_ = vy;
  last_wz_ = wz;

  inverseKinematics(vx, vy, wz, target_velocity_);

  double current_velocity[4];
  for (int i = 0; i < 4; ++i)
  {
    current_velocity[i] = joints_[i].getVelocity();
    if (std::fabs(target_velocity_[i]) < 1e-6)
    {
      pid_[i].reset();   // 指令为零：清积分，避免停车残余力矩
    }
    const double error = target_velocity_[i] - current_velocity[i];
    double effort = pid_[i].computeCommand(error, period);
    effort = std::max(-max_effort_, std::min(max_effort_, effort));
    joints_[i].setCommand(effort);
  }

  forwardKinematics(current_velocity, &vx, &vy, &wz);

  const double dt = period.toSec();
  const double cos = std::cos(odom_theta_);
  const double sin = std::sin(odom_theta_);
  odom_x_ += (vx * cos - vy * sin) * dt;
  odom_y_ += (vx * sin + vy * cos) * dt;
  odom_theta_ += wz * dt;
  odom_theta_ = std::atan2(std::sin(odom_theta_), std::cos(odom_theta_));

  velocity_update(current_velocity);

  publish_accumulator_ += period.toSec();
  if (publish_accumulator_ >= 1.0 / publish_rate_)
  {
    publish_accumulator_ = 0;
    odom_update(time, vx, vy, wz);
    tf_update(time);
  }
}

void HeroChassisController::stopping(const ros::Time&)
{
  for (int i = 0; i < 4; ++i)
  {
    pid_[i].reset();
    joints_[i].setCommand(0.);
  }
}

void HeroChassisController::forwardKinematics(const double w[4], double* vx, double* vy, double* wz) const
{
  const double k = (wheel_base_ + wheel_track_) / 2.0;
  const double r = wheel_radius_;

  *vx = (w[kFrontLeft] + w[kFrontRight] + w[kBackLeft] + w[kBackRight]) * r / 4.0;
  *vy = (-w[kFrontLeft] + w[kFrontRight] + w[kBackLeft] - w[kBackRight]) * r / 4.0;
  *wz = (-w[kFrontLeft] + w[kFrontRight] - w[kBackLeft] + w[kBackRight]) * r / (4.0 * k);
}

void HeroChassisController::inverseKinematics(double vx, double vy, double wz, double w[4]) const
{
  const double k = (wheel_base_ + wheel_track_) / 2.0;
  const double r = wheel_radius_;

  w[kFrontLeft] = (vx - vy - k * wz) / r;
  w[kFrontRight] = (vx + vy + k * wz) / r;
  w[kBackLeft] = (vx + vy - k * wz) / r;
  w[kBackRight] = (vx - vy + k * wz) / r;
}

void HeroChassisController::odom_update(const ros::Time& time, double vx, double vy, double wz)
{
  if (odom_pub_ && odom_pub_->trylock())
  {
    nav_msgs::Odometry& odom = odom_pub_->msg_;

    odom.header.stamp = time;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";

    odom.pose.pose.position.x = odom_x_;
    odom.pose.pose.position.y = odom_y_;
    odom.pose.pose.position.z = 0.0;

    odom.pose.pose.orientation.x = 0.0;
    odom.pose.pose.orientation.y = 0.0;
    odom.pose.pose.orientation.z = std::sin(odom_theta_ / 2.0);
    odom.pose.pose.orientation.w = std::cos(odom_theta_ / 2.0);

    odom.twist.twist.linear.x = vx;
    odom.twist.twist.linear.y = vy;
    odom.twist.twist.angular.z = wz;

    odom_pub_->unlockAndPublish();
  }
}
void HeroChassisController::velocity_update(const double* current_velocity)
{
  if (target_velocity_pub_ && target_velocity_pub_->trylock())
  {
    target_velocity_pub_->msg_.data.resize(4);
    for (int i = 0; i < 4; ++i)
    {
      target_velocity_pub_->msg_.data[i] = target_velocity_[i];
    }
    target_velocity_pub_->unlockAndPublish();
  }
  if (current_velocity_pub_ && current_velocity_pub_->trylock())
  {
    current_velocity_pub_->msg_.data.resize(4);
    for (int i = 0; i < 4; ++i)
    {
      current_velocity_pub_->msg_.data[i] = current_velocity[i];
    }
    current_velocity_pub_->unlockAndPublish();
  }
}

void HeroChassisController::tf_update(const ros::Time& time)
{
  geometry_msgs::TransformStamped tf_msgs;
  tf_msgs.header.stamp = time;
  tf_msgs.header.frame_id = "odom";
  tf_msgs.child_frame_id = "base_link";

  tf_msgs.transform.translation.x = odom_x_;
  tf_msgs.transform.translation.y = odom_y_;
  tf_msgs.transform.translation.z = 0.0;

  tf_msgs.transform.rotation.x = 0.0;
  tf_msgs.transform.rotation.y = 0.0;
  tf_msgs.transform.rotation.z = std::sin(odom_theta_ / 2.0);
  tf_msgs.transform.rotation.w = std::cos(odom_theta_ / 2.0);

  tf_broadcaster_->sendTransform(tf_msgs);
}
}  // namespace hero_chassis_controller

PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController, controller_interface::ControllerBase)
