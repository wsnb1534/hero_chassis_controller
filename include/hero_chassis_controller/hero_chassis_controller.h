#ifndef HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H
#define HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H

#include <memory>

#include <control_toolbox/pid.h>
#include <controller_interface/controller.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <hardware_interface/joint_command_interface.h>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <std_msgs/Float64MultiArray.h>
#include <cmath>
#include <tf2_ros/transform_broadcaster.h>

namespace hero_chassis_controller {

class HeroChassisController
    : public controller_interface::Controller<hardware_interface::EffortJointInterface> {
 public:
  bool init(hardware_interface::EffortJointInterface* effort_joint_interface,
            ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh) override;
  void starting(const ros::Time& time) override;
  void update(const ros::Time& time, const ros::Duration& period) override;
  void stopping(const ros::Time& time) override;
  void inverseKinematics(double vx, double vy, double wz, double w[4]) const;
  void forwardKinematics(const double w[4] , double *vx, double *vy, double *wz) const;
 private:
  void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg);
  void odom_update(const ros::Time& time,double vx,double vy,double wz);
  void velocity_update(const double *current_velocity);
  void tf_update(const ros::Time& time);

  hardware_interface::JointHandle joints_[4];
  control_toolbox::Pid pid_[4];

  realtime_tools::RealtimeBuffer<geometry_msgs::Twist> cmd_vel_buffer_;
  ros::Subscriber cmd_vel_sub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::Float64MultiArray>>
      target_velocity_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::Float64MultiArray>>
      current_velocity_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<realtime_tools::RealtimePublisher<nav_msgs::Odometry>> odom_pub_;
  double odom_x_{0.0};       // 世界坐标系下的累计位置 (m)
  double odom_y_{0.0};
  double odom_theta_{0.0};   // 累计朝向 (rad)

  double publish_accumulator_{0.0};
  double publish_rate_{50}; 

  double wheel_radius_{0.07625};
  double wheel_base_{0.4};
  double wheel_track_{0.4};
  double max_effort_{5.0};
  double target_velocity_[4]{};
};

}  // namespace hero_chassis_controller

#endif  // HERO_CHASSIS_CONTROLLER_HERO_CHASSIS_CONTROLLER_H
