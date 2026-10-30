# hero_chassis_controller

RM 英雄机器人麦克纳姆轮底盘控制器，基于 ros_control。

## 功能
- 四轮速度 PID 控制
- 逆运动学：/cmd_vel -> 四轮期望转速
- 正运动学 + 里程计：/odom 与 odom->base_link
- 世界坐标系速度模式（tf 变换）
- 加速度限幅、cmd_vel 超时保护

## 编译
catkin build hero_chassis_controller

## 运行
roslaunch hero_chassis_controller run_simulation_and_controller.launch

## 配置
config/controllers.yaml
