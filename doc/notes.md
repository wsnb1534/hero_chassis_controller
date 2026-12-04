# 流程概要
## launch
- 加载硬件接口
```xml
  <node name="rm_hw" pkg="rm_hw" type="rm_hw" output="screen" respawn="false"/>
```
仿真用rm_gazebo/RmRobotHWSim
- 启动 rm_hw/gazebo 插件（内部创建 controller_manager）+ controller_spawner + robot_state_publisher
- 加载各种参数进参数服务器
- 加载通讯参数，实车can0（默认），虚拟接口vcan0
```xml
  <arg name="can_bus" default="can0" doc="CAN 接口名，无硬件自测时用 vcan0"/>
```
## package
- 导出plugin:hero_chassis_controller_plugins.xml 声明类名和基类
```xml
<export>
    <controller_interface plugin="${prefix}/hero_chassis_controller_plugins.xml"/>
</export>
```
- 各种依赖（包括plugin）
## controller
- init:导入参数，初始化话题发布器、订阅器，初始化pid控制器
- start：清零速度、坐标，复位pid控制器，将力矩设置为0
- update:1khz实时，正逆运动学，发布odom和tf，pid控制
- stop：pid控制器复位，力矩设置为0
- 导入plugin
```cpp
PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController, controller_interface::ControllerBase)
```
- 无论真机还是仿真，都是读取轮子角速度，发布力矩
## config
- 命名空间：controller/hero_chassis_controller
- 底盘基础数据
- pid参数在各自轮子的controller/hero_chassis_controller/(wheel_name)_pid
```cpp
pid_[i].init(ros::NodeHandle(controller_nh, kPidNames[i]))
```
- 关节状态发布速率

## 仿真
- hardware_interface连接到gazebo_ros_control:读取速度，发布力矩
- 频率取决于 Gazebo 步长

## 真机
- rm_hw:已实现can解析协议驱动3508电机（官方源码已实现）
- 只需写hw配置和launch、yaml
- read:can反馈帧->ActData->transmission->关节状态
- write:关节力矩->transmission->电机力矩->effort2act->0x200帧