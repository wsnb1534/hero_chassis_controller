# hero_chassis_controller

RoboMaster 英雄机器人麦克纳姆轮底盘控制器。

基于 `ros_control` 的 `ControllerBase` 实现，通过 **pluginlib** 以插件形式加载，
可直接运行在 Gazebo 仿真中，也可在真实机器人上由 `controller_manager` 加载。

## 功能

- **四轮速度 PID 控制**：每个轮子一个 `control_toolbox::Pid`，输出关节力矩
- **逆运动学**：订阅 `/cmd_vel`，解算出四个轮子的期望转速
- **正运动学 + 里程计**：由轮子实测转速反解底盘速度，积分得到位姿，发布 `/odom`
- **坐标变换**：广播 `odom` → `base_link`
- **两种速度模式**：底盘坐标系模式 / 全局坐标系模式（通过 tf 变换）
- **cmd_vel 超时保护**：超过设定时间没有新指令则自动停车
- **加速度限幅**：对线速度与角速度指令做加速度约束，避免启停冲击

## 目录结构

```
hero_chassis_controller/
├── CMakeLists.txt
├── package.xml
├── hero_chassis_controller_plugins.xml   # pluginlib 导出描述
├── config/
│   └── controllers.yaml                  # 控制器参数与 PID 参数
├── include/hero_chassis_controller/
│   └── hero_chassis_controller.h
├── launch/
│   └── run_simulation_and_controller.launch
└── src/
    └── hero_chassis_controller.cpp
```

## 依赖

`roscpp` `controller_interface` `hardware_interface` `pluginlib` `control_toolbox`
`realtime_tools` `geometry_msgs` `nav_msgs` `std_msgs` `tf` `tf2` `tf2_ros` `tf2_geometry_msgs`

代码规范检查使用 `roslint`。

## 编译

工作区使用 **catkin_tools**（不是 `catkin_make`）：

```bash
cd ~/catkin_ws
catkin build hero_chassis_controller
source devel/setup.bash
```

代码规范检查：

```bash
catkin build hero_chassis_controller --no-deps --make-args roslint
```

Debug 构建：

```bash
catkin build --force-cmake -DCMAKE_BUILD_TYPE=Debug
```

## 运行

```bash
roslaunch hero_chassis_controller run_simulation_and_controller.launch
```

发送速度指令：

```bash
# 前进 0.3 m/s
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.3, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

> 注意：`rostopic pub -1` 只发送一次，随后会被 `cmd_vel_timeout` 保护停车。
> 持续运动请参考 `teleop_twist_keyboard`。

键盘操控：

```bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

## 参数

全部参数在 `config/controllers.yaml` 中配置，通过 `<rosparam>` 加载到
`/controller/hero_chassis_controller/` 命名空间下。

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `velocity_frame` | string | `base_link` | 速度指令所在坐标系。`base_link` 为底盘坐标系模式；设为 `odom` 或 `map` 则启用全局坐标系模式 |
| `wheel_radius` | double | 0.07625 | 轮子半径（m） |
| `wheel_base` | double | 0.4 | 前后轴距（m） |
| `wheel_track` | double | 0.4 | 左右轮距（m） |
| `max_effort` | double | 5.0 | PID 输出力矩限幅（N·m） |
| `cmd_vel_timeout` | double | 0.5 | 指令超时时间（s），超过该时间未收到新指令则停车；`<= 0` 表示关闭该功能 |
| `max_linear_acceleration` | double | 1.0 | 线加速度上限（m/s²），`<= 0` 表示不限幅 |
| `max_angular_acceleration` | double | 2.0 | 角加速度上限（rad/s²），`<= 0` 表示不限幅 |

每个轮子对应一组 PID 参数，键名为 `left_front_pid`、`right_front_pid`、
`left_back_pid`、`right_back_pid`：

| 参数 | 说明 |
| --- | --- |
| `p` / `i` / `d` | PID 增益 |
| `i_clamp` | 积分项限幅 |
| `antiwindup` | 是否启用抗积分饱和 |

## 话题与 TF

| 方向 | 名称 | 类型 | 说明 |
| --- | --- | --- | --- |
| 订阅 | `/cmd_vel` | `geometry_msgs/Twist` | 底盘速度指令 |
| 发布 | `/odom` | `nav_msgs/Odometry` | 里程计，`pose` 为世界系、`twist` 为车体系 |
| 发布 | `/controller/hero_chassis_controller/target_velocity` | `std_msgs/Float64MultiArray` | 四个轮子的期望转速（rad/s），用于调参时观察跟踪效果 |
| 发布 | `/controller/hero_chassis_controller/current_velocity` | `std_msgs/Float64MultiArray` | 四个轮子的实测转速（rad/s） |
| TF | `odom` → `base_link` | — | 由里程计位姿广播，与 `/odom` 同频率发布 |

轮速数组的顺序固定为：`[左前, 右前, 左后, 右后]`。

## 运动学

记轮半径 `R = wheel_radius`，`k = (wheel_base + wheel_track) / 2`，
底盘速度 `(vx, vy, wz)` 为底盘坐标系下的量。

逆运动学（底盘速度 → 四轮期望转速）：

```
w[左前] = ( vx - vy - k·wz) / R
w[右前] = ( vx + vy + k·wz) / R
w[左后] = ( vx + vy - k·wz) / R
w[右后] = ( vx - vy + k·wz) / R
```

正运动学（四轮实测转速 → 底盘速度），与上式互为逆运算：

```
vx = R·( w[左前] + w[右前] + w[左后] + w[右后]) / 4
vy = R·(-w[左前] + w[右前] + w[左后] - w[右后]) / 4
wz = R·(-w[左前] + w[右前] - w[左后] + w[右后]) / (4·k)
```

里程计使用正运动学得到的实测速度，先按当前朝向旋转到世界系再积分，
因此 `/odom` 的 `pose` 在世界系、`twist` 在车体系。

## 两种速度模式

- **底盘坐标系模式**（`velocity_frame: base_link`）：`/cmd_vel` 直接作为底盘坐标系下的速度，
  机器人原地旋转后再前进会沿新的朝向走。
- **全局坐标系模式**（`velocity_frame: odom`）：`/cmd_vel` 视为世界坐标系下的速度，
  控制器通过 `tf` 查询 `base_link` ← `velocity_frame` 的变换，把指令转到车体系再执行。
  机器人原地旋转后仍然沿世界系同一方向前进。tf 查询失败时输出全零速度，底盘安全停车。

## 调试

`.so` 由 gzserver 通过 `dlopen` 加载进进程，因此**每次重新编译后必须重启 gzserver**，
否则运行的仍是内存中的旧代码。

CLion 中使用 **Attach to process** 附加到 `gzserver` 即可下断点调试 `update()`。

## 已知限制

- 里程计仅由轮速积分得到，未融合 IMU，长时间运行会有累计漂移
- 发布频率默认 50 Hz，暂未从配置文件读取
- 坐标系名称 `odom` / `base_link` 目前为固定值
- 未提供 `dynamic_reconfigure` 接口，PID 参数修改后需重新加载控制器生效
