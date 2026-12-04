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
│   ├── controllers.yaml                  # 仿真：控制器参数与 PID 参数
│   ├── controllers_real.yaml             # 实车：控制器参数与 PID 参数
│   └── hero_hw.yaml                      # 实车：rm_hw 总线与电机配置
├── doc/
│   ├── architecture.md                   # 包架构、依赖与复用性
│   ├── assessment_notes.md               # 第 1/3/4/7 题笔记
│   └── can_bench.md                      # CAN 台架操作说明
├── include/hero_chassis_controller/
│   └── hero_chassis_controller.h
├── launch/
│   ├── run_simulation_and_controller.launch
│   └── run_real_robot.launch             # 实车入口（rm_hw）
├── scripts/
│   ├── can_bench_test.sh                 # 台架发帧
│   ├── parse_feedback.py                 # 反馈帧解析
│   └── fake_motor.py                     # vcan 假电机自测
└── src/
    └── hero_chassis_controller.cpp
```

## 依赖

编译期：`roscpp` `controller_interface` `hardware_interface` `pluginlib` `control_toolbox`
`realtime_tools` `geometry_msgs` `nav_msgs` `std_msgs` `tf` `tf2` `tf2_ros` `tf2_geometry_msgs`

运行期（仅实车 launch 使用，控制器本身不链接）：`rm_hw` `rm_description`
`controller_manager` `joint_state_controller` `robot_state_publisher` `xacro`。

代码规范检查使用 `roslint`。

## 编译

进入容器（display让gazebo和rviz在宿主机运行出来）

```bash
docker exec -it -u wsnb -e DISPLAY=:1 wsnb-noetic bash
```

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

## 实车运行（rm_hw）

**前置依赖**（只需在容器里装一次）：

```bash
sudo apt install ros-noetic-rm-hw can-utils iproute2
```

**建立 CAN 接口**（1 Mbps，接线与 USB-CAN 驱动见 `doc/can_bench.md`）：

```bash
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

C620 电机 ID 设为 1~4，对应反馈帧 `0x201~0x204`；如果实际 ID 不同，
修改 `config/hero_hw.yaml` 里的 `id` 即可。

**启动**：

```bash
roslaunch hero_chassis_controller run_real_robot.launch
```

这个 launch 做四件事：

1. 用 `rm_description` 生成实车 `robot_description`（`use_simulation:=false`，保留 transmission）；
2. 加载 `rm_hw` 的执行器系数与 `config/hero_hw.yaml`；
3. 启动 `rm_hw`（内部创建 `controller_manager`，并在 `/actuator_states` 发布电机原始状态）；
4. 加载 `config/controllers_real.yaml`，spawn `hero_chassis_controller` 和 `joint_state_controller`，
   同时启动 `robot_state_publisher`。

**检查与操控**：

```bash
rostopic hz /joint_states                                   # 四个轮子的关节状态
rostopic echo /actuator_states                              # 角度/转速/电流/温度/频率
rostopic echo /controller/hero_chassis_controller/current_velocity
rosrun teleop_twist_keyboard teleop_twist_keyboard.py       # 键盘操控
```

## 无硬件自测（vcan + 假电机）

没有电机时可以先验证整条软件链路：

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0

# 终端 1：模拟四个 M3508（指令力矩 -> 加速度 -> 速度，含粘性阻尼）
./src/hero_chassis_controller/scripts/fake_motor.py --iface vcan0

# 终端 2：用 vcan 启动 rm_hw + 控制器
roslaunch hero_chassis_controller run_real_robot.launch can_bus:=vcan0
```

此时 `/joint_states`、`/actuator_states`、`/odom` 应当正常发布，`/cmd_vel` 能驱动假电机。
纯 P 控制会有约 10% 的稳态误差（假对象带阻尼），用 `dynparam` 加 I 后会收敛到目标；
假电机只用于验证配置、话题、方向和控制器逻辑，**不能代替实车 PID 调参**。

## CAN 台架（考核第 2 题）

不启动 rm_hw，直接用 `cansend` / `candump`（**必须有控制组队员在场，轮子离地**）：

```bash
# 电机 ID 1，幅值 0.1（正转 2s → 反转 2s → 停）
./src/hero_chassis_controller/scripts/can_bench_test.sh can0 1 0.1

# 另开终端记录反馈并解析成 CSV
candump -L can0 > candump.log
./src/hero_chassis_controller/scripts/parse_feedback.py candump.log -o feedback.csv
```

帧格式、常见问题和验收标准见 `doc/can_bench.md`。

## 实车调参

- `control_toolbox::Pid::init()` 会自动创建 dynamic_reconfigure，所以直接运行：
  `rosrun rqt_reconfigure rqt_reconfigure`，可以**在线修改四个 PID 的 p/i/d/i_clamp**，不用重启；
- 调好后把最终值写回 `config/controllers_real.yaml`（动态参数只在控制器加载期间生效）；
- 用 PlotJuggler 观察 `/controller/hero_chassis_controller/target_velocity`、
  `current_velocity`、`/actuator_states`、`/odom`，依据曲线判断超调、稳态误差、饱和和异常；
- 建议顺序：离地单轮 → 离地四轮 → 落地慢速。先 P 后 I、先小 `max_effort`，实车不要直接套用仿真参数。

## 架构与复用性

控制器只依赖 `hardware_interface::EffortJointInterface`，不链接 Gazebo 或 rm_hw：

- 仿真：`gazebo_ros_control` + URDF transmission 提供 `EffortJointInterface`；
- 实车：`rm_hw` 通过同一条 URDF transmission 链路注册完全相同的接口。

因此仿真和实车共用同一个 `.so`、同一套 `/cmd_vel`/`/odom`/TF 接口，
只在 `launch/` 和 `config/` 中区分硬件。详细设计依据见 `doc/architecture.md`。

## 安全注意

- 控制器自带 `cmd_vel_timeout`（默认 0.5s）和加速度限幅，但**不能替代物理急停**；
- C620 没有默认的断线超时，进程退出后最后一条指令可能继续保持，台架时准备好清零帧和电源开关；
- 第一次上电务必让轮子离地，控制组队员在场。

## 文档

- `doc/architecture.md`：包架构、依赖划分、仿真/实车区别与复用性（第 5 题）
- `doc/assessment_notes.md`：第 1、3、4、7 题的理解笔记
- `doc/can_bench.md`：第 2 题 CAN 台架操作与帧格式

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
