# 理解类题目笔记（第 1、3、4、7 题）

> 这是答辩提纲，结论要能在仿真/实车数据里找到对应证据。
> 代码行号以当前仓库为准，读之前先打开文件对照。

## 第 1 题：电机常识（5 分）

### 电流与输出扭矩

- 直流无刷电机的电磁转矩与相电流成正比：`τ = Kt · I`，`Kt` 是转矩常数；
- C620 内部是**转矩电流闭环**：上位机给的是电流指令（raw `±16384` ↔ `±20A`），
  C620 通过 FOC 控制三相电流去跟踪它，所以"M3508 被当成一个电流源/力矩源"；
- 因此我们控制器的 PID 输出本质上是**力矩指令**（rm_hw 再按系数换算成电流 raw）。
  这也解释了为什么速度环 PI 就够了：电流环已经由 C620 完成。

### 减速箱提高扭矩的代价

- 理想关系：`τ_out = N·τ_in`，`ω_out = ω_in/N`（N ≈ 19.2）；
- 代价：输出转速降低；折算到电机侧的等效惯量变大（`J_eq = J_rotor·N²`）；
  效率 < 1、发热增加；引入齿隙；对编码器分辨率提出更高要求（转子侧分辨率被缩小到输出侧时除以 N）。

### 编码器的安装位置与校准

- M3508 的编码器在**转子侧**，C620 反馈的是转子机械角度；输出轴角度 = 转子角度 / N；
- 转子侧测量的好处是分辨率高（`8192` 计数/圈，折算到输出侧更细），
  但**齿隙以内的输出轴转动测不到**；
- 上电时角度是绝对位置，但"机械零位"需要标定：rm_hw 的 hw 配置里
  `need calibration: true` 会走标定流程，把 `offset` 写进 `actuator_states`；
- 方向也要标定：右轮 URDF 里的 `mechanical_reduction` 是负值就是用来处理镜像安装的。

### 齿隙与死区对控制的影响

- 齿隙：换向时电机先"空转"一段才带动轮子，表现为换向滞后、速度环小误差时不响应；
- 死区：很小的指令不足以克服静摩擦，轮子不动；
- 对 PID 的影响：积分会在死区内累积（需要 `i_clamp` + `antiwindup`）；
  P 太大时在齿隙两侧来回振荡；D 项对编码器噪声和齿隙冲击敏感；
- 应对：速度环为主、限制 P、加积分限幅、加减速度限幅（本控制器已实现），
  必要时做死区补偿；答辩时用 PlotJuggler 的 target/current velocity 曲线说明。

## 第 3 题：interface 的注册与使用（10 分）

### ros_control 的分层

| 层 | 职责 |
| --- | --- |
| `controller_manager` | 加载/卸载/切换控制器，按周期调用 update |
| `controller_interface::Controller` | 控制器本体：`init/starting/update/stopping` |
| `hardware_interface::RobotHW` | 硬件抽象：注册 `JointStateInterface` / `EffortJointInterface` 等 |
| `transmission_interface` | joint 与 actuator 之间的位置/速度/力矩换算 |
| `joint_limits_interface` | 关节限幅（rm_hw 里在 write 前执行） |

### EffortJointInterface 是怎么注册出来的

1. 实车 URDF 的 `<transmission>` 标签声明了 actuator 和 joint
   （`rm_description/urdf/common/mecanum_wheel.urdf.xacro` 的 `wheel_transmission` 宏）；
2. `RmRobotHW::init()` 里的 `setupTransmission()` 用
   `transmission_interface::TransmissionInterfaceLoader` 解析 URDF；
3. loader 在 `RobotHW` 上注册 `JointStateInterface` 和 `EffortJointInterface`
   （以及 actuator 侧的接口），控制器从 `controller_manager` 拿到的就是它们。

### 你的控制器如何取得 handle、读状态、写命令

- [init()](../src/hero_chassis_controller.cpp#L26)：拿到 `EffortJointInterface*`，
  第 31 行 `effort_joint_interface->getHandle("left_front_wheel_joint")` 得到 `JointHandle`；
- [update()](../src/hero_chassis_controller.cpp#L101)：第 168 行 `joints_[i].getVelocity()`
  读取关节速度（由 actuator 反馈经 transmission 换算而来），
  第 172 行 `joints_[i].setCommand(effort)` 写下力矩命令；
- [插件导出](../src/hero_chassis_controller.cpp#L294)：
  `PLUGINLIB_EXPORT_CLASS(...)` + `hero_chassis_controller_plugins.xml`，
  `controller_manager` 通过 pluginlib 按 `type` 字段加载这个 `.so`。

### 答辩要强调

控制器**只认识 JointHandle**，不知道底下是 Gazebo 还是 CAN；
这是它能复用到实车的原因，也是 ros_control 分层的价值。

## 第 4 题：rm_hw 的设计思路（15 分）

源码位置：`~/ros1_src/rm_control/rm_hw/`（只读源码，运行时用 apt 安装的包）。

### RmRobotHW（`src/hardware_interface/hardware_interface.cpp`）

职责：把"CAN 上的电机"包装成 ros_control 认识的 `RobotHW`。

主要成员：

- `can_buses_`：每条 CAN 总线一个 `CanBus`，负责收发帧；
- `bus_id2act_data_`：`bus -> 反馈帧 ID -> ActData`，保存原始反馈和换算后的状态；
- `transmission_loader_`、`act_to_jnt_state_`、`jnt_to_act_effort_`：
  从 URDF 加载传动，并在 actuator 状态/命令与 joint 状态/命令之间传播；
- `effort_joint_handles_`：注册出去的所有关节力矩句柄；
- 各类 Interface（ActuatorState、EffortActuator、RobotState、Imu、Gpio）和
  `/actuator_states` 发布器——**读取电机原始值就靠这个话题**。

### init / read / write

- `init()`：读 `actuator_coefficient` 与 `actuators` 参数 → 按总线创建 CanBus →
  加载 URDF → 建立 transmission → 建立关节限幅 → 注册接口；
- `read()`：`CanBus::read()` 解码反馈 → 无反馈超过 0.1s 或温度 > 99℃ 的电机标记
  `halted`（速度/力矩清零）→ `act_to_jnt_state_->propagate()` → 把关节命令清零（安全默认）；
- `write()`：`jnt_to_act_effort_->propagate()` 把关节力矩换算成电机力矩 →
  关节限幅 → 再次 propagate → `CanBus::write()` 发 CAN。

### RmRobotHWLoop（`src/control_loop.cpp`）

- 读取三个必填参数：`loop_frequency`、`cycle_time_error_threshold`、`thread_priority`；
- 创建 `controller_manager::ControllerManager`；
- 独立线程按 `1/loop_frequency` 循环：`read` → `controller_manager_->update()` → `write`；
- 周期超时会告警；线程尝试设置 `SCHED_FIFO` 优先级。

### CanBus（`src/hardware_interface/can_bus.cpp`）

- 写：`0x200`（ID 1~4）和 `0x1FF`（ID 5~8），槽位 = `id - 0x201`；
  每帧先清零，再把 `effort2act * exe_effort` 限幅后按 int16 大端写入；
- 读：解析 `0x201~0x208` 的角度、rpm、电流、温度，换算成位置/速度/力矩，
  速度再过一阶低通（`lp_cutoff_frequency`）。

### 和你写的控制器的关系

控制器读写的是 `JointHandle`，RmRobotHW 读写的是 actuator；
中间由 transmission 做换算（见第 7 题）。控制器完全不感知 CAN、C620、反馈帧 ID。

## 第 7 题：actuator 与 joint 的映射（20 分）

### 概念区别

- **joint**：URDF 里的运动学关节，是输出侧（轮子）的量，仿真、可视化、里程计都用它；
- **actuator**：物理电机（转子），CAN 上收发的是它的量；
- **transmission**：两者的映射，包含减速比、方向（符号）和（可选）偏移。

### 换算关系（SimpleTransmission，减速比 N）

```
q_joint   = q_act / N
ω_joint   = ω_act / N
τ_joint   = τ_act · N
```

电机侧看：`τ_act = τ_joint / N`、`ω_act = ω_joint · N`。

hero 的 URDF 中：

```xml
<xacro:wheel_transmission prefix="left_front"  mechanical_reduction="19.2032"/>
<xacro:wheel_transmission prefix="right_front" mechanical_reduction="-19.2032"/>
```

右轮的负号让镜像安装的电机在 joint 侧与左侧保持一致的符号约定。

### 一条命令的完整链路（以 1 N·m 关节力矩为例）

1. 控制器 `setCommand(1.0)`（关节力矩）；
2. transmission：`τ_act = 1.0 / 19.2032 ≈ 0.0521 N·m`；
3. `CanBus`：`raw = effort2act · τ_act ≈ 52437.56 × 0.0521 ≈ 2731`；
4. 大端写入 `0x200` 对应槽位，C620 按电流环输出。

反馈方向反过来：`rpm = 1000` → 转子 `104.7 rad/s` → 关节 `104.7 / 19.2032 ≈ 5.45 rad/s`。

### 为什么需要 transmission（答辩口径）

控制器按机器人语义工作（轮子转多快、给多大力矩），
硬件只认识转子；减速比和方向是机械结构属性，不应该散落在控制器代码里。
transmission 把这层映射集中在 URDF/配置中，换电机或换减速箱只改 URDF，
控制器代码不动。
