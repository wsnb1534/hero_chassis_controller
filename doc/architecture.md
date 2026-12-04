# 包架构与依赖设计（对应考核第 5 题）

## 设计目标

同一份控制器代码，不改一行，既能跑 Gazebo 仿真，也能跑实车。

```
               +--------------------------------------+
/cmd_vel --->  | hero_chassis_controller (插件)        |  ---> effort 命令
               |  IK / PID / FK / odom / tf / 限幅     |
               +--------------------------------------+
                                |
                  硬件无关的 ros_control 接口
                   hardware_interface::EffortJointInterface
                                |
          +---------------------+---------------------+
          |                                           |
   gazebo_ros_control + rm_robot_hw_sim          rm_hw (RmRobotHW + CanBus)
   （仿真时由 gzserver 加载）                    （实车时由 controller_manager 加载）
          |                                           |
        Gazebo 物理引擎                          socketcan -> C620 -> M3508
```

控制器只依赖 `hardware_interface` / `controller_interface` / `control_toolbox`，
不 include 任何 Gazebo 或 rm_hw 的头文件，因此换硬件不需要重新编译控制器。

## 包内布局

```
hero_chassis_controller/
├── include/hero_chassis_controller/
│   └── hero_chassis_controller.h       # 控制器声明
├── src/
│   └── hero_chassis_controller.cpp     # 控制器实现（插件导出）
├── hero_chassis_controller_plugins.xml # pluginlib 描述文件
├── config/
│   ├── controllers.yaml                # 仿真：PID 与控制器参数
│   ├── controllers_real.yaml           # 实车：PID 与控制器参数（可单独调）
│   └── hero_hw.yaml                    # 实车：rm_hw 总线与电机配置
├── launch/
│   ├── run_simulation_and_controller.launch  # 仿真入口
│   └── run_real_robot.launch                 # 实车入口（rm_hw）
├── scripts/
│   ├── can_bench_test.sh               # 第 2 题：台架发帧
│   ├── parse_feedback.py               # 第 2 题：反馈帧解析
│   └── fake_motor.py                   # 无硬件自测：vcan 假电机
├── doc/
│   ├── architecture.md                 # 本文件
│   ├── assessment_notes.md             # 第 1/3/4/7 题笔记
│   └── can_bench.md                    # 第 2 题操作说明
└── README.md
```

## 依赖划分依据

| 依赖 | 类型 | 原因 |
| --- | --- | --- |
| `hardware_interface`、`controller_interface`、`pluginlib`、`control_toolbox`、`realtime_tools` | 编译期 | 控制器直接使用的抽象接口与工具 |
| `geometry_msgs`、`nav_msgs`、`tf2*` | 编译期 | 话题与坐标变换 |
| `rm_hw`、`rm_description`、`controller_manager`、`joint_state_controller`、`robot_state_publisher`、`xacro` | 运行期（`exec_depend` 或启动文件） | 只在实车 launch 里用到；控制器本身不需要链接它们 |
| gazebo、`rm_gazebo` | 运行期（仿真） | 只在仿真 launch 里用到 |

关键点：**rm_hw 不出现在控制器的 `find_package` / `target_link_libraries` 里**。
控制器与硬件之间只通过 `JointHandle` 交互，这正是它能同时跑仿真和实车的原因。

## 仿真与实车的区别

| | 仿真 | 实车 |
| --- | --- | --- |
| 启动文件 | `run_simulation_and_controller.launch` | `run_real_robot.launch` |
| robot_description | `rm_description_for_task` / `rm_description`，带 Gazebo 插件 | `rm_description`，`use_simulation:=false`，带 transmission |
| 硬件接口层 | `gazebo_ros_control` + `rm_robot_hw_sim` | `rm_hw`（`RmRobotHW` + `CanBus`） |
| 关节状态来源 | Gazebo 物理引擎 | CAN 反馈帧（0x201~0x204） |
| 力矩输出去向 | Gazebo 关节 | CAN 控制帧（0x200）→ C620 → M3508 |
| 控制器参数 | `config/controllers.yaml` | `config/controllers_real.yaml` |
| 控制器 `.so` | 同一个 | 同一个 |
| 对外话题/TF | `/cmd_vel`、`/odom`、`odom->base_link` | 完全相同 |

`run_real_robot.launch` 的 `can_bus` 参数可以设成 `vcan0`，配合 `scripts/fake_motor.py`
在没有硬件时验证整条链路（配置、话题、方向、控制器逻辑）。

## 复用性怎么讲（答辩口径）

1. 控制器实现的是 `controller_interface::Controller<EffortJointInterface>`，
   这是 ros_control 定义的抽象层，不绑定具体硬件；
2. 仿真和实车都通过 URDF 的 `<transmission>` 注册出同名的 `EffortJointInterface`，
   所以控制器拿到的 `JointHandle` 语义一致：读关节速度、写关节力矩；
3. 差异全部收敛在"硬件接口层"和"配置文件"里：仿真用 Gazebo 插件，实车用 rm_hw；
   换硬件只需要换 launch 和 hw 配置，不用动控制器；
4. 当前关节名（`left_front_wheel_joint` 等）与 `rm_description` 的 hero URDF 一致，
   若换机器人需要同步修改 `src/hero_chassis_controller.cpp` 里的 `kJointNames`。
