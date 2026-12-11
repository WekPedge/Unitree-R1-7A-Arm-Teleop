# R1-7A 末端位姿控制

此目录是 ROS 2 Jazzy 末端控制节点。Pinocchio 4.1 读取工作区的右臂模型 `urdf/urdf/R1-7a-DEX1-R-2.urdf`，两个 MuJoCo 视图在构建时由同一份 URDF 和 SDK 网格生成。底层驱动持有串口并运行关节控制循环。

逆运动学和实测位置检查使用 URDF 与驱动位置软限位的交集。两份工作区 URDF 的 J1–J7 位置限位已与[本机驱动软限位](../drivers/README.md)一致。J3 为 `[-3.455852, 0.313852]` rad，J4 为 `[-3.127956, 0]` rad，J6 为 `[-0.744775, 0.744775]` rad。修改工作区 URDF 或驱动限位后，先重新构建驱动，再重新构建末端节点。

## 构建与启停

从工作空间根目录运行。构建入口面向 Ubuntu 24.04 x86_64，需要已经构建 `drivers/`。启动控制时使用本机图形桌面会话。

```bash
./scripts/build_terminal_control.sh

# 按实际需要使用 --sim 或真机串口。
./scripts/motor_enable.sh start --sim
./scripts/motion_control.sh start
./scripts/terminal_control.sh start
./scripts/terminal_control.sh status
./scripts/terminal_control.sh stop
./scripts/motor_enable.sh stop
```

启动脚本要求驱动处于健康的运动会话，并检查是否已有其他节点发布关节指令。脚本启动两个 MuJoCo 窗口，然后启动末端控制节点。停止时先冻结新目标、通过现有运动停止命令进入保持并保存录包，再关闭控制节点和窗口。电机继续保持，最后一条命令用于单独失能。

若启动时 J2 略小于零或 J4 略大于零，且仍在标定的静止范围内，末端节点会报告 `ready=true`、`driver_hold=true`。此时驱动保持原位，处于 `WAITING_COMMAND`。只有收到有效且逆解可行的目标后才会开始发布指令。指令仍须满足 J2 ≥ 0、J4 ≤ 0，首个目标可能带动这两轴回到指令范围内。

默认 TCP 是 URDF 的 `Link7`。确定实际工具偏置后，可在启动时使用 `--tcp-xyz X Y Z` 和 `--tcp-rpy R P Y` 设置相对 `Link7` 的固定变换，单位为米和弧度。首版只解七个旋转关节，夹爪保持进入控制时的行程。

## ROS 2 接口

| 话题 | 类型与用途 |
| --- | --- |
| `/r1_arm/cartesian/target` | `geometry_msgs/msg/PoseStamped`，`frame_id=base_link`，以米和四元数表示期望位姿，时间戳取当前主机系统时间 |
| `/r1_arm/cartesian/pose` | `geometry_msgs/msg/PoseStamped`，从七轴实测关节角计算的 TCP 位姿，使用反馈时间 |
| `/r1_arm/cartesian/status` | `std_msgs/msg/String`，包含 JSON 格式的节点状态 |
| `/r1_arm/command` | 节点输出的八路关节指令。底层驱动继续做关节保护和总线调度 |
| `/r1_arm/feedback` | 底层驱动发布的八路实测关节反馈 |

面向 VR 和视觉输入时，上游应把设备坐标变换到 `base_link`，并持续发布带时间戳的目标。末端控制器默认以 200 Hz 更新位置指令，关节跟随速度上限 25°/s，限加速度 6 rad/s²。J1–J7 使用 Kp=60、Kd=1。常规末端控制从首个有效跟踪目标开始，在 3 秒内平滑接入空爪七轴重力模型，按实测关节角更新。J2 采用三姿态前伸标定，J3、J4 使用长力臂修正。关节位置参考只跟随规划。七轴重力通过 MIT 的 tau 单独下发，常规标定模式的 tau 只含承重分量。状态字段 `calibrated_gravity_nm` 给出平滑接入和限幅后的七轴前馈，可对照 `/r1_arm/applied_command` 的 `tau`。

IK 的收敛阈值为位置 0.05 mm、姿态 0.001 rad。这两个阈值只衡量模型内的逆解残差。低速画圆匀速段每 10 ms 前进约 0.079 mm，过大的收敛阈值会让求解器连续返回上一个关节位置。两种画圆脚本都以 100 Hz 为目标频率，按实际经过时间计算轨迹，单独渲染视图。遇到延迟会跳过错过的周期。

目标超时、逆解不可用或调用冻结服务时，反馈健康的控制器持续保持最近实际下发的位置，缺少新鲜下发数据时沿用最后的指令位置。冻结期间摩擦前馈归零。驱动执行运动 `stop` 时沿用锁存的静态保持目标，限幅或卸载仍可能改变支撑力。带载时先确认独立机械支撑再停止会话。真机单圈脚本在正常完成或中断后等待按 Enter 再执行这一步。

## 两路 MuJoCo 视图

- **Command** 显示发布到 `/r1_arm/command` 的指令关节角。启动等待指令时显示驱动的 `/r1_arm/applied_command` 保持姿态。暂时没有可配对的指令时，用实测姿态预览并标注 `Feedback preview`。窗口的 `Source` 标明当前数据来源。
- **Feedback** 显示 `/r1_arm/feedback` 回传的实测关节角。

两路由同一进程按同一个渲染节拍更新，指令与不早于它的反馈快照按时间戳配对。视图按消息设置模型关节姿态，用于观察上层下发与底层反馈。夹爪行程按比例映射到模型的两指滑动关节，仅供可视化。真机连接前，`--sim` 下的 Feedback 显示驱动模拟后端的回传。关闭任一窗口会退出双视图，并触发末端会话的停止流程。

## 日志与录包

`Terminal_Control/.run/session.log` 记录启动、窗口及节点日志，`status` 返回会话状态。默认录包覆盖关节指令、实际下发和反馈。需要记录末端目标时用 `R1_RECORD_CARTESIAN=1 ./scripts/motion_control.sh start` 开始运动会话，额外订阅以下 `/r1_arm/cartesian/` 话题。

- `reference` 是原始轨迹，`target` 是积分修正后发给 IK 的目标。两者共用时间戳。计算跟随精度时以 `reference` 为准。
- `correction` 是 JSON 字符串，含同一时间戳 `stamp_ns`、阶段 `stage`、基坐标系平移量 `translation_m` 和左乘的旋转向量 `rotation_vector_rad`。
- `pose` 由反馈关节角做正运动学得到，`status` 记录控制状态和 IK 残差。验证真实工具的绝对精度仍需独立测量。
