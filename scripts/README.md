# scripts 操作手册

下面的命令都从工作空间根目录运行。日常主动臂遥操数采使用 `motor_enable.sh` 使能和失能，使用 `follow_controller_arm.sh --execute` 接管并录包。完整的按键和查包步骤见[机械臂使能与数采指南](../readme.md)。

## ROS 2 驱动与运动控制

| 脚本 | 什么时候用 | 常用命令 |
| --- | --- | --- |
| [motor_enable.sh](motor_enable.sh) | 管理驱动、串口和电机使能。启动成功后从动臂进入 `HOLD`。`stop` 失能并释放串口。 | 真机 `./scripts/motor_enable.sh start --tty /dev/ttyUSB1`。模拟 `./scripts/motor_enable.sh start --sim`。也支持 `status`、`stop`。 |
| [follow_controller_arm.sh](follow_controller_arm.sh) | 主动臂遥操数采。驱动处于空闲 `HOLD` 时运行，核对角度后按 Enter，程序自动开始运动会话并录制主从臂数据。 | `./scripts/follow_controller_arm.sh --execute`。省略 `--execute` 只读对照角度。 |
| [diagnose_follow_timing.sh](diagnose_follow_timing.sh) | 离线检查已封包的遥操数据，报告时间间隔和暂停、恢复、故障事件。 | `./scripts/diagnose_follow_timing.sh` 默认读取最新遥操包，也可指定目录或单个 MCAP 文件。 |
| [motion_control.sh](motion_control.sh) | 其他 ROS 上游控制器使用的会话入口。`start` 启动运动会话并录包，默认记录请求指令、实际下发和电机反馈。`stop` 结束录包并交接保持。主动臂跟随脚本会自行调用这两项。 | `./scripts/motion_control.sh start`、`status`、`stop`。电机报错时可用 `fault_reset` 清故障。 |
| [terminal_control.sh](terminal_control.sh) | 用末端位姿目标控制七轴机械臂。先使能，再启动运动会话，随后用本脚本打开控制节点和 Command / Feedback 两路 MuJoCo 视图。 | `./scripts/terminal_control.sh start`、`status`、`stop`。停止时会结束运动会话并封包。 |

从动臂的串口号按实际接线填写。做末端位姿控制时，如果还需要记录末端目标、位姿和状态，在开启运动会话时运行 `R1_RECORD_CARTESIAN=1 ./scripts/motion_control.sh start`。详见 [ROS 2 驱动说明](../drivers/README.md)和[末端控制说明](../Terminal_Control/README.md)。

## 主动臂标定、预览与构建

| 脚本 | 用途和入口 |
| --- | --- |
| [calibrate_controller_arm.sh](calibrate_controller_arm.sh) | 首次用 `--port "$LEADER_PORT" --ids 1,2,3,4,5,6,7` 采集七轴端点，写入本机 `Controller_Arm/config/calibration.json` 和各轴 CSV。用 `--resume` 续标，端点完成后用 `--references` 采集四个参考姿态并写入本机 `viewer.json`。 |
| [play_controller_arm.sh](play_controller_arm.sh) | 在 MuJoCo 中查看主动臂关节映射。运行 `./scripts/play_controller_arm.sh` 读取主动臂，或用 `--replay J4` 离线查看该轴的标定记录。使用完实时预览后退出以释放主动臂串口。 |
| [build_controller_arm.sh](build_controller_arm.sh) | 编译主动臂串口采集库和 `Controller_Arm/build/controller_arm_monitor`。首次安装或修改主动臂 C++ 采集代码后运行。 |
| [build_terminal_control.sh](build_terminal_control.sh) | 准备 Pinocchio 和模型，构建安装跟随与末端控制共用的 ROS 节点，并生成 MuJoCo 视图模型。修改 C++ 跟随控制后运行。 |
| [view_mujoco.py](view_mujoco.py) | 单独加载并查看右臂 URDF 模型。用 `Terminal_Control/.venv/bin/python scripts/view_mujoco.py --check` 可在无窗口模式验证模型能加载并步进。 |

## 原厂七轴工具

ROS 驱动、原厂算法和网页控制台共用硬件锁。从 ROS 遥操切换到原厂工具前，先结束会话，承托机械臂并执行 `./scripts/motor_enable.sh stop` 释放串口。原厂重力补偿与示教程序面向七轴本体，当前内走线版的第八路 M4010 夹爪不在其控制范围内。真机启动前应确认机型与左右臂标定兼容。

| 脚本 | 用途和入口 |
| --- | --- |
| [build_algo.sh](build_algo.sh) | 在已执行 `source /opt/ros/jazzy/setup.bash` 的 Ubuntu 24.04 x86_64 终端中，准备左右臂 URDF 与兼容库，编译原厂重力补偿和示教程序。 |
| [gravity_compensation.sh](gravity_compensation.sh) | 启动可手动拖动的原厂七轴重力补偿。右臂示例为 `./scripts/gravity_compensation.sh start --seven-axis -r --tty /dev/ttyUSB1`。另有 `status` 和 `stop`。 |
| [roboplan_record.sh](roboplan_record.sh) | 手拖示教、保存轨迹 CSV 并回放。右臂示例为 `./scripts/roboplan_record.sh start --seven-axis -r --tty /dev/ttyUSB1`，再用 `./scripts/roboplan_record.sh attach` 进入交互终端。另有 `status` 和 `stop`。 |
| [run_web.sh](run_web.sh) | 首次从仓库根目录运行 `./console/r1_7a_web_console-1.0.0/build.sh x86` 编译网页控制台。用 `./scripts/run_web.sh --sim` 启动模拟，默认地址为 [127.0.0.1:8420](http://127.0.0.1:8420/)，在启动终端按 Ctrl+C 退出。 |

两个原厂算法入口都用 `-r` 选右臂、`-l` 选左臂，支持 `--urdf PATH`。示教终端中按 Enter 开始记录，再按 Enter 结束。机械臂会回到起点并自动回放。轨迹默认保存在 `.run/algo/trajectories/`，启动时可用 `--output PATH` 指定，同一会话再次记录会覆盖该 CSV。Ctrl+D 断开交互终端并保留会话，输入 `q` 再按 Enter 可请求退出。程序日志在 `.run/algo/`。原厂算法停止时会失能，停止前先承托机械臂。

## 脚本使用的内部工具

| 文件 | 作用 |
| --- | --- |
| [driver_shell_common.sh](driver_shell_common.sh) | 驱动和运动会话脚本共用的 ROS 环境、进程记录、录包路径和封包逻辑。 |
| [control_scheduling.sh](control_scheduling.sh) | 收紧驱动与跟随进程的 Linux 定时器唤醒余量。系统不支持时沿用原设置。 |
| [driver_shell_client.py](driver_shell_client.py) | 调用驱动状态转换服务，并在开始运动前检查录包节点是否已订阅基础话题。 |
| [hardware_lock.sh](hardware_lock.sh) | 管理驱动、原厂算法与网页控制台的互斥锁，并检查串口占用。 |
| [algorithm_service.py](algorithm_service.py) | 管理原厂算法进程、日志、启动确认，以及示教终端的连接和分离。 |
| [tests/test_algorithm_service.py](tests/test_algorithm_service.py) | 用模拟子进程离线检查原厂算法的启动、停止、终端重连和互斥。 |
