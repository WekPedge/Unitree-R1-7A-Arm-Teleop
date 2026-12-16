# 这个世界上，总有人在与贫困进行着不屈的斗争
# 一款廉价的 Unitree R1-7A 主动臂遥操控制器已在本项目中开源(构建总花费小于400RMB)


用七个飞特 STS3215 舵机的编码器读取自制主动臂的姿态，通过 ROS 2 控制宇树 R1-7A 内走线右臂和 M4010 夹爪。主动臂由人手带动，软件只读七轴位置。从动臂按规划的位置和速度跟随，包含空爪重力补偿与桌面高度跟随。遥操会话自动录制 ROS 2 bag。

## 实机演示

| 自制七轴主动臂 | R1-7A 桌面取放 |
| :---: | :---: |
| [<img src="docs/media/leader-arm.png" alt="装配完成的七轴主动臂，底座上装有舵机总线转接板" width="480">](docs/media/leader-arm.png) | [<img src="docs/media/teleop-preview.webp" alt="R1-7A 的夹爪从桌上夹起白色圆环，向右移动后放下" width="480">](docs/media/teleop-demo.mp4) |

[完整遥操演示（MP4，约 11 秒）](docs/media/teleop-demo.mp4)

**首次使用**按下文依次构建、辨认两个串口、标定主动臂，再用模拟从动臂核对操作。已完成标定的同一套设备，日常可直接跳到 [启动真机遥操](#启动真机遥操)。主动控制器的 SOLIDWORKS 总装和打印文件见 [Mechanical_Structure/](Mechanical_Structure/)。

## 项目结构

| 目录 | 内容 |
| --- | --- |
| [docs/media/](docs/media/) | 主动臂实物照片、实机演示视频和首页动图。 |
| [Mechanical_Structure/](Mechanical_Structure/) | 七轴主动控制器的 SOLIDWORKS 总装、零件和 3D 打印文件。 |
| [Controller_Arm/](Controller_Arm/) | 飞特串口采集器、端点和参考姿态标定、七轴映射、夹爪按键、MuJoCo 主动臂预览及 ROS 跟随桥接。 |
| [drivers/](drivers/) | ROS 2 从动臂驱动、消息与服务。管理电机使能、实测反馈、模式切换、串口和模拟后端。 |
| [Terminal_Control/](Terminal_Control/) | 七轴跟随规划、位置和速度下发、重力补偿、末端运动学与可视化。 |
| [scripts/](scripts/) | 日常操作入口。构建、标定、使能、遥操和录包等脚本的参数见[脚本手册](scripts/README.md)。 |
| [SDK/r1-7a_sdk/](SDK/r1-7a_sdk/) | 宇树底层通信 SDK、七关节加夹爪的电机配置和配套模型；驱动使用此目录的版本。 |
| [urdf/](urdf/) | 本项目使用的从动右臂 URDF、网格和关节限位。 |
| [algo/](algo/) | 原厂七轴算法示例、示教程序，以及控制器构建所需的 Pinocchio 依赖。 |
| [console/](console/) | 独立的七轴网页控制台。常规主动臂遥操使用终端脚本。 |

## 安装与构建

已验证环境为 **Ubuntu 24.04 x86_64、ROS 2 Jazzy、系统 Python 3.12**。首次构建需要联网下载兼容库和 MuJoCo 依赖。先按照 [ROS 2 Jazzy 的 Ubuntu 安装指南](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 配置 ROS 软件源，再安装依赖。

```bash
sudo apt update
sudo apt install git build-essential cmake curl libeigen3-dev libboost-dev \
  libconsole-bridge-dev libtinyxml2.6.2v5 python3-colcon-common-extensions \
  ros-jazzy-ros-base ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap \
  ros-jazzy-urdfdom-headers ros-jazzy-rosidl-default-generators \
  python3-numpy python3-scipy python3-pykdl python3-yaml python3-pil \
  python3-venv libglfw3 libgl1-mesa-dri fonts-noto-cjk
git clone https://github.com/WekPedge/Unitree-R1-7A-Arm-Teleop.git
cd Unitree-R1-7A-Arm-Teleop
```

以下命令均在仓库根目录的 Bash 终端执行。构建顺序为从动臂 ROS 驱动、主动臂采集器、运动控制节点。

```bash
source /opt/ros/jazzy/setup.bash
(cd drivers && colcon build --base-paths .)
./scripts/build_controller_arm.sh
./scripts/build_terminal_control.sh
```

### 串口与执行权限

- 如果脚本报 `Permission denied`，在仓库根目录执行 `chmod +x scripts/*.sh` 恢复入口脚本的执行位。
- 两块 USB 转接板分别连接主动臂和从动臂。逐个插拔并运行 `ls -l /dev/serial/by-id/`，记下各自稳定的完整路径。主动臂使用飞特总线，J1 到 J7 的舵机 ID 必须唯一；从动臂使用宇树串口。
- Ubuntu 下用 `sudo usermod -aG dialout "$USER"` 授予当前用户串口权限，**注销并重新登录**后用 `id -nG` 核对。播放器、监视器和遥操桥接同一时间只能有一个占用主动臂串口。运行遥操脚本使用普通用户。

## 首次标定主动臂

此步骤只需连接并给自制主动臂供电。将主动臂的七个舵机按底座 **J1 → 末端 J7** 排列。下例假设 ID 顺序为 `1,2,3,4,5,6,7`，若装配不同，传入自己的顺序。

```bash
ls -l /dev/serial/by-id/
read -r -p '请输入主动臂的完整串口路径：' LEADER_PORT
./scripts/calibrate_controller_arm.sh --port "$LEADER_PORT" --ids 1,2,3,4,5,6,7
```

1. **记录七轴端点。** 按终端提示站在当前关节的**局部正轴一侧朝向关节中心**。顺时针轻触下限，停稳约 0.2 秒，按 Enter；逆时针轻触上限，停稳后再按 Enter。J1 到 J7 共 14 次确认。各轴的观察方向和动作示意见[主动臂标定说明](Controller_Arm/README.md)。若中断，运行 `./scripts/calibrate_controller_arm.sh --resume` 继续。
2. **记录四个参考姿态。** 端点完成后运行下方第一条命令。依次让整臂停稳在**收起、向前伸手、近处触桌、远处触桌**四个姿态，每个姿态按一次 Enter。使用实际遥操的底座、桌面和握姿。两阶段结果分别写入 `Controller_Arm/config/calibration.json` 和 `viewer.json`，仅保存在本机。
3. **目视验收。** 在本机图形桌面运行下方第二条命令，每次只拨动一个关节，核对轴号、方向以及抬起后回到原位的姿态。按 Esc 关闭预览以释放串口。重新安装舵机或更换主动臂后，重新做两阶段标定。

```bash
./scripts/calibrate_controller_arm.sh --references
./scripts/play_controller_arm.sh
```

**从动臂有单独的标定。** 上述两条标定命令采集的是主动臂。仓库中的右臂电机方向、零偏、软限位和空爪重力参数来自开发样机。首次使用另一台从动右臂时，应先用该机标定和已知姿态逐轴核对方向、零位与可用行程，再启用跟随；变更 SDK 标定或驱动限位后需重新构建。详见[从动臂驱动与标定参数](drivers/README.md)。

## 用模拟从动臂试操

用 `./scripts/play_controller_arm.sh --table` 可以在 MuJoCo 中查看桌面跟随目标。先从近处向远处平拖，再抬手重复。右侧显示的两指最低点以底座安装板底面为零，近远触桌参考均约为 −36 mm。按 Esc 退出预览并释放主动臂串口。

保留已标定的主动臂连接，启动内存模拟驱动，即可练习接管、夹爪、冻结、退出和录包。此流程无需连接从动臂。

```bash
./scripts/motor_enable.sh start --sim
./scripts/follow_controller_arm.sh --execute
# 按下节所述完成冻结和退出，再关闭模拟驱动
./scripts/motor_enable.sh stop
```

## 启动真机遥操

先关闭模拟驱动和主动臂预览。固定底座、为空爪和连杆留出扫掠空间，准备好独立支撑。下探映射允许爪尖越过底座安装板底面，凹槽与桌面的实际高度需要现场核对。

```bash
ls -l /dev/serial/by-id/
read -r -p '请输入宇树从动臂的完整串口路径：' FOLLOWER_PORT
./scripts/motor_enable.sh start --tty "$FOLLOWER_PORT"
./scripts/motor_enable.sh status
```

状态为 `HOLD` 且 `motion_active` 为 `false` 时即可接管。第一次可先运行 `./scripts/follow_controller_arm.sh`，只读比较主从七轴角度，按 Enter 退出。正式遥操和数采使用同一条命令：

```bash
./scripts/follow_controller_arm.sh --execute
```

| 时机 | 在启动终端中的操作 |
| --- | --- |
| 接管 | 核对两臂角度，按 **Enter**。程序开始录包，从从动臂实测姿态平滑进入跟随。 |
| 遥操 | 移动主动臂，**Q** 闭合夹爪，**W** 张开。普通终端长按依靠键盘连发，最后一个字符后约 80 ms 撤力；支持松键报告的终端可按住、松键撤力。 |
| 暂停 | 点按 **Enter** 后松开。跟随冻结，电机仍使能，录包继续。 |
| 结束 | 看到交接提示并确认独立支撑已承载后，再按一次 **Enter**。驱动回到空闲 `HOLD`，录包封存。 |

采下一段时重新运行 `follow_controller_arm.sh --execute`。全部结束，确认可以失能后执行：

```bash
./scripts/motor_enable.sh stop
```

## 查看数据

封包后执行 `./scripts/diagnose_follow_timing.sh` 可检查最近一次遥操的指令周期、八路反馈年龄及暂停与恢复时间。也可以在命令后指定录包目录或单个 MCAP 文件。短时反馈延迟的处理流程见[遥操说明](Controller_Arm/README.md#短时反馈延迟)。

每次接管会在仓库根目录的 `rosbags/` 下生成一个新目录，终端会打印实际路径。要查看录制时长、话题和消息数：

```bash
source drivers/install/setup.bash
latest_bag=$(ls -1d rosbags/r1_arm_*/ | sort | tail -n 1)
ros2 bag info "$latest_bag"
```

录包包含主动臂映射目标 `/r1_arm/leader/target`、控制器请求 `/r1_arm/command`、实际下发 `/r1_arm/applied_command`、编码器反馈 `/r1_arm/feedback` 和控制状态 `/r1_arm/cartesian/status`。录包、运行日志和每台主动臂的标定结果已加入 Git 忽略规则。

## 许可证

项目根目录保留 [MIT 许可证](LICENSE)。宇树 SDK、原厂算法和电机通信库保留各自的 BSD-3-Clause 声明；ROS 包以 `package.xml` 中声明的许可为准。随附的 Pinocchio、three.js 和 SDK 中派生的 CRC 头文件各有对应的许可文本。[SDK](SDK/r1-7a_sdk/LICENSE) · [原厂算法](algo/LICENSE) · [Pinocchio](algo/algo/pinocchio/LICENSE) · [three.js](console/r1_7a_web_console-1.0.0/web/three.LICENSE) · [CRC](SDK/r1-7a_sdk/thirdparty/dex-1/include/crc/GPL-2.0-only.txt)
