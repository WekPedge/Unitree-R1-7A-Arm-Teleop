# R1-7a 网页控制台（r1_7a_web）

浏览器里的七轴控制台：连接、使能、单关节点动、整组目标、速度限制、急停复位，
外加一个跟着真实关节角走的 3D 姿态视图。

**本包与官方 SDK 相互独立。** 官方 SDK（`r1-7a_sdk-main`）保持原样，一行未改；
控制台作为外挂程序存在，只在编译期借用 SDK 的 `ArmMotorBus`、在运行期通过串口
和 SDK 抢同一条总线——两者不要同时跑。

```
r1_7a_web_console-1.0.0/
├── bin/r1_7a_web              build.sh 生成的 x86_64 控制台
├── run_web.sh                 启动脚本，自动定位 web/ 与标定文件
├── build.sh                   重新编译（需要官方 SDK 的源码目录）
├── CMakeLists.txt             同上，供 cmake 直接使用
├── src/web_console.cpp        唯一新增的源码（约 900 行，POSIX socket + 200 Hz 伺服环）
├── web/                       页面与 3D 资源
│   ├── index.html             与 r1_7a_project 控制台同一份页面
│   ├── three.min.js           渲染器（MIT）
│   ├── model3d.json           8 连杆 / 7 关节的关节链
│   ├── meshes.bin             三角面，float32 LE，每面 9 个 float
│   ├── limits.json            软限位（度）
│   └── README.md              接口契约、安全设计、排障表
├── config/joint_calib_right.txt   右臂关节标定（ArmMotorBus 必需）
├── thirdparty/motor_controller/
│   ├── include/               原厂头（MotorController.h / MotorProtocol.h / SerialPort.h）
│   └── lib/x86/               原厂预编译库（BSD-3，随包分发）
└── VERSION
```

## 快速开始

```bash
# 在本目录构建。本仓库通过 ../../algo 提供网页模型所需的七轴 SDK。
./build.sh x86

# 1) 先看界面：模拟臂，不碰硬件
./run_web.sh --sim

# 2) 浏览器打开（默认只监听回环地址）
#    http://127.0.0.1:8420/

# 3) 切真机前先停掉模拟臂：Ctrl+C 回到提示符才算停（否则 8420 端口冲突）
#    真机：先 ls /dev/ttyUSB* 看实际设备名（不一定是 0），再接
./run_web.sh --tty /dev/ttyUSB1
```

包内 `bin/r1_7a_web` 的 RUNPATH 是 `$ORIGIN/../thirdparty/motor_controller/lib/x86`，
所以解压到任何目录都能直接跑，不需要设 `LD_LIBRARY_PATH`。验证：

```bash
ldd bin/r1_7a_web | grep -i motor        # 应指向包内 thirdparty，不应是 not found
```

| 参数 | 作用 |
|---|---|
| `--sim` | 启动即连模拟臂 |
| `--tty /dev/ttyUSB1` | 启动即连真机（等价于点「连接真机」）。**设备名不固定**，先 `ls /dev/ttyUSB*` |
| `--port 8420` | **HTTP 端口**，不是串口 |
| `--listen 0.0.0.0` | 只填 IP；端口用 `--port` |
| `--web-dir` `--calib` `--rate` `--no-browser` | 覆盖页面目录、标定文件、伺服频率、不自动开浏览器 |

`--help` 有完整说明。

## 重新编译

编译只需要**官方 SDK 的源码目录**，不需要它编过：

```bash
# SDK 在本包同级目录（默认就能找到）：
./build.sh x86

# SDK 在别处：
R1_7A_SDK_DIR=/opt/r1-7a_sdk-main ./build.sh x86
# 或
cmake -S . -B build -DR1_7A_SDK_DIR=/opt/r1-7a_sdk-main -DR1_7A_PLATFORM=x86
cmake --build build
```

编译时链接的是**本包内**的 `libmotor_controller.so`，`arm_motor_bus.cpp` 取自 SDK，
因此不会在交付物里出现第二份驱动实现。ARM 平台传 `arm64`，但本包只带了 x86 的原厂库，
需要先从官方 SDK 的 `thirdparty/motor_controller/lib/aarch64/` 复制过来。

**必须用系统 g++**：原厂库是 libstdc++ ABI，clang+libc++ 或 zig 交叉编译会链接失败。

## 环境要求

| 项 | 要求 |
|---|---|
| 系统 | Ubuntu 22.04+ / Debian 12+（glibc ≥ 2.34） |
| 架构 | x86_64（预编译）；aarch64 需自行复制库并编译 |
| 运行时 | 无额外依赖，不需要 Python / Node |
| 串口 | 真机需要 `/dev/ttyUSB*` 的读写权限（`dialout` 组） |

20.04 / glibc 2.31 跑不起来（预编译二进制要 2.34+），请在目标机上重新编译。

## 与官方 SDK 的边界

控制通路只有 `ArmMotorBus`：

- 打开串口 → `open()`，加载 `config/joint_calib_right.txt`；
- 200 Hz 伺服环把「目标角」按 `dq` 与加速度上限斜坡下发 `step()`；
- 回帧读 `states()`，转成度后交给页面。

页面自算正运动学（`web/model3d.json` + `meshes.bin`），服务端只发关节角，
所以 3D 视图与真实关节永远一致，也不会因为前端算错而反过来影响控制。

页面（`web/index.html`）与 `r1_7a_project` 的控制台是同一份，两边操作与观感一致；
换掉的只是服务端实现（Python → C++）。13 个 HTTP 端点、JSON 字段名完全相同，
具体见 [`web/README.md`](web/README.md)。

## 安全设计

- **目标一律夹到软限位内 0.5°**：`/api/target`、`/api/jog` 都过这一道。
- **速度按斜坡下发**：200 Hz 环按 `speed_dps` 与加速度上限爬升，远目标不是阶跃；
  逐关节还有 URDF 限速（J1–J4 3 rad/s、J5–J7 4 rad/s）。
- **目标 0.3 s 未刷新就不再追**：关页面、断网、进程被杀，臂停在最后指令上。
- **急停 = 断使能**：**本机没有抱闸，臂会因自重下沉**，急停前先托住末端。
- **默认只监听 127.0.0.1**：确需局域网访问才加 `--listen 0.0.0.0`，此时同网段
  任何人都能驱动机械臂。

## 排障

| 现象 | 原因 | 处理 |
|---|---|---|
| 页面打开是空白 / 404 | `--web-dir` 指错 | 用 `./run_web.sh`，它按脚本位置解析 |
| 点「连接真机」报标定缺失 | `config/joint_calib_right.txt` 不在 | 用 `./run_web.sh`，或 `--calib` 指定 |
| 连接被拒、`/dev/ttyUSB*` 不存在 | 串口没插 / 权限不足 | `ls /dev/ttyUSB*`、`sudo usermod -aG dialout $USER` 后重新登录 |
| 显示「已连接」但关节没反应 | 可能连的是模拟臂 | 看启动横幅有无 `sim` 后缀；`curl -s localhost:8420/api/state` 里 `sim` 应为 `false`、`port` 为实际设备 |
| 能连上但关节不动 | 未使能 / 目标过期 / 驱动器故障 | 先点「使能」，再点「清故障」，最后看状态卡的 `servo.error_max_deg` |
| 想确认链接到了哪个库 | — | `ldd bin/r1_7a_web \| grep motor` |

更多（总线 CRC 密度、断连行为、端点字段含义）见 `web/README.md`。
