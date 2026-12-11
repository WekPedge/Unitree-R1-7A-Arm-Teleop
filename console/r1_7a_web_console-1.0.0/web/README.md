# 网页控制台（r1_7a_web）

浏览器里的七轴控制台：连接、使能、单关节点动、整组目标、速度限制、急停复位，
外加一个跟着真实关节角走的 3D 姿态视图。零外部依赖——页面是静态文件，后端是
`bin/r1_7a_web`，控制通路上只有 `ArmMotorBus`。

```bash
# 模拟臂，不碰硬件
./run_web.sh --sim

# 真机：设备名不固定，先 ls /dev/ttyUSB* 再填
./run_web.sh --tty /dev/ttyUSB1

# 指定串口与网页端口（--port 是 HTTP 端口，不是串口）
./bin/r1_7a_web --tty /dev/ttyUSB3 --port 8421
```

打开 `http://127.0.0.1:8420/`。
> `bin/r1_7a_web` 是在 Ubuntu 22.04 x86_64 上编译的（glibc 2.35）。其他发行版或
> 架构请在本包根目录跑 `./build.sh x86`（或 `arm64`）重新编译，不要直接拷二进制。
页面默认只监听回环地址，别的机器连不上；
确需局域网访问才加 `--listen 0.0.0.0`。

## 为什么不是 Python

原 `r1_7a_project` 的控制台用 Python 写，因为那边有 `libr1_7a_capi`。官方 SDK
是纯 C++ 且带预编译的 `motor_controller`，再插一层解释器只会让现场多一个装不
上的依赖。页面（`web/index.html`）与那边是同一份，所以两边的观感与行为一致；
换的是下面这层服务端实现。

## 接口

| 方法 | 路径 | 请求体 | 作用 |
|---|---|---|---|
| GET | `/` | — | 页面 |
| GET | `/three.min.js` | — | 渲染器（MIT） |
| GET | `/api/model3d` | — | 关节链与网格索引 |
| GET | `/api/meshes.bin` | — | 三角面（float32 LE，每面 9 个 float） |
| GET | `/api/state` | — | 状态快照 |
| POST | `/api/connect` | `{sim, port}` | 打开串口或模拟臂 |
| POST | `/api/disconnect` | — | 停流并关串口，保留最后读数 |
| POST | `/api/target` | `{q_deg:[7]}` 或 `{joint,value}` | 绝对目标 |
| POST | `/api/jog` | `{joint, delta}` | 单关节增量（度） |
| POST | `/api/speed` | `{dps, accel?}` | 速度上限，0 = 逐关节满速 |
| POST | `/api/hold` | — | 目标对齐当前实测角，清零速度指令，原地停住 |
| POST | `/api/enable` | — | 重新使能（急停后必须先做这一步） |
| POST | `/api/reset` | — | 清驱动器故障位 |
| POST | `/api/estop` | — | 急停：停流 + 断使能 |

`/api/state` 的关键字段：`connected`、`sim`、`q_deg[7]`、`dq`、`tau`、`foc`、
`feedback`、`fault`、`limits_deg`、`servo{running,faulted,error_max_deg}`、
`speed_dps`、`speed_caps_dps[7]`。断开后返回 `frozen:true` 与断开前的最后读数。

## 安全设计（与项目版一致）

* **目标一律夹到软限位内 0.5°**：`/api/target`、`/api/jog` 都过这一道，越界只
  改目标、不顶硬限位。
* **速度按斜坡下发**：伺服环 200 Hz，命令位置按 `dps` 与加速度上限爬升，远处
  目标不是一个阶跃。逐关节还有 URDF 限速（J1–J4 3 rad/s、J5–J7 4 rad/s）。
* **急停 = 断使能**：`mode 0` 之后电机不再出力，**臂会因自重下沉**。这台臂没有
  抱闸，页面上的黄字说的就是这件事。急停不等待状态锁，避免"急停被卡住"。
* **急停后不自动恢复**：必须先点「使能」，避免误触滑块让臂突然动起来。
* **关闭页面不会让臂继续跑**：目标只在页面轮询时更新；页面关了就没有新目标，
  伺服环停在最后一次命令上。

## 3D 视图的来源

`web/model3d.json` 与 `web/meshes.bin` 由 `r1_7a_project` 的同一套 MJCF 解析
生成（8 个 link、7 个关节、86570 个三角面），网格是视觉 STL，与 RViz 同源。
姿态是页面用关节角自己算的正运动学，服务端只发角度——这样 3D 视图不会因为
后端实现不同而与真机对不上。

重新生成（模型更新后）：

```bash
python3 /path/to/r1_7a_project/tools/gen_assets.py \
        /path/to/r1_7a_project /path/to/r1_7a_web_console-1.0.0/web
```

## 排障

| 现象 | 原因 | 处置 |
|---|---|---|
| 页面打不开 | 端口被占用 / 只监听回环 | `--port 8421`，或在 WSL 里 `curl 127.0.0.1:8420` 先确认服务活着 |
| 点「连接真机」报"串口打开失败" | 设备名不对或无权限 | `ls /dev/ttyUSB*`；`sudo usermod -aG dialout $USER` 后重新登录 |
| 报"1.5 s 内没有收齐 7 个关节的反馈" | 供电、总线或反馈丢包 | 查 24 V 与 4 芯航插；确认没有别的程序占着同一串口 |
| 启动警告"找不到 joint_calib_right.txt" | 工作目录不对 | 用 `./run_web.sh` 启动，它会按脚本位置解析 |
| 3D 视图空白 | `web/meshes.bin` 缺失 | 用 `./run_web.sh` 启动（自动带 `--web-dir`），或重新生成资源 |
| 页面显示"已停止"且滑块无反应 | 急停或故障后未使能 | 先点「使能」；故障反复出现先点「复位」 |
| 显示已连接但关节没反应 | 连的可能是模拟臂 | 启动横幅第二行有 `sim` 后缀即模拟；`/api/state` 里 `sim` 应为 `false` |

真机首次使用建议：先在**不装负载、臂放低**的状态下，用小角度（单次 1.5°、
速度 10 °/s）确认每个关节的方向与限位，再上台架。
