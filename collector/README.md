# R1-7A 双摄示范采集

默认任务是把绿色小方块夹进蓝白色小盒子。下面的命令在项目根目录运行。原有主动臂标定、ROS 驱动和跟随控制器需要已构建。采集端使用系统 Python，离线 LeRobot 导出使用 `collector/.venv`。

## 第一轮实机测试

1. 关闭占用摄像头的其他预览程序。若从动臂还没使能，使用原项目的命令启动驱动，等它进入空闲 `HOLD`。已使能时跳过。

   ```bash
   ./scripts/motor_enable.sh start --tty /dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBUS0AI-if00-port0
   ```

2. 启动采集。它会同时打开原有的主动臂读取、遥操接管流程和双摄预览。无需另外启动跟随或整场录包。

   ```bash
   ./collector/run.sh
   ```

3. 确认左边是顶眼、右边是腕眼，画面实时更新，夹爪和目标能看清。按键都在**启动命令的终端**输入。预览窗口只显示画面与状态，关闭窗口不停止录制。

| 当前状态 | 按键 | 结果 |
| --- | --- | --- |
| 已显示主从角度 | Enter | 接管从动臂，等终端显示“采集就绪” |
| 遥操中，尚未录制 | 空格 | 开始第一个包 |
| 录制中 | 空格 | 截止到按键时刻，后台完成独立示范包，继续遥操 |
| 刚停止录制 | D 或 d | 删除刚停止的包，包括仍在导出的包。再按 D 不会删更早的包 |
| 刚停止录制 | 空格 | 保留上一包并开始下一包 |
| 遥操中 | 按住 Q / W | 闭合夹持 / 张开。松键撤力，沿用原终端的按键处理 |
| 遥操中 | Enter | 结束本次采集和跟随。若还在录制，自动封包保留 |

先试录 3 条。第一条停止后按 D，第二条停止后把场景复位，再按空格开始第三条。复位时不用退出遥操。两次空格之间只录一条完整示范。普通终端请短按空格，避免长按带来的自动重复。

**结束前先让独立支撑承载机械臂。** 正常按一次 Enter 即冻结跟随并交接到驱动的 `HOLD`，不再等第二次确认。电机仍然使能。若控制器未能确认冻结或正在等待反馈恢复，按原遥操提示确认支撑。确认可以失能后，按需执行以下命令。

```bash
./scripts/motor_enable.sh stop
```

默认绑定 USB 端口 3 为顶眼、4 为腕眼，使用 `/dev/v4l/by-path`，无需依赖可能变化的 video 编号。换插口后，可按实际画面用 `--top`、`--wrist` 指定两个设备。另有 `--headless` 仅用终端和 `--task "任务描述"` 自定义任务。

## 检查、回放和训练数据导出

控制台会打印会话目录。实机数据在 `collector/data/real/<会话>/`，仿真在 `collector/data/sim/<会话>/`。删除后包号会跳号。下面取最近一次实机会话，并校验全部保留包。校验会从原始时间戳重算对齐结果，解码每对图像，检查 MCAP 文件头尾，显示有效帧数和双摄时间差。

```bash
session=$(ls -1dt collector/data/real/*/ | head -1)
/usr/bin/python3 -B collector/inspect_session.py "$session"
```

回看这一会话中第一条保留的示范。Esc 或 Q 关闭回放。

```bash
episodes=("$session"episode_*/)
/usr/bin/python3 -B collector/inspect_session.py --play "${episodes[0]}"
```

每次按空格停止时先导出独立包。确认示范质量后，用以下命令把这一会话合并成一个新的本地 LeRobot v3 数据集。可直接在 `--output` 前列出多个会话目录，也可用 `collector/data/real/*/` 选择全部实机会话。已有输出不会被覆盖。

```bash
./collector/export.sh "$session" --output collector/data/lerobot/green_block_v1
```

默认保留带时序提示的已完成包。加 `--clean-only` 可跳过存在无效对齐帧的整包。导出器用 PyAV 和 H.264 生成两路 640×360 等比例视频和 Parquet 数据，经官方加载器回读后才发布目录，不上传数据。本机已准备好导出环境。新环境首次使用时执行 `./collector/setup_export.sh`。本机训练若遇到 TorchCodec 动态库问题，可在 LeRobot 中选择 `--dataset.video_backend=pyav`。

## 每包内容和时间对齐

- `raw/top.mjpeg` 和 `raw/wrist.mjpeg` 保留两路 1280×720 原始 JPEG。对应 CSV 记录 V4L2 帧时间戳、序号、字节位置和长度。相机线程各自取帧，使用同一时钟偏移将单调时钟转为主机系统时间。这是软件配对，未做硬件同步。
- `raw/robot/` 包含 ROS 2 MCAP 与元数据，保存主动臂映射目标、从动臂反馈、控制指令、实际下发指令和控制器状态。另有 `feedback.csv`、`leader.csv` 和 `intent.csv`。
- `aligned.npz` 以 30 Hz 建立训练时间轴，每个时刻选最近的顶眼帧，再配最近的腕眼帧。按各轴反馈自己的接收时间插值。保留原始图像行号、纳秒时间戳和逐帧 `valid` 标记。对齐异常只影响数据提示，不干预运动控制。
- `state` 为从动臂 J1–J7 实测角度（rad）和夹爪行程（m）。`action` 为遥操映射后的七轴关节目标（rad）和夹爪意图。最后一维 −1 表示闭合夹持，0 表示撤力，+1 表示张开。完全落在两帧之间的短按会标到动作前的观测帧，原始事件另存。部署时应将最后一维映射回相同的夹爪操作。
- `info.json` 记录任务、时间段、两路原始帧数、30 Hz 帧数、有效帧数和同步统计。导出失败会保留隐藏的 `.episode_*.partial` 供排查，避免把不完整的包当成成功示范。

采集进程只订阅 ROS。原有跟随控制器继续负责运动，采集服务不增加位置、速度、夹爪、软限位或录制时长限制。相机断开会尝试重连，采集异常会打印提示，遥操与图像写盘相互独立。

## 仿真复测

```bash
./collector/run.sh --sim
/usr/bin/python3 -B -m unittest discover -s collector/tests -v
/usr/bin/python3 -B collector/tests/smoke_sim.py
/usr/bin/python3 -B collector/tests/smoke_sim.py --with-viewer --discard-saved
```

第一行可手动操作，其余为自动测试。仿真使用单独的本机 ROS 域、项目内存驱动、已有跟随控制器、模拟主动臂与合成双摄。两路合成图像预设相差 2 ms，用于验证时间戳和导出逻辑。实机画质、对时、抓取效果需用真实示范确认。
