"""Run the actual collector in an isolated ROS simulation, driven through a PTY.

Run with /usr/bin/python3 -B collector/tests/smoke_sim.py. Kept episodes stay
under collector/data/sim so the same session can be used to test the exporter.
"""
import argparse
import csv
import errno
import json
import os
from pathlib import Path
import pty
import re
import select
import subprocess
import sys
import time

import cv2
import numpy as np
import psutil
import yaml

HERE = Path(__file__).resolve().parents[1]
TOPICS = {"/r1_arm/" + part for part in
          ("leader/target", "command", "applied_command", "feedback", "cartesian/status")}


class Terminal:
    def __init__(self, master, proc):
        self.master = master
        self.proc = proc
        self.log = bytearray()
        self.cursor = 0

    def read(self, delay):
        if select.select([self.master], [], [], max(0, delay))[0]:
            try:
                data = os.read(self.master, 65536)
            except OSError as exc:
                if exc.errno != errno.EIO:
                    raise
                data = b""
            if not data:
                raise RuntimeError(f"采集终端提前退出，退出码 {self.proc.poll()}")
            self.log.extend(data)
            sys.stdout.buffer.write(data)
            sys.stdout.buffer.flush()

    def expect(self, text, timeout=30):
        token = text.encode()
        deadline = time.monotonic() + timeout
        while self.log.find(token, self.cursor) == -1:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"等待终端超时 {text!r}")
            self.read(remaining)
        self.cursor = self.log.index(token, self.cursor) + len(token)

    def press(self, data, duration=0):
        # Repeat plain Q/W characters like a terminal without key-up events.
        deadline = time.monotonic() + duration
        while True:
            os.write(self.master, data)
            if time.monotonic() >= deadline:
                return
            time.sleep(.035)


def exercise(tty, discard_saved=False):
    tty.expect("仿真模式")
    tty.expect("按 Enter 从实测姿态开始追随")
    match = re.search(r"会话目录 ([^\r\n]+)", tty.log.decode(errors="replace"))
    assert match, "缺少会话路径"
    session = Path(match[1]).resolve()
    assert session.parent == (HERE / "data/sim").resolve(), session
    tty.press(b"\r")
    tty.expect("采集就绪")
    time.sleep(.4)
    assert json.loads((session / "session.json").read_text())["sim"] is True

    tty.press(b" ")
    time.sleep(.2)
    tty.press(b"d")  # cannot discard during capture
    tty.press(b"q", .45)
    time.sleep(.22)
    tty.press(b" d")  # stop and immediately discard while the writer may still run
    tty.expect("停止录制")
    tty.expect("已删除 episode_000001")
    time.sleep(.2)
    tty.press(b"d")  # not even a previous episode may be removed twice
    time.sleep(.22)
    assert not list(session.glob("episode_*")), session
    assert not list(session.glob(".episode_*.partial")), session

    tty.press(b" ")
    time.sleep(.25)
    for key in (b"q", b"w", b"q"):
        tty.press(key, .45)
        time.sleep(.22)
    tty.press(b" ")
    tty.expect("停止录制")
    tty.expect("已导出 episode_")
    time.sleep(.2)
    kept = list(session.glob("episode_*"))
    assert len(kept) == 1 and (kept[0] / "aligned.npz").is_file(), kept

    tty.press(b" ")  # implicitly keep #2 and start #3
    time.sleep(.35)
    tty.press(b"d")  # must not delete the previously accepted package
    time.sleep(.55)
    if discard_saved:
        tty.press(b" ")
        tty.expect("已导出 episode_000003")
        tty.press(b"D")
        tty.expect("已删除 episode_000003")
    tty.press(b"\r")  # seal the current episode, if any, and end the session
    tty.expect("数采已结束")
    assert tty.proc.wait(timeout=8) == 0
    assert "已结束遥操，驱动状态 HOLD".encode() in tty.log
    episodes = sorted(session.glob("episode_*"))
    expected = ["episode_000002"] if discard_saved else ["episode_000002", "episode_000003"]
    assert [p.name for p in episodes] == expected, episodes
    assert episodes[0] == kept[0] and not list(session.glob(".episode_*.partial"))
    return episodes


def check_episode(path, check_intent):
    raw = path / "raw"
    info = json.loads((path / "info.json").read_text())
    assert info["sim"] is True and info["fps"] == 30 and info["task"]
    assert not any('冻结' in w for w in info['warnings']), info['warnings']
    for stream in ('top', 'wrist', 'feedback', 'leader', 'intent'):
        with (raw / f'{stream}.csv').open(newline='') as f:
            assert all(info['start_ns'] <= int(row['stamp_ns']) < info['stop_ns']
                       for row in csv.DictReader(f)), stream
    bag = raw / "robot"
    meta = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    counts = {r["topic_metadata"]["name"]: r["message_count"] for r in meta["topics_with_message_count"]}
    assert all(counts.get(name, 0) > 0 for name in TOPICS), counts
    assert meta["storage_identifier"] == "mcap" and meta["relative_file_paths"]
    for name in meta["relative_file_paths"]:
        assert (bag / name).stat().st_size > 0

    with np.load(path / "aligned.npz", allow_pickle=False) as data:
        n = len(data["timestamp"])
        assert n >= 10 and data["state"].shape == data["action"].shape == (n, 8)
        assert np.isfinite(data["state"]).all() and np.isfinite(data["action"]).all()
        np.testing.assert_allclose(data["timestamp"], np.arange(n)/30)
        labels = set(data["action"][:, 7])
        assert labels == ({-1, 0, 1} if check_intent else {0}), labels
        skew_ms = abs(data["top_ns"] - data["wrist_ns"]) / 1e6
        assert np.isclose(np.median(skew_ms), 2.0) and np.percentile(skew_ms, 95) < 20, skew_ms
        assert data["valid"].mean() > .8, data["valid"]
        for role in ("top", "wrist"):
            with (raw / f"{role}.csv").open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            indices = data[role + "_idx"]
            assert np.all((indices >= 0) & (indices < len(rows)))
            stamps = [int(rows[i]["stamp_ns"]) for i in indices]
            np.testing.assert_array_equal(stamps, data[role + "_ns"])
            with (raw / f"{role}.mjpeg").open("rb") as stream:
                for i in indices[[0, n//2, -1]]:
                    row = rows[i]
                    stream.seek(int(row["offset"]))
                    jpeg = stream.read(int(row["size"]))
                    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                    assert image is not None and image.shape == (720, 1280, 3), (role, i)
        print(f"{path.name}  {n} 帧，双摄时间差 P95 {np.percentile(skew_ms, 95):.2f} ms")


def main():
    parser = argparse.ArgumentParser(description='只用模拟驱动和合成图像测试数采全流程')
    parser.add_argument('--with-viewer', action='store_true', help='使用离屏 Qt 预览')
    parser.add_argument('--discard-saved', action='store_true', help='删除已导出的末包后再退出')
    args = parser.parse_args()
    env = os.environ.copy()
    if args.with_viewer:
        env.update(QT_QPA_PLATFORM='offscreen', DISPLAY=':0')
    master, slave = pty.openpty()
    try:
        # Invalid camera paths make an accidental real-camera fallback fail.
        proc = subprocess.Popen(
            [str(HERE / "run.sh"), "--sim", *([] if args.with_viewer else ["--headless"]),
             "--top", "/dev/nonexistent-sim-top", "--wrist", "/dev/nonexistent-sim-wrist"],
            stdin=slave, stdout=slave, stderr=subprocess.STDOUT, start_new_session=True, cwd=HERE, env=env)
        try:
            os.close(slave)
            slave = None
            episodes = exercise(Terminal(master, proc), args.discard_saved)
        finally:
            if proc.poll() is None:
                # The ROS children have separate sessions. Never signal by name,
                # domain or process group, which could affect another collector.
                owned = psutil.Process(proc.pid).children(recursive=True)
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                for child in owned:
                    try:
                        child.terminate()
                    except psutil.NoSuchProcess:
                        pass
                for child in psutil.wait_procs(owned, timeout=3)[1]:
                    try:
                        child.kill()
                    except psutil.NoSuchProcess:
                        pass
    finally:
        os.close(master)
        if slave is not None:
            os.close(slave)
    for i, episode in enumerate(episodes):
        check_episode(episode, check_intent=i == 0)
    print(f"仿真采集通过，保留 {len(episodes)} 条示范  {episodes[0].parent}")


if __name__ == "__main__":
    main()
