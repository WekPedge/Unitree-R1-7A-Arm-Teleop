"""Independent camera, ROS observer and episode writer. No robot command publishers."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import csv
import json
import os
from pathlib import Path
import queue
import shutil
import socket
import sys
import threading
import time
import traceback

import cv2
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
import rosbag2_py as bag
from r1_arm_driver.msg import JointFeedback, JointCommand
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from alignment import align
from camera import Cameras

TOPICS = {
    'leader': ('/r1_arm/leader/target', JointState),
    'feedback': ('/r1_arm/feedback', JointFeedback),
    'command': ('/r1_arm/command', JointCommand),
    'applied': ('/r1_arm/applied_command', JointCommand),
    'status': ('/r1_arm/cartesian/status', String),
}
VIEWS = ('top', 'wrist')
NS = 1_000_000_000


def ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def dump(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2) + '\n', encoding='utf8')


class Episode:
    """Write one independently deletable package. Publish the directory atomically."""

    def __init__(self, config, number, start_ns, intent):
        self.start_ns = start_ns
        self.stop_ns = None
        self.number = number
        self.name = f'episode_{number:06d}'
        self.final = Path(config['session']) / self.name
        self.stage = self.final.with_name('.' + self.name + '.partial')
        self.raw = self.stage / 'raw'
        self.raw.mkdir(parents=True)
        self.errors = set()
        self.holds = set()
        self.config = config
        self.failed = False
        self.discard = False
        self.counts = dict.fromkeys(TOPICS, 0)
        self.files = ExitStack()
        self.ros = bag.SequentialWriter()
        try:
            self.ros.open(bag.StorageOptions(uri=str(self.raw/'robot'), storage_id='mcap'),
                          bag.ConverterOptions('', ''))
            self.files.callback(self.ros.close)
            for i, (topic, cls) in enumerate(TOPICS.values()):
                typ = cls.__module__.split('.')[0] + '/msg/' + cls.__name__
                self.ros.create_topic(bag.TopicMetadata(
                    id=i, name=topic, type=typ, serialization_format='cdr'))
            self.mjpeg, self.csv = {}, {}
            for role in VIEWS:
                self.mjpeg[role] = self.files.enter_context((self.raw/f'{role}.mjpeg').open('wb'))
                self.table(role, 'sequence', 'offset', 'size')
            self.table('leader', *[f'q{i}' for i in range(7)])
            self.table('feedback', *[f'{k}{i}' for k in ('rx','q','fresh') for i in range(8)], 'state')
            self.table('intent', 'intent')
            self.csv['intent'].writerow([start_ns, intent])
            dump(self.stage/'recording.json', dict(start_ns=start_ns, task=config['task'],
                                                  sim=config['sim'], number=number))
        except Exception:
            self.files.close()
            raise

    def table(self, name, *cols):
        file = self.files.enter_context((self.raw/f'{name}.csv').open('w', newline=''))
        self.csv[name] = csv.writer(file)
        self.csv[name].writerow(['stamp_ns', *cols])

    def write(self, kind, stamp, data):
        if self.failed or stamp < self.start_ns or (self.stop_ns is not None and stamp >= self.stop_ns):
            return
        if kind in VIEWS:
            sequence, jpeg = data
            stream = self.mjpeg[kind]
            offset = stream.tell()
            stream.write(jpeg)
            self.csv[kind].writerow([stamp, sequence, offset, len(jpeg)])
        elif kind == 'intent':
            self.csv['intent'].writerow([stamp, data])
        elif kind == 'warning':
            self.errors.add(data)
        else:
            payload, msg = data
            self.ros.write(TOPICS[kind][0], payload, stamp)
            self.counts[kind] += 1
            if kind == 'leader':
                self.csv[kind].writerow([stamp, *msg.position[:7]])
            elif kind == 'feedback':
                self.csv[kind].writerow([stamp, *map(ns, msg.received_at), *msg.q,
                                          *map(int, msg.fresh), msg.state])
            elif kind == 'status':
                status = json.loads(msg.data)
                self.holds.add(status.get('feedback_holds', 0))
                if status.get('frozen') or status.get('state') == 'FEEDBACK_HOLD':
                    self.errors.add('录制期间控制器曾冻结或暂停，请复核。')

    def export(self):
        if self.failed:
            raise RuntimeError('数据写入不完整')
        arrays, stats = align(self.raw, self.start_ns, self.stop_ns)
        if len(self.holds) > 1:
            self.errors.add('控制器在期间发生反馈暂停，请复核。')
        for key, value in self.counts.items():
            if not value:
                self.errors.add(f'缺少 {TOPICS[key][0]} 消息')
        stats['warnings'].extend(sorted(self.errors))
        np.savez(self.stage/'aligned.npz', **arrays)
        info = dict(number=self.number, task=self.config['task'], sim=self.config['sim'],
                    start_ns=self.start_ns, stop_ns=self.stop_ns, ros_counts=self.counts,
                    images=['top','wrist'], resolution=[1280,720],
                    state=['J%d.rad' % n for n in range(1,8)] + ['gripper_stroke.m'],
                    action=['J%d_target.rad' % n for n in range(1,8)] + ['gripper_intent'],
                    intent={'-1':'close/grasp','0':'release effort','1':'open'}, **stats)
        dump(self.stage/'info.json', info)
        self.stage.rename(self.final)
        return info


class Recorder:
    def __init__(self, config):
        self.config = config
        self.events = queue.Queue(maxsize=8192)
        self.keys = queue.SimpleQueue()
        self.dropped = 0
        self.done = threading.Event()
        self.frames = {}
        self.rates = {role: deque(maxlen=60) for role in VIEWS}
        self.positions = ()
        self.intent = 0
        self.state = 'WAITING'
        self.notice = '等待 Enter 接管遥操'
        self.number = self.saved = 0
        self.active = self.review = None
        self.pending = deque()
        self.exports = ThreadPoolExecutor(max_workers=1, thread_name_prefix='export')
        self.lock = threading.Lock()
        self.last_error = {}
        self.recent = deque(maxlen=350)
        self.bad = set()

    def notify(self, text):
        self.notice = text
        print('[采集] ' + text, flush=True)

    def snapshot(self):
        with self.lock:
            frames = self.frames.copy()
            fps = {k: (len(times)-1)*NS/(times[-1]-times[0])
                   for k,times in self.rates.items() if times and times[-1]>times[0]}
            skew = None
            if all(self.rates.values()):
                skew = min(abs(self.rates['top'][-1]-x) for x in self.rates['wrist'])/1e6
        ep = self.active or self.review
        elapsed = ((ep.stop_ns or time.time_ns())-ep.start_ns)/NS if ep else 0.
        return dict(frames=frames, fps=fps, state=self.state, number=self.number,
                    elapsed=elapsed, saved=self.saved, intent=self.intent, positions=self.positions,
                    notice=self.notice, sim=self.config['sim'], skew_ms=skew)

    def put(self, kind, stamp, data):
        try:
            self.events.put_nowait((time.monotonic(), (kind, stamp, data)))
        except queue.Full:
            self.dropped += 1

    def camera(self, role, stamp, seq, jpeg):
        with self.lock:
            self.frames[role] = (stamp,seq,jpeg)
            self.rates[role].append(stamp)
        self.put(role,stamp,(seq,jpeg))

    def camera_error(self, role, message):
        now = time.monotonic()
        if now-self.last_error.get(role,-10) > 3:
            self.last_error[role] = now
            self.put('warning',time.time_ns(),f'{role} {message}')

    def receive(self, kind, payload):
        msg = deserialize_message(payload, TOPICS[kind][1])
        if kind == 'leader':
            stamp = ns(msg.header.stamp)
        elif kind == 'status':
            stamp = time.time_ns()
        else:
            stamp = ns(msg.stamp)
        if kind == 'feedback':
            self.positions = tuple(msg.q)
        self.put(kind,stamp,(payload,msg))

    def read_commands(self, channel):
        try:
            while packet := channel.recv(2048):
                self.keys.put(json.loads(packet))
        finally:
            self.keys.put(('end',time.time_ns(),None))

    def record(self, ep, event):
        try:
            ep.write(*event)
        except Exception as exc:
            ep.failed = True
            self.notify(f'{ep.name} 写入异常：{exc}，保留原始目录，遥操继续。')

    def stop(self, stamp):
        ep = self.active
        if ep is None:
            return
        ep.stop_ns = stamp
        self.active = None
        self.review = ep
        self.state = 'REVIEW'
        # An image with a driver timestamp just before Stop can still be in USB transit.
        self.pending.append((time.monotonic()+.085, ep))
        self.notify(f'停止录制 {ep.name} · 后台导出中，D 删除本包，空格保留并开始下一包。')

    def finalize(self, ep):
        try:
            ep.files.close()
            dump(ep.stage/'recording.json', dict(number=ep.number, start_ns=ep.start_ns,
                 stop_ns=ep.stop_ns, sim=self.config['sim'], task=self.config['task']))
            if ep.discard:
                return
            info = ep.export()
            self.saved += 1
            self.notify(f"已导出 {ep.name} · {info['frames']} 帧 · 双摄 P95 "
                        f"{info['sync_ms']['p95']:.2f} ms · 已保留 {self.saved} 包")
            for warning in info['warnings']:
                self.notify(f'{ep.name} 提示：{warning}')
        except Exception as exc:
            self.bad.add(ep.name)
            self.notify(f'导出失败 {ep.name}：{exc}。已保留 {ep.stage}，D 仍可删除这一包。')

    def remove(self, ep):
        # Only this session's most recently stopped, explicitly rejected episode.
        try:
            if ep.final.exists():
                shutil.rmtree(ep.final)
                self.saved -= 1
            elif ep.stage.exists():
                shutil.rmtree(ep.stage)
            self.bad.discard(ep.name)
            self.notify(f'已删除 {ep.name} · 空格开始下一包。')
        except OSError as exc:
            self.bad.add(ep.name)
            self.notify(f'删除失败 {ep.name}：{exc}')

    def event(self, kind, stamp, value):
        if kind == 'ready':
            if self.state == 'WAITING':
                self.state = 'READY'
                self.notice = '空格开始录制'
        elif kind == 'intent':
            self.intent = value
            if self.active:
                self.record(self.active, (kind,stamp,value))
        elif kind == 'space':
            if self.active:
                self.stop(stamp)
                return
            self.review = None
            self.number += 1
            try:
                ep = Episode(self.config, self.number, stamp, self.intent)
            except Exception as exc:
                self.state = 'READY'
                self.bad.add(f'episode_{self.number:06d}')
                self.notify(f'无法开始记录：{exc}，遥操继续。')
                return
            self.active, self.state = ep, 'RECORDING'
            for item in self.recent:
                if item[1] >= stamp:
                    self.record(ep,item)
            self.notify(f'开始录制 {ep.name} · 空格停止并导出')
        elif kind == 'delete':
            if self.review is None:
                self.notify('D 只删除刚刚停止的包，当前没有待删包。')
                return
            ep = self.review
            self.review, self.state = None,'READY'
            ep.discard = True
            if not any(p is ep for _,p in self.pending):
                self.exports.submit(self.remove, ep)
        elif kind in ('finish','end'):
            self.stop(stamp)
            self.state = 'FINISHING'

    def run(self):
        ending = False
        buffered = deque()
        while True:
            while not self.keys.empty():
                kind, stamp, value = self.keys.get()
                self.event(kind,stamp,value)
                if kind == 'end':
                    ending = True
                    break
            if self.dropped:
                count, self.dropped = self.dropped, 0
                message = f'写入队列拥塞，丢失 {count} 条消息'
                self.notify(message)
                if self.active:
                    self.active.errors.add(message)
            # Drain in small batches to keep keyboard edges responsive during disk I/O.
            for _ in range(100):
                try:
                    buffered.append(self.events.get(timeout=.003 if not _ else 0))
                except queue.Empty:
                    break
            # Keyboard edges arrive via a separate process. Give Stop precedence
            # over ROS messages from the subsequent HOLD handoff.
            cutoff = time.monotonic() - .012
            while buffered and buffered[0][0] <= cutoff:
                _, item = buffered.popleft()
                kind, stamp, data = item
                if kind == 'warning':
                    self.notify(data)
                self.recent.append(item)
                if self.active:
                    self.record(self.active, item)
                for _, ep in self.pending:
                    self.record(ep, item)
            while self.pending and self.pending[0][0] <= time.monotonic():
                _,ep = self.pending.popleft()
                self.exports.submit(self.finalize, ep)
                if ep.discard:
                    self.exports.submit(self.remove, ep)
            if ending and not self.pending:
                break
        self.exports.shutdown()
        self.notify(f"本次保留 {self.saved} 包 · {self.config['session']}")
        return bool(self.bad)


def main():
    config = json.loads(sys.argv[2])
    channel = socket.socket(fileno=int(sys.argv[1]))
    cv2.setNumThreads(1)
    rclpy.init(args=['--ros-args', *config['ros_args']], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('r1_dataset_recorder')
    rec = Recorder(config)
    cameras = Cameras(config['top'],config['wrist'],config['sim'],rec.camera,rec.camera_error)
    qos = QoSProfile(depth=150, reliability=ReliabilityPolicy.BEST_EFFORT)
    for kind, (topic, cls) in TOPICS.items():
        def cb_for(key):
            return lambda payload: rec.receive(key,payload)
        node.create_subscription(cls, topic, cb_for(kind), qos, raw=True)
    result = [1]

    def spin():
        try:
            while not rec.done.is_set():
                rclpy.spin_once(node,timeout_sec=.05)
        except Exception as exc:
            rec.bad.add('ros')
            rec.keys.put(('end', time.time_ns(), None))
            rec.notify(f'ROS 监听异常：{exc}')

    def loop():
        try:
            result[0] = int(rec.run())
        except Exception:
            traceback.print_exc()
        finally:
            rec.done.set()

    cameras.start()
    dump(Path(config['session'])/'session.json',dict(**config,fps=30,clock_offset_ns=cameras.offset_ns))
    ros = threading.Thread(target=spin)
    ros.start()
    threading.Thread(target=rec.read_commands,args=(channel,),daemon=True).start()
    writer = threading.Thread(target=loop)
    writer.start()
    channel.send(b'ready')
    try:
        if not config['headless'] and (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
            from viewer import run_viewer
            run_viewer(rec.snapshot,rec.done)
        writer.join()
    finally:
        rec.done.set()
        cameras.close()
        ros.join()
        node.destroy_node()
        rclpy.shutdown()
        channel.close()
    return result[0]


if __name__ == '__main__':
    sys.exit(main())
