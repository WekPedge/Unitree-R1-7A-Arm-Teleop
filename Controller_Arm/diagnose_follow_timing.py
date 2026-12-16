"""Offline timing and hold/recovery events for R1 teleoperation bags. No ROS node."""
import argparse
from array import array
from datetime import datetime
import json
import math
from pathlib import Path
import struct
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from r1_arm_driver.msg import JointFeedback
from std_msgs.msg import String
import yaml


BAGS = Path(__file__).resolve().parents[1] / 'rosbags'
LEADER = '/r1_arm/leader/target'
STATUS = '/r1_arm/cartesian/status'
FEEDBACK = '/r1_arm/feedback'
TOPICS = {
    LEADER: ('主动臂目标', 'sensor_msgs/msg/JointState'),
    '/r1_arm/command': ('运控指令', 'r1_arm_driver/msg/JointCommand'),
    '/r1_arm/applied_command': ('驱动下发', 'r1_arm_driver/msg/JointCommand'),
    FEEDBACK: ('驱动反馈', 'r1_arm_driver/msg/JointFeedback'),
    STATUS: ('控制器状态', 'std_msgs/msg/String'),
}
AXES = ('J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'J7', '夹爪')
TIMING = {
    'tick_gap_ms': '末次周期 ms',
    'max_tick_gap_ms': '最大周期 ms',
    'max_feedback_age_ms': '最大反馈年龄 ms',
    'feedback_holds': '累计暂停次数',
    'feedback_resumes': '累计恢复次数',
    'feedback_hold_ms': '末帧报告的暂停时长 ms',
}
NS = 1_000_000_000
# Jazzy CDR1 fast path for the exact fixed layout in drivers/msg/JointFeedback.msg.
# All health flags and state strings follow the nine timestamps and three double[8] fields.
FEEDBACK_HASH = 'RIHS01_ee0e05103549d939a7af5420387c9869c02570a666620d4dbaa882728265bc63'
CLOCKS = struct.Struct('<4x' + 'iI' * 9)
FLAGS_OFFSET = CLOCKS.size + 3 * 8 * 8


def latest():
    for meta in sorted(BAGS.glob('r1_arm_*/metadata.yaml'), reverse=True):
        data = yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
        if any(t['topic_metadata']['name'] == LEADER for t in data['topics_with_message_count']):
            return meta.parent
    raise ValueError(f'{BAGS} 下没有已封包的遥操记录，请指定录包路径')


def clock(ns):
    sec, part = divmod(int(ns), NS)
    return datetime.fromtimestamp(sec).strftime('%H:%M:%S') + f'.{part // 1000:06d}'


def ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def motor_issues(msg):
    issues = []
    for i, name in enumerate(AXES):
        if not msg.fresh[i]:
            issues.append(f'{name} 过期')
        if msg.error_code[i]:
            issues.append(f'{name} 错误码 {msg.error_code[i]}')
        if msg.timeout[i]:
            issues.append(f'{name} 电机超时')
        if msg.mode[i] != 1:
            issues.append(f'{name} mode={msg.mode[i]}')
    return '，'.join(issues)


class Timeline:
    def __init__(self):
        self.times = {name: array('q') for name in TOPICS}
        self.rx = array('q')
        self.events = []
        self.states = {}
        self.holds = {}
        self.last_flags = None
        self.issues = ''
        self.bad_frames = 0
        self.timing = {}

    def state(self, t, source, state, reason, frozen=False):
        previous = self.states.get(source)
        self.states[source] = (state, reason, frozen)
        if previous == self.states[source]:
            return
        text = f'{source} {state}'
        if reason:
            text += f'  {reason}'
        if frozen:
            text += '  已冻结'
        if state == 'FEEDBACK_HOLD':
            self.holds.setdefault(source, t)
        elif source in self.holds:
            elapsed = (t - self.holds.pop(source)) / 1e6
            if state == 'CONTROL':
                outcome = '驱动恢复接收控制指令'
            elif state == 'TRACKING' and not frozen:
                outcome = '恢复跟随'
            elif 'FAULT' in state:
                outcome = '转入故障，未恢复'
            else:
                outcome = '结束暂停，未确认恢复'
            text += f'  {outcome}（暂停 {elapsed:.2f} ms）'
        self.events.append((t, text))

    def status(self, received, status):
        self.state(received, '控制器', status['state'], status.get('reason'), status.get('frozen'))
        self.timing = {key: status[key] for key in TIMING if key in status}

    def feedback(self, raw, fast):
        if fast and raw[:2] == b'\x00\x01':
            # Decode the variable-size ROS message only on changes to its state/flags.
            clocks = CLOCKS.unpack_from(raw)
            stamp = clocks[0] * NS + clocks[1]
            times = [clocks[i] * NS + clocks[i + 1] for i in range(2, len(clocks), 2)]
            flags = raw[FLAGS_OFFSET:]
            msg = deserialize_message(raw, JointFeedback) if flags != self.last_flags else None
            self.last_flags = flags
        else:
            msg = deserialize_message(raw, JointFeedback)
            stamp, times = ns(msg.stamp), [ns(x) for x in msg.received_at]
            self.last_flags = None
        self.rx.extend(times)
        if msg is not None:
            self.state(stamp, '驱动', msg.state, msg.fault_reason)
            issues = motor_issues(msg)
            if issues != self.issues:
                self.issues = issues
                self.events.append((stamp, issues or '八路反馈标志恢复正常'))
        if self.issues:
            self.bad_frames += 1
        return stamp

    def read(self, path):
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                    rosbag2_py.ConverterOptions('', ''))
        try:
            infos = {t.name: t for t in reader.get_all_topics_and_types() if t.name in TOPICS}
            if FEEDBACK not in infos:
                raise ValueError('录包没有 /r1_arm/feedback')
            for name, info in infos.items():
                if info.type != TOPICS[name][1] or info.serialization_format != 'cdr':
                    raise ValueError(f'不支持的话题格式 {name} {info.type} {info.serialization_format}')
            fast = getattr(infos[FEEDBACK], 'type_description_hash', '') == FEEDBACK_HASH
            reader.set_filter(rosbag2_py.StorageFilter(topics=list(infos)))
            while reader.has_next():
                name, raw, received = reader.read_next()
                if name == FEEDBACK:
                    stamp = self.feedback(raw, fast)
                elif name == STATUS:
                    stamp = received  # std_msgs/String has no source timestamp.
                    self.status(stamp, json.loads(deserialize_message(raw, String).data))
                else:
                    # Both JointCommand.stamp and JointState.header.stamp begin at
                    # the first CDR field. Skip positions, gains and names on large bags.
                    if raw[:2] not in (b'\x00\x01', b'\x00\x00'):
                        raise ValueError(f'{name} 不是 CDR1 消息')
                    sec, part = struct.unpack_from('<iI' if raw[1] else '>iI', raw, 4)
                    stamp = sec * NS + part
                self.times[name].append(stamp)
        finally:
            reader.close()

    def report(self, threshold_ms):
        fb = np.asarray(self.times[FEEDBACK])
        if not len(fb):
            raise ValueError('没有反馈样本')
        print(f'反馈窗口 {clock(fb[0])} – {clock(fb[-1])}，持续 {(fb[-1]-fb[0])/NS:.2f} s')
        print('各环节间隔采用消息时间戳，控制器状态采用录包接收时间。单位 ms。')
        print(f'环节          帧数     中位数       P99       最大   ≥{threshold_ms:g} ms   最大间隔起止                       末帧')
        events = self.events.copy()
        for name, samples in self.times.items():
            t = np.asarray(samples)
            label = TOPICS[name][0]
            if len(t) < 2:
                print(f'{label}  {len(t)} 帧，无法计算间隔')
                continue
            gap = np.diff(t) / 1e6
            i = int(np.argmax(gap))
            median, p99 = np.percentile(gap, [50, 99])
            large = np.flatnonzero(gap >= threshold_ms)
            print(f'{label:　<5} {len(t):7} {median:10.3f} {p99:9.3f} {gap[i]:10.3f} {len(large):7}    '
                  f'{clock(t[i])} – {clock(t[i+1])}  {clock(t[-1])}')
            if len(large) > 20:
                print(f'  {label}长间隔较多，时间线仅展示最长的 20 个')
                large = large[np.argpartition(gap[large], -20)[-20:]]
            for j in large:
                events.append((t[j+1], f'{label}间隔 {gap[j]:.3f} ms'))
            if np.any(gap <= 0):
                print(f'  其中 {np.count_nonzero(gap <= 0)} 个时间戳重复或倒退')
        print('各轴按已录到的 received_at 去重，间隔涵盖驱动未发布的时段。单位 ms。')
        print('通道    最大接收间隔    最大发布时样本年龄    最大接收间隔起止')
        for label, samples in zip(AXES, np.asarray(self.rx).reshape(-1, 8).T):
            valid = samples > 0
            t = samples[valid]
            t = t[np.r_[True, t[1:] != t[:-1]]] if len(t) else t
            if len(t) < 2:
                print(f'{label}  有效时间戳不足')
                continue
            gap = np.diff(t)
            i = int(np.argmax(gap))
            age = (fb[valid] - samples[valid]).max() / 1e6
            print(f'{label} {gap[i]/1e6:14.3f} {age:21.3f}    {clock(t[i])} – {clock(t[i+1])}')
        print(f'反馈标志异常共 {self.bad_frames} 帧。')
        print('状态与长间隔时间线（本地时间）')
        for t, text in sorted(events, key=lambda event: event[0]):
            print(clock(t), text)
        for source in self.holds:
            print(f'{source}最后仍处于 FEEDBACK_HOLD，录包未确认恢复')
        if self.timing:
            print('控制器末帧时序统计')
            for key, value in self.timing.items():
                print(f'  {TIMING[key]}  {value}')


def main():
    parser = argparse.ArgumentParser(description='离线检查七轴遥操时序、反馈状态和暂停恢复记录。')
    parser.add_argument('bag', nargs='?', type=Path, help='录包目录或单个 MCAP 文件，默认最近已封包的遥操记录')
    parser.add_argument('--gap-ms', type=float, default=40., help='列入时间线的间隔阈值，默认 40 ms，仅影响报告')
    args = parser.parse_args()
    if not math.isfinite(args.gap_ms) or args.gap_ms <= 0:
        parser.error('--gap-ms 必须是正数')
    path = args.bag.expanduser().resolve() if args.bag else latest()
    if not path.exists():
        raise ValueError(f'找不到录包 {path}')
    print('离线读取', path, flush=True)
    data = Timeline()
    data.read(path)
    data.report(args.gap_ms)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, RuntimeError, KeyError, struct.error, yaml.YAMLError) as exc:
        sys.exit(f'录包诊断失败，{exc}')
