"""One relative Cartesian out-and-back, via the regular terminal controller only."""
import argparse
import copy
import json
import math
import sys
import time
from pathlib import Path
from xml.etree import ElementTree
import PyKDL as kdl
import rclpy
from geometry_msgs.msg import PoseStamped
from r1_arm_driver.msg import JointCommand, JointFeedback
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

BASE = '/r1_arm/cartesian/'
TARGET = BASE+'target'
URDF = Path(__file__).resolve().parents[2] / 'urdf/urdf/R1-7a-DEX1-R-2.urdf'


def reachable_origin(origin, measured):
    """Map the measured TCP to the nearest legal J2/J4 angles, preserving the tool offset."""
    reference = list(measured[:4])
    reference[1] = max(0., reference[1])
    reference[3] = min(0., reference[3])
    if reference == list(measured[:4]):
        return origin
    model = ElementTree.parse(URDF)
    actual, legal = kdl.Frame(), kdl.Frame()
    for idx, angle in enumerate(reference):
        joint = model.find(f"joint[@name='J{idx+1}']")
        fixed = joint.find('origin')
        xyz = kdl.Vector(*map(float, fixed.get('xyz').split()))
        rpy = kdl.Rotation.RPY(*map(float, fixed.get('rpy').split()))
        axis = kdl.Vector(*map(float, joint.find('axis').get('xyz').split()))
        mount = kdl.Frame(rpy, xyz)
        actual = actual * mount * kdl.Frame(kdl.Rotation.Rot(axis, measured[idx]))
        legal = legal * mount * kdl.Frame(kdl.Rotation.Rot(axis, angle))
    p, q = origin.pose.position, origin.pose.orientation
    tcp = kdl.Frame(kdl.Rotation.Quaternion(q.x, q.y, q.z, q.w), kdl.Vector(p.x, p.y, p.z))
    pose = legal * actual.Inverse() * tcp
    out = copy.deepcopy(origin)
    p, q = out.pose.position, out.pose.orientation
    p.x, p.y, p.z = pose.p
    q.x, q.y, q.z, q.w = pose.M.GetQuaternion()
    print(f'首个末端目标按指令边界计算，J2 参考 {measured[1]:+.5f} → {reference[1]:+.5f} rad，'
          f'J4 参考 {measured[3]:+.5f} → {reference[3]:+.5f} rad。')
    return out


def rotated(origin, yaw):
    out = copy.deepcopy(origin)
    p, q = out.pose.position, out.pose.orientation
    s, c = math.sin(yaw), math.cos(yaw)
    p.x, p.y = c*p.x-s*p.y, s*p.x+c*p.y
    s, c = math.sin(yaw/2), math.cos(yaw/2)
    q.x, q.y, q.z, q.w = c*q.x-s*q.y, s*q.x+c*q.y, c*q.z+s*q.w, c*q.w-s*q.z
    return out


def run(node):
    samples = {}
    def receive(key, msg):
        samples[key] = (time.monotonic(), msg)
    for kind, topic, key in [(PoseStamped,BASE+'pose','pose'), (String,BASE+'status','status'),
                              (JointFeedback,'/r1_arm/feedback','fb'), (JointCommand,'/r1_arm/applied_command','applied')]:
        node.create_subscription(kind, topic, lambda msg, k=key: receive(k, msg), qos_profile_sensor_data)
    pub = node.create_publisher(PoseStamped, TARGET, 1)
    def value(key):
        if key not in samples or time.monotonic()-samples[key][0] > .12:
            raise RuntimeError('缺少新鲜的 '+key+' 数据')
        return samples[key][1]
    def check(allow_wait=False):
        state = json.loads(value('status').data)
        fb = value('fb')
        waiting = allow_wait and fb.state == 'WAITING_COMMAND'
        if (not state['ready'] or state['frozen'] or (fb.state != 'CONTROL' and not waiting) or
            not all(fb.fresh) or any(fb.timeout) or any(fb.error_code) or
            not all(m==1 for m in fb.mode)):
            raise RuntimeError(f"末端={state['state']} ready={state['ready']} frozen={state['frozen']} "
                               f"驱动={fb.state} 原因={fb.fault_reason or state.get('reason') or '无'} "
                               f"fresh={list(fb.fresh)} timeout={list(fb.timeout)} "
                               f"error={list(fb.error_code)} mode={list(fb.mode)}")
        if node.count_publishers(TARGET) != 1 or pub.get_subscription_count() < 1:
            raise RuntimeError('请确认末端节点已运行且没有其他目标发布者')
        return state,fb
    def spin_to(t):
        while time.monotonic() < t:
            rclpy.spin_once(node,timeout_sec=max(0.,min(.01,t-time.monotonic())))
    print('等待常规末端节点、驱动和指令话题就绪…')
    wait_start=time.monotonic()
    while time.monotonic()-wait_start<8.:
        spin_to(time.monotonic()+.05)
        if (len(samples)==4 and pub.get_subscription_count() and
                min(stamp for stamp,_ in samples.values())>time.monotonic()-.1
                and time.monotonic()-wait_start>=1.):
            break
    state, fb = check(allow_wait=True)
    if fb.state == 'WAITING_COMMAND' and not state.get('driver_hold'):
        raise RuntimeError(f"驱动等待指令，但末端尚未确认原位保持，末端状态 {state}")
    if state['state'] not in ('HOLD','HOLD_STALE_TARGET') or max(map(abs,fb.dq[:7]))>.10:
        raise RuntimeError('请先让常规末端控制在原位停稳')
    if abs(fb.q[0])>2.56:
        raise RuntimeError('J1 接近限位，取消测试')
    origin = value('pose')
    if origin.header.frame_id != 'base_link':
        raise RuntimeError('当前末端坐标系不匹配')
    q0 = list(fb.q)
    origin = reachable_origin(origin, q0)
    # Give the two independently published status streams time to acknowledge
    # the same target before starting the clock for the yaw test.
    deadline = time.monotonic() + 2.
    settled_since = None
    controlled = fb.state == 'CONTROL'
    while True:
        origin.header.stamp=node.get_clock().now().to_msg()
        pub.publish(origin)
        spin_to(time.monotonic()+.01)
        state,fb=check(allow_wait=not controlled)
        controlled = fb.state == 'CONTROL'
        if any(abs(x-y)>.10 for x,y in zip(fb.q[:7],q0)):
            raise RuntimeError('接管期间关节偏离起始位置过大')
        if state['state'] in ('HOLD_INVALID_TARGET','HOLD_INVALID_IK'):
            raise RuntimeError(f'首个末端目标被拒绝，{state}')
        now = time.monotonic()
        if controlled and state['state']=='TRACKING' and max(map(abs,fb.dq[:7]))<=.10:
            if settled_since is None:
                settled_since = now
            elif now-settled_since >= .10:
                break
        else:
            settled_since = None
        if now>=deadline:
            raise RuntimeError(f"首目标接管或停稳超时，驱动={fb.state} 末端={state}")
    print(f'起始 J1 {q0[0]:+.4f} rad，发送绕基座 Z 轴 +0.05 rad 再返回的末端目标。')
    start = time.monotonic()
    low = high = 0.
    last = start
    while True:
        now = time.monotonic()
        if now-last > .10:
            raise RuntimeError('目标发送间隔异常')
        state,fb=check()
        t=now-start
        if t>.12 and state['state']!='TRACKING':
            raise RuntimeError('末端未跟踪目标，'+state['state'])
        if any(abs(x-y)>.10 for x,y in zip(fb.q[:7],q0)):
            raise RuntimeError('关节偏离起始位置过大')
        cmd=value('applied')
        gravity = state.get('calibrated_gravity_nm')
        if gravity is not None:
            # Status and dispatch arrive independently. Allow their measured
            # arrival skew and transport latency at the controller's 4 Nm/s slew.
            skew = abs(samples['status'][0] - samples['applied'][0])
            valid_tau = len(gravity) == 7 and all(
                abs(actual - expected) <= 4. * (skew + .04)
                for actual, expected in zip(cmd.tau[:7], gravity)) and cmd.tau[7] == 0.
        else:
            valid_tau = not any(cmd.tau[1:]) and abs(cmd.tau[0]) <= .60001
        if not valid_tau or any(cmd.dq) or cmd.kp[0]!=60. or cmd.kd[0]!=1.:
            raise RuntimeError('下发指令与当前控制模式不符')
        low,high=min(low,cmd.tau[0]),max(high,cmd.tau[0])
        if t>=2.1:
            break
        u=min(1.,t/.65,max(0.,(1.60-t)/.65))
        goal=rotated(origin,.05*(.5-.5*math.cos(math.pi*u)))
        goal.header.stamp=node.get_clock().now().to_msg()
        pub.publish(goal)
        last=now
        spin_to(now+.01)
    print(f'实际下发 J1 tau 范围 [{low:+.4f}, {high:+.4f}] N·m，末帧 {cmd.tau[0]:+.4f} N·m')
    if gravity is not None:
        print('已完成往返，驱动实际下发的七轴力矩与标定重力一致。驱动仍在使能。')
        return
    if not (low<0<high and cmd.tau[0]==0.):
        raise RuntimeError('未观察到 J1 双向补偿并归零，检查录包和起始姿态')
    print('已验证双向前馈和停点归零。驱动仍在使能。')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute',action='store_true')
    if not parser.parse_args().execute:
        sys.exit('仅预览。加 --execute 将从当前末端姿态绕基座 Z 轴转动 0.05 rad 后返回，逆解可带动多轴。')
    rclpy.init(args=[])
    node=rclpy.create_node('r1_check_j1_feed')
    try:
        run(node)
    except (KeyboardInterrupt,RuntimeError) as exc:
        print('停止发布目标。请检查驱动状态。',exc,file=sys.stderr)
        sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
