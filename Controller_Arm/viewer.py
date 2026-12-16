#!/usr/bin/env python3
"""One-way leader to R1-7A right-arm URDF viewer. This process has no ROS output."""

import argparse
from functools import lru_cache
from itertools import product
import math
from pathlib import Path
import sys
import time

import glfw
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from gripper import GAP_RATIO, STROKE_M, SimulatedGripper
from preview import (CALIBRATION, HERE, JOINTS, NAMES, REFERENCES, Live, input_source,
                     load_follow, load_profile, reversals)

sys.path.insert(0, str(HERE.parent / "scripts"))
from view_mujoco import load_model


def base_bottom_z(model, data):
    """Height of the fixed mounting plate underside, including the mesh transform."""
    for g in range(model.ngeom):
        if (model.geom_group[g] == 1 and model.geom_type[g] == mj.mjtGeom.mjGEOM_MESH
                and model.mesh(model.geom_dataid[g]).name == "base_link"):
            mesh = model.geom_dataid[g]
            start = model.mesh_vertadr[mesh]
            vertices = model.mesh_vert[start:start + model.mesh_vertnum[mesh]]
            return data.geom_xpos[g, 2] + (vertices @ data.geom_xmat[g, 6:9]).min()
    raise ValueError("URDF 缺少底座安装板可视网格")


def finger_meshes(model):
    """Cache local vertex positions for the two visual finger meshes."""
    fingers = {model.body(f"Link_finger_{i}").id for i in (1, 2)}
    meshes = []
    for g in range(model.ngeom):
        if (model.geom_bodyid[g] in fingers and model.geom_group[g] == 1
                and model.geom_type[g] == mj.mjtGeom.mjGEOM_MESH):
            mesh = model.geom_dataid[g]
            start = model.mesh_vertadr[mesh]
            meshes.append((g, model.mesh_vert[start:start+model.mesh_vertnum[mesh]]))
    if {model.geom_bodyid[g] for g, _ in meshes} != fingers:
        raise ValueError("URDF 缺少夹爪可视网格")
    return meshes


def lowest_finger_point(meshes, data):
    """Return the lowest point on either visual finger mesh in world coordinates."""
    points = []
    for g, vertices in meshes:
        rotation = data.geom_xmat[g].reshape(3, 3)
        vertex = vertices[np.argmin(vertices @ rotation[2])]
        points.append(data.geom_xpos[g] + rotation @ vertex)
    return min(points, key=lambda p: p[2])


def finger_height(meshes, data):
    return lowest_finger_point(meshes, data)[2]


def limit_finger_depth(model, data, meshes, min_z, prefer_lower=None):
    """Clip J2 to the table crossing. Both input and output have up-to-date FK."""
    point = lowest_finger_point(meshes, data)
    if min_z is None or point[2] >= min_z:
        return point[2]

    shoulder = model.joint("J2")
    addr = shoulder.qposadr[0]
    requested = data.qpos[addr]

    def evaluate(angle):
        data.qpos[addr] = angle
        mj.mj_forward(model, data)
        return finger_height(meshes, data)

    # J3 may put the hand on either side of J2. Start in the direction that
    # raises the fingertip, then stay on that branch while contact persists.
    if prefer_lower is None:
        j = shoulder.id
        prefer_lower = np.cross(data.xaxis[j], point - data.xanchor[j])[2] <= 0
    for clear in shoulder.range if prefer_lower else shoulder.range[::-1]:
        if evaluate(clear) >= min_z:
            break
    else:
        return evaluate(requested)  # Infeasible height. Show the actual residual.

    deep = requested
    for _ in range(20):  # J2 spans < pi, leaving < 0.0002 degrees of uncertainty.
        mid = (deep + clear) / 2
        if evaluate(mid) < min_z:
            deep = mid
        else:
            clear = mid
    return evaluate(clear)


@lru_cache(maxsize=24)
def font(size, kind):
    if kind == "number":
        return ImageFont.truetype("DejaVuSansMono.ttf", size)
    weight = "Bold" if kind == "bold" else "Regular"
    return ImageFont.truetype(f"NotoSansCJK-{weight}.ttc", size, index=2)


class Panel:
    """Use the local CJK font for labels. Cache the raster for slower HUD updates."""

    def __init__(self, profile, replay):
        self.ids = profile["ids"]
        self.replay = replay
        self.pixels = None
        self.redraw_at = 0

    def draw(self, context, rect, status, pose, q, selected, reverse, rate, gain, height,
             depth_notice, gripper):
        now = time.monotonic()
        h, w = rect.height, rect.width
        if (self.pixels is None or self.pixels.shape[:2] != (h, w)
                or now >= self.redraw_at):
            self.redraw_at = now + 0.08
            image = Image.new("RGB", (w, h), "#111c2b")
            d = ImageDraw.Draw(image)
            fg, muted, mint, orange = "#eaf2fc", "#9bb0ca", "#60e2cd", "#ffb45c"

            def text(x, y, value, color=fg, size=16, kind="normal", align="l"):
                d.text((x, y), value, font=font(size, kind), fill=color, anchor=align + "m")

            left, right = 24, w - 24
            text(left, 33, "R1-7A   /   右臂仿真", fg, 23, "bold")
            state = status or (f"离线回放  ·  {self.replay}" if self.replay else "实时跟随")
            color = orange if status else mint
            d.ellipse((left, 64, left+9, 73), fill=color)
            text(left+18, 68, state, color, 15, "bold")
            text(right, 68, f"{rate:.0f} Hz" if rate else "—", muted, 15, "number", "r")
            d.line((left, 93, right, 93), fill="#34485d")
            text(left, 116, "关节", muted, 14)
            text(100, 116, "舵机", muted, 14)
            text(w-146, 116, "计数", muted, 14, align="r")
            text(right, 116, "目标角度", muted, 14, align="r")
            row_h = (h - 370) / 7
            for i, j in enumerate(JOINTS):
                y = int(137 + (i + .5) * row_h)
                if i == selected:
                    d.rounded_rectangle((12, int(y-row_h/2)+1, w-12, int(y+row_h/2)-1),
                                        6, fill="#20384a")
                over = pose and pose.overrun[i]
                accent = orange if over else mint if i == selected else "#7899b9"
                text(left, y-5, j.name, mint if i == selected else fg, 18, "bold")
                if j.name in reverse:
                    text(left+31, y-5, "反", orange, 13, "bold")
                text(100, y-5, f"ID{self.ids[i]}", muted, 15, "number")
                text(w-146, y-5, str(pose.raw[i]) if pose else "-", orange if over else fg,
                     16, "number", "r")
                text(right, y-5, f"{math.degrees(q[i]):+.2f}°" if pose else "-",
                     orange if over else fg, 17, "number", "r")
                if pose:
                    bar = y + int(row_h*.29)
                    x = left + round((right-left) * (q[i]-j.lo)/(j.hi-j.lo))
                    d.line((left, bar, right, bar), fill="#35495e", width=3)
                    d.line((left, bar, x, bar), fill=accent, width=3)
                    d.ellipse((x-3, bar-3, x+3, bar+3), fill=accent)

            j = JOINTS[selected]
            text(left, h-211, f"{j.name}    局部正轴 {j.axis}", orange, 16, "bold")
            text(right, h-211, f"{math.degrees(j.lo):.1f}° ~ {math.degrees(j.hi):.1f}°",
                 fg, 14, "number", "r")
            mode = f"角度跟随  ×{gain:.3f}" if gain is not None else "原限位映射"
            text(left, h-182, mode, mint if gain is not None else orange, 15, "bold")
            if pose:
                text(right, h-182, f"指爪最低点 {height*1000:.1f} mm",
                     orange if height < 0 else fg, 14, align="r")
            warnings = [f"J{i+1} {v:+d}" for i, v in enumerate(pose.overrun) if v] if pose else []
            if depth_notice:
                text(left, h-153, depth_notice, orange, 14)
            elif warnings:
                text(left, h-153, "限幅  " + "   ".join(warnings[:3]) + "  计数", orange, 15)
            else:
                text(left, h-153, "高度相对底座底面，未做碰撞检测", muted, 14)
            d.line((left, h-132, right, h-132), fill="#34485d")
            gap_mm = gripper.stroke * GAP_RATIO * 1000
            stop_mm = gripper.minimum * GAP_RATIO * 1000
            if stop_mm > 0:
                grip_mode = f"{stop_mm:g} mm 阻挡"
            else:
                grip_mode = "已合拢" if gripper.stroke == 0 else "空夹"
            for i, line in enumerate(("1–7  选轴      F  临时反向      R  还原",
                                      "[  ]  调节增益        M  切换映射",
                                      f"按住 Q 合 / W 开    {grip_mode} · 开度 {gap_mm:.1f} mm",
                                      f"请求 {gripper.pid.force:+.2f} / 编码 {gripper.applied_force:+.2f} N   Esc 退出")):
                text(left, h-109+i*28, line, muted, 15)
            self.pixels = np.ascontiguousarray(np.asarray(image)[::-1])
        # Establish a 2D viewport before drawing outside the 3D scene's rectangle.
        mj.mjr_rectangle(rect, .067, .110, .169, 1.)
        mj.mjr_drawPixels(self.pixels.ravel(), None, rect, context)


class View:
    def __init__(self, profile, replay=None, hidden=False, reference=None, legacy=False,
                 minimum_gap_m=0., travel_test=False, *, table=False):
        self.profile = profile
        if table:
            from table_reach import TableReachMap
            self.follow = TableReachMap(profile)
        else:
            self.follow = load_follow(profile)
        if self.follow is None:
            print("当前标定没有匹配的参考姿态，使用原限位映射。", flush=True)
        self.default_follow = self.follow is not None and not legacy
        self.following = self.default_follow
        self.model = model = load_model()
        self.data = mj.MjData(model)
        mj.mj_forward(model, self.data)
        self.base_z = base_bottom_z(model, self.data)
        self.fingers = finger_meshes(model)
        self.jids = [model.joint(name).id for name in NAMES]
        self.addr = model.jnt_qposadr[self.jids]
        self.visual = model.geom_group == 1
        bounds = model.geom_aabb[self.visual]
        self.corners = (bounds[:, None, :3] + bounds[:, None, 3:] *
                        np.asarray(list(product((-1, 1), repeat=3))))
        if model.nu or not np.allclose(model.jnt_range[self.jids],
                                       [(j.lo, j.hi) for j in JOINTS], rtol=0, atol=1e-9):
            raise ValueError("URDF 与本地七轴限位不一致，或模型含有执行器")
        self.gripper = SimulatedGripper(minimum_gap_m, travel_test, grasp=not travel_test)
        self.gripper_time = time.monotonic()
        self.finger_joints = [model.joint(f"Joint_finger_{i}") for i in (1, 2)]
        self.options = mj.MjvOption()
        self.options.geomgroup[0] = 0
        self.scene = mj.MjvScene(model, maxgeom=160)
        self.camera = mj.MjvCamera()
        self.home()
        model.vis.headlight.ambient[:] = (.40, .43, .49)
        model.vis.headlight.diffuse[:] = (.67, .67, .66)
        self.selected = NAMES.index(replay) if replay else NAMES.index("J4")
        self.defaults = reversals()
        self.reverse = self.defaults.copy()
        self.panel = Panel(profile, REFERENCES.get(reference, replay))
        screen = glfw.get_video_mode(glfw.get_primary_monitor()).size
        glfw.window_hint(glfw.VISIBLE, not hidden)
        self.window = glfw.create_window(min(1400, screen.width-64), min(850, screen.height-100),
                                         "R1-7A   |   Leader arm   /   MuJoCo", None, None)
        if not self.window:
            raise RuntimeError("无法创建 MuJoCo 窗口")
        glfw.set_window_size_limits(self.window, 920, 650, glfw.DONT_CARE, glfw.DONT_CARE)
        glfw.make_context_current(self.window)
        glfw.swap_interval(0)
        self.context = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_100)
        self.last_cursor = glfw.get_cursor_pos(self.window)
        glfw.set_key_callback(self.window, self.key)
        glfw.set_window_focus_callback(self.window, self.focus)
        glfw.set_cursor_pos_callback(self.window, self.drag)
        glfw.set_scroll_callback(self.window, self.zoom)
        self.posed = False
        self.q = (0.,)*7
        self.prefer_lower = None

    def home(self):
        self.auto_fit = True
        self.camera.lookat[:] = (0, 0, .10)
        self.camera.distance = .78
        self.camera.azimuth = 135
        self.camera.elevation = -21

    def focus(self, _window, focused):
        if not focused:
            self.gripper.pid.held.clear()

    def key(self, window, key, _scan, action, mods):
        if key in (glfw.KEY_Q, glfw.KEY_W):
            self.gripper.pid.key('q' if key == glfw.KEY_Q else 'w', action != glfw.RELEASE)
            return
        adjust = key in (glfw.KEY_LEFT_BRACKET, glfw.KEY_RIGHT_BRACKET)
        if action != glfw.PRESS and not (action == glfw.REPEAT and adjust):
            return
        if glfw.KEY_1 <= key <= glfw.KEY_7:
            self.selected = key - glfw.KEY_1
        elif key == glfw.KEY_F:
            self.reverse.symmetric_difference_update({NAMES[self.selected]})
            print("仿真临时反向关节", ", ".join(sorted(self.reverse)) or "无", flush=True)
        elif key == glfw.KEY_M and self.follow:
            self.following = not self.following
        elif adjust and self.following:
            step = .001 if mods & glfw.MOD_SHIFT else .01
            delta = step if key == glfw.KEY_RIGHT_BRACKET else -step
            gains = self.follow.gains
            gains[self.selected] = min(3., max(.1, round(gains[self.selected] + delta, 3)))
            print(f"{NAMES[self.selected]} 临时跟随增益 {gains[self.selected]:.3f}", flush=True)
        elif key == glfw.KEY_R:
            self.reverse = self.defaults.copy()
            self.following = self.default_follow
            if self.follow:
                self.follow.gains[:] = self.follow.defaults
        elif key == glfw.KEY_HOME:
            self.home()
        elif key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        self.panel.redraw_at = 0

    def drag(self, window, x, y):
        dx, dy = x - self.last_cursor[0], y - self.last_cursor[1]
        self.last_cursor = x, y
        h = max(1, glfw.get_window_size(window)[1])
        if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT):
            action = mj.mjtMouse.mjMOUSE_ROTATE_V
        elif glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_RIGHT):
            self.auto_fit = False
            action = mj.mjtMouse.mjMOUSE_MOVE_V
        else:
            return
        mj.mjv_moveCamera(self.model, action, dx/h, dy/h, self.scene, self.camera)

    def zoom(self, _window, _x, y):
        self.auto_fit = False
        mj.mjv_moveCamera(self.model, mj.mjtMouse.mjMOUSE_ZOOM, 0., -.065*y, self.scene, self.camera)

    def fit(self, aspect):
        # Keep the base stationary. Only move back if a link would leave the viewport.
        cam = self.scene.camera[0]
        world = self.corners @ self.data.geom_xmat[self.visual].reshape(-1, 3, 3).transpose(0, 2, 1)
        world += self.data.geom_xpos[self.visual, None, :]
        points = world.reshape(-1, 3) - self.camera.lookat
        dx = abs(points @ np.cross(cam.forward, cam.up)) / aspect
        dy = abs(points @ cam.up)
        cone = math.tan(math.radians(self.model.vis.global_.fovy / 2))
        required = np.max(1.12 * np.maximum(dx, dy) / cone - points @ cam.forward)
        if required > self.camera.distance:
            self.camera.distance = required
            mj.mjv_updateCamera(self.model, self.data, self.camera, self.scene)

    def backdrop(self):
        # Camera-facing visual only. No physics or collision body.
        cam = self.scene.camera[0]
        rotation = np.column_stack((np.cross(cam.forward, cam.up), cam.up, -cam.forward))
        geom = self.scene.geoms[self.scene.ngeom]
        mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_BOX, np.array([30., 30., .01]),
                        self.camera.lookat + 5 * cam.forward, rotation.astype(float).ravel(),
                        np.array([.048, .079, .119, 1.], dtype=np.float32))
        geom.specular = 0.
        self.scene.ngeom += 1

    def segment(self, a, b, width, color, kind=mj.mjtGeom.mjGEOM_LINE):
        geom = self.scene.geoms[self.scene.ngeom]
        mj.mjv_initGeom(geom, kind, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                        np.array(color, dtype=np.float32))
        mj.mjv_connector(geom, kind, width, np.asarray(a, dtype=float), np.asarray(b, dtype=float))
        self.scene.ngeom += 1

    def draw(self, pose, status, rate):
        w, h = glfw.get_framebuffer_size(self.window)
        if w < 500 or h < 550:
            return
        gain = self.follow.gains[self.selected] if self.following else None
        now = time.monotonic()
        # Advance in 200 Hz steps independently of the render frame rate.
        self.gripper_time = max(self.gripper_time, now - .1)
        while self.gripper_time + .005 <= now:
            self.gripper.step(.005)
            self.gripper_time += .005
        fraction = self.gripper.stroke / STROKE_M
        if pose:
            if self.following:
                pose = self.follow.apply(pose)
            self.q = pose.targets(self.reverse, open_fraction=fraction)
        for joint in self.finger_joints:
            lo, hi = joint.range
            self.data.qpos[joint.qposadr[0]] = lo + fraction * (hi - lo)
        self.data.qpos[self.addr] = self.q
        mj.mj_forward(self.model, self.data)
        floor = self.follow.min_finger_z if self.following and pose else None
        world_z = limit_finger_depth(self.model, self.data, self.fingers, floor,
                                     self.prefer_lower)
        self.height = world_z - self.base_z
        corrected = tuple(self.data.qpos[self.addr])
        self.prefer_lower = None if corrected == self.q else corrected[1] < self.q[1]
        depth_notice = ""
        if floor is not None and world_z < floor - 1e-5:
            depth_notice = "超出下探范围，当前姿态未能满足限深"
        elif floor is not None and corrected != self.q:
            depth_notice = f"已限深  ·  相对底座底面 {(floor-self.base_z)*1000:.1f} mm"
        self.q = corrected
        mj.mjv_updateScene(self.model, self.data, self.options, None, self.camera,
                           mj.mjtCatBit.mjCAT_ALL, self.scene)
        side = min(380, max(345, w//4))
        if self.auto_fit and pose:
            self.fit((w-side) / h)
        self.backdrop()
        # Show URDF visual meshes only. Tint the link downstream of the selected axis.
        jid = self.jids[self.selected]
        for geom in self.scene.geoms[:self.scene.ngeom]:
            if geom.objtype == mj.mjtObj.mjOBJ_GEOM:
                link = self.model.geom_bodyid[geom.objid]
                geom.rgba[:3] = (.16, .72, .69) if link == self.model.jnt_bodyid[jid] else (.77, .82, .90)
        for k in range(-10, 11):
            z, pos = self.base_z, k * .05
            color = (.14, .22, .29, 1.) if k % 5 == 0 else (.075, .115, .155, 1.)
            self.segment((pos, -.5, z), (pos, .5, z), 1, color)
            self.segment((-.5, pos, z), (.5, pos, z), 1, color)
        origin = self.data.xanchor[jid]
        self.segment(origin, origin + .17*self.data.xaxis[jid], .005,
                     (1., .45, .06, 1.), mj.mjtGeom.mjGEOM_ARROW)
        mj.mjr_render(mj.MjrRect(0, 0, w-side, h), self.scene, self.context)
        self.panel.draw(self.context, mj.MjrRect(w-side, 0, side, h), status, pose,
                        self.q, self.selected, self.reverse, rate, gain, self.height, depth_notice, self.gripper)
        return pose

    def run(self, source, frame_limit=0):
        rendered = 0
        last_warning = None
        start = time.monotonic()
        while not glfw.window_should_close(self.window):
            now = time.monotonic_ns()
            glfw.poll_events()
            pose, status = source.snapshot(now)
            pose = self.draw(pose, status, source.rate)
            if pose:
                self.posed = True
                warnings = tuple(i for i, v in enumerate(pose.overrun) if v)
                if warnings != last_warning and warnings:
                    print("仿真限幅", "，".join(f"J{i+1} 原值 {pose.raw[i]}，越界 {pose.overrun[i]:+d} 计数"
                                               for i in warnings), flush=True)
                last_warning = warnings
            glfw.swap_buffers(self.window)
            rendered += 1
            if frame_limit and rendered >= frame_limit:
                break
            time.sleep(max(0., 1/60 - (time.monotonic_ns()-now)/1e9))
        elapsed = time.monotonic() - start
        print(f"渲染 {rendered} 帧，平均 {rendered / elapsed:.1f} FPS。", flush=True)
        if isinstance(source, Live):
            print(f"有效采集 {source.count} 帧，丢弃 {source.bad} 帧。", flush=True)
            if frame_limit and (not self.posed or status):
                raise RuntimeError("未获得新鲜的完整七轴数据")

    def close(self):
        self.context.free()
        glfw.destroy_window(self.window)


def main():
    parser = argparse.ArgumentParser(description="主动臂实时驱动本机右臂 URDF，仅用于仿真。")
    parser.add_argument("--calibration", type=Path, default=CALIBRATION)
    parser.add_argument("--port", help="主动臂串口，默认采用标定时的设备")
    offline = parser.add_mutually_exclusive_group()
    offline.add_argument("--replay", choices=NAMES, help="往返播放指定关节标定期间的七通道记录，不连接硬件")
    offline.add_argument("--reference", choices=REFERENCES, help="离线查看收起、伸手、近处或远处触地姿态")
    mapping = parser.add_mutually_exclusive_group()
    mapping.add_argument("--legacy", action="store_true", help="启动时使用原限位映射，可按 M 对比")
    mapping.add_argument("--table", action="store_true", help="预览常规遥操的桌面高度映射")
    parser.add_argument("--gripper-travel-test", action="store_true", help="模拟取消夹爪 ±1 N 软件限幅的空夹测试")
    parser.add_argument("--gripper-stop-mm", type=float, default=0., help="模拟刚性物体阻挡的最小模型开度，0 至 82 mm")
    parser.add_argument("--frames", type=int, default=0, help="渲染指定帧数后退出")
    parser.add_argument("--hidden", action="store_true", help="隐藏测试窗口，仍需图形桌面")
    args = parser.parse_args()
    if args.frames < 0 or (args.hidden and not args.frames):
        parser.error("隐藏测试请指定正数 --frames")
    profile = load_profile(args.calibration)
    if not glfw.init():
        raise RuntimeError("请从本机图形桌面启动播放器")
    try:
        view = View(profile, args.replay, args.hidden, args.reference, args.legacy,
                    args.gripper_stop_mm / 1000, args.gripper_travel_test, table=args.table)
        try:
            with input_source(profile, args, view.follow) as source:
                print("仅仿真。1–7 选轴，[ ] 临时调增益，M 切换映射，F 临时反向，"
                      "按住 Q 闭合、W 张开，松键停，R 恢复，Home 重置视角，Esc 退出。", flush=True)
                view.run(source, args.frames)
        finally:
            view.close()
    finally:
        glfw.terminate()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, mj.FatalError) as e:
        sys.exit(f"播放器启动或运行失败，{e}")
