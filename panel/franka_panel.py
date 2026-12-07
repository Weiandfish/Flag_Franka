"""Local Mac panel worker. Each process owns one fixed host, mode and arm type."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import sys
import threading
import time

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from franka_remote import Franka, SessionError

PULSE_TTL = 0.20
TICK = 0.05


def emit(event, **fields):
    print(json.dumps({"event": event, **fields}, allow_nan=False), flush=True)


def point3(values):
    xyz = tuple(values)
    if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
        raise ValueError("invalid Cartesian coordinates")
    return xyz


class Buttons:
    def __init__(self, axes):
        self.axes = axes
        self.lock = threading.Lock()
        self.closed = False
        self.enabled = False
        self.press = None
        self.drag_target = None
        self.expires = 0.
        self.release_pending = False

    def input_loop(self):
        try:
            for line in os.fdopen(os.dup(0), "rb", buffering=0):
                msg = json.loads(line)
                op, key = msg["op"], msg.get("id")
                with self.lock:
                    now = time.monotonic()
                    if op == "quit":
                        break
                    if op == "release":
                        self.release_pending = True
                        self.press = None
                        continue
                    if not self.enabled or not isinstance(key, str) or not key:
                        continue
                    # Queued UI events must not become new motion after a stall.
                    age = time.time() - float(msg["time"])
                    if not 0 <= age < PULSE_TTL:
                        self.press = None
                        continue
                    if op == "begin" and self.press is None:
                        axis, sign = msg["axis"], msg["sign"]
                        if type(axis) is not int or not 0 <= axis < self.axes or sign not in (-1, 1):
                            raise ValueError("invalid jog axis")
                        self.press = (key, axis, sign)
                    elif op == "target" and self.press is None and self.axes == 6:
                        xyz, reference = tuple(msg['xyz']), tuple(msg['reference'])
                        if len(xyz) != 3 or len(reference) != 3 or not all(math.isfinite(v) for v in xyz + reference):
                            raise ValueError("invalid Cartesian target")
                        self.press = (key, 'target', (xyz, reference))
                    elif op == "drag" and self.press is None and self.axes == 6:
                        reference = point3(msg["reference"])
                        self.drag_target = point3(msg["xyz"])
                        self.press = (key, "drag", reference)
                    elif op == "pulse":
                        if not self.press or self.press[0] != key or now >= self.expires:
                            self.press = None
                            continue
                        if self.press[1] == "drag":
                            self.drag_target = point3(msg["xyz"])
                    else:
                        continue
                    self.expires = now + PULSE_TTL - age
        except (KeyError, TypeError, ValueError) as exc:
            print(exc, file=sys.stderr)
        finally:
            with self.lock:
                self.closed = True
                self.press = None

    def current(self):
        with self.lock:
            if time.monotonic() >= self.expires:
                self.press = None
            return self.closed, self.press

    def latest_target(self, press):
        with self.lock:
            if self.closed or self.press != press or time.monotonic() >= self.expires:
                return None
            return self.drag_target

    def take_release(self):
        with self.lock:
            pending = self.release_pending
            self.release_pending = False
            return pending

    def ready(self, value):
        with self.lock:
            self.enabled = value
            if not value:
                self.press = None
                self.release_pending = False


def rotated(q, axis, angle):
    # Left multiplication expresses the rotation in the robot base frame.
    a, b, c, w = q
    v = [0., 0., 0.]
    v[axis] = math.sin(angle / 2)
    x, y, z = v
    k = math.cos(angle / 2)
    return [k*a+x*w+y*c-z*b, k*b-x*c+y*w+z*a, k*c+x*b-y*a+z*w, k*w-x*a-y*b-z*c]


def follow_drag(arm, buttons, press, first):
    pose = first["pose"].copy()
    start = pose[:3]
    reference = press[2]
    if arm.mode != "pose" or math.dist(reference, start) > 0.0008:
        raise ValueError("末端起点已改变，请松开后重新拖动")
    remaining = 0.008
    last = time.monotonic()
    while remaining > 1e-9:
        target = buttons.latest_target(press)
        if target is None:
            break
        if math.dist(reference, target) > 0.008000001:
            raise ValueError("拖动目标超出范围")
        # Express the gesture relative to the fresh FCI origin, with fixed orientation.
        desired = [s + (t - r) for s, t, r in zip(start, target, reference)]
        now = time.monotonic()
        dt = now - last
        last = now
        if dt > PULSE_TTL:
            break
        distance = math.dist(desired, pose[:3])
        step = min(distance, remaining, 0.003 * min(dt, TICK * 1.5))
        if step > 0:
            for i in range(3):
                pose[i] += (desired[i] - pose[i]) * step / distance
            remaining -= step
        if buttons.current() != (False, press):
            break
        state = arm.send_pose(pose)
        emit("sample", state=state)
        if state["contact"] or state["fault"]:
            break
        time.sleep(max(0., now + TICK - time.monotonic()))


def jog(arm, buttons, press):
    axis = press[1]
    first = arm.observe()
    if first["fault"] or first["contact"] or first["mode"] != "idle":
        raise RuntimeError("控制器未处于可点动的空闲状态")
    emit("moving", state=first)
    if axis == "drag":
        follow_drag(arm, buttons, press, first)
    else:
        jog_axis_or_target(arm, buttons, press, first)
    buttons.ready(False)
    emit("stopping")
    final = arm.stop()
    if final["status"] != "stopped" or final["fault"] or final["contact"]:
        raise SessionError("NUC 结束点动：" + final["status"])
    emit("stopped", state=final)


def jog_axis_or_target(arm, buttons, press, first):
    _, axis, sign = press
    joint = arm.mode == "joint"
    base = first["q" if joint else "pose"]
    direction = None
    if axis == "target":
        xyz, reference = sign
        travel = math.dist(xyz, base[:3])
        if joint or not 0 < travel <= 0.008000001 or math.dist(reference, base[:3]) > 0.0008:
            raise ValueError("目标超出单次行程或起点已改变，请重新预览")
        direction = [(v-b)/travel for v,b in zip(xyz,base)]
    linear = not joint and (direction is not None or axis < 3)
    speed = 0.003 if linear else math.radians(1)
    limit = 0.008 if linear else math.radians(2)
    if direction is not None:
        limit = travel
    distance = 0.
    reached_at = None
    last = time.monotonic()
    while buttons.current() == (False, press):
        now = time.monotonic()
        dt = now - last
        if dt > PULSE_TTL:
            break
        last = now
        distance = min(limit, distance + speed * min(dt, TICK*1.5))
        goal = base.copy()
        if direction is not None:
            goal[:3] = [base[i] + distance*direction[i] for i in range(3)]
        elif joint or linear:
            goal[axis] += sign * distance
        else:
            goal[3:] = rotated(base[3:], axis-3, sign*distance)
        if buttons.current() != (False, press):
            break
        state = arm.send_joints(goal) if joint else arm.send_pose(goal)
        emit("sample", state=state)
        if state["contact"] or state["fault"]:
            break
        if distance >= limit:
            if direction is None or math.dist(state["pose"][:3], xyz) <= 0.0003:
                break
            reached_at = now if reached_at is None else reached_at
            if now-reached_at >= 0.8:
                break
        time.sleep(max(0., last + TICK - time.monotonic()))


def run(args):
    if not re.fullmatch(r"[a-zA-Z0-9_.@-]+", args.host) or args.host.startswith("-"):
        raise ValueError("请输入 SSH 主机名或 user@host")
    if args.read:
        with Franka(args.host, mode="state", live=True, ssh_config=args.ssh_config) as arm:
            emit("read", state=arm.state)
        return
    buttons = Buttons(7 if args.mode == "joint" else 6)
    threading.Thread(target=buttons.input_loop, daemon=True).start()
    while not buttons.current()[0]:
        with Franka(args.host, mode=args.mode, live=args.live, ssh_config=args.ssh_config) as arm:
            if buttons.current()[0]:
                break
            buttons.ready(True)
            emit("ready", state=arm.state)
            next_read = time.monotonic()+0.2
            while True:
                closed, press = buttons.current()
                if closed:
                    break
                if press:
                    try:
                        jog(arm, buttons, press)
                    except SessionError:
                        latest = arm.state
                        if latest and latest["status"] == "watchdog":
                            emit("error", state=latest, message="NUC 已因指令超时停止。检查网络后重新连接。")
                            return
                        raise
                    break
                if buttons.take_release():
                    emit("ready", state=arm.observe())
                if time.monotonic() >= next_read:
                    emit("sample", state=arm.observe())
                    next_read = time.monotonic()+0.2
                time.sleep(0.01)
        buttons.ready(False)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--host", required=True)
    p.add_argument("--mode", choices=["joint", "pose"], default="joint")
    p.add_argument("--live", action="store_true")
    p.add_argument("--read", action="store_true")
    p.add_argument("--ssh-config")
    try:
        run(p.parse_args())
    except Exception as e:
        emit("error", message=str(e))
        sys.exit(1)
