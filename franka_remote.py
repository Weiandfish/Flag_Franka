"""Franka over an OpenSSH stdio session. Python 3.8+, standard library only."""
import argparse
import json
import math
import os
from pathlib import Path
import select
import subprocess
import time


class SessionError(RuntimeError):
    """The command was not acknowledged or the session ended."""


class Franka:
    def __init__(self, host, *, mode="joint", live=False, ssh_config=None):
        if mode not in ("joint", "pose", "state"):
            raise ValueError("mode must be joint, pose, or state")
        if not host or host.startswith("-") or any(c.isspace() for c in host):
            raise ValueError("expected an SSH host or user@host")
        self.mode = mode
        self.live = live
        known_hosts = Path(__file__).resolve().with_name("nuc_known_hosts")
        if not known_hosts.is_file():
            raise FileNotFoundError("缺少 NUC 主机公钥。请按 README 使用 tools/pin-host-key.sh 配置。")
        self._cmd = ["ssh", "-T", "-o", "HostKeyAlias=franka-control-nuc",
                     "-o", "StrictHostKeyChecking=yes", "-o", "UpdateHostKeys=no",
                     "-o", f"UserKnownHostsFile={known_hosts}", "-o", "ClearAllForwardings=yes",
                     "-o", "ForwardAgent=no", "-o", "ConnectTimeout=5",
                     "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2"]
        if ssh_config:
            self._cmd.extend(["-F", os.fspath(ssh_config)])
        self._cmd.extend([host, ".local/bin/franka-remote", "live" if live else "sim", mode])
        self._proc = None
        self._buffer = bytearray()
        self.state = None

    def __enter__(self):
        if self._proc is not None:
            raise RuntimeError("session already open")
        self._proc = subprocess.Popen(self._cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      bufsize=0)
        try:
            self._receive(timeout=60)
            return self
        except BaseException:
            self._dispose()
            raise

    def _receive(self, timeout=3):
        end = time.monotonic() + timeout
        stream = self._proc.stdout
        while b"\n" not in self._buffer:
            wait = end - time.monotonic()
            if wait <= 0 or not select.select([stream], [], [], wait)[0]:
                raise SessionError("NUC response timed out")
            data = os.read(stream.fileno(), 4096)
            if not data:
                raise SessionError("NUC closed the session; see SSH stderr")
            self._buffer.extend(data)
            if len(self._buffer) > 8192:
                raise SessionError("oversized NUC response")
        line, _, rest = self._buffer.partition(b"\n")
        self._buffer = bytearray(rest)
        state = json.loads(line)
        if state.get("v") != 1 or state.get("simulated") is not (not self.live):
            raise SessionError("unexpected NUC protocol or execution mode")
        self.state = state
        return state

    def _exchange(self, command, stopping=False):
        if self._proc is None:
            raise SessionError("session is closed")
        try:
            self._proc.stdin.write((command + "\n").encode("ascii"))
            state = self._receive()
            if not stopping and state["status"] not in ("ready", "streaming"):
                raise SessionError("NUC ended session: " + state["status"])
            return state
        except BaseException:
            self._dispose()
            raise

    def observe(self):
        """Get a fresh observation and token. This does not refresh the watchdog."""
        return self._exchange("observe")

    def _target(self, mode, values, observation):
        if self.mode != mode or self.state is None:
            raise SessionError("target does not match the open session")
        values = tuple(float(v) for v in values)
        if len(values) != 7 or not all(map(math.isfinite, values)):
            raise ValueError("expected seven finite values")
        obs = self.state if observation is None else observation
        if obs is not self.state:
            raise SessionError("policy observation has been superseded")
        return self._exchange("target {} {}".format(obs["token"],
                              " ".join(format(v, ".17g") for v in values)))

    def send_joints(self, q, *, observation=None):
        """Seven absolute joint angles in radians."""
        return self._target("joint", q, observation)

    def send_pose(self, xyz_xyzw, *, observation=None):
        """Absolute EE pose in the robot base frame: metres, then unit quaternion xyzw."""
        return self._target("pose", xyz_xyzw, observation)

    def send_pose_delta(self, translation, rotvec, *, observation=None):
        """Base-frame delta from this observation, metres and rotation-vector radians."""
        obs = self.state if observation is None else observation
        d, r = tuple(translation), tuple(rotvec)
        if len(d) != 3 or len(r) != 3:
            raise ValueError("expected two 3-vectors")
        pose = obs["pose"]
        theta = math.sqrt(sum(i*i for i in r))
        scale = math.sin(theta/2)/theta if theta else 0.5
        x, y, z = (i*scale for i in r)
        w = math.cos(theta/2)
        a, b, c, e = pose[3:]
        quat = [w*a+x*e+y*c-z*b, w*b-x*c+y*e+z*a, w*c+x*b-y*a+z*e, w*e-x*a-y*b-z*c]
        return self.send_pose([pose[i]+d[i] for i in range(3)]+quat, observation=obs)

    def _dispose(self):
        p, self._proc = self._proc, None
        if p is not None:
            try:
                p.stdin.close()
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
            finally:
                p.stdout.close()
        self._buffer.clear()

    def stop(self):
        """Wait for NUC braking and the final sample before closing SSH."""
        try:
            if self._proc is not None and self.mode != "state":
                return self._exchange("stop", stopping=True)
            return self.state
        finally:
            self._dispose()

    def __exit__(self, exc_type, exc, tb):
        if exc_type is None:
            self.stop()
        else:
            self._dispose()  # EOF also requests braking


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host")
    parser.add_argument("action", choices=["state", "simulate-joint", "simulate-pose"])
    parser.add_argument("--ssh-config")
    args = parser.parse_args()
    mode = {"state": "state", "simulate-joint": "joint", "simulate-pose": "pose"}[args.action]
    with Franka(args.host, mode=mode, live=mode=="state", ssh_config=args.ssh_config) as arm:
        if mode == "state":
            print(json.dumps(arm.state, indent=2))
            return
        initial = list(arm.state["q" if mode=="joint" else "pose"])
        start = time.monotonic()
        for i in range(60):
            goal = initial.copy()
            goal[6 if mode=="joint" else 0] += (0.015 if mode=="joint" else 0.003)*math.sin(i*math.pi/59)**2
            (arm.send_joints if mode=="joint" else arm.send_pose)(goal)
            time.sleep(max(0, start+(i+1)/30-time.monotonic()))
        print(json.dumps(arm.stop(), indent=2))


if __name__ == "__main__":
    main()
