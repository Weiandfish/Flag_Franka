"""Check the panel's target and release protocol against the NUC software simulator."""
import argparse
import json
import math
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]


def check(host, config, scenario):
    release_early = scenario == "release"
    drag = scenario in ("steer", "lost-pulse", "budget")
    command = [sys.executable, "-u", str(ROOT / "panel/franka_panel.py"),
               "--host", host, "--mode", "pose"]
    if config:
        command.extend(["--ssh-config", config])
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True, bufsize=1) as worker:
        events = queue.Queue()

        def read_events():
            for line in worker.stdout:
                events.put(json.loads(line))
            events.put({"event": "closed"})

        threading.Thread(target=read_events, daemon=True).start()

        def send(op, **fields):
            message = dict(op=op, id="sim-check", time=time.time(), **fields)
            worker.stdin.write(json.dumps(message) + "\n")
            worker.stdin.flush()

        try:
            ready = events.get(timeout=60)
            if ready["event"] != "ready" or ready["state"]["simulated"] is not True:
                raise RuntimeError(ready)
            pose = ready["state"]["pose"]
            distance = 0.006 if release_early else 0.003
            delta = [distance * 0.8, distance * 0.6, 0]
            target = [p + d for p, d in zip(pose, delta)]
            if drag:
                target = [pose[0] + 0.008, pose[1], pose[2]]
            send("drag" if drag else "target", xyz=target, reference=pose[:3])
            started = time.monotonic()
            next_pulse = started
            released = False
            max_x = pose[0]
            while time.monotonic() - started < 8:
                now = time.monotonic()
                elapsed = now - started
                if scenario == "steer" and elapsed > 0.7:
                    target = [pose[0] - 0.002, pose[1] + 0.002, pose[2]]
                release_due = (release_early and elapsed >= 0.55) or (scenario == "steer" and elapsed >= 2.3)
                if release_due and not released:
                    send("release")
                    released = True
                if not released and now >= next_pulse and not (scenario == "lost-pulse" and elapsed > 0.55):
                    send("pulse", **({"xyz": target} if drag else {}))
                    next_pulse = now + 0.045
                try:
                    event = events.get(timeout=0.015)
                except queue.Empty:
                    continue
                if event["event"] in ("error", "closed"):
                    raise RuntimeError(event)
                if event["event"] == "sample":
                    max_x = max(max_x, event["state"]["pose"][0])
                if event["event"] == "stopped":
                    state = event["state"]
                    end = state["pose"]
                    assert state["simulated"] and state["status"] == "stopped"
                    assert math.dist(pose[3:], end[3:]) < 1e-6
                    moved = math.dist(end[:3], pose[:3])
                    if scenario == "steer":
                        assert released and max_x - pose[0] > 0.0004, max_x
                        assert end[0] < pose[0] and end[1] > pose[1] + 0.0005, end
                    elif scenario == "lost-pulse":
                        assert not released and elapsed < 1.5 and 0 < moved < 0.0035, (elapsed, moved)
                    elif scenario == "budget":
                        assert not released and 0.0065 < moved <= 0.0081, moved
                    elif release_early:
                        assert released and 0 < moved < distance - 0.001, moved
                    else:
                        assert math.dist(target, end[:3]) < 0.0004, end
                    return moved
            raise TimeoutError("Missing stopped event")
        finally:
            if worker.poll() is None:
                try:
                    send("quit")
                except BrokenPipeError:
                    pass
                worker.stdin.close()
                try:
                    worker.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    worker.kill()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host")
    parser.add_argument("--ssh-config")
    args = parser.parse_args()
    for scenario in ("target", "release", "steer", "lost-pulse", "budget"):
        moved = check(args.host, args.ssh_config, scenario)
        print(scenario, f"{moved * 1000:.3f} mm", flush=True)
