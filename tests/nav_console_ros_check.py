"""Run only inside the disconnected ROS test container. No chassis or guard."""

import os
import sys
import threading
import subprocess
import time
import json
import queue
from pathlib import Path

assert os.environ["ROS_DOMAIN_ID"] == "197" and os.environ["ROS_LOCALHOST_ONLY"] == "1"
assert Path("/.dockerenv").exists() and set(os.listdir("/sys/class/net")) == {"lo"}
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from geometry_msgs.msg import TwistStamped, PointStamped, PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from demo_interfaces.srv import SetRuntimeMode
from nav2_msgs.srv import LoadMap
from gamepad_teleop.node import GamepadTeleop

rclpy.init()
n = rclpy.create_node("console_fixture")
pad = GamepadTeleop(parameter_overrides=[Parameter("nav_gears", value=True)])
runtime = {"mode": "IDLE", "phase": "IDLE", "generation": 0, "authority_epoch": None}
guard = {"authority_epoch": 42, "authority_state": "DISARMED"}
nav = {"armed_epoch": None, "active": False, "ready": True}
calls = []


def mode(req, res):
    calls.append(req.mode)
    runtime.update(mode=req.mode, phase="ACTIVE", authority_epoch=43, generation=runtime["generation"] + 1)
    guard.update(authority_epoch=43, authority_state="ARMED_MANUAL")
    nav.update(armed_epoch=43)
    res.success = True
    return res


def trigger(name):
    def run(req, res):
        calls.append(name)
        if name == "locate":
            calls.append(("held_pose", runtime.get("operator_pose")))
        if name in ("stop", "estop"):
            runtime.update(mode="IDLE", phase="IDLE", authority_epoch=None)
            guard.update(authority_epoch=44, authority_state="DISARMED")
        res.success = True
        return res

    return run


n.create_service(SetRuntimeMode, "/robot/set_mode", mode)


def resume(req, res):
    calls.append(req.map_url)
    res.result = LoadMap.Response.RESULT_SUCCESS
    return res


n.create_service(LoadMap, "/navigation/resume_mapping", resume)
from relay import SERVICES

for key, topic in SERVICES.items():
    n.create_service(Trigger, topic, trigger(key))
pubs = [
    (n.create_publisher(String, k, 1), d)
    for k, d in [("/robot/state", runtime), ("/control/state", guard), ("/navigation/state", nav)]
]
n.create_timer(0.02, lambda: [p.publish(String(data=json.dumps(d))) for p, d in pubs])
vel = []
goals = []
gears = []
n.create_subscription(TwistStamped, "/robot/cmd_vel", lambda m: vel.append(m.twist.linear.x), 10)
n.create_subscription(PointStamped, "/clicked_point", goals.append, 1)
n.create_subscription(String, "/navigation/gear_request", gears.append, 1)
ex = SingleThreadedExecutor()
ex.add_node(n)
ex.add_node(pad)
worker = threading.Thread(target=ex.spin)
worker.start()
p = subprocess.Popen(
    [sys.executable, "-u", "/console/relay.py"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
)
messages = queue.Queue()


def read():
    for line in p.stdout:
        messages.put(json.loads(line))


threading.Thread(target=read, daemon=True).start()


def until(key, match=lambda m: True, timeout=3):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = messages.get(timeout=timeout)
        if key in msg and match(msg):
            return msg
    raise AssertionError(key)


def send(a, ok=True, **values):
    while not messages.empty():
        messages.get_nowait()
    q = dict(
        action=a,
        client="test-window",
        ticket=until("ticket")["ticket"],
        generation=runtime["generation"],
        epoch=guard["authority_epoch"],
        id=a,
    )
    q.update(values)
    p.stdin.write(json.dumps(q) + "\n")
    p.stdin.flush()
    msg = until("ack")
    assert msg["ok"] == ok, (q, msg)
    return q


try:
    until("ticket")
    time.sleep(0.9)
    assert not calls and not vel
    send("resumeMap", False, name="checkpoint")
    runtime.update(mapping=True)
    time.sleep(0.1)
    send("resumeMap", name="checkpoint")
    until("ticket", lambda m: not m["pending"])
    assert calls == ["checkpoint"] and not vel and not goals
    calls.clear()
    runtime.update(mapping=False)
    time.sleep(0.1)
    send("drive", False, throttle=1, steer=0)
    send("manual")
    bound = until("ticket", lambda m: m.get("owner") == "test-window")
    assert bound["manualContext"] == {"generation": 1, "epoch": 43}
    send("leave", epoch=42)
    send("leave", client="other-page")
    assert "stop" not in calls
    for i in range(4):
        command = send("drive", throttle=0.9, steer=0.2)
    time.sleep(0.025)
    assert 0 < max(vel) <= 0.15, vel
    sent = send("release", ticket=command["ticket"])
    time.sleep(0.04)
    assert vel[-1] == 0, vel
    send("pulse", False, ticket=sent["ticket"])
    send("drive", throttle=-0.8, steer=0)
    send("drive", throttle=-0.8, steer=0)
    time.sleep(0.32)
    assert "stop" in calls and min(vel) < 0 and vel[-1] == 0 and not n.count_publishers("/robot/cmd_vel"), (
        calls,
        vel,
    )
    send("leave")
    time.sleep(0.08)
    assert calls.count("stop") == 1
    send("navigate")
    time.sleep(0.2)
    send("goal", False, x=1, y=2, epoch=42)
    send("goal", x=1, y=2)
    send("gear")
    time.sleep(0.1)
    assert len(goals) == len(gears) == 1 and goals[0].header.frame_id == "map"
    send("cancel")
    time.sleep(0.08)
    send("estop")
    time.sleep(0.08)
    assert calls[-2:] == ["cancel", "estop"]
    poses = []
    n.create_subscription(PoseStamped, "/navigation/operator_pose", poses.append,
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    send("locateAt", False, x=1.0, y=float("inf"), yaw=0.5)
    # The runtime never reports the pose: fail, and never fall back to a global search.
    before = len(calls)
    send("locateAt", x=1.5, y=-2.0, yaw=0.5)
    lost = until("result", lambda m: m["result"] == "locateAt", timeout=5)
    assert not lost["ok"] and lost["detail"] == "operator_pose_not_received", lost
    assert len(calls) == before and n.count_publishers("/navigation/operator_pose") == 0, calls
    # A stop while waiting drops the request as well.
    send("locateAt", x=1.5, y=-2.0, yaw=0.5)
    send("stop")
    time.sleep(0.2)
    assert calls[before:] == ["stop"], calls
    poses.clear()
    send("locateAt", x=1.5, y=-2.0, yaw=0.5)
    time.sleep(0.3)
    assert len(calls) == before + 1 and len(poses) == 1 and poses[0].header.frame_id == "map", (calls, poses)
    stamp = poses[0].header.stamp.sec * 10**9 + poses[0].header.stamp.nanosec
    runtime["operator_pose"] = stamp
    time.sleep(0.3)
    assert calls[-2:] == ["locate", ("held_pose", stamp)], calls
    import math
    assert (poses[0].pose.position.x, poses[0].pose.position.y) == (1.5, -2.0)
    assert abs(2 * math.atan2(poses[0].pose.orientation.z, poses[0].pose.orientation.w) - 0.5) < 1e-9
    assert n.count_publishers("/navigation/operator_pose") == 0  # dropped once the runtime holds it
    for a in ("new", "locate", "follow", "idle"):
        send(a)
        time.sleep(0.12)
    runtime["mapping"] = True
    time.sleep(0.08)
    send("locateAt", False, x=1.0, y=1.0, yaw=0.0)
    send("save")
    time.sleep(0.08)
    assert calls[-1] == "save"
    assert n.count_publishers("/cmd_vel") == n.count_publishers("/chassis/cmd_vel") == 0
    print("PASS", calls, "manual", vel, "goals", len(goals), "gear", len(gears))
finally:
    p.stdin.close()
    assert p.wait(timeout=5) == 0
    ex.shutdown()
    worker.join(timeout=2)
    assert not worker.is_alive()
    pad.destroy_node()
    n.destroy_node()
    rclpy.shutdown()
