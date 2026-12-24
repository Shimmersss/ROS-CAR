"""Opt-in Jetson process. One SSH session, no network listener and no direct guard velocity inputs."""

import json
import math
import queue
import secrets
import sys
import threading
import time

import rclpy
import selection
from demo_interfaces.srv import SetRuntimeMode
from gamepad_teleop.logic import GamepadConfig, TeleopLogic
from geometry_msgs.msg import PointStamped, PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from nav2_msgs.srv import LoadMap
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from std_srvs.srv import Trigger

SERVICES = dict(
    stop="/robot/stop",
    estop="/robot/estop",
    reset_fault="/control/reset_fault",
    reset_estop="/control/reset_estop",
    save="/navigation/save_map",
    new="/robot/new_map",
    locate="/robot/relocalize",
    cancel="/navigation/cancel_goal",
    recover="/control/recover_scan_fault",
)
# Same topic as demo_motion.runtime_node.OPERATOR_POSE_TOPIC (latched, map frame).
OPERATOR_POSE = "/navigation/operator_pose"
MODES = dict(manual="ROS_CONTROL", follow="FOLLOW", navigate="NAVIGATION", idle="IDLE")
now = time.monotonic


def emit(**msg):
    print(json.dumps(msg), flush=True)


class Relay(Node):
    def __init__(self):
        super().__init__("console_remote")
        self.calls = {k: self.create_client(Trigger, v) for k, v in SERVICES.items()}
        self.calls["resumeMap"] = self.create_client(LoadMap, "/navigation/resume_mapping")
        self.mode = self.create_client(SetRuntimeMode, "/robot/set_mode")
        self.goal = self.create_publisher(PointStamped, "/clicked_point", 1)
        self.gear = self.create_publisher(String, "/gamepad/web_gear", 1)
        self.saved = self.create_publisher(String, "/gamepad/map_save", 1)
        self.high_at = -10
        self.high_request = None
        if HIGH:
            self.params = self.create_client(GetParameters, "/gamepad_teleop/get_parameters")
            self.create_timer(1.0, self.refresh_high)
        self.latest = {}
        self.scan_mount = None
        self.create_subscription(TFMessage, "/tf_static", self.static_tf,
                                 QoSProfile(depth=32, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.selected = selection.selected()
        self.still = {}
        self.create_subscription(Odometry, "/odom", lambda m: self.velocity("odom", m.twist.twist), 1)
        self.create_subscription(Twist, "/cmd_vel", lambda m: self.velocity("cmd", m), 1)
        for key, topic in [
            ("robot", "/robot/state"),
            ("guard", "/control/state"),
            ("nav", "/navigation/state"),
        ]:
            self.create_subscription(String, topic, lambda m, k=key: self.update(k, m), 1)
        self.manual = None
        self.owner = None
        self.wait_manual = None
        self.pending = None
        self.pose = None
        self.pose_wait = None
        self.driving = False
        self.high = False
        self.tickets = {}
        self.last_press = -1
        self.logic = TeleopLogic(GamepadConfig(joy_timeout_s=0.16, max_linear_mps=0.15), physical_stick=False)
        self.create_timer(0.035, self.tick)

    def velocity(self, key, msg):
        if all(abs(v) < 0.001 for v in (msg.linear.x, msg.linear.y, msg.angular.z)):
            t = now()
            prev, start = self.still.get(key, (0, t))
            self.still[key] = (t, start if t - prev < 0.35 else t)
        else:
            self.still.pop(key, None)

    def can_select(self):
        r, g = self.fresh("robot"), self.fresh("guard")
        t = now()
        return (
            not self.manual
            and not self.pending
            and r.get("mode") == "IDLE"
            and r.get("phase") == "IDLE"
            and not r.get("module")
            and not r.get("mapping")
            and g.get("authority_state") == "DISARMED"
            and len(self.still) == 2
            and all(t - end < 0.35 and t - start > 0.5 for end, start in self.still.values())
        )

    def refresh_high(self):
        if not self.params.service_is_ready() or self.high_request is not None:
            return
        issued = now()

        def done(f):
            self.high_request = None
            values = [] if f.exception() else f.result().values
            self.high_at = issued if values and values[0].bool_value else -10

        self.high_request = self.params.call_async(GetParameters.Request(names=["high_gear_enabled"]))
        self.high_request.add_done_callback(done)

    def allow_high(self):
        return (
            HIGH
            and now() - self.high_at < 2
            and (self.fresh("guard").get("external_limits") or {}).get("max_linear", 0) >= 0.5
        )

    def static_tf(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id == "mid360_scan" and tf.header.frame_id == "base_footprint":
                p, q = tf.transform.translation, tf.transform.rotation
                yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
                values = [p.x, p.y, yaw]
                self.scan_mount = values if all(map(math.isfinite, values)) else None

    def update(self, key, msg):
        self.latest.pop(key, None)
        try:
            d = json.loads(msg.data)
            if isinstance(d, dict):
                self.latest[key] = now(), d
        except ValueError:
            pass

    def fresh(self, key):
        t, d = self.latest.get(key, (-10, {}))
        return d if now() - t < 0.45 else {}

    def publish(self, v, w):
        m = TwistStamped()
        m.header.frame_id = "base_link"
        m.header.stamp = self.get_clock().now().to_msg()
        m.twist.linear.x = float(v)
        m.twist.angular.z = float(w)
        self.manual.publish(m)

    def release(self):
        self.driving = False
        self.owner = None
        self.wait_manual = None
        self.high = False
        self.logic.reset_output()
        if self.manual:
            self.publish(0, 0)
            self.destroy_publisher(self.manual)
            self.manual = None

    def halt(self, why="手动会话已结束"):
        self.release()
        self.tickets.clear()
        if self.calls["stop"].service_is_ready():
            self.calls["stop"].call_async(Trigger.Request())
        print(time.strftime("%F %T"), "Manual exit:", why, file=sys.stderr, flush=True)
        emit(result=secrets.token_hex(8), ok=False, detail=why)

    def matches(self, r, g):
        return (
            r.get("mode") == "ROS_CONTROL"
            and r.get("phase") == "ACTIVE"
            and g.get("authority_state") == "ARMED_MANUAL"
            and self.owner is not None
            and self.owner[1:] == (r.get("generation"), r.get("authority_epoch"))
            and g.get("authority_epoch") == self.owner[2]
            and self.count_publishers("/robot/cmd_vel") == 1
        )

    def tick(self):
        t = now()
        if self.owner:
            if not self.matches(self.fresh("robot"), self.fresh("guard")):
                self.halt("手动授权、发布者或车端状态异常")
            elif self.driving and t - self.last_press > 0.16:
                self.halt("驾驶输入中断超过 160 ms")
            elif t - self.heartbeat > 0.45:
                self.halt("手动接管心跳中断超过 450 ms")
        # Relocalization restarts the navigation module (~60 s on the loaded Jetson) and then waits
        # up to 100 s; never stop it from here while the runtime is still working.
        if self.pending and t - self.pending[1] > 180:
            self.pending = None
            self.halt("车端 180 秒内没有返回结果，已停车")
        self.tickets = {k: v for k, v in self.tickets.items() if t - v < 0.65}
        k = secrets.token_hex(12)
        self.tickets[k] = t
        emit(
            ticket=k,
            selected=self.selected,
            scanMount=self.scan_mount,
            canSelect=self.can_select(),
            canResume=self.calls["resumeMap"].service_is_ready(),
            owner=self.owner[0] if self.owner else None,
            manualContext=dict(generation=self.owner[1], epoch=self.owner[2]) if self.owner else None,
            high=self.high,
            gears=self.gear.get_subscription_count() > 0,
            allowHigh=self.allow_high(),
            pending=bool(self.pending),
        )

    def command(self, q):
        a = q["action"]
        client = q["client"]
        if a in ("stop", "estop"):
            self.tickets.clear()
            self.pending = None
            self.release()
            return self.call(a, q)
        # A release only zeros this owner's output. It cannot extend the lease or
        # grant permission. Invalidate all outstanding drive tickets before acknowledging.
        if a == "leave":
            # Automatic exits never stop another page, a later lease or a different mode.
            if self.owner and self.owner == (client, q["generation"], q["epoch"]):
                self.halt(
                    {
                        "blur": "页面失焦，结束手动接管",
                        "close": "已关闭手动面板",
                        "input": "手动输入异常，结束接管",
                        "display": "网页车辆状态未更新，结束接管",
                    }.get(q.get("cause"), "页面离开，结束接管")
                )
            return
        if a == "release":
            if not self.owner or self.owner != (client, q["generation"], q["epoch"]):
                raise ValueError("非当前接管页面")
            self.tickets.clear()
            self.publish(0, 0)
            self.driving = False
            self.logic.reset_output()
            return
        issued = self.tickets.pop(q["ticket"], -10)
        if now() - issued > (0.15 if a in ("drive", "pulse") else 0.6):
            raise ValueError("请求过期")
        r, g = self.fresh("robot"), self.fresh("guard")
        if (
            not r
            or not g
            or r.get("generation") != q["generation"]
            or g.get("authority_epoch") != q["epoch"]
            or type(q["epoch"]) is not int
        ):
            raise ValueError("车辆状态已变，请重新确认")
        if a == "selectMap":
            if not self.can_select() or q["previous"] != self.selected:
                raise ValueError("请先退出模块，确认车辆静止、待机且未授权")
            try:
                selection.select(q["name"])
            except (OSError, ValueError, KeyError, IndexError, TypeError, selection.yaml.YAMLError) as exc:
                raise ValueError("地图校验或保存失败") from exc
            self.selected = q["name"]
            self.tickets.clear()
            emit(result=q["id"], ok=True, detail="已选 " + self.selected + "，下次定位加载")
            return
        if a in ("drive", "pulse", "manualGear"):
            if not self.matches(r, g) or self.owner[0] != client or issued <= self.heartbeat:
                raise ValueError("无本页接管权或输入乱序")
            self.heartbeat = issued
            if a == "pulse":
                return
            if a == "manualGear":
                if self.driving:
                    raise ValueError("请先松开摇杆")
                # Only permit high gear when explicitly enabled at launch and actually supported.
                if not self.allow_high():
                    raise ValueError("车端未开启手动高速")
                self.high = not self.high
                return
            x, y = q["steer"], q["throttle"]
            if not all(type(v) in (int, float) and math.isfinite(v) and abs(v) <= 1 for v in (x, y)):
                raise ValueError("摇杆越界")
            self.logic.update([0, y, 0, x, 0, 0, 0, 0], [0, 0, 0, 0, 1, 0, 0, 0], now())
            self.high = self.high and self.allow_high()
            self.logic.gear = 2 if self.high else 0
            self.publish(*self.logic.velocity(now()))
            self.last_press = issued
            self.driving = True
            return
        if self.pending:
            raise ValueError("车辆正在切换")
        if a in ("goal", "gear"):
            nav = self.fresh("nav")
            if (
                r.get("mode") != "NAVIGATION"
                or r.get("phase") != "ACTIVE"
                or r.get("mapping")
                or g.get("authority_state") != "ARMED_MANUAL"
                or r.get("authority_epoch") != q["epoch"]
                or not nav
                or nav.get("fault")
                or nav.get("armed_epoch") != q["epoch"]
            ):
                raise ValueError("当前导航未授权或故障")
            if a == "gear":
                if not self.gear.get_subscription_count():
                    raise ValueError("换挡接口未开启")
                self.gear.publish(
                    String(
                        data=json.dumps(dict(epoch=q["epoch"], stamp_ns=self.get_clock().now().nanoseconds))
                    )
                )
                return
            if not nav.get("ready") or nav.get("active") or not self.goal.get_subscription_count():
                raise ValueError("导航未就绪或已有任务")
            m = PointStamped()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.point.x, m.point.y = float(q["x"]), float(q["y"])
            if not all(math.isfinite(v) for v in (m.point.x, m.point.y)):
                raise ValueError("非法坐标")
            self.tickets.clear()
            self.goal.publish(m)
            return
        if a == "reset":
            a = {"ESTOP": "reset_estop", "FAULT": "reset_fault"}[g["authority_state"]]
        elif a == "resumeMap":
            if not r.get("mapping") or g.get("authority_state") != "DISARMED":
                raise ValueError("请先开启新建图、停车撤权，再选择续建地图")
            if not isinstance(q.get("name"), str):
                raise ValueError("地图名称无效")
        elif a == "locateAt":
            if r.get("mapping"):
                raise ValueError("建图中不能重定位")
            if not all(type(q.get(k)) in (int, float) and math.isfinite(q[k]) for k in ("x", "y", "yaw")):
                raise ValueError("非法位姿")
        elif a not in (*MODES, "locate", "new", "save", "cancel", "recover"):
            raise ValueError("指令不支持")
        if a == "save" and not r.get("mapping"):
            raise ValueError("未建图")
        if a == "manual":
            if self.manual or self.count_publishers("/robot/cmd_vel"):
                raise ValueError("手动通道已占用")
            self.manual = self.create_publisher(TwistStamped, "/robot/cmd_vel", 1)
        elif self.manual:
            raise ValueError("请先停车退出手动接管")
        self.call(a, q)

    def call(self, a, q):
        c = self.mode if a in MODES else self.calls["locate" if a == "locateAt" else a]
        if not c.service_is_ready():
            if a == "manual":
                self.release()
            raise ValueError("车端服务未就绪")
        if a == "resumeMap":
            req = LoadMap.Request(map_url=q["name"])
        else:
            req = SetRuntimeMode.Request(mode=MODES[a]) if a in MODES else Trigger.Request()
        token = (q["id"], now())
        self.pending = token
        self.tickets.clear()
        self.drop_pose()
        if a == "locateAt":
            # The runtime holds the pose from here on, so losing this SSH session cannot turn the
            # request into a global search. It is called only after it reports this exact stamp.
            self.pose = self.create_publisher(
                PoseStamped, OPERATOR_POSE, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            )
            m = PoseStamped()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.pose.position.x, m.pose.position.y = float(q["x"]), float(q["y"])
            m.pose.orientation.z, m.pose.orientation.w = math.sin(q["yaw"] / 2), math.cos(q["yaw"] / 2)
            self.pose.publish(m)
            stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
            self.pose_wait = (stamp, now() + 3.0, token, lambda: self.dispatch(a, q, c, req, token))
            return
        self.dispatch(a, q, c, req, token)

    def dispatch(self, a, q, c, req, token):
        def done(f):
            if self.pending != token:
                return
            self.pending = None
            res = f.result() if not f.exception() else None
            if a == "resumeMap":
                ok = bool(res and res.result == LoadMap.Response.RESULT_SUCCESS)
                detail = ("续建已对齐 · " + q["name"] if ok else
                          "未合并，请检查地图并在旧图特征清晰处重试" if res and res.result == 2 else
                          "未合并，请检查是否已续建或定位数据尚未就绪")
                emit(result=q["id"], ok=ok, detail=detail)
                return
            ok = bool(res and res.success)
            if a == "save":
                self.saved.publish(
                    String(data=json.dumps(dict(ok=ok, message=getattr(res, "message", "call failed"))))
                )
            if a == "manual":
                if ok:
                    self.wait_manual = (q["client"], now())
                else:
                    self.release()
            emit(
                result=q["id"],
                ok=ok,
                detail=(getattr(res, "message", None) or getattr(res, "detail", None) or a),
            )

        c.call_async(req).add_done_callback(done)

    def drop_pose(self):
        self.pose_wait = None
        if self.pose is not None:
            self.destroy_publisher(self.pose)
            self.pose = None

    def confirm_pose(self):
        if self.pose_wait is None:
            return
        stamp, deadline, token, start = self.pose_wait
        if self.pending != token:  # stopped meanwhile
            self.drop_pose()
        elif self.fresh("robot").get("operator_pose") == stamp:
            start()
            self.drop_pose()
        elif now() > deadline:
            self.drop_pose()
            self.pending = None
            emit(result=token[0], ok=False, detail="operator_pose_not_received")

    def bind(self):
        if not self.manual or not getattr(self, "wait_manual", None):
            return
        client, t = self.wait_manual
        r, g = self.fresh("robot"), self.fresh("guard")
        if (
            r.get("mode") == "ROS_CONTROL"
            and r.get("phase") == "ACTIVE"
            and type(r.get("authority_epoch")) is int
        ):
            self.owner = (client, r["generation"], r["authority_epoch"])
            if self.matches(r, g):
                self.heartbeat = now()
                self.wait_manual = None
                return
            self.owner = None
        if now() - t > 0.8:
            self.halt()


def read_lines(inbox):
    for line in sys.stdin:
        inbox.put(json.loads(line))
    inbox.put(None)


def main():
    rclpy.init()
    n = Relay()
    inbox = queue.Queue(maxsize=32)
    threading.Thread(target=read_lines, args=(inbox,), daemon=True).start()
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.008)
            n.bind()
            n.confirm_pose()
            if inbox.empty():
                continue
            q = inbox.get()
            if q is None:
                break
            try:
                n.command(q)
                n.tick()
                emit(ack=q["id"], ok=True)
            except (KeyError, ValueError, TypeError, OverflowError) as e:
                if (
                    q.get("action") == "drive"
                    and n.owner
                    and n.owner == (q.get("client"), q.get("generation"), q.get("epoch"))
                    and n.driving
                ):
                    n.halt("驾驶请求被拒绝 · " + str(e))
                emit(ack=q.get("id"), ok=False, detail=str(e))
    finally:
        if n.manual:
            n.halt()
        n.destroy_node()
        rclpy.shutdown()


HIGH = "--high" in sys.argv

if __name__ == "__main__":
    main()
