"""Observe stage transitions and call /voice/say without blocking perception or control."""
from collections import OrderedDict
import json
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from person_interfaces.msg import OwnerState, FallAlarm
from roscar_interfaces.srv import SayText
from std_msgs.msg import String
from .phases import PhaseTransitions, FallTransitions, RuntimeTransitions, map_save_text


class PhaseAnnouncements(Node):
    def __init__(self, **kwargs):
        super().__init__('phase_announcements', **kwargs)
        self.transitions = PhaseTransitions()
        self.falls = FallTransitions()
        self.runtime = RuntimeTransitions()
        self.estop = False
        self.fall_stamp = 0
        self.pending = OrderedDict()
        self.current = {}
        self.inflight = None
        self.inflight_started = 0.
        self.retry_at = 0.
        self.client = self.create_client(SayText, '/voice/say')
        self.events = self.create_publisher(String, '/system/phase', 10)
        self.create_subscription(OwnerState, '/perception/owner_state', self.on_owner, 10)
        self.create_subscription(String, '/control/state', self.on_control, 10)
        self.create_subscription(FallAlarm, '/perception/fall_alarm', self.on_fall, 10)
        # Demo on-demand runtime only; absent elsewhere, so this stays silent there.
        self.create_subscription(String, '/robot/state', self.on_runtime, 10)
        self.gear_stamp = 0
        self.nav_epoch = None
        self.create_subscription(String, '/navigation/speed_gear', self.on_nav_gear, 1)
        self.create_subscription(String, '/gamepad/map_save', self.on_map_save, 10)
        self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def enqueue(self, source, phase, text):
        now = time.monotonic()
        self.current[source] = (phase, now)
        if text:
            self.pending[source] = (phase, text, now)
            self.events.publish(String(data=json.dumps(dict(source=source, phase=phase, text=text), ensure_ascii=False)))
        elif source in self.pending:
            item = self.pending[source]
            if item[0] == phase:
                # Keep a still-current announcement through TTS startup; heartbeat
                # refreshes freshness only, it never creates another utterance.
                self.pending[source] = (phase, item[1], now)
            else:
                self.pending.pop(source)

    def on_owner(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if stamp <= 0 or not 0 <= self.get_clock().now().nanoseconds*1e-9-stamp <= 1.:
            return
        self.enqueue('owner', msg.state, self.transitions.owner(msg.state, msg.event, msg.sequence))

    def on_control(self, msg):
        try:
            state = json.loads(msg.data)
            if isinstance(state, dict):
                self.estop = state.get('authority_state') == 'ESTOP'
                phase = str(state.get('command_mode', '')) + ':' + str(state.get('authority_state', ''))
                self.enqueue('control', phase, self.transitions.control(state))
        except (ValueError, TypeError):
            return

    def on_runtime(self, msg):
        try:
            state = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(state, dict):
            epoch = (state.get('authority_epoch') if state.get('mode') == 'NAVIGATION'
                     and state.get('phase') == 'ACTIVE' else None)
            if self.nav_epoch != epoch:
                self.current.pop('nav_gear', None)
                self.pending.pop('nav_gear', None)
                self.nav_epoch = epoch
            phase = ':'.join(str(state.get(k, '')) for k in ('generation', 'mode', 'phase', 'detail'))
            self.enqueue('runtime', phase, self.runtime.update(state, estop=self.estop))

    def on_nav_gear(self, msg):
        try:
            report = json.loads(msg.data)
            if not isinstance(report, dict) or report.get('changed') is not True:
                return
            gear, stamp = report['gear'], report['stamp_ns']
            if (type(self.nav_epoch) is not int or report.get('epoch') != self.nav_epoch or self.estop
                    or type(gear) is not int or not 1 <= gear <= 3 or type(stamp) is not int
                    or stamp <= self.gear_stamp or not 0 <= self.get_clock().now().nanoseconds-stamp <= 500_000_000):
                return
        except (ValueError, TypeError, KeyError):
            return
        self.gear_stamp = stamp
        self.enqueue('nav_gear', str(stamp), ('导航低速档，每秒零点一米',
                     '导航中速档，每秒零点三米', '导航高速档，每秒零点五米')[gear-1])

    def on_map_save(self, msg):
        try:
            result = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(result, dict):
            self.enqueue('map_save', msg.data, map_save_text(result))

    def on_fall(self, msg):
        stamp_ns = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds-stamp_ns)*1e-9
        if stamp_ns <= 0 or not 0 <= age <= .5 or stamp_ns <= self.fall_stamp:
            # Stale traffic cannot sustain an unsent warning or count as recovery.
            self.falls.update(False, 0)
            self.enqueue('fall', 'INVALID', None)
            return
        self.fall_stamp = stamp_ns
        text = self.falls.update(msg.valid, msg.stage)
        phase = str(msg.stage) if msg.valid else 'INVALID'
        self.enqueue('fall', phase, text)

    def tick(self):
        # At most one own service request. Coalesce unsent transitions per source;
        # an unavailable/busy TTS must never build an unbounded stale speech queue.
        now = time.monotonic()
        if self.inflight is not None:
            source, item, future = self.inflight
            if not future.done():
                if now-self.inflight_started < 130.:
                    return
                # The bridge normally bounds playback at 120 s. A dead service must
                # not wedge this observer forever; this never cancels global speech.
                future.cancel()
                self.get_logger().warning('阶段播报接口未响应，丢弃本次请求')
            self.inflight = None
            try:
                result = future.result() if not future.cancelled() else None
                if result is None:
                    raise RuntimeError('Speech service did not return a result')
                current = self.current.get(source)
                if (result.status in ('busy', 'unavailable') and source not in self.pending
                        and current and current[0] == item[0] and now-current[1] < 4.):
                    self.pending[source] = (item[0], item[1], current[1])
                    self.retry_at = now + .3
            except Exception as exc:
                self.get_logger().warning('阶段播报失败：' + type(exc).__name__)
        self.pending = OrderedDict((source, item) for source, item in self.pending.items() if now-item[2] < 4.)
        if self.pending and now >= self.retry_at and self.client.service_is_ready():
            source, item = self.pending.popitem(last=False)
            self.inflight_started = now
            self.inflight = (source, item, self.client.call_async(SayText.Request(text=item[1])))


def main(args=None):
    rclpy.init(args=args)
    node = PhaseAnnouncements()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
