"""Check the age of the last accepted scan registration independently of TF."""

import math
import time

from std_msgs.msg import Header

LOCALIZATION_TOPIC = '/navigation/localization_health'


class LocalizationHealth:
    def __init__(self, node, frame, timeout_s):
        if not math.isfinite(timeout_s) or timeout_s < 0:
            raise ValueError('localization_health_timeout_s must be finite and nonnegative')
        self.node = node
        self.frame = frame
        self.timeout_s = timeout_s
        self.observed_ns = 0
        self.received_at = -math.inf
        if timeout_s:
            self.subscription = node.create_subscription(Header, LOCALIZATION_TOPIC, self.update, 1)

    def update(self, msg):
        self.observed_ns = (msg.stamp.sec * 10**9 + msg.stamp.nanosec
                            if msg.frame_id == self.frame else 0)
        self.received_at = time.monotonic()

    def check(self):
        if not self.timeout_s:
            return
        age_s = (self.node.get_clock().now().nanoseconds - self.observed_ns) * 1e-9
        if (self.node.count_publishers(LOCALIZATION_TOPIC) != 1 or self.observed_ns <= 0
                or not 0 <= age_s <= self.timeout_s
                or not 0 <= time.monotonic() - self.received_at <= self.timeout_s):
            raise ValueError('localization_registration_unavailable')
