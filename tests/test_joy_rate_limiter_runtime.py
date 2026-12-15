"""A flooding /joy_raw is capped, while every button or D-pad change passes at once. No hardware."""
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Joy


def main():
    rclpy.init()
    node = Node('joy_rate_limiter_test')
    received = []
    qos = QoSProfile(depth=1000)
    pub = node.create_publisher(Joy, 'joy_raw', qos)
    node.create_subscription(Joy, 'joy', lambda m: received.append((time.monotonic(), m)), qos)
    proc = subprocess.Popen([get_package_prefix('joy_rate_limiter')+'/lib/joy_rate_limiter/joy_rate_limiter'])

    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=max(0., min(.002, end-time.monotonic())))

    def send(x, button=0, hat=0.):
        pub.publish(Joy(axes=[0., x, 0., 0., 0., 0., 0., hat], buttons=[0, button]))

    try:
        deadline = time.monotonic()+10.
        while not (node.count_subscribers('joy_raw') and node.count_publishers('joy')):
            assert time.monotonic() < deadline and proc.poll() is None, 'limiter did not start'
            spin(.1)
        spin(.5)
        # Flood: a jittering stick near 1 kHz.
        received.clear()
        start = time.monotonic()
        sent = 0
        while time.monotonic()-start < 2.:
            send(.01*(sent % 7))
            sent += 1
            spin(.0005)
        rate = len(received)/2.
        assert sent/2. > 200, f'test could only send {sent/2:.0f} Hz'
        assert 30 <= rate <= 60, rate
        # The last stick value always arrives, so a released stick cannot stick.
        send(.5)
        send(0.)
        spin(.2)
        assert received[-1][1].axes[1] == 0.
        # Button and D-pad edges pass during the flood, in order and without waiting for a slot.
        received.clear()
        edges = []
        for i in range(20):
            for button, hat in ((1, 0.), (0, 0.), (0, 1.), (0, 0.)):
                for _ in range(3):
                    send(.01*(i % 7), button, hat)
                edges.append((button, hat))
                spin(.004)
        spin(.2)
        seen = []
        for _, m in received:
            state = (m.buttons[1], m.axes[7])
            if not seen or seen[-1] != state:
                seen.append(state)
        assert seen == edges, (len(seen), len(edges))
        # Nothing is invented once the pad goes silent.
        received.clear()
        spin(.6)
        assert not received
        print(f'PASS joy rate limiter: {sent/2:.0f} Hz in, {rate:.0f} Hz out, {len(edges)} edges kept')
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
