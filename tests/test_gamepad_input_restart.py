"""The gamepad reader crashes when its receiver is unplugged: it must come back with its components.

Uses the real launch file without a device. The joy package itself may be missing in the test image, so the
limiter in the same container shows that components were loaded again. No hardware, no motion."""
import os
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node


def container():
    out = subprocess.run(['pgrep', '-f', 'component_container.*gamepad_input'], capture_output=True, text=True).stdout
    return [int(p) for p in out.split()]


def main():
    rclpy.init()
    node = Node('gamepad_input_restart_test')
    launch = subprocess.Popen(['ros2', 'launch', 'gamepad_teleop', 'gamepad.launch.py'], start_new_session=True,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    def wait(ready, seconds, what):
        end = time.monotonic()+seconds
        while not ready():
            assert time.monotonic() < end and launch.poll() is None, what
            rclpy.spin_once(node, timeout_sec=.05)

    limiter = lambda: node.count_publishers('/joy') == 1 and node.count_subscribers('/joy_raw') == 1
    try:
        wait(lambda: container() and limiter(), 25, 'gamepad input did not start')
        for sig in (signal.SIGSEGV, signal.SIGKILL):  # twice: the restarted one must be watched too
            old = container()
            assert len(old) == 1, old
            os.kill(old[0], sig)
            begin = time.monotonic()
            wait(lambda: container() and container() != old, 10, 'not started again')
            assert time.monotonic()-begin > 1.5, 'no pause between restarts'
            # Discovery forgets the killed process late; the new one must be the only publisher in the end.
            wait(limiter, 30, 'components were not loaded again')
            print(f'PASS input back {time.monotonic()-begin:.1f} s after signal {int(sig)}', flush=True)
        os.killpg(launch.pid, signal.SIGINT)
        launch.wait(timeout=15)
        time.sleep(3.)
        assert not container(), 'started again during shutdown'
        print('PASS shutdown does not restart the input', flush=True)
    finally:
        if launch.poll() is None:
            os.killpg(launch.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
