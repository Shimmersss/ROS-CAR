"""Exercise only a freshly allocated Linux PTY. Never publish to ROS or open a car port."""
import errno
import fcntl
import os
import pty
import select
import signal
import subprocess
import time
import tty
from pathlib import Path


def main():
    assert os.environ['ROS_LOCALHOST_ONLY'] == '1' and os.environ['ROS_DOMAIN_ID'] == '197'
    install = Path(subprocess.check_output(['ros2', 'pkg', 'prefix', 'turn_on_wheeltec_robot'], text=True).strip())
    driver = install / 'lib/turn_on_wheeltec_robot/wheeltec_robot_node'
    master, slave = pty.openpty()
    tty.setraw(slave)
    path = os.ttyname(slave)
    assert path.startswith('/dev/pts/')
    args = [str(driver), '--ros-args', '-p', 'usart_port_name:='+path, '-p', 'car_mode:=mini_akm']
    fcntl.flock(slave, fcntl.LOCK_EX | fcntl.LOCK_NB)
    attempt = subprocess.run(args, capture_output=True, timeout=8, text=True)
    assert attempt.returncode != 0 and 'temporarily unavailable' in attempt.stdout+attempt.stderr, attempt
    fcntl.flock(slave, fcntl.LOCK_UN)
    for enabled in ('false', 'true'):
        proc = subprocess.Popen(args+['-p', 'accept_velocity_commands:='+enabled])
        try:
            end = time.monotonic()+6
            while time.monotonic() < end:
                assert proc.poll() is None
                try:
                    os.close(os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK))
                except OSError as exc:
                    assert exc.errno == errno.EBUSY, exc
                    break
                time.sleep(.05)
            else:
                raise AssertionError('second open was not denied')
            time.sleep(.35)
        finally:
            proc.send_signal(signal.SIGINT)
            assert proc.wait(timeout=5) == 0
        wire = bytearray()
        while select.select([master], [], [], .1)[0]:
            wire.extend(os.read(master, 4096))
        zero = bytes([0x7b] + [0]*8 + [0x7b, 0x7d])
        assert len(wire) >= 3*len(zero) and wire == zero*(len(wire)//len(zero)), wire
        print('zero frames', len(wire)//len(zero), 'subscription configured', enabled)
        os.close(os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK))
    os.close(slave)
    os.close(master)
    print('PASS busy before startup, concurrent open rejected, clean close and reopen')


if __name__ == '__main__':
    main()
