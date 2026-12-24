#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$ROOT/artifacts"
docker build --platform linux/arm64 -f "$ROOT/deploy/humble-test.Dockerfile" -t roscar-humble-test "$ROOT/deploy"
docker build --platform linux/arm64 -f "$ROOT/deploy/navigation-test.Dockerfile" -t roscar-navigation-test "$ROOT/deploy"
docker run --rm --platform linux/arm64 -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=171 \
  -v "$ROOT/ros2_ws/src:/workspace/ros2_ws/src:ro" \
  -v "$ROOT/scripts:/workspace/scripts:ro" -v "$ROOT/tests:/workspace/tests:ro" \
  roscar-navigation-test bash -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    colcon build --base-paths src --event-handlers console_direct+
    source install/setup.bash
    python3 -m unittest discover -s src/navigation_bringup/test -v
    python3 /workspace/tests/test_nav_estimate_launch.py
    ROS_DOMAIN_ID=170 python3 /workspace/tests/test_costmap_live_obstacles.py --defaults || { cat /tmp/costmap-live-test.log; exit 1; }
    python3 /workspace/tests/test_navigation_stack.py || { cat /tmp/slam-test.log /tmp/nav2-test.log /tmp/goal-test.log /tmp/amcl-test.log; exit 1; }
    ROS_DOMAIN_ID=172 python3 /workspace/tests/test_navigation_bridges.py
    ROS_DOMAIN_ID=173 python3 /workspace/tests/test_ackermann_maneuvers_runtime.py || { cat /tmp/ackermann-maneuvers-test.log; exit 1; }
    ROS_DOMAIN_ID=174 python3 /workspace/tests/test_directional_clearance_runtime.py
    ROS_DOMAIN_ID=175 python3 /workspace/tests/test_directional_clearance_runtime.py --calibrated-geometry
    ROS_DOMAIN_ID=176 python3 /workspace/tests/test_directional_clearance_runtime.py --resume-on-clear
    ROS_DOMAIN_ID=176 python3 /workspace/tests/test_directional_clearance_runtime.py --path-clearance --resume-on-clear
    gcc -fPIC -shared -o /tmp/nav_test_clock.so /workspace/tests/nav_test_clock.c
    LD_PRELOAD=/tmp/nav_test_clock.so ROS_DOMAIN_ID=184 python3 /workspace/tests/test_navigation_gears_rpp.py
    TEST_MPPI=1 LD_PRELOAD=/tmp/nav_test_clock.so ROS_DOMAIN_ID=184 python3 /workspace/tests/test_navigation_gears_rpp.py
    TEST_MPPI=low LD_PRELOAD=/tmp/nav_test_clock.so ROS_DOMAIN_ID=184 python3 /workspace/tests/test_navigation_gears_rpp.py
    ROS_DOMAIN_ID=185 python3 /workspace/tests/test_mppi_yaw_overshoot.py
    LD_PRELOAD=/tmp/nav_test_clock.so ROS_DOMAIN_ID=179 python3 /workspace/tests/test_obstacle_wait_navigation_runtime.py --data-gaps || { cat /tmp/obstacle-wait-test-gaps.log; exit 1; }
    LD_PRELOAD=/tmp/nav_test_clock.so ROS_DOMAIN_ID=176 python3 /workspace/tests/test_obstacle_wait_navigation_runtime.py --wall || { cat /tmp/obstacle-wait-test-wall.log; exit 1; }
    LD_PRELOAD=/tmp/nav_test_clock.so ROS_DOMAIN_ID=178 python3 /workspace/tests/test_obstacle_wait_navigation_runtime.py --detour || { cat /tmp/obstacle-wait-test-detour.log; exit 1; }
    LD_PRELOAD=/tmp/nav_test_clock.so ROS_DOMAIN_ID=177 python3 /workspace/tests/test_obstacle_wait_navigation_runtime.py || { cat /tmp/obstacle-wait-test.log; exit 1; }
  ' 2>&1 | tee "$ROOT/artifacts/navigation-test.log"
