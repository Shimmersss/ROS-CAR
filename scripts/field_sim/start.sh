#!/usr/bin/env bash
# Runs inside the navigation container, with the arguments the car's module and guard use.
set -eo pipefail
source /opt/ros/humble/setup.bash
mkdir -p /build && cd /build
colcon build --parallel-workers 4 --base-paths /workspace/ros2_ws/src \
    --packages-up-to demo_motion motion_guard navigation_bringup > build.log 2>&1 || { tail -30 build.log; exit 1; }
source install/setup.bash
# The virtual machine's clock is stepped back every few seconds; real age checks would report stale data.
gcc -fPIC -shared -o /tmp/nav_test_clock.so /workspace/tests/nav_test_clock.c
export LD_PRELOAD=/tmp/nav_test_clock.so
SIM=/workspace/scripts/field_sim
# Proposed profile. 1.35 s and 0.30 m/s2 cover every stop measured on 2026-12-17 (0.05 / 0.16 / 0.26 m of
# rolling from 0.1 / 0.3 / 0.5 m/s). FIELD_* override it; safety.yaml keeps what the car runs today.
sed -e "s/max_linear_mps: .*/max_linear_mps: ${FIELD_MAX_SPEED:-0.52}/" -e "s/max_reverse_mps: .*/max_reverse_mps: ${FIELD_MAX_REVERSE:-0.32}/" \
    -e "s/max_angular_rps: .*/max_angular_rps: ${FIELD_MAX_TURN:-0.84}/" -e "s/reaction_s: .*/reaction_s: ${FIELD_REACTION:-1.35}/" \
    -e "s/deceleration_mps2: .*/deceleration_mps2: ${FIELD_DECEL:-0.30}/" $SIM/safety.yaml > /tmp/safety.yaml
export ROS_LOCALHOST_ONLY=1 XDG_STATE_HOME=/tmp/state
# The car's profile: with shared memory, Nav2 processes silently stopped receiving /tf.
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/ros2_ws/src/perception_bringup/config/fastdds_robot_udp.xml
# Started one after another: with everything at once the guard once never saw the gateway's publisher.
python3 -u $SIM/bridge.py &
sleep 1
ros2 run demo_motion nav_runtime --ros-args -p min_turn_radius_m:=0.4 &
sleep 2
ros2 launch navigation_bringup navigation_guard.launch.py safety_config:=/tmp/safety.yaml \
    motion_enabled:=true directional_clearance:=true resume_on_clear:=true mapping_zero_handoff:=true \
    manual_override:=true auto_resume:=true path_clearance:=true emergency_kws_required:=false &
ros2 launch $SIM/navigation.launch.py task:=goal lidar:=mid360 runtime_gateway:=true with_guard:=false \
    start_lidar_driver:=false mode:=localization map:=/field/map.yaml cloud_map:=/field/map.pcd \
    mid360_config:=install/navigation_bringup/share/navigation_bringup/config/mid360_estimate.yaml \
    safety_config:=/tmp/safety.yaml min_turn_radius_m:=0.5 ackermann_maneuvers:=true directional_clearance:=true path_clearance:=true \
    goal_xy_tolerance_m:=0.08 check_progress:=true rectangular_footprint:=true nav_controller:=mppi \
    nav_speed_mps:="${FIELD_SPEED:-0.50}" nav_reverse_mps:="${FIELD_REVERSE:-0.30}" conformal_cbf_mode:="${FIELD_CONFORMAL_CBF:-off}" resume_on_clear:=true blocked_wait_s:=120.0 &
wait -n
