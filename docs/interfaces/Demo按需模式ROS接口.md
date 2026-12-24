# Demo 按需模式 ROS 接口调用文档

2026-12-15 按工作区源码核对外部调用。实际部署版本、运动开关和可选功能以运行图与状态为准。另见[调用速查](Agent控制接口速查.md)。

Demo 按需入口为 `scripts/run_demo_onboard.sh` → `run_demo_runtime.sh`。语音、文字播报和唯一底盘驱动常驻。调度器通过独立的 guard 单元管理 camera 和 lidar 两种配置，每次只运行一种。感知、MID360 导航和检测执行器按需启动。默认关闭录制。

## 1. 连接与调用环境

推荐从电脑 SSH 到小车，再执行本页命令。小车最近记录的 Wi-Fi 地址为 `192.168.2.172`，部署路径为 `/home/wheeltec/ROSCAR-current`。

```bash
ssh wheeltec@192.168.2.172
source /opt/ros/humble/setup.bash
source /home/wheeltec/ROSCAR-current/install/setup.bash
# 与当前服务使用相同的 ROS 域与 DDS 配置；不要打印或外传私有文件内容
set -a
source "$HOME/.config/roscar/robot.env"
set +a
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-182}" ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
```

先检查服务和模式。服务已经自启动，不要再启动第二套 launch：

```bash
systemctl --user is-active roscar-robot.service
ros2 topic echo /robot/state --once
ros2 topic echo /control/state --once
ros2 service list -t
```

正常待机为 `/robot/state` 的 `mode=IDLE, phase=IDLE`，以及 `/control/state` 的 `command_mode=IDLE, authority_state=DISARMED`。`motion_enabled=true` 仅表示底盘运动能力已打开，不代表当前正在运动。首次启动可能短暂为 BOOTING，等到 IDLE 再调用。

其他 Linux ROS 2 Humble 客户端也可接入，但必须构建同一版本的接口包、配置可通信的 DDS 与相同域号（默认 182）；不要将 Jetson 的 aarch64 install 直接用于 x86 电脑。以下命令默认在小车 SSH 终端执行。

## 2. 跟随、跌倒与模式切换

```bash
# 开始跟随：中央认领，启动当前跟随和跌倒检测，并完成零请求/当前 epoch 授权
ros2 service call /follow/start std_srvs/srv/Trigger '{}'
# 精确认领可通过统一入口指定 target_id；空字符串选中央新鲜轨迹
ros2 service call /robot/set_mode demo_interfaces/srv/SetRuntimeMode "{mode: FOLLOW, target_id: ''}"
# 停车并撤销授权，保留已启动的导航模块
ros2 service call /robot/stop std_srvs/srv/Trigger '{}'
# 只看感知，不授权运动
ros2 service call /robot/set_mode demo_interfaces/srv/SetRuntimeMode '{mode: PERCEPTION}'
# 启动 MID360 导航并授权目标点
ros2 service call /robot/set_mode demo_interfaces/srv/SetRuntimeMode '{mode: NAVIGATION}'
# 进入 ROS 速度控制并保留感知或导航，返回成功后才接受速度
ros2 service call /robot/set_mode demo_interfaces/srv/SetRuntimeMode '{mode: ROS_CONTROL}'
# 卸载已保留的模块并回到 camera guard
ros2 service call /robot/set_mode demo_interfaces/srv/SetRuntimeMode '{mode: IDLE}'
```

| mode | 调用成功后的行为 |
|---|---|
| `IDLE` | 停车、撤销授权、卸载当前模块并换回 camera guard |
| `FOLLOW` | 启动真实 RGB-D、Pose、ReID/VitTrack、跌倒检测，认领主人并开启跟随 |
| `PERCEPTION` | 启动同一感知链，但不认领、不授权运动 |
| `NAVIGATION` | 启动 MID360 与 Nav2，lidar guard 授权后接受 `/navigation/goal_pose`。已有地图时也接受 `map` 系 `/clicked_point`（PointStamped），一次点击可发起行驶或替换目标 |
| `ROS_CONTROL` | 保留正在运行的感知或导航，接受 `/robot/cmd_vel` 流式控制 |
| `RELATIVE` | 不开相机，加载 `/demo/*` 距离/角度闭环接口，按每个动作授权 |
| `FACE` | 预热面诊原图采集，不调用模型 |
| `FACE_UPLOAD` | 预热旧面诊上传；现有上传端仍返回 404 |
| `PCB / HELMET / TONGUE` | 预热对应采集/推理链，等待具体检测调用 |

`/robot/set_mode` 类型为 `demo_interfaces/srv/SetRuntimeMode`。请求字段：`mode`、`target_id`；响应字段：`success`、`mode`、`detail`。只有 `success=true` 才表示该次切换完成；失败时应读 detail 和 `/control/state`，不要直接发送运动请求。

`/follow/start`、`/follow/stop`、`/robot/stop` 均为 `std_srvs/srv/Trigger`，返回 `success/message`。`/follow/stop` 与全模式停止等价；可随时在另一个已加载环境的终端调用 `/robot/stop`。

未知模式、非法目标编号拒绝且不改变当前任务。跟随启动包含最多 50 秒模型启动、20 秒认领及运动就绪等待；无人时明确失败并回到停车状态。返回成功才表示已启动。切换先归零和 STOP，再申请当前 epoch。感知模块保留时，FOLLOW 会沿用仍在保留期的主人。感知模块重建后按新轨迹认领。导航与手柄互相交接会取消旧目标，重新进入导航后需要提交新目标。

`/robot/state` 的 `module`、`guard`、`source` 和 `authority_epoch` 分别表示当前模块、guard 配置、速度来源和当前有效授权。无模块或授权时相应字段为 null。导航目标使用当前 NAVIGATION 的 epoch。

跟随沿用本轮用户确认的固定机位配置：1.3 m、最高 0.2 m/s、角速度最高 0.5 rad/s、Ackermann 最小软件半径 0.4 m、ReID 丢失找回、主人 20 秒保留、跌倒暂停与当前快速下降规则。三项几何确认仍是原现场临时配置，不代表正式测距/机械半径标定。

### 2.1 地图管理和目标导航

以下为独立操作，按任务选择。重定位会卸载当前建图会话，**先存图**。重定位和新建图只接受 IDLE、ROS_CONTROL、NAVIGATION，且当前模块为空或 NAVIGATION。保留感知时先显式切 IDLE。

| 服务（均为 `std_srvs/srv/Trigger`） | 成功结果 | 失败时检查 |
|---|---|---|
| `/robot/new_map` | 先停车撤权，进入 MAPPING，完成后 `mapping_ok`、`mapping=true`。需要手动行驶时另申请 ROS_CONTROL | `already_mapping` 表示已有建图会话，不会清空地图 |
| `/navigation/save_map` | 建图时保存 YAML、PGM、PCD，message 返回路径和规模。保留当前模式、授权和原地图配置 | 检查新鲜 /map 和 LIO 点云，未保存前勿卸载 |
| `/robot/relocalize` | 停车撤权，在配置地图上进入 RELOCALIZING，完成后 `relocalization_ok`。核对实际位姿后重新申请 NAVIGATION | `saved_map_required` 需同时配置 NAV_MAP、NAV_CLOUD_MAP。新建图后直接申请导航可能返回 `relocalization_required` |
| 人工指定位姿重定位 | 在车端执行 `bash scripts/relocalize_at.sh X Y 朝向°`，或在网页控制台用「定位」工具在已选导航地图上拖出位姿（见 [Web 导航控制台](../demo/README.md#web-导航控制台)）。先发布 `/navigation/operator_pose`（`geometry_msgs/msg/PoseStamped`，frame `map`，时间戳为当前时刻），等 `/robot/state.operator_pose` 等于该时间戳（纳秒），再调用 `/robot/relocalize`。位姿由 runtime 保存 10 秒，只用一次。跳过全局搜索，仍须新鲜配准连续确认在 1.0 m、20° 内（全局搜索候选仍为 0.35 m、6°）。成功后同样未授权 | 位置说错会报 `registration_not_confirmed`，不会接受。话题上有发布者但 runtime 没有收到有效位姿时返回 `operator_pose_not_received`，不会改用全局搜索。脚本报 no operator pose support 时，说明车端未部署此版本 |
| 从上次位置自动定位 | 已配置地图时，导航模块每次加载都从未定位开始（`localization_required=true`）。这时申请 NAVIGATION（LB+Y 或网页「导航授权」）不授权：`/robot/state.last_pose=true` 时返回 `relocalizing_from_last_pose`，后台按上次确认的位置重定位，成功后为 `relocalization_ok`，核对车位后再申请一次才授权 | 没有可用位置时返回 `relocalization_required` 并播报「还没有定位，请先在网页上指定位置」。位置存于 `~/.local/state/roscar/last_pose.json`，换地图或地图文件变化后不用；未定位时轮速累计移动超过 0.3 m，或配准报 `registration_not_confirmed` 后删除。关机或断电期间搬动过车无法察觉，相似走廊可能误配，授权前须核对 |
| `/navigation/cancel_goal` | 取消目标并清导航器自身故障，保留模式。需要撤权时另调 /robot/stop | 不清 guard 的 FAULT 或 ESTOP |

MID360 的 `/navigation/resume_mapping` 使用 `nav2_msgs/srv/LoadMap`，`map_url` 填车端地图目录下的相对名称（无扩展名）。新建图后在原图覆盖处静止操作。服务使用最近 8 帧 LIO 点云匹配旧 PCD，成功返回 result=0 和合并栅格。无效地图或匹配失败返回 2，数据未就绪或本轮已经合并返回 255。控制台从 `/mapping/merged_map` 读取合并预览（`nav_msgs/msg/OccupancyGrid`），`/map` 仍为本轮 SLAM 局部成果。合并后 `/navigation/save_map` 另存合并栅格和点云。不发布速度、授权、导航目标或 TF。

重定位复用已加载的导航模块：模块在运行、不是建图、所载地图与当前所选一致时，只更新位置并重新核对点云，不重启。`registration_not_confirmed`、`navigation_not_ready`、`localization_inputs_missing`、`global_search_timeout`、`vehicle_or_authority_changed`、`weak_global_match` 会自动重启模块再试一次，两次合计不超过 170 秒。定位期间只有车真的移动或授权状态改变才以 `stationary_disarmed_required` 取消。

定位跑飞后自动恢复（`DEMO_AUTO_RELOCALIZE`，Demo 默认 true）：`/navigation/lio_state.fault` 为 `lio_pose_jump` 或 `lio_nonplanar_pose` 时，Point-LIO 不会自行恢复。runtime 等轮速静止 2 秒后停车撤权，直接重启导航模块，并按上次确认的位置重定位。成功后为 `relocalization_ok`，不授权、不续原目标。以下情况不自动恢复：建图、手动驾驶（ROS_CONTROL）、guard 处于 FAULT/ESTOP、没有可用的上次位置、10 分钟内已自动恢复 3 次。手动驾驶结束或 guard 复位后，条件满足即恢复。失败时按普通定位失败上报，不自动重试。`/robot/state.auto_relocalize` 表示功能开启且仍有次数。故障期间人工重定位也会直接重启模块。

已配置地图时，开机后默认在后台预热导航（`DEMO_NAV_PRELOAD=true`）：`mode=IDLE, module=NAVIGATION, guard=lidar, localization_required=true`，不授权、不定位。任何模式请求都可打断预热。显式 IDLE 或切换跟随会卸载，之后不再自动预热。

新建图和重定位成功后均为 `mode=IDLE, phase=IDLE, module=NAVIGATION, source=none, authority_epoch=null`。Trigger 请求为 `{}`，检查 `success/message`。例如在建图期间保存：

```bash
ros2 service call /navigation/save_map std_srvs/srv/Trigger '{}'
```

已有地图的目标导航按以下顺序调用：

1. 切换 NAVIGATION 成功后，核对新鲜的 `/robot/state`（NAVIGATION、ACTIVE、source=navigation）和 `/control/state`（EXTERNAL、ARMED_MANUAL）。两者的 authority_epoch 与 `/navigation/state` 的 armed_epoch 应一致且非空，导航状态应为 `ready=true, fault=false`。
2. 只发一次新目标。指定朝向用 `/navigation/goal_pose`（`geometry_msgs/msg/PoseStamped`），frame_id 为 `map`，平面位置单位米，z=0，四元数为 (0, 0, sin(yaw/2), cos(yaw/2))。该入口由导航器重写时间戳，客户端须避免重放。启用点选时也可发 `/clicked_point`（`geometry_msgs/msg/PointStamped`），朝向按当前位置指向目标计算。点击时间戳须在本次授权订阅建立后、严格递增，与车端时差不超过 2 秒。
3. 发布话题没有服务回执。核对 `/navigation/active_goal`（PoseStamped）及 `/navigation/state`（String JSON）的 active、reason、distance_remaining、last_failure。新有效目标可替换旧目标，拒绝新目标不保证旧目标已取消。跟踪本次目标直至 `reason=goal_reached`，单看 active=false 不能判定到达。`waiting_for_clear_path` 表示等待通路，勿重复发点。`backing_off` 表示规划轮廓贴到障碍，车以 0.08 m/s 退开最多 0.5 m 后重新规划，此时 `escape` 为请求的 [线速度, 角速度]，`allow_motion` 仍为 false。`no_room_to_back_off` 表示没有可退方向或被 guard 拦住，车停着并继续重试（2026-12-23，尚未部署）。
4. 交接或撤权后丢弃旧目标。需整车停车用 `/robot/stop`。不要直接调用 Nav2 action 或发布内部速度请求。

```bash
ros2 topic echo /navigation/state --once
ros2 service call /navigation/cancel_goal std_srvs/srv/Trigger '{}'
```

## 3. ROS 前进、后退与转向

`ROS_CONTROL` 下发布 `/robot/cmd_vel`，类型 `geometry_msgs/msg/TwistStamped`，`header.frame_id=base_link`，时间戳必须是当前 ROS 时间。推荐 20 Hz 持续发送；输入超过 0.2 秒未更新、未来/过期时间戳、不支持轴、NaN 均输出零。退出再进入不复用旧请求。正 linear.x 前进，负值后退，正 angular.z 左转，负值右转。仅支持 linear.x/angular.z，从新鲜 `/control/state.external_limits` 读取 max_linear、max_reverse、max_angular，不硬编码历史上限。按 `|w| <= |v| / R` 限制转弯，camera 的 R 为 0.4 m，lidar 读取 NAV_MIN_TURN_RADIUS_M（默认 0.4 m）。零车速不原地转向。

```bash
# 在 ROS_CONTROL 成功后，示例：低速前进；Ctrl-C 停止发布后会制动
ros2 topic pub -r 20 /robot/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.1}}}"
```

同一时间只运行一个速度发布命令。以下示例分别执行，结束后 Ctrl-C；切换到下一条前先确认已停车：

```bash
# 后退
ros2 topic pub -r 20 /robot/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: -0.1}}}"
# 前进左转（弧线）
ros2 topic pub -r 20 /robot/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.1}, angular: {z: 0.15}}}"
# 前进右转（弧线）
ros2 topic pub -r 20 /robot/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.1}, angular: {z: -0.15}}}"
# 停车并退出控制模式
ros2 service call /robot/stop std_srvs/srv/Trigger '{}'
```

Python/C++ 调用方需要在每帧填写当前时间戳，并在 ROS_CONTROL 成功后才开始发送。消息在授权前生成，即使授权后重发也不会作为新控制请求使用。

本入口的 `/chassis/cmd_vel` 由调度器独占；外部程序使用 `/robot/cmd_vel`。勿同时运行旧 `roscar_api api.launch.py`、motion_adapter、整车入口或自行发布最终 `/cmd_vel`。重复输入发布者触发停车。

### 3.1 手柄遥控（可选，默认关闭）

`gamepad_teleop` 把车上 USB 手柄接到同一个 `ROS_CONTROL` 门面：`joy_node` 读 `/dev/input/js0`，手柄节点调用 `/robot/set_mode` / `/robot/stop`，并以 20 Hz 发布 `/robot/cmd_vel`。它不发布 `/chassis/cmd_vel` 或 `/cmd_vel`，授权仍由调度器向 guard 绑定当前 epoch 完成。`/robot/cmd_vel` 发布者只在手柄接管期间存在，平时不会与其他 ROS 客户端构成重复发布者。

| 操作（Xbox 布局） | 作用 |
|---|---|
| 按住 LB + 按 START（前后杆空挡） | `/robot/set_mode ROS_CONTROL`。保持 LB 按下，接管成功后从空挡推前后杆即可行驶。无需松键或等待，转向杆偏移不阻止接管。接管时或重新按 LB 时已有的前后杆偏量不会直接发车 |
| 按住 LB + 左摇杆上下 | 前进/后退，满杆前进低、中、高档分别为 0.10、0.30、0.50 m/s，倒车分别为 0.10、0.10、0.30 m/s，受当前 guard 限制 |
| 按住 LB + 点按 RB（两摇杆回中） | 已接管且启用高档配置时按低→中→高→低循环，每次接管从低档开始 |
| 导航中按住 LB + 点按 RB（摇杆回中） | 仅启用 `NAV_SPEED_GEARS` 时生效。按中速 0.30 → 高速 0.50 → 低速 0.10 → 中速循环，单位 m/s，变更后播报。手动档位独立 |
| 按住 LB + 右摇杆左右 | 按曲率转向，最小半径 0.4 m、角速度上限 0.50 rad/s，车速为零时不转 |
| 松开 LB | 立即输出零，保持 ROS_CONTROL |
| 按住 LB + X / LB + Y | 交还跟随 / 导航 |
| B | `/robot/stop` 停车，保留已运行的导航模块 |
| BACK | `/robot/estop` 停车并请求当前 guard 锁存急停 |
| 按住 LB + 按一下 A（不计时、不查摇杆） | 按 `/control/state` 复位锁存的急停（`/control/reset_estop`）或故障（`/control/reset_fault`），只回到 DISARMED，不授权；不按住 LB 单按 A 不会复位，同时按 B 或 BACK 时以停车为准。播报「急停已解除」/「故障已复位」 |
| LB + 十字键左，保持 1 秒 | `/robot/relocalize`（Trigger）。在已配置的地图上重新定位。定位成功后仍未授权，确认位姿后按 LB + Y |
| LB + 十字键右，保持 1 秒 | `/robot/new_map`（Trigger）。停车撤权，创建独立建图会话。就绪后按 LB + START 手动接管，重复请求不会清空正在建的图 |
| 按住 LB + 按住十字键上或下一秒（两摇杆回中） | MID360 建图时调用 `/navigation/save_map`，在板端 `~/ROSCAR-maps/` 写入 `map_日期_时间.yaml/pgm/pcd`，不覆盖旧图，不改变模式和运动。播报「地图已保存」「没有在建图，无法保存」或「地图保存失败」；结果同时发布到 `/gamepad/map_save` |

实体手柄松杆归零不等待。前后方向突变时先输出零速，持续反向输入至少 60 ms 才按原加速度起步，单个回弹采样不能靠定时器重复使用。连续回中 100 ms 后可直接向任一方向起步。无需额外按键。上述时间按手柄采样计算，实际停稳还需制动时间。

导航三档仅在已有地图且启用 NAV_SPEED_GEARS 时使用，源码默认关闭，未据此确认车端可用。手柄使用 `/navigation/gear_request`（String JSON，`epoch`、`stamp_ns`）。速度适配器只接受当前授权、300 ms 内的新请求，按档位发布 `/navigation/speed_limit`（nav2_msgs/SpeedLimit，绝对 m/s），同步限制输出。Foxglove 可读 `/navigation/speed_gear`（String JSON，`epoch`、`gear` 1 至 3、`speed_mps`、`stamp_ns`、`changed`）。播报节点只处理当前授权的变档事件，不重复播报心跳。切档不申请运动授权，不发导航目标。

网页手柄通过 SSH 会话运行可选的 ROS 客户端。手动接管只在申请 ROS_CONTROL 时创建 `/robot/cmd_vel`（TwistStamped），申请失败或退出即释放。选点用新的 map 系 `/clicked_point`。开启 nav_gears 的新版手柄节点另订阅 `/gamepad/web_gear`（std_msgs/String，同 gear_request 的 JSON）。仅在 NAVIGATION/ACTIVE、非建图、未接管、未切换、授权 epoch 一致且请求年龄在 0 至 300 ms 时原样转交唯一的 `/navigation/gear_request` 发布者，不刷新时间戳。最终档位以 `/navigation/speed_gear` 回报为准。

十字键操作时回中摇杆，只按住 LB 和一个方向。重新连接后先松开十字键。左右操作只用于 Demo 待机、手动控制或导航场景，先撤销旧授权和目标。准备阶段 `/robot/state.phase` 分别为 `RELOCALIZING`、`MAPPING`，成功后为 `IDLE`，`module=NAVIGATION`，`source=none`，`authority_epoch=null`，`detail` 为 `relocalization_ok` 或 `mapping_ok`，`mapping` 区分建图会话。失败时查看服务消息和 `detail`。B 或 BACK 可中断。普通停车保留导航模块，重新定位会卸载当前会话，请先存图。

**手柄失联保护（12 月 19 日事件驱动版）**　启动器将 joy_node 的 autorepeat_rate 设为 0，关闭缓存输入的定时重发。只要设备持续提供有效新事件，固定油门、连续推杆均无时长限制。手柄节点拒绝空、重复、倒退、未来或超过 350 ms 的时间戳（12-21 由 200 ms 放宽）。行驶时也会在 20 Hz 输出前检查输入年龄，超时发零、释放发布者并请求停车，重新收到输入不会自动恢复行驶。仅在设备提供新事件时，长按组合键才能持续计时。设备无事件时仍会超时。若接收器在无线失联后自行重复上报，软件不能仅凭事件判断链路正常，须在隔离驱动动力后复验。

**转向断流修订（本地验证，未部署）**　joy::Joy 和 JoyRateLimiter 在 gamepad_input 内使用进程内通信。/joy_raw 改为未做 5% 死区处理的设备事件，/joy 仍应用原 5% 死区和 50 Hz 常规限频，按键和十字键变化立即转发。下游手柄 0.12 死区不变。两个包须配套编译更新，禁止只改驱动参数。发生 joy_lost 时查 gamepad.log 的 source、cause、gap_ms、age_ms 及 joy_raw resumed 的源时间差，区分输入空窗、调度延迟和格式错误。保持不变且设备完全无事件时仍会停车。部署前隔离驱动动力，复核无线断开、接收器重复上报、重连和原始轴抖动。

启动前已有的按键不会触发动作。接管期间，`/joy` 超过 0.5 秒没有更新，或接收到格式不符的输入时，手柄节点发零并调用 `/robot/stop`。语音、API 或冲突导致调度器离开 `ROS_CONTROL` 时，手柄节点释放发布者，需重新按 LB+START。Demo 启动时设 `follow_button=2`、`navigation_button=3`、`map_action_axis=6`、`save_map_axis=7`。单独启动手柄节点时这些功能默认关闭。

**手柄断流自动继续（2026-12-23 用户要求，已部署，未实车验证）**　手动接管中手柄数据晚到或中断时立即输出零，保持 ROS_CONTROL。1 秒内恢复且仍按住 LB 时直接继续；超过 1 秒需油门先回空挡；超过 5 秒停车撤权，须重新接管。手柄读取进程因 USB 断开而崩溃时仍需重启服务。

**导航下手柄接管不受雷达拦截（2026-12-21 用户要求）**　雷达 guard（lidar、mapping）默认开启 `manual_override`，由 `NAV_MANUAL_OVERRIDE` 控制，取值 true/false，默认 true，runtime 与 guard 读取同一值。手柄接管（ROS_CONTROL）时，runtime 把转发到 `/chassis/cmd_vel` 的指令 `frame_id` 设为 `base_link_manual`；guard 遇到这类指令时，不检查 `/scan` 的发布者、时效和刹车包络。导航发来的指令仍为 `base_link`，照常全部检查。授权 epoch、急停锁存、任务保持、请求时效、速度上限、发布者唯一性、LB 死人键、手柄时效和底盘串口看门狗不变。相机 guard 不接受该 frame。开启后，导航模式下可用手柄把车开到障碍物上，避障全靠操作者自己注意。

导航模块保留且车辆因 `scan_timeout` 或 `scan_timestamp` 停在 IDLE 时，等扫描恢复后重新按 LB+START。手柄通过 `/control/recover_scan_fault` 复位这两种扫描故障，随后按新授权流程接管。持续按住 START 不会自动重试。急停和其他故障仍按上表复位。

**切换播报（2026-12-04）。** 阶段播报器同时读 `/robot/state`，经唯一 TTS 队列播报：加载导航或跟随模块时「正在加载导航/跟随，请稍候」，就绪时「导航已就绪」「手柄已接管」，导航或手柄模式停车时「已停车」，启动失败时「导航启动失败／跟随启动失败／手柄接管失败」加简短原因（停车包络内有障碍、需解除急停或复位故障、主人认领失败、模块未启动）。跟随的开始/暂停、急停及其复位仍由 guard 状态播报，camera guard 启动时不再误报「跟随已暂停」。播报只观察状态，不调用模式或运动接口。

**现场试运行通过（2026-12-02）。** 车上使用 Xbox 360 兼容手柄（413d:2104，xpad 8 轴/11 键，设备为 `/dev/input/js0`），板上已有 `ros-humble-joy`。本次从 `/home/wheeltec/gamepad-trial/` 手动运行。现场确认 LB+START 接管、按住 LB 行驶、松开归零、B 停车退出。前进指令 0.15 m/s 时，里程计为 0.14～0.15 m/s，后退指令 −0.10 m/s 时约为 −0.10 m/s。右摇杆横向为 `/joy` 轴 3，满舵指令达到 0.4 m 软件半径限制。里程计角速度在直行时也有波动，前进转向方向及倒车时的转向符号仍需现场目测，机械转弯半径待 T1.6 标定。换手柄时，先用 `ros2 topic echo /joy` 核对按键和轴索引。

**板端已正式接入（2026-12-02）。** 临时手柄节点已停止，`gamepad_teleop` 已装入 `/home/wheeltec/ROSCAR-current/install`，私有 `~/.config/roscar/robot.env` 已启用 `DEMO_GAMEPAD=true`。重启 `roscar-robot` 后确认只有一组 `joy_node` 和 `gamepad_teleop`，`/joy` 收到真实手柄输入，guard 为 IDLE/DISARMED，最终速度为零。转向实车复核沿用上段的现场待办。

导航入口（`ROBOT_MODE=navigation`）在 `NAV_GAMEPAD=true`（默认随 `DEMO_GAMEPAD`）时使用同一手柄，由 `nav_runtime` 提供 `/robot/*`：模式只有 `IDLE`、`ROS_CONTROL`、`NAVIGATION`，LB+Y 进入 `NAVIGATION`，详见 [MID360 导航接入](../MID360导航接入.md)。

其他 demo 部署默认关闭手柄。完成安装并停止任何临时手柄节点后，可在私有 `robot.env` 显式设置 `DEMO_GAMEPAD=true`（可选 `GAMEPAD_DEVICE_ID`）并重启服务。重启会短暂中断语音、底盘和调度器。手柄由 `run_demo_runtime.sh` 作为可选模块启动，日志在 `artifacts/demo-runtime/gamepad.log`，手柄进程退出不会重启底盘或语音。

2026-12-17 板端已启用 `DEMO_GAMEPAD_HIGH_GEAR=true` 并核对实体手柄三档参数。此开关提高 camera guard 手动上限及串口上限，调度器按当前 guard 限速。切到 lidar guard 后以 `/control/state` 的 `external_limits` 为准。FOLLOW 和相对运动各自仍限 0.20 m/s。档位变化记录到 `gamepad.log`，[三档实测记录](../demo/导航标定记录.md)列出制动与换向验证范围。

在核心已运行、工作区已安装该包且没有其他手柄实例时，也可单独启动：

```bash
ros2 launch gamepad_teleop gamepad.launch.py device_id:=0
```

### 3.2 底盘串口写帧诊断

板端入口可设置 `CHASSIS_SERIAL_TX_TRACE=true` 并重启服务，开启只读话题 `/chassis/serial_tx`。默认关闭。消息为 `geometry_msgs/msg/TwistStamped`，订阅使用 best-effort。时间戳在串口驱动返回整帧写成功后生成，速度为帧内经过限幅和量化的实际值，含看门狗发出的零速帧。该时间戳表示本机写入完成，下位机接收、执行和车轮起转仍需另外观测。

排查遥控延迟时同步采集 `/joy`、`/cmd_vel`、`/chassis/serial_tx` 和 `/odom`。视频尽量同框拍到左摇杆和一个驱动轮，用摇杆开始拨动的画面对齐 ROS 的输入变化。静止起步和未停稳换向分开记录。

## 4. 按距离与角度执行动作

需要按距离/角度闭环时，先切 `RELATIVE`，再调用原 `/demo/move_distance`、`/demo/turn_angle` 或 `/demo/move_relative`；它们复用原里程计闭环和每任务授权，任务结束 guard 回 IDLE；相对控制器保持就绪，直到显式切换/停车时卸载。详细控制规则见 [相对运动 ROS 接口](../demo/相对运动ROS接口.md)。`RELATIVE` 与流式速度控制互斥；Ackermann 转向是弧线，存在位移。

```bash
ros2 service call /robot/set_mode demo_interfaces/srv/SetRuntimeMode '{mode: RELATIVE}'
# 前进 0.3 米；distance_m 为负数时后退，speed_mps=0 使用配置默认值
ros2 service call /demo/move_distance demo_interfaces/srv/MoveDistance \
  '{distance_m: 0.3, speed_mps: 0.1}'
# 前进弧线左转 30 度；负角度为右转
ros2 service call /demo/turn_angle demo_interfaces/srv/TurnAngle \
  '{angle_deg: 30.0, yaw_rate_rps: 0.15, reverse: false}'
# 取消当前相对动作
ros2 service call /demo/motion_cancel std_srvs/srv/Trigger '{}'
# 卸载相对控制器
ros2 service call /robot/stop std_srvs/srv/Trigger '{}'
```

MoveDistance 返回 `success/status/message/travelled_m`；TurnAngle 另返回 `turned_deg`。状态为 SUCCEEDED、REJECTED、ABORTED、CANCELED、TIMEOUT。接口是阻塞调用，需要反馈或 action 取消时使用 `/demo/move_relative`（`demo_interfaces/action/MoveRelative`）：

```bash
ros2 action send_goal /demo/move_relative demo_interfaces/action/MoveRelative \
  '{kind: MOVE, distance_m: 0.3, angle_deg: 0.0, speed: 0.1, timeout_s: 10.0}' --feedback
```

当前配置单次距离上限 2 m、角度上限 180°、速度上限 0.2 m/s；`speed=0` 使用默认速度。车辆不能原地旋转，转角任务会产生位移。里程计与机械半径仍未完成卷尺/地面标记标定，返回 SUCCEEDED 只表示达到当前里程计容差。

## 5. 面诊原图、PCB、安全帽与舌苔

以下公共服务常驻，调用会自动停车、切入对应模式、启动原始 RGB 和拍照执行器，完成后卸载并回 IDLE。不需要先调用 set_mode。也可先 set_mode 预热该模式，然后调用服务。只允许一个拍照/推理任务；新的模式请求取消旧任务，等待旧 cgroup 与停车租约释放后再启动。

| 服务 | 类型 | 能力 |
|---|---|---|
| `/face/capture` | `demo_interfaces/srv/CaptureFace` | 面诊采集并直接返回原始 JPEG；success/captured 仅表示采集成功，明确 model_not_integrated |
| `/capture/face` | `capture_task_interfaces/srv/RunCapture` | 面诊采集上传，detail 始终标记 `model_not_integrated`；成功只表示上传成功 |
| `/inspect/face` | `capture_task_interfaces/srv/RunInspection` | 立即返回 unavailable / model_not_integrated，不伪造面诊结论 |
| `/inspect/pcb` | `capture_task_interfaces/srv/RunInspection` | 原 PCB 网关推理 |
| `/inspect/helmet` | 同上 | 原安全帽网关推理 |
| `/inspect/tongue` | 同上 | 原舌苔网关推理 |

```bash
ros2 service call /face/capture demo_interfaces/srv/CaptureFace \
  "{task_id: '', announce: '', prepare_sec: -1.0, timeout_sec: 60.0}"
ros2 service call /inspect/pcb capture_task_interfaces/srv/RunInspection \
  "{task_id: '', announce: '', prepare_sec: -1.0, timeout_sec: 60.0}"
```

安全帽和舌苔使用相同请求字段，分别调用 `/inspect/helmet`、`/inspect/tongue`：

```bash
ros2 service call /inspect/helmet capture_task_interfaces/srv/RunInspection \
  "{task_id: 'helmet-001', announce: '', prepare_sec: -1.0, timeout_sec: 60.0}"
ros2 service call /inspect/tongue capture_task_interfaces/srv/RunInspection \
  "{task_id: 'tongue-001', announce: '', prepare_sec: -1.0, timeout_sec: 60.0}"
# 取消时 task_id 必须与该门面正在执行的任务一致；也可使用 /robot/stop 全局停车取消
ros2 service call /inspect/cancel capture_task_interfaces/srv/CancelCapture "{task_id: 'tongue-001'}"
```

| 请求字段 | 含义 |
|---|---|
| `task_id` | 空字符串自动生成；自填 ID 使用 1–64 位字母、数字、下划线或连字符 |
| `announce` | 空字符串使用默认提示；非空时使用符合原播报校验规则的提示文本 |
| `prepare_sec` | `-1.0` 使用配置默认等待；`0.0` 不额外等待；非负值最大 30 秒 |
| `timeout_sec` | `0.0` 使用默认任务时限；正值最大 600 秒；不包含模式启动和退出等待 |

返回值区分：

- `/face/capture`：`success/status/detail/task_id/capture_id/image`；成功为 `captured`，`image` 是带采集时间戳、`format=jpeg` 的 `sensor_msgs/CompressedImage` 原图，不是标注图。`model_not_integrated` 是能力说明，成功采集也会保留此标记。
- `/inspect/*`：`success/status/detail/task_id/capture_id/result_json/annotated_image`；`analyzed` 表示完成分析，`result_json` 是 JSON 字符串，`annotated_image` 为返回的 JPEG 标注图。`retake` 表示需要重拍，success=false，不代表已经完成有效分类。
- `/capture/face`：旧上传响应为 `success/status/detail/task_id/capture_id/upload_json`，上传成功为 `uploaded`。它不返回原图、不做面诊分类。
- 取消返回 `success/detail`；detail 可为 cancel_requested、not_active、not_owner。失败/超时/取消后不能将残留结果当作成功分析。

CLI 会展开图像字节数组，程序接入建议直接读取响应中的字节，按需保存。例如在调用方接收 `/face/capture` 的成功响应 `response` 后：

```python
from pathlib import Path
if response.success and response.status == 'captured':
    Path('face.jpg').write_bytes(bytes(response.image.data))
```

这只在调用方主动保存；车端执行器默认不保存 JPEG。此示例只展示响应处理，不会自行发起 ROS 调用。

面诊推荐使用 `/face/capture`，不依赖上传端、不调用推理、不在车端保存 JPEG。`FACE` 预热此采集模式；`FACE_UPLOAD` 是可选旧上传模式。旧 `/capture/face` 仍保留上传契约，但现有 5011 接收端实测返回 `upload_http_404`（未确认接收 ROS 自建任务 ID），该上传能力未验收，不影响直接 ROS 采集。

空 task_id 自动生成；prepare_sec=-1 沿用原配置，0 为无额外准备等待。等待唯一 TTS 播报完成后才采集新鲜原始 RGB；robot 安全配置使用 TaskHold 和新鲜静止里程计，租约释放不会续跟。结果保留原 status/result_json/annotated_image 契约。超时、取消、相机/网关/播报/停车失败明确返回失败。`/capture/cancel`、`/inspect/cancel` 复用 CancelCapture，只取消本门面拥有且 task_id 匹配的任务；`/robot/stop` 为全模式停止。面诊采集原图通过返回的 image 交给调用者；可选上传不在项目保存；其他模式也默认不保存图像。直接使用 `/capture_task/run` 是内部接口，启动的执行器只接受当前模式的 task_type。

网关地址和 token_file 从板端私有配置读取；部署默认沿用现有网关和上传接收端。缺模型或远端不可达会返回实际错误，不降级模拟。语音唤醒、ASR 与 `/voice/say`（SayText）、`/voice/speak`（SpeakText）始终复用原唯一队列，语音 STOP 同时取消待启动模式。此入口未把方向口令改成自动运动授权；ROS 运动由上述显式调用启动。

## 6. 常开语音与文字播报

普通文字播报调用 `/voice/say`，类型 `roscar_interfaces/srv/SayText`，不经过运动意图解析：

```bash
ros2 service call /voice/say roscar_interfaces/srv/SayText "{text: '你好，我现在处于待机模式。'}"
```

请求只有 `text`；响应为 `success/status/utterance_id/message`。`success=true, status=completed` 表示合成及 ALSA 播放完成。文字播报不打开跟随，也不授予运动权限。不要另启一套 TTS。

需要 action 反馈/按 goal 取消时使用同一队列的 `/voice/speak`：

```bash
ros2 action send_goal /voice/speak execution_mode_interfaces/action/SpeakText \
  "{utterance_id: 'external-speech-001', text: '准备开始检测。'}" --feedback
```

此 action 返回 `status/detail`，反馈字段为 `phase`；completed 同样表示播放完成。跟随、主人阶段和跌倒提示使用现有唯一队列。当前 demo 语音急停配置沿用现场设置：口头急停转普通 STOP，外部锁存急停使用 `/robot/estop`。

收音恢复（2026-10-20）：麦克风启动占用、录音进程退出或连续 2 秒无音频时，采集器关闭旧进程并按 1、2、4、5 秒上限重试；不启动多个录音所有者、不发布伪造音频。重连时序号留出缺口，旧半句作废；不改变现有运动权限或清除急停/故障锁存。通用 KWS 的失效锁存也不会被本修复解除。

判断收音是否恢复应检查真实数据，不能只看 service active 或 topic 存在：

```bash
ros2 topic hz /voice/audio
```

正常为约 25 帧/秒（16 kHz、单声道、每帧 1280 字节）；采集/播报的完成与 ASR 内容准确率分别验证。本轮实车短暂占用解除后约 2.1 秒恢复，单独结束录音子进程后也自动恢复，核心无需重启；播报期间音频持续采集。

## 7. 状态、停止与故障处理

| 话题 | 类型 | 用途 |
|---|---|---|
| `/robot/state` | `std_msgs/msg/String`，JSON | 模式生命周期；不等于底盘授权状态 |
| `/control/state` | 同上 | 最终 command_mode、authority_state、ready、reason、fall_paused、TaskHold |
| `/control/follow_state` | 同上 | 当前跟随原因、目标、距离、偏角、速度请求；常驻控制器可能在待机时也发布 |
| `/perception/owner_state` | `person_interfaces/msg/OwnerState` | 未认领、跟踪、丢失、找回、释放；仅感知模式运行时有数据 |
| `/perception/fall_alarm` | `person_interfaces/msg/FallAlarm` | valid、stage、track_id、detail；NONE=0、SUSPECTED=1、CONFIRMED=2 |
| `/perception/target_state` | `person_interfaces/msg/TargetState` | 选中目标及位置有效性；不是电机命令 |

```bash
ros2 topic echo /perception/owner_state
ros2 topic echo /perception/fall_alarm
# 普通停车：撤权，保留导航模块
ros2 service call /robot/stop std_srvs/srv/Trigger '{}'
# 显式急停：锁存，普通模式切换不会清除
ros2 service call /robot/estop std_srvs/srv/Trigger '{}'
```

有意复位前应先检查 `/control/state` 的故障原因。`/control/reset_estop`、`/control/reset_fault` 均为 Trigger，复位成功仍不代表已授权；排除原因后再显式调用所需模式。不要用反复启动模式代替故障处理。具体锁存与授权规则沿用 [既有接口手册](ROS接口使用文档.md)。

| detail / 现象 | 处理 |
|---|---|
| `booting` | 等 `/robot/state.phase=IDLE` 后重试 |
| `owner_claim_failed:*` | 人在画面中央站好后重新调用 FOLLOW；检查画面和主人状态 |
| `motion_not_ready:*` / `authorize_failed:*` | 查 `/control/state`，解决目标、请求时效、配置确认或锁存问题 |
| `old_resources_not_released:*` | 旧进程/发现信息/租约尚未清理，保持停车，检查 module 和 camera 日志 |
| `previous_operation_still_stopping` | 上一任务仍在清理；等 IDLE 后再调用，不并发重试 |
| `capture_start_timeout` | 检查相机、TTS 和执行器日志，以及唯一发布者是否成立 |
| `model_not_integrated` | 面诊模型未接入；使用 `/face/capture` 获取原图 |
| `upload_http_404` | 旧上传端尚未确认接受 ROS 自建任务；直接采集不受影响 |
| `retake` | 根据 result_json 的重拍提示，重新发起检测 |

## 8. 自启动、日志与资源管理

`/robot/state` 为 JSON：mode、phase、detail、generation、module、guard、source、mapping、authority_epoch、operator_pose、localization_required、localization_error、last_pose、recording=false。`localization_required=true` 时拒绝 NAVIGATION，`localization_error` 是最近一次重定位或新建图的失败原因：配准类如 `registration_not_confirmed`、`ambiguous_global_match`，被中断时为 `cancelled_by_*`，如 `cancelled_by_stop_request`、`cancelled_by_estop`。开始、耗时和失败原因同时写入 `artifacts/demo-runtime/manager.log`。phase 包含 BOOTING/IDLE/STARTING/RELOCALIZING/MAPPING/ACTIVE/STOPPING/ERROR。最终运动状态仍读 `/control/state`，跟随细节读 `/control/follow_state`，主人和跌倒沿用原 `/perception/*` 契约。

开机 `roscar-robot.service` 只启动常驻核心，完成 STOP 后进入 IDLE/DISARMED；不启动相机、推理、跟随或录像。核心同时启动 Foxglove bridge（2026-12-04 用户要求，`DEMO_FOXGLOVE` 默认 true，端口 8765，日志 `artifacts/demo-runtime/foxglove.log`）：它是可选进程，只转发话题和 Foxglove 点选的目标点，不发运动指令，退出不会停掉核心。Mac 连接 `ws://<小车 Wi-Fi 地址>:8765`，导航用 `foxglove/mid360-navigation-layout.json`；Wi-Fi 下建议关闭两路原始点云。重型模式归属唯一 `roscar-demo-module.service`，整个 cgroup 绑定核心服务；模式切换等待旧进程全部退出、相机发布者消失、TaskHold 释放。核心退出连带停止模块，进程故障不重启授权。保留显式 ESTOP 和所有非目标故障锁存；普通停止不清锁存。

FOLLOW/PERCEPTION 才加载 Pose/ReID/VitTrack；采集模式只开 RGB，关闭深度流、配准和本机检测模型；RELATIVE 不开相机，ROS_CONTROL 不新开相机，但接管时可保留既有感知或导航模块。不调用 empty_cache 伪装卸载，直接终止模型进程释放 CUDA 内存。语音持续占用的内存是常驻基线。原 `roscar-capture-inference.service` 和旧全栈/适配服务必须停用，避免额外执行器和相机所有者。

部署、实测数据及验证边界见 WORKLOG 的 2026-10-19 按需模式记录。模式集成验证不替代新一轮实车移动、检测准确率或绝对测距验收。

新增 `CaptureTask.Result.original_image` 仅供 collect 模式使用，与 annotated_image 区分；同步重编译 capture_task_interfaces 和所有客户端。旧 overlay 不得与新接口混用。通用 upload/infer 默认与原服务类型保持不变。

采集/推理门面超时预算从执行器接收任务时开始，另有模式停车与资源启动等待；程序调用方的外层等待必须覆盖任务时限及模式启动、清理时间；默认 60 秒任务可将外层等待先设为 300 秒，再按实际耗时调整。外部取消优先调用 `/robot/stop` 或带 task_id 的 cancel；不要将客户端超时误认为服务端已取消。

```bash
# 服务状态与日志；无需为日常模式切换重启核心
systemctl --user status roscar-robot.service --no-pager
systemctl --user status roscar-demo-module.service --no-pager
tail -n 50 /home/wheeltec/ROSCAR-current/artifacts/demo-runtime/manager.log
ls /home/wheeltec/ROSCAR-current/artifacts/demo-runtime/module-*.log
```

没有激活模式时，`roscar-demo-module.service` 可能显示 inactive 或不存在，这是 transient unit 正常清理后的状态。核心服务 enabled，用户 Linger 保持原配置；服务故障不会自动重启。维护时如确需重启核心，恢复后仍先回待机，必须重新调用模式。接口服务可能需要数秒完成 ROS 发现。

## 9. 本轮验证记录（2026-10-19）

| 检查 | 结果与边界 |
|---|---|
| Jetson Humble 构建 | 五个变更包实际构建通过 |
| 模式/取消/授权回归 | 隔离 ROS 域 228，真实 manager/guard + 合成资源通过；不算真人跟随复验 |
| 既有采集/推理接口 | 14 项、6 项隔离 ROS 回归通过；相对动作与 launch 回归通过 |
| 面诊直接采集 | 真实车载相机 JPEG 返回，包含时间戳、captured / model_not_integrated；无模型推理 |
| PCB/安全帽 | 真实采集→网关→分析/标注图→卸载完成；仅空场景接口联通，未验准确率 |
| 舌苔 | 无舌体画面返回 retake，未伪造分类 |
| 语音 | `/voice/say` 完成真实 ALSA 播放并返回 completed |
| 停车与资源释放 | 静止接口测试非零速度=0；完成后相机=0、唯一 /cmd_vel、IDLE/DISARMED |
| 核心故障 | 无运动模式下强制结束核心，子模式退出；再启动只回待机，不自动跟随 |

保留原用户已确认的跟随/跌倒效果；本轮未重新做有位移的跟随或断电重启。旧面诊上传端仍返回 404，使用 `/face/capture` 可独立取得图像。
