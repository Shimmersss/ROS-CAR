# TargetState 公共接口 v0.1

完整对外接口、字段、QoS、失败语义与 Python 示例见 [ROS接口使用文档](ROS接口使用文档.md)。新增 `roscar_interfaces/srv/SetControlMode`、`/chassis/cmd_vel` 和 `/perception/detections`；本页 TargetState 结构不变。`/control/state` 新增 `command_mode`，切换来源总是停车并解除授权。

> 历史路线：A 骨架（`route:=astra`）与红色目标（`route:=red`）已退役，资料见 [归档](../archive/README.md)。C（`route:=yolo_pose`）沿用本页 TargetState，`source=yolo`；人体状态、地面与统一定位的附加话题见 [方案 C 实现与验收](../方案C实现与验收.md) 与 [统一定位与三维姿态](../方案C统一定位与三维姿态.md)。


话题：/perception/target_state；消息：person_interfaces/msg/TargetState。
A/B/demo 使用同一接口。输出描述观测状态，不是控制命令。

| 字段 | 约定 |
|---|---|
| header.stamp | 本次状态发布时间，不冒充采集时间 |
| header.frame_id | position 所属坐标系；没有有效坐标时可为空 |
| observation_stamp | 最近用于本次有效观测的源采集时间；未知为零 |
| source | astra / yolo / red_object / demo |
| is_simulated | 只有显式 demo 为 true；下游必须区分 |
| status | 0 NOT_READY、1 SEARCHING、2 TRACKING、3 LOST、4 STALE |
| detail | 可读状态原因，不用字符串代替状态机判断 |
| target_id | 当前选定轨迹 ID；不代表持久身份 |
| position_valid | 只有新鲜且通过验证的观测为 true；未来预测值不得设为 true |
| position | 米，optical 坐标：X 右、Y 下、Z 前；无效为 NaN |
| horizontal_distance_m | sqrt(X² + Z²)，不是光轴 Z；无效为 NaN |
| bearing_rad | atan2(X, Z)，向相机右侧为正；无效为 NaN |
| measurement_age_s | 发布时间减源观测时间，秒；无法计算时为 NaN |
| confidence | 0–1；不同算法不保证可直接比较，未知为 NaN |

## 状态规则

- NOT_READY：算法未初始化/未接入，不应显示为检测不到人。
- SEARCHING：数据与算法可用，尚未选定目标。
- TRACKING：持有目标轨迹；只有通过时效与质量检查的真实观测或明确模拟观测才 position_valid=true。
- LOST：输入正常，但选定目标未匹配；保留 ID 可用于解释，不保留伪装成新观测的旧位置。
- STALE：相机/上游消息过期，位置无效。由后续真实适配器负责超时检测。
- 整个节点退出时，它无法继续发布 STALE；Foxglove 或后续消费者还必须监测话题断流。

当前 A route 已接入真实 `/bodylist` 适配器并实现 SEARCHING/TRACKING/LOST/STALE；B route 已实现真实 RGB-D 节点，未配置模型/配准时 NOT_READY，有效输入时支持 SEARCHING/TRACKING/LOST/STALE（本地验证，待实机验收）。demo 周期性展示模拟 TRACKING/LOST。

Astra 原 Bodyposture 没有 header，不得直接把回调接收时间称为传感器采集时间。真实适配时补源时间，或明确暴露时间未知。不同 optical/SDK 轴约定必须先确认后转换。

B 提供 `/perception/lock_target` 与 `/perception/release_target`（std_srvs/Trigger），锁定最新画面水平中央轨迹；精确选择当前候选可使用 `/perception/claim_owner`。ID 为 epoch:track_id，流重置保留主人预留，需先显式释放再重新认领，或等待丢失超时。详见下方主人生命周期契约与 [B 实现](../方案B实现与验收.md)。

## 红色方案 A 接口（2026-09-16）

`route:=red` 或 `route_a.launch.py` 发布相同 TargetState，source 为 `red_object`，target_id 为 `red:<递增编号>`；三个连续关联帧锁定，丢失一秒后重新搜索。SEARCHING/LOST/STALE/NOT_READY 及无效深度均无有效位置。

- `/perception/detections_image`：sensor_msgs/Image，bgr8 标注图。
- `/perception/red_mask_image`：sensor_msgs/Image，mono8 红色掩码。
- `/perception/target_marker`：visualization_msgs/Marker，红色目标位置；无效时 DELETE。
- 底盘可选输出 `/odom`（Odometry）、`/imu/data_raw`（Imu）、`/PowerVoltage`（Float32）；`/cmd_vel` 仅可选控制链存在时发布。

跟随器的 `expected_source` 默认 astra，新 A 显式设为 red_object；timestamped 来源必须同时通过观测时间、发布年龄和 measurement_age_s 检查，禁止把陈旧观测重发当作新观测。

## 原始视频与检测框视频（2026-09-16）

Foxglove 导入 `foxglove/red-layout.json`（仓库根目录下）后，上方并排显示原始彩色视频 `/perception/color_image` 与画框视频 `/perception/detections_image`，下方保留掩码、状态和底盘信息。原始帧保持相机输入的像素、编码和 header；画框帧为 bgr8 并保留相同 header，黄色框标识红色候选，绿色框仅标识同帧被 RGB-D 跟踪接受且深度有效的目标。

视频仅依赖配置的 `color_topic`，无需深度或配准确认即可显示与检测；缺少深度时 TargetState 仍为 NOT_READY，不会因此允许运动。必须有真实相机发布彩色话题才能看到实时画面。本轮完成本机代码和布局，未修改小车或在线 Foxglove 配置。

## RuntimeMetrics 性能接口

`/perception/performance`（source=red_object）和 `/control/performance`（source=follower），类型 person_interfaces/RuntimeMetrics，默认 1 Hz。包含真实窗口秒数、输入/输出计数及 FPS、processing/rgbd/observation_age/control_latency 四组平均与 P95 毫秒值。无样本为 NaN，空窗口计数和 FPS 为零。控制模块未启动则不存在控制性能话题。完整测量边界见方案 A 红色物体跟随文档的“性能统计”。

## N10P 雷达接口

`/scan` 为 sensor_msgs/LaserScan，`/radar/points` 为 sensor_msgs/PointCloud2，均在 laser 坐标系；`/radar/status` 为 std_msgs/String JSON，包含 status、frame_id、hz、valid_points、nearest_m、observation_age_s、detail。状态为 WAITING/OK/NO_RETURNS/INVALID/STALE。最近回波只用于数据检查，不表示机器人净空或允许运动；尚未融合到目标状态、导航或 `/cmd_vel`。安装 TF 仅在明确标定并启用时发布。

## 受保护跟随控制

跟随节点输出 `/control/cmd_vel_request`：geometry_msgs/TwistStamped，header 为计算/发布时间、frame_id=base_link，仅 linear.x 和 angular.z。`motion_guard` 是正式链路唯一 `/cmd_vel`（Twist）发布者；请求、目标、扫描均必须唯一发布者，旧请求和无效目标无法授权运动。

`/control/state` 为 JSON String（mode、ready、reason、last_fault、motion_enabled）。mode 为 PERCEPTION_ONLY/STANDBY/ARMED/FAULT；`/control/arm`、`/control/stop`、`/control/disarm` 均为 std_srvs/Trigger。故障恢复、重新看到目标和节点重启均不自动恢复运动。详情见 motion_guard 包 README。

语音控制使用 `roscar_interfaces/msg/VoiceCommand` `/voice/command` 和
`VoiceCommandResult` `/voice/command_result`。路由器只在 `EXTERNAL` 模式发布
`/chassis/cmd_vel` 请求，并通过上述模式/授权服务进入保护链路；手动语音速度支持
[-0.15, 0.15] m/s，跟随与导航生产者仍可保持不倒车约束。常用中文命令优先本地解析，
复杂表达才交给 DeepSeek 工具调用。

## 导航接口

`/navigation/follow_goal` 为 map 下 PoseStamped；`/navigation/state` 为 String JSON（stamp_ns、active、fault、ready、allow_motion、reason、distance_remaining）；`/navigation/cmd_vel_raw` 为 Nav2 Twist，仅经 velocity_adapter 转为现有 TwistStamped 请求。`/navigation/start_follow`、`/navigation/stop_follow` 均为 Trigger，不直接绕过 /control/arm。地图与代价地图是 OccupancyGrid，/plan 和 /local_plan 是 Path；/initialpose 为 AMCL PoseWithCovarianceStamped。所有导航速度仍须经过 motion_guard。


## B 的可选车体坐标输出

独立 TF 节点派生 `/perception/target_state_base`（相同消息类型）和 `/perception/target_marker_base`。原 `/perception/target_state` 始终保持光学坐标契约，不会因标定状态改变。

base 话题的 `header.frame_id=base_link`（可配置），position 为 X 前、Y 左、Z 上，距离 `hypot(X,Y)`、偏角 `atan2(Y,X)`（左正）；header.stamp 为发布时刻，observation_stamp 沿用来源观测时间，TF 在观测时刻查询。位置只有源数据、标定确认和 TF 都有效时才有效；无效位置/距离/偏角为 NaN，Marker DELETE。消息结构不变，仅补充字段注释。

未标定时默认不发布安装 TF，占位单位矩阵仅存于 camera_mount.yaml；原光学话题、检测图、锁定服务与 Marker 继续可用。**旧 person_follower 使用光学坐标语义，不能直接接 base 话题。** TF 节点仅接受真实 yolo 来源，不将 demo 当实际校准观测。整个 TF 节点退出时，新话题消费者仍需自行检测断流。
## C 路线新增接口

显式 `route:=yolo_pose` 使用 Pose 模型；继承原 `TargetState`（source 仍为 yolo）、检测框及锁定服务。新增 `/perception/person_states`（person_interfaces/PersonStateArray），采集时间和逐人轨迹、COCO17 2D/3D 关键点及有效位、姿态/跌倒阶段/原因；无效坐标 NaN。姿态枚举 0未知/1站立/2坐蹲/3躺卧/4跌倒，跌倒阶段 0无/1疑似/2确认。失效时 valid=false，人体列表为空。可选 `height_continue_s>0`（需 `height_fall_enabled`）时另发 `/perception/person_states_continued`（同类型）：倒地后被检测器丢失、仍在原位测身体顶的人，框为最后检出框、置信度 0、关键点无效，只携带跌倒阶段与原因；不进入 `person_states`，重新检出并交接后回到 `person_states`。`/perception/fall_alarm`（person_interfaces/FallAlarm）每帧汇总上述两个话题：同一 header，`stage` 为本帧最高跌倒阶段（0 无/1 疑似/2 确认），并给出对应 `track_id`、框、是否来自延续（`continued`）、疑似/确认人数和 `geometry_confirmed`（仅表示三维/高度几何的 `pose3d_gravity_confirmed` 与 `pose3d_ground_confirmed` 均已确认；它不是 stage 的总上限，二维路径在 `pose_upright_confirmed=true` 时即使本字段为 false 也可达到 2，下游不应据此丢弃确认）；同阶段优先取有检测的人。失效时 valid=false。延续中的人交接回真实检测时 stage 不回落，下游按 stage 上升沿提醒即可，不必自行合并两个话题。首版只发布状态，未接语音或运动。

C 另提供独立单目地面定位（需确认安装外参和地面，默认未确认）：`/perception/person_ground_states`（PersonGroundArray，base 坐标接地点、`std_m`、`method`、真实测量龄，偏角左正）和锁定目标的 `/perception/target_state_ground`（TargetState，`source=yolo_ground`，不与 `yolo` 的相机光学目标混用）。

新增 `/perception/skeleton_markers`（visualization_msgs/MarkerArray）与 `/perception/performance`（RuntimeMetrics）。C 仅检测和显示，不消费跌倒消息到语音或控制。详细输入契约及参数见 [方案 C 实现与验收](../方案C实现与验收.md)。

### C 可选身份观察接口

`/perception/person_identities`（PersonIdentityArray）携带原RGB观测header及PersonIdentity列表。`track_id`是ByteTrack epoch:ID，`person_id`是会话内外观身份；只有verified=true才有当前确认映射。LOST身份没有当前轨迹或位置。余弦距离不是概率；无效心跳为空列表/零观测时间。默认独立于TargetState和锁定服务；显式reid_lock_enabled可让C在连续确认后恢复到当前轨迹，TargetState.target_id仍为epoch:track_id，不自动转移身高先验。启用、状态和限制见 [ReID接入](../方案C身份ReID接入与验收.md)。


### C 统一接地点与三维状态

新增 `/perception/person_positions`（PersonGroundArray）、`/perception/target_state_unified`（TargetState，source=yolo_unified）和 `/perception/position_markers`。位置为base系双踝中点的地面投影，区别于原光学框中心；method为depth_ankles/depth_body_projection/mono_ankles/body_contact/fused_contact；detail列参与来源和短时躯体映射年龄。原深度先换算为共同脚下参考点后作保守融合，冲突/确认中/过期无效，不沿用旧位置。可选ReID锁定门控同步生效，不连接控制。

PersonState新增body_depth_valid/body_depth_m/body_depth_source，传递当前躯体深度观测，无效NaN，不填补关节；消息包及消费者需重建。posture/fall_stage保持原枚举，detail标注basis=3d/2d/invalid3d。完整标定、参数、兼容性和验收边界见 [统一定位与三维姿态](../方案C统一定位与三维姿态.md)。

## 主人生命周期与认领（2026-10-13）

`/perception/owner_state`（`person_interfaces/msg/OwnerState`）发布 `header/state/target_id/person_id/sequence/event/lost_for_s/reclaim_after_s/can_claim`，state 为 UNCLAIMED/TRACKING/LOST。sequence 在本进程每次状态变化时增加，不能跨进程当持久身份；事件为 ready/claimed/lost/returned/expired/released。认领接口 `/perception/claim_owner`（`person_interfaces/srv/ClaimOwner`）接受空 target_id 选中央人物，或精确的当前 epoch:track_id，返回 success/message；旧 lock_target/release_target 保持可用。

主人失去跟踪后按单调时钟等待 `owner_lost_timeout_s=10.0`，在期限内恢复则保留主人；期限到达先清旧绑定、旧联动选择代次及 ReID 找回状态，重新开放认领。`claim_owner` 与兼容 `lock_target` 只在 `can_claim=true`（UNCLAIMED）接受认领；TRACKING/LOST 时包括同 ID 重复认领在内均拒绝，不改变旧绑定、选择代次或丢失计时。主动换人须先 release 再认领。显式开启的单人自动认领策略此时重新等待三帧确认；主动 release 则继续抑制自动认领。断流同样计时，10 秒恰好到达时释放优先。该计时不扩大 motion_guard 的目标运动宽限，也不直接授权。

地面与统一定位的选中目标输出始终遵守主 target_state 的 TRACKING/来源/非模拟/新鲜度门禁，不再仅在 ReID 锁定时检查；主选择 LOST 或 SOT 冲突暂停时，不得从仍有效的全员几何数组重新生成一个有效主人目标。二维主目标没有光学深度仍可使用独立且有效的地面几何。完整调用见 [ROS 接口使用文档](ROS接口使用文档.md)。
