# ROSCAR 控制接口速查（给 Agent）

本文件用于调用已有运行栈，不负责部署或启动硬件。完整说明见 [ROS 接口使用文档](ROS接口使用文档.md)。

## 连接与基本规则

- 在 Jetson 上调用：SSH `roscar-ethernet`（`wheeltec@192.168.100.2`）。加载 `/opt/ros/humble/setup.bash` 和 `/home/wheeltec/ROSCAR-current/install/setup.bash`；`ROS_DOMAIN_ID` 必须与运行栈一致，板端当前配置为 182。
- 不另起一套 guard、相机或录音节点。可用 `ros2 run roscar_api interfaces --json --wait 1` 查看实际接口。
- 外部速度只发 `/chassis/cmd_vel`，禁止直接发布 `/cmd_vel`。
- 所有服务必须检查 `success` 和错误说明；调用成功不等于车已移动，需读状态和 `/odom`。
- 不自行修改运动开关、确认项、限速或清除故障。运动及急停/故障复位需要用户授权；不能用循环复位绕过保护。

## 控制服务

| 服务 | 类型 | 请求与作用 |
|---|---|---|
| `/control/set_mode` | `roscar_interfaces/srv/SetControlMode` | `{mode: IDLE/EXTERNAL/FOLLOW}`；返回 `authority_epoch`，切换会停车并撤销旧授权 |
| `/control/authorize` | `roscar_interfaces/srv/AuthorizeMotion` | `{mode: EXTERNAL/FOLLOW, authority_epoch: 当前代次}`；条件通过后授权 |
| `/control/stop` 或 `/control/disarm` | `std_srvs/srv/Trigger` | `{}`；停车、回 IDLE，不清急停/故障 |
| `/control/estop` | `std_srvs/srv/Trigger` | `{}`；锁存急停，跨重启保留 |
| `/control/reset_estop` | `std_srvs/srv/Trigger` | `{}`；健康条件满足才复位，只回未授权状态 |
| `/control/reset_fault` | `std_srvs/srv/Trigger` | `{}`；故障条件恢复才复位，只回未授权状态 |

不要使用旧 `/control/arm`；使用绑定代次的 `/control/authorize`。

## 外部速度调用顺序

1. 订阅 `/control/state`，确认无 ESTOP/FAULT、无停车租约、运动许可和健康检查满足。
2. 调用 `set_mode(EXTERNAL)`，保存成功响应的 `authority_epoch`。
3. 启动唯一速度发布者，以 20 Hz 连续发送带新时间戳的零请求。
4. 调用 `authorize(EXTERNAL, authority_epoch)`；成功且状态为 `ARMED_MANUAL` 后，才发送非零请求。
5. 结束时发送零请求，并调用 `/control/stop`。切换、停车、故障或重启后不能复用旧授权。

速度消息为 `geometry_msgs/msg/TwistStamped`：

```python
msg = TwistStamped()
msg.header.stamp = node.get_clock().now().to_msg()  # 每条更新
msg.header.frame_id = 'base_link'
msg.twist.linear.x = v   # m/s，正向前，负向后
msg.twist.angular.z = w  # rad/s，正向左转
publisher.publish(msg)  # publisher: /chassis/cmd_vel，建议 20 Hz
```

其余速度分量为零；不允许 NaN/Infinity。默认请求有效期 0.2 秒，超时或重复发布者会停车。限速以实际 guard 参数为准，可用 `ros2 param get /motion_guard max_linear_mps`、`max_reverse_mps`、`max_angular_rps` 查询；不要硬编码历史限速。底盘为阿克曼，不应请求原地转向。

FOLLOW 使用内置跟随器，外部 Agent 不发布跟随速度。先认领主人，再选择 FOLLOW；通常需要当前 epoch 授权。显式配置的自动跟随入口可能自动授权，仍须检查 `ARMED_FOLLOW`，不能仅看 mode。

## 主人、播报、停车任务

| 接口 | 类型 | 用法 |
|---|---|---|
| `/perception/claim_owner` | `person_interfaces/srv/ClaimOwner` | `{target_id: ""}` 选中央人物，或 `{target_id: "epoch:track_id"}` 精确认领；已有主人或丢失预留期间拒绝换人 |
| `/perception/release_target` | `std_srvs/srv/Trigger` | `{}` 主动释放；先停车再释放/换人 |
| `/voice/say` | `roscar_interfaces/srv/SayText` | `{text: "任务完成"}`；仅播报，不解析运动；`success=true/status=completed` 表示播放完成 |
| `/control/task_hold` | `execution_mode_interfaces/srv/TaskHold` | 静止任务的停车租约，见下方 |

TaskHold：`ACQUIRE` 填 `owner/session_id/lease_sec`（0.5–10 秒），成功保存返回的 `token`；到期前用 `RENEW` 填 `token/lease_sec`；结束用 `RELEASE` 填 `token`。释放/到期仍保持 IDLE，不会恢复跟随。任务还须检查新鲜 `/odom` 确实静止。

```bash
ros2 service call /control/stop std_srvs/srv/Trigger '{}'
ros2 service call /perception/claim_owner person_interfaces/srv/ClaimOwner '{target_id: ""}'
ros2 service call /voice/say roscar_interfaces/srv/SayText '{text: "任务完成"}'
```

## 必须监测的状态

- `/control/state`：`std_msgs/msg/String` 的 JSON。关注 `command_mode`、`authority_state`、`authority_epoch`、`ready`、`reason`、`motion_enabled`、`emergency_healthy`、`task_hold`。`ready=true` 不等于已授权。
- `/odom`：`nav_msgs/msg/Odometry`，看实际速度；状态/回传陈旧时不能继续假定可运动。
- `/perception/owner_state`：`person_interfaces/msg/OwnerState`，主人认领/丢失/重新开放状态，以实时消息为准，不硬编码等待时长。
- `/perception/target_state`：`person_interfaces/msg/TargetState`，看 `position_valid` 与新鲜度。
- `/perception/fall_alarm`：`person_interfaces/msg/FallAlarm`，`valid=true` 且新鲜时，stage 0=无、1=疑似、2=确认；现有观察器已自动播报，不要重复播报同一事件。

失败处理：先停车，记录服务 `message/detail` 与状态 `reason`，报告具体原因；不要通过重启、重复认领或清锁存来强行恢复运动。
