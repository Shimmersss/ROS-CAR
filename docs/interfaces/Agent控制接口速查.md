# ROSCAR 整车外部调用速查

2026-12-15 按 `scripts/run_demo_onboard.sh` 的按需整车入口核对。适用于已有运行栈。完整命令见[整车 ROS 接口](Demo按需模式ROS接口.md)，消息字段见[通用接口手册](ROS接口使用文档.md)。

## 先确认连接和控制权

SSH 到 Jetson（最近记录为 `wheeltec@192.168.2.172`，DHCP 地址以现场为准），按[连接步骤](Demo按需模式ROS接口.md#1-连接与调用环境)加载 Humble、当前 install 和同一 DDS 配置。先只读检查：

```bash
ros2 service type /robot/set_mode
ros2 topic echo /robot/state --once
ros2 topic echo /control/state --once
ros2 topic info /robot/cmd_vel --verbose
```

应看到 `demo_interfaces/srv/SetRuntimeMode`。如果缺失，核对运行入口、域号和接口版本。不要另起 guard、相机、录音或拍照服务，也不要改用底层授权接口。手柄与外部程序共用一个速度入口，已有操作者时不得抢占。运动及急停、故障复位须经用户授权。

## 按任务选择入口

| 任务 | 调用 | 判断结果 |
|---|---|---|
| 普通停车 | `/robot/stop`（Trigger） | 撤权并取消任务，保留已加载的导航。检查新鲜 `/odom` 确认静止 |
| 停车并卸载 | `/robot/set_mode` 传 `IDLE` | 卸载重型模块，切回 camera guard。先保存未存地图 |
| 锁存急停 | `/robot/estop`（Trigger） | 核对 `/control/state.authority_state=ESTOP`。普通停车不清锁存 |
| 只看感知 | `PERCEPTION` | 不授权。订阅 `/perception/person_states`、`/perception/fall_alarm` |
| 跟随 | `FOLLOW` 或 `/follow/start`（Trigger，中央认领） | `source=follow`、`ARMED_FOLLOW`，查看 `/perception/owner_state`、`/control/follow_state` |
| 连续手动控制 | `ROS_CONTROL` 后独占 `/robot/cmd_vel` | `source=manual`、`ARMED_MANUAL`。可保留感知或导航 |
| 定距或转角 | `RELATIVE` 后调 `/demo/move_distance`、`/demo/turn_angle` 或 action `/demo/move_relative` | 每次动作单独授权，检查最终结果。取消用 `/demo/motion_cancel` |
| 地图目标导航 | `NAVIGATION` 后发 `/navigation/goal_pose` 或已启用的 `/clicked_point` | `source=navigation`、`ARMED_MANUAL`，再核对 `/navigation/state`。取消目标用 `/navigation/cancel_goal` |
| 重定位、建图、存图 | `/robot/relocalize`、`/robot/new_map`、`/navigation/save_map`（Trigger） | 前两项成功后仍未授权。保存返回文件信息，不切图 |
| 面诊原图、上传 | `/face/capture`、`/capture/face` | 分别返回原始 JPEG、上传回执。面诊模型未接入 |
| 检测 | `/inspect/pcb`、`/inspect/helmet`、`/inspect/tongue` | 自动停车切换，检查 status、result_json 和标注图。按 task_id 调 `/inspect/cancel` |
| 播报、识别开关 | `/voice/say`（SayText）、`/voice/set_asr_enabled`（SetBool） | 播报完成看 `success=true,status=completed`。识别状态读 `/voice/asr_status` |

表中的大写模式传给 `/robot/set_mode`。请求字段为 `mode` 和 `target_id`，仅 FOLLOW 可指定数字形式的 `epoch:track_id`，留空选中央人物。检查响应 `success/mode/detail`。Trigger 类型为 `std_srvs/srv/Trigger`，请求为 `{}`，检查 `success/message`。示例按需单独执行：

```bash
ros2 service call /robot/stop std_srvs/srv/Trigger '{}'
ros2 service call /robot/set_mode demo_interfaces/srv/SetRuntimeMode '{mode: PERCEPTION}'
ros2 service call /voice/say roscar_interfaces/srv/SayText '{text: "任务完成"}'
```

## 连续控制的检查顺序

1. 调用 `/robot/set_mode` 选择 `ROS_CONTROL`。调度器负责停车、发零和绑定新授权。外部不调用 `/control/set_mode` 或 `/control/authorize`，不发布 `/chassis/cmd_vel` 或 `/cmd_vel`。
2. 持续解析 `/robot/state` 和 `/control/state`（均为 `std_msgs/msg/String` JSON）。确认前者为 `ROS_CONTROL/ACTIVE/manual`，后者为 `EXTERNAL/ARMED_MANUAL`，两者 `authority_epoch` 非空且相同。单看 ready 或 ARMED_MANUAL 无法区分手动和导航。
3. 以 20 Hz 发 `geometry_msgs/msg/TwistStamped`，每条更新 ROS 时间，frame 为 `base_link`。只填 `linear.x`（m/s）和 `angular.z`（rad/s），其余置零。有效期 0.2 秒，限速读 `/control/state` 的 `external_limits`。阿克曼转向需要位移。
4. 正常结束先发零，再调 `/robot/stop` 并释放发布者。状态陈旧、模式或授权变更时停止发送旧请求，检查 detail、reason 和里程计，禁止自动重放或循环复位。
