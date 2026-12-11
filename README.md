# ROSCAR · 室内人体跟随与跌倒检测

**当前主线：C 路线**。Gemini Pro RGB-D 加 YOLO26s-pose，实现人体骨架、姿态与跌倒检测，并沿用 B 的跟踪、测距和选人契约。项目默认入口仍为 B（YOLO26s 检测 + ByteTrack）。A 骨架和红色目标路线已退役，资料在 [归档](docs/archive/README.md)。

各模块的验证程度不同。容器编译、CI 单测、合成测试和离线录像回放都不等于 Jetson 实机或实车验收；具体证据见 [WORKLOG](WORKLOG.md)。

Demo 按需模式与 MID360 导航已于 2026-12-03 通过 PR #34 合并到 main（`8adb2e7`）。按需入口在同一进程内切换视觉跟随与导航，手柄可随时接管再交还，快捷键与验收范围见 [双切换设计与验证](docs/demo/导航跟随双切换设计.md)，调用方式见 [按需 ROS 接口](docs/interfaces/Demo按需模式ROS接口.md)。2026-12-04 起小车开机服务改用新代码（`ROSCAR-current` → `ROSCAR-switch-20261203`），开机后各进程正常；手柄接管、跟随 ↔ 导航切换和导航运动尚未在车上实测。

## 当前状态（2026-12-04）

| 模块 | 状态 |
|---|---|
| Demo 按需入口 | 开机 IDLE/DISARMED，语音、底盘和唯一 guard 常驻；跟随、导航、ROS 控制、面诊采集、PCB/安全帽/舌苔互斥按需加载。10-19 版本的跟随与跌倒效果经用户现场确认；12-03 双切换版本有 Humble 合成回归和板端隔离验证，12-04 起作为开机服务运行，实车切换和运动未验收，Gemini 未接通时跟随不可用 |
| 手柄 | Xbox 兼容手柄经 `gamepad_teleop` 进入 ROS_CONTROL，按住 LB 才出速度，已在车上实测前进/后退和转向；导航/跟随之间的 LB+X / LB+Y 交还尚未实车验证 |
| C 跌倒检测 | 已在 Mac 上用车载机位重拍并人工标注 20 次跌倒和 19 个反例动作，离线复评并调整规则；10-19 用户在 Demo 现场确认跌倒效果，但未做系统化的真人跌倒验收。见 [整体逻辑](docs/跌倒检测整体逻辑.md)、[评估记录](docs/跌倒检测评估记录.md) |
| C 定位、三维姿态、ReID | 软件已实现，安装外参、重力和地面确认开关默认关闭；ReID 默认关闭 |
| B 人体检测/跟踪 | Jetson 上 YOLO26s/ByteTrack 有真人在线检测；RGB-D 配准、外参和绝对测距精度待验收 |
| 语音 | 共享录音 + 常开 KWS + Qwen3-ASR / Silero VAD + 固定规则 + Matcha 中文女声（Vocos）；8 秒续聊、显式授权；舌苔流程和文字播报接口保留，讯飞仅识别回退 |
| 底盘、运动保护 | 底盘串口在 Jetson 收发里程计；`motion_guard` 是唯一 `/cmd_vel` 出口，默认运动关闭、不自动授权，急停锁存跨 guard 替换保留 |
| 导航 | 默认雷达 MID360（Point-LIO 里程计 + small_gicp 定位 + Nav2 Smac Hybrid-A*，N10P 保留为 `lidar:=n10p`）。真实雷达静止链路、板上建图/定位和 Nav2 激活通过；导航入口默认使用估计外参与安全配置（非实测），估计停车包络约 0.64 m，现场曾因此拒绝授权，待复核。实车导航、避障与停车距离未验收 |
| 拍照推理 | 车端 `/inspect/*` 与 5060 网关（PCB、安全帽、舌诊）有真实拍照调用记录；面诊只采集原图，模型未接入；内容准确率未验收 |
| 云台 | 设计与串口协议草案、桥接软件（仅仿真），无硬件 |

其余行（C、B、语音）沿用 10-12 通用入口的基线记录，逐次证据见 [WORKLOG](WORKLOG.md)。

## 快速入口

**Demo 按需开机入口（Jetson，当前开机服务）**

```bash
bash scripts/run_demo_onboard.sh
```

由 `roscar-robot.service` 启动，开机 IDLE/DISARMED、不录制，并开 Foxglove bridge（端口 8765，`DEMO_FOXGLOVE=false` 可关）。用 `/follow/start` 开始跟随，`/robot/set_mode` 切到 NAVIGATION 等模式；手柄 LB+START 接管，LB+X / LB+Y 交还跟随 / 导航，B 停车，显式 IDLE 卸载全部模块。`ROBOT_MODE=navigation` 改为独立导航整机（`NAV_MOTION_ENABLED` 默认 false），三种整机入口互斥。详见 [Demo 文档入口](docs/demo/README.md) 与 [MID360 导航接入](docs/MID360导航接入.md)。

**C 路线（Jetson）**

```bash
GEMINI_SERIAL=AY2755200PW \
GEMINI_CALIBRATION="$PWD/ros2_ws/src/perception_bringup/config/gemini_AY2755200PW.json" \
bash scripts/start_c.sh
```

`start_c.sh` 等价于 `PERCEPTION_ROUTE=c bash scripts/start_project.sh`。默认要求 Jetson 上导出的 Pose FP16 engine，缺失时报错，不会退回 detect。语音、雷达和底盘开关与 B 相同；运动默认关闭，跌倒状态不接语音或运动。Foxglove 导入 `foxglove/c-layout.json`。参数、模型准备和验收边界见 [方案 C 实现与验收](docs/方案C实现与验收.md)。

**C 离线评估（Mac）**

```bash
.venv/bin/python scripts/record_gemini_mac.py <段名>
```

上面是录制命令。标注用 `scripts/label_recording.py`，回放与评估用 `scripts/replay_falls.py` 和 `scripts/evaluate_falls.py`，本机骨架预览用 `scripts/preview_pose_mac.py`。录制与交付要求见 [重拍视频要求](docs/重拍视频要求20261010.md)。

**B 路线 / 整机（Jetson）**

```bash
bash scripts/start_project.sh
```

这条命令启动相机、B、Foxglove 和语音。默认不接底盘、不启动跟随、运动关闭；`WITH_FOLLOWER=true` 启动唯一保护层，允许在运动关闭下运行舌苔停车保持。查看选项用 `--help`。

> `scripts/start_robot.sh` 会打开底盘串口、语音和跟随器，但默认运动关闭、几何确认关闭且不自动授权。开启运动能力仍需显式模式授权；相机/制动参数须现场核验。它默认仍走 B；新 Gemini 摄像头请用 C 入口。此轮未更改小车正在运行的服务。

**对外 ROS 2 接口**（[接口目录](docs/interfaces/README.md)）：`ros2 launch roscar_api api.launch.py` 默认 IDLE、运动关闭、不启动硬件。外部速度只发 `/chassis/cmd_vel`，由唯一的 motion_guard 输出 `/cmd_vel`。不要与已包含 motion_guard 的入口叠加启动。详见 [ROS 接口使用文档](docs/interfaces/ROS接口使用文档.md)。

主人认领使用 `ros2 run roscar_api target claim [--id epoch:track_id]`；丢失满 10 秒释放旧主人并允许重新认领，不延长运动保护宽限。启用语音/TTS 后，主人和跟随阶段自动简短播报，舌苔逐阶段播报并等待播放完成。`ros2 run roscar_api interfaces --json` 可枚举全部运行中接口；API 可选接入语音、舌苔和云台，参数及调用示例集中在上述手册。

ASR 可通过 `/voice/set_asr_enabled`（`std_srvs/srv/SetBool`）独立启停：关闭退出识别进程并释放 ASR/VAD 模型内存，播报与共享录音保持原配置；重新开启加载模型后再唤醒。启动初值可用 `VOICE_ASR_ENABLED=false`，运行状态见 `/voice/asr_status`。2026-10-14 已部署并通过板端启停、内存释放和播报共存验证，详见 [ROS 接口手册 9.1](docs/interfaces/ROS接口使用文档.md#91-语音与阶段播报)。

## 构建与测试

Jetson 或 Ubuntu（Humble）：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src -r -y
# 从仓库根目录构建，匹配 start_project/start_c 的 install 路径
bash scripts/build_ros.sh
source install/setup.bash
```

Mac：

```bash
PYTHON=.venv/bin/python scripts/ci_unit_tests.sh
```

这与 GitHub Actions `unit-tests` 同口径：纯 Python 单测，不含 ROS、硬件、权重和录像。`python3 scripts/check_project.py` 做结构检查，`bash scripts/test_container.sh` 在 Linux ARM64 Humble 容器里编译并运行 ROS 测试。三者都不能代替 Jetson 验证。

已构建的 Humble 环境运行 `bash scripts/test_flow_regressions.sh`，验证主人 10 秒生命周期、播报、运动/识别/定位/晚到语音五项回归及公共接口、舌苔整合。Demo 按需切换、手柄和 guard 替换的回归用 `bash scripts/test_demo_container.sh`，导航用 `bash scripts/test_navigation_container.sh`。全部使用隔离 ROS 域和合成输入，不启动真实硬件。

同步到 Jetson 默认只预览差异，核对后追加 `--apply`；不传厂商包、权重、录像和构建产物，也不做远端删除。开机服务使用 `/home/wheeltec/ROSCAR-current`（现指向 `ROSCAR-switch-20261203`，旧版 `ROSCAR-demo-20261016` 保留用于回退），不要直接覆盖。验证时同步到新的隔离目录；Wi-Fi 地址由 DHCP 分配，连接前先核对：

```bash
python3 scripts/sync_to_jetson.py --host wheeltec@192.168.2.172 --dest /home/wheeltec/ROSCAR-<隔离目录名>
```

## 目录

```text
ros2_ws/src/
  person_interfaces/     TargetState、PersonState 等公共消息
  yolo_person_tracker/   B 检测跟踪与 C 骨架/跌倒、地面与统一定位、ReID
  perception_bringup/    路线选择（yolo_pose / yolo / astra / red / demo）与 pose.yaml
  roscar_interfaces/     SetControlMode 服务
  roscar_api/            对外统一入口与示例
  motion_guard/          速度保护，唯一 /cmd_vel 出口
  navigation_bringup/    MID360/N10P 导航：Point-LIO 桥接、small_gicp 定位、Nav2、lidar guard
  demo_interfaces/       Demo 按需模式、相对运动等服务定义
  demo_motion/           按需运行时管理、模式切换、速度门面与相对运动
  gamepad_teleop/        手柄接管（/joy → /robot/cmd_vel，经唯一 guard）
  gimbal_interfaces/     云台消息
  gimbal_bridge/         云台串口桥接（仅仿真验证）
  execution_mode_interfaces/ execution_mode_manager/ tongue_mode/
                         舌苔任务、模式调度、停车保持
  capture_task_interfaces/ 独立拍照 action 与 RunCapture / CancelCapture 服务
  capture_task/          云端任务→完成确认播报→新鲜原始RGB→上传，含可选 ROS 服务门面（默认关闭）
  offline_voice/         本地 ASR/TTS 语音入口
  xfyun_speech/          讯飞流式 ASR/TTS（回退）
  deepseek_ros2/         DeepSeek 文本桥（历史源码，不作为运动回退）
  voice_command_router/  语音控制路由
  astra_body_adapter/    A 骨架适配与 person_follower（历史路线）
  bodyreader_msg/        厂商骨架消息（历史路线）
  red_object_tracker/    红色目标跟踪（历史路线）
  chassis_vendor/ radar_vendor/ mid360_vendor/ wheeltec_mic*/ tts_make_ros2/
                         迁入的厂商包，COLCON_IGNORE，独立脚本构建
scripts/   启动、构建、同步、录制/标注/评估
tests/     本机测试
foxglove/  布局与连接说明
models/    权重来源与哈希；仅 models/inference/ 的三个推理模型经 Git LFS 入库
services/  5060 推理网关（独立于 ROS）
data/      录像与外部数据集（不入库）
docs/      方案、接口、计划；docs/archive/ 为历史文档
```

厂商原包 `JP6.2_wheeltec_ros2_src_20260903/` 和 `淘宝信息/` 只在本地保留，不进 Git，也不参与构建。

## 文档索引

接口文档统一放在 [docs/interfaces/](docs/interfaces/README.md)，对方 Agent 先读 [Agent 控制接口速查](docs/interfaces/Agent控制接口速查.md)。

**接口**
- [ROS 接口使用手册](docs/interfaces/ROS接口使用文档.md)（拍照上传、播报、停车租约、epoch 授权、主人认领、跌倒字段与 CLI/Python 订阅） · [TargetState / OwnerState](docs/interfaces/interfaces.md) · [跟随状态接口](docs/interfaces/跟随状态接口.md)
- [Demo 按需模式 ROS 接口](docs/interfaces/Demo按需模式ROS接口.md)（语音常开，跟随、导航、ROS 控制与检测按需启动，手柄接管）
- [文字播报 ROS 接口](docs/interfaces/文字播报ROS接口.md) · [执行模式接口与合并约定](docs/interfaces/执行模式模块接口与合并约定.md)
- [云端拍照任务接口协议](docs/interfaces/云端拍照任务接口协议.md) · [云端拍照任务 ROS 接口方案](docs/interfaces/云端拍照任务ROS接口方案.md)
- [底盘物理串口协议](docs/interfaces/物理串口协议说明.md) · [云台跟随设计与串口协议](docs/interfaces/云台跟随设计与串口协议.md)（草案）

**Demo 按需模式与导航**（入口 [docs/demo/](docs/demo/README.md)）
- [导航/跟随双切换设计](docs/demo/导航跟随双切换设计.md) · [MID360 导航接入](docs/MID360导航接入.md) · [导航与自动绕障](docs/导航与自动绕障.md) · [N10P 雷达接入](docs/N10P雷达接入.md)
- [内存性能优化与进度](docs/demo/内存性能优化与进度.md) · [Codex 任务清单](docs/demo/Codex任务清单.md) · [相对运动 ROS 接口](docs/demo/相对运动ROS接口.md) · [车端部署与补录](docs/demo/车端部署与补录.md)
- 跟随：[阿克曼跟随与测距核对](docs/demo/20261019阿克曼跟随与测距核对.md) · [跟随请求超时修复](docs/demo/20261019跟随请求超时修复.md) · [主人连续跟随与丢失找回](docs/demo/主人连续跟随与丢失找回.md) · [主人找回优化](docs/demo/20261019主人找回优化.md) · [ReID 确认链修复](docs/demo/20261019ReID低帧率修复.md) · [跟随实录分析](docs/demo/20261019跟随实录分析.md)
- 跌倒：[跌倒暂停与静止延续验收](docs/demo/跌倒暂停与静止延续验收.md) · [1.3 m 出画评估](docs/demo/1.3米近距离出画离线评估.md) · [A2a/A4 离线优化](docs/demo/A2a与A4离线优化.md) · [T2.6 离线优化评估](docs/demo/T2.6离线检测优化评估.md)

**C 路线（主线）**
- [10-13 板端联调与开机跟随](docs/2026-10-13板端联调与开机跟随.md)：部署、负载优化、固定机位跌倒与开机服务
- [方案 C 实现与验收](docs/方案C实现与验收.md)：入口、模型、参数、骨架与跌倒首版
- [跌倒检测整体逻辑](docs/跌倒检测整体逻辑.md) · [跌倒检测评估记录](docs/跌倒检测评估记录.md)
- [统一定位与三维姿态](docs/方案C统一定位与三维姿态.md) · [单目地面定位独立验收](docs/方案C单目地面定位独立验收.md) · [身份 ReID](docs/方案C身份ReID接入与验收.md) · [单目标跟踪联动](docs/方案C单目标跟踪联动.md)
- [多源融合设计](docs/方案C多源人体感知融合设计.md) · [文献与开源项目评估](docs/方案C文献与开源项目评估.md)
- 数据：[重拍视频要求](docs/重拍视频要求20261010.md) · [Gemini 彩色偏蓝排查](docs/Gemini彩色偏蓝排查20261010.md) · [现场实测要求](docs/现场实测要求20261008.md) · [C 上车跟随交接](docs/C上车跟随交接20261012.md)

**拍照推理与云端任务**
- [5060 推理服务启停](docs/5060推理服务启停.md)：`roscar-infer` 启停/状态/日志、开机自启、隧道端口占用处理
- [云端推理部署与迁移](docs/云端推理部署与迁移.md)：新电脑部署三个模型、SSH 迁移、小车推理/上传端口与 token 更新
- [拍照推理接口返回值](docs/拍照推理接口返回值.md)：车端三类真实 JSON、图片与状态解释 · [仓库内推理模型](models/inference/README.md)：Git LFS 资产、来源、大小和 SHA256
- [拍照推理闭环实现与验收](docs/拍照推理闭环实现与验收.md) · [执行指南](docs/拍照推理闭环执行指南.md) · [推理网关使用说明](services/inference_gateway/README.md)
- [云端拍照任务实现与验收](docs/云端拍照任务实现与验收.md) · [执行方案](docs/云端拍照任务执行方案.md) · [修复说明](docs/云端拍照任务修复说明.md) · [10-15 WSL 模拟云端联调](docs/2026-10-15WSL模拟云端拍照联调.md)

**语音与舌苔**
- [10-14 Matcha 语音部署与验证](docs/2026-10-14Matcha语音部署与验证.md)：新女声、ASR 开关、车端验证及运动关闭状态
- [语音控制说明书](docs/语音控制使用说明书.md) · [语音入口与回退](docs/语音入口与回退.md) · [固定语音规则与离线验收](docs/固定语音规则与离线验收.md) · [端侧 ASR 候选实测](docs/端侧ASR候选实测.md)
- [语音舌苔整合与验收](docs/语音舌苔流程整合与验收.md) · [舌苔检测模式开发与部署](docs/舌苔检测模式开发与部署说明.md) · [舌苔来源分支验证记录](docs/舌苔检测模式验证记录.md) · [原语音舌苔实机记录](docs/2026-10-12语音舌苔实机试运行.md)
- [远端 C 与语音合并说明](docs/远端C与语音合并说明20261012.md) · [语音优化无车验收](docs/语音优化无车实施与验收.md) · [Orin Nano 优化方案](docs/Orin Nano 小车语音控制系统优化.md)

**公共与其他**
- [完整方案](人体跟随感知方案.md) · [架构](docs/architecture.md) · [分阶段计划](docs/roadmap.md) · [开发工作流](docs/development.md)
- [方案 B 实现与验收](docs/方案B实现与验收.md) · [motion_guard](ros2_ws/src/motion_guard/README.md)
- [构建与部署](deploy/README.md) · [Foxglove](foxglove/README.md) · [原厂代码索引](docs/vendor_inventory.md) · [工作记录](WORKLOG.md) · [归档](docs/archive/README.md)

## 许可

代码托管在 GitHub `Shimmersss/ROS-CAR`。项目新增文件暂未授予开源许可证，ROS 包许可证暂写为 Proprietary；第三方代码和模型保留各自原许可。正式发布前由项目所有者确定许可证。
