<a id="readme-top"></a>

<div align="center">

<img src="docs/media/logo.svg" width="84" alt="ROSCAR">

# ROSCAR

**室内人体跟随小车**

跟随人 · 检测跌倒 · 建图导航 · 语音交互 · 拍照检测

[![unit-tests](https://github.com/Shimmersss/ROS-CAR/actions/workflows/unit-tests.yml/badge.svg?branch=main)](https://github.com/Shimmersss/ROS-CAR/actions/workflows/unit-tests.yml)
[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Jetson Orin Nano](https://img.shields.io/badge/Jetson-Orin%20Nano%20Super-76B900?logo=nvidia&logoColor=white)](docs/项目交接文档.md)
[![License: PolyForm Noncommercial](https://img.shields.io/badge/License-PolyForm%20Noncommercial-d9534f)](LICENSE)

[整车文档](docs/demo/README.md) · [ROS 接口](docs/interfaces/Demo按需模式ROS接口.md) · [项目交接](docs/项目交接文档.md) · [工作记录](WORKLOG.md) · [反馈问题](https://github.com/Shimmersss/ROS-CAR/issues)

</div>

> [!IMPORTANT]
> 本项目禁止商业使用，见[许可](#许可)。

<details>
<summary>目录</summary>

1. [实车画面](#实车画面)
2. [功能](#功能)
3. [系统结构](#系统结构)
4. [当前状态](#当前状态)
5. [快速入口](#快速入口)
6. [导航技术路线](#导航技术路线)
7. [构建与测试](#构建与测试)
8. [代码结构](#代码结构)
9. [文档索引](#文档索引)
10. [许可](#许可)
11. [致谢](#致谢)

</details>

## 实车画面

2026-12-24 实车，已有地图上的目标点导航，全程自主行驶，前进上限 0.50 m/s。点动图可打开清晰视频。

| 途中有人放下泡沫板 | 回程再次经过 |
|---|---|
| [![小车停下、后退一点，再绕过刚放下的泡沫板](docs/media/nav-obstacle-placed.gif)](docs/media/nav-obstacle-placed.mp4) | [![小车从泡沫板旁边通过](docs/media/nav-obstacle-return.gif)](docs/media/nav-obstacle-return.mp4) |
| 车减速停住，后退一点，再从旁边绕过去 | 减速从板和墙之间通过，再拐出走廊 |

| 小车 | 网页导航控制台（12-17 连车截图，待机） |
|---|---|
| ![拐弯中的小车，顶部是 MID360 雷达](docs/media/car.jpg) | ![网页导航控制台显示地图、车速和各模块状态](docs/media/nav-console.png) |

画面只裁剪、调亮和压缩，未加速。这些片段不代表避障已验收：同一次行驶里，车推动过一块平放在地上的泡沫板，雷达看不到这么矮的物体。

## 功能

| 功能 | 说明 |
|---|---|
| **人体跟随** | YOLO26s-pose 检测骨架，RGB-D 测距，ReID 找回走丢的主人 |
| **跌倒检测** | 按骨架和身体高度的变化判断，疑似和确认分别语音提醒 |
| **建图与导航** | MID360 建图，已有地图上选点导航，被挡时停车等待或绕行 |
| **语音** | 本地语音识别和播报，固定规则解析，大模型不参与运动控制 |
| **手柄与网页** | 手柄可随时请求接管，网页控制台和 Foxglove 可看地图、选目标点 |
| **拍照检测** | PCB 缺陷、安全帽识别；面诊目前只采集原图 |
| **运动保护** | `motion_guard` 是唯一速度出口，开机不授权，急停锁存 |

**硬件**：Jetson Orin Nano Super 8GB、Gemini Pro 深度相机、Livox MID360 雷达、WHEELTEC 阿克曼底盘。<br>
**软件**：Ubuntu 22.04、JetPack 6.2、ROS 2 Humble。

## 系统结构

```mermaid
flowchart LR
  CAM[Gemini RGB-D] --> VIS[人体检测 / 跌倒 / ReID]
  LIDAR[MID360] --> NAV[定位与 Nav2 导航]
  MIC[麦克风] --> VOICE[语音识别与规则]
  PAD[手柄 / ROS 接口] --> GW
  VIS --> FOLLOW[跟随控制] --> GW[整车网关]
  NAV --> GW
  VOICE --> GW
  GW --> GUARD[motion_guard]
  LIDAR -. 导航时扫描停车 .-> GUARD
  GUARD -- /cmd_vel --> BASE[底盘]
```

跟随、导航、ROS 控制和拍照按需启动，同一时间只运行一种模式。

## 当前状态

截至 2026-12-24。容器编译、CI 单测、合成测试和离线录像回放都不等于实车验收，逐次证据见 [WORKLOG](WORKLOG.md)。

| 模块 | 进度 | 还差什么 |
|---|---|---|
| 整车按需模式 | 🟢 实车使用 | 跟随与导航双向切换待联验 |
| 手柄接管 | 🟢 实车使用 | 断开重连修复未装车 |
| 人体跟随 | 🟢 现场确认可用 | 跟随时无避障；配准和绝对测距精度未验收 |
| 建图与导航 | 🟡 实车可到达目标 | 定位精度、停车距离、高速制动未验收 |
| 跌倒检测 | 🟡 离线评估 + 现场确认 | 未做系统化真人验收 |
| 语音 | 🟡 已上车，播报经听验 | 识别效果未系统验收；整车关闭了语音急停 |
| 拍照检测 | 🟡 有真实调用 | 内容准确率未验收 |
| 云台 | ⚪ 仅仿真 | 无硬件 |

<details>
<summary>各模块详细状态</summary>

| 模块 | 状态 |
|---|---|
| 整车 | 开机 IDLE/DISARMED，语音、底盘、Foxglove 和唯一 guard 常驻。跟随、导航、ROS 控制及拍照任务按需切换。已配置地图时，开机后台预热导航，不授权。当前板端已验证导航启动、无线出图及手柄接管，视觉跟随与导航双向切换仍待联验 |
| 手柄 | LB+START 接管，保持 LB 按下，接管成功后从空挡推前后杆行驶，松 LB 归零，B 停车。12-17 已部署实体手柄三档与回弹过滤，LB+RB 循环切换前进 0.10 / 0.30 / 0.50 m/s。车端加载导航后，手柄同样受导航 guard 上限约束。见[实测记录](docs/demo/导航标定记录.md) |
| 跌倒检测 | 已在 Mac 上用车载机位重拍并人工标注 20 次跌倒和 19 个反例动作，离线复评并调整规则；10-19 用户现场确认跌倒效果，但未做系统化的真人跌倒验收。见 [整体逻辑](docs/跌倒检测整体逻辑.md)、[评估记录](docs/跌倒检测评估记录.md) |
| 定位、三维姿态、ReID | 软件已实现，安装外参、重力和地面确认开关默认关闭；整车用 ReID 找回主人，身份锁定关闭 |
| 人体检测与跟踪 | Jetson 上 YOLO26s/ByteTrack 有真人在线检测；RGB-D 配准、外参和绝对测距精度待验收 |
| 语音 | 共享录音 + Qwen3-ASR / Silero VAD + 固定规则 + Matcha 中文女声（Vocos）；8 秒续聊、显式授权；舌苔流程和文字播报接口保留，讯飞仅识别回退；整车关闭语音急停，不启动独立 KWS |
| 底盘、运动保护 | 底盘串口在 Jetson 收发里程计；`motion_guard` 是唯一 `/cmd_vel` 出口，开机不授权，急停锁存跨 guard 替换保留 |
| MID360 建图与导航 | 已有地图目标点导航可在实车运行：12-24 首次以 0.50 m/s 上限行驶，6 段目标全部到达，误差 0.05–0.09 m，也出现过起步来回挪、窄处一顿一顿和推动平放泡沫板。支持网页与 Foxglove 选点、手柄全局重定位、新建图和保存。障碍等待、数据中断后自动继续、定位跑飞后自动恢复已部署。起步来回挪、窄处顿挫和手柄断开重连的修复只通过仿真或容器测试，未装车。制动模型仍是估计值，定位精度、停车距离和高速制动未验收。建图时近障自动停车关闭，需操作者停车 |
| 拍照推理 | 车端 `/inspect/*` 与 5060 网关（PCB、安全帽、舌诊）有真实拍照调用记录；面诊只采集原图，模型未接入；内容准确率未验收 |
| 云台 | 设计与串口协议草案、桥接软件（仅仿真），无硬件 |

感知和语音两部分沿用 10-12 的基线记录，逐次证据见 [WORKLOG](WORKLOG.md)。

</details>

## 快速入口

> [!WARNING]
> 小车会真实移动。首次运行先读[整车文档](docs/demo/README.md)和[项目交接文档](docs/项目交接文档.md)，核对部署版本、控制链和已知故障。

### 整车（Jetson）

```bash
bash scripts/run_demo_onboard.sh
```

由 `roscar-robot.service` 启动，开机 IDLE/DISARMED、不录制，并开 Foxglove bridge（端口 8765，`DEMO_FOXGLOVE=false` 可关）。用 `/follow/start` 开始跟随，`/robot/set_mode` 切到 NAVIGATION 等模式；手柄 LB+START 接管，LB+X / LB+Y 交还跟随 / 导航，建图时按住 LB+十字键上或下一秒保存地图，B 停车，显式 IDLE 卸载全部模块。设 `ROBOT_MODE=navigation` 可只开导航（`NAV_MOTION_ENABLED` 默认 false），`ROBOT_MODE=follow` 只开跟随，三者互斥。详见[整车文档](docs/demo/README.md)与 [MID360 导航接入](docs/MID360导航接入.md)。

### 对外 ROS 2 接口

完整说明见[调用速查](docs/interfaces/Agent控制接口速查.md)和[整车接口手册](docs/interfaces/Demo按需模式ROS接口.md)。通过 `/robot/set_mode` 选择模式。连续控制选 ROS_CONTROL，外部只发 `/robot/cmd_vel`。调度器独占 `/chassis/cmd_vel`，唯一 motion_guard 输出 `/cmd_vel`。普通停车用 `/robot/stop`，保留导航模块。显式切 IDLE 卸载模块。锁存急停用 `/robot/estop`。

跟随用 FOLLOW，留空 target_id 认领中央人物，或指定 `epoch:track_id`。主人丢失保留窗口不延长运动保护宽限。地图导航选 NAVIGATION，授权就绪后发送新的 map 系目标。用 `ros2 run roscar_api interfaces --json` 查看运行图。独立 `roscar_api api.launch.py` 的底层授权流程见[通用手册](docs/interfaces/ROS接口使用文档.md)，禁止与整车叠加启动。

ASR 可通过 `/voice/set_asr_enabled`（`std_srvs/srv/SetBool`）独立启停：关闭退出识别进程并释放 ASR/VAD 模型内存，播报与共享录音保持原配置；重新开启加载模型后再唤醒。启动初值可用 `VOICE_ASR_ENABLED=false`，运行状态见 `/voice/asr_status`。2026-10-14 已部署并通过板端启停、内存释放和播报共存验证，详见 [ROS 接口手册 9.1](docs/interfaces/ROS接口使用文档.md#91-语音与阶段播报)。

### 调试与离线评估

<details>
<summary>单独调试视觉（Jetson）</summary>

```bash
GEMINI_SERIAL=AY2755200PW \
GEMINI_CALIBRATION="$PWD/ros2_ws/src/perception_bringup/config/gemini_AY2755200PW.json" \
bash scripts/start_c.sh
```

默认要求 Jetson 上导出的 Pose FP16 engine，缺失时报错，不会退回普通检测。默认不接底盘、不跟随、运动关闭。Foxglove 导入 `foxglove/c-layout.json`。参数、模型准备和验收边界见[视觉感知实现与验收](docs/方案C实现与验收.md)。

`scripts/start_project.sh` 和 `scripts/start_robot.sh` 也只用于调试，默认加载不带骨架和跌倒的人体检测，选项用 `bash scripts/start_project.sh --help` 查看。`start_robot.sh` 会打开底盘串口、语音和跟随器，但默认运动关闭，运动需显式授权。不要与整车服务同时运行。

</details>

<details>
<summary>录制与离线评估（Mac）</summary>

```bash
.venv/bin/python scripts/record_gemini_mac.py <段名>
```

上面是录制命令。标注用 `scripts/label_recording.py`，回放与评估用 `scripts/replay_falls.py` 和 `scripts/evaluate_falls.py`，本机骨架预览用 `scripts/preview_pose_mac.py`。录制与交付要求见 [重拍视频要求](docs/重拍视频要求20261010.md)。

</details>

## 导航技术路线

先用 MID360 建图，再在已有地图上按目标点导航。

```text
MID360 点云 + IMU
  ├─ Point-LIO → odom→车体；small_gicp 配准已存点云 → map→odom
  └─ mid360_scan → /scan → 代价地图、motion_guard
目标点 → Smac Hybrid-A* → 路径平滑 → MPPI → velocity_adapter
       → 整车网关 → motion_guard → /cmd_vel → 底盘
```

| 环节 | 做法 |
|---|---|
| 建图 | Point-LIO 提供位姿，SLAM Toolbox 只画栅格，扫描匹配和回环关闭。同时保存 2D 栅格和 3D 点云 |
| 定位 | 初值来自人工指定、上次位置或全局搜索，再由 small_gicp 持续配准。配准不合格或过期就停车 |
| 全局规划 | Smac Hybrid-A*，满足阿克曼最小转弯半径。车端允许倒车和多点掉头，路径失效时重新规划 |
| 局部控制 | 车端用 MPPI（20 Hz）。代码默认是 Regulated Pure Pursuit，设 `NAV_CONTROLLER=mppi` 切换 |
| 避障与停车 | /scan 实时更新代价地图。motion_guard 按车身将扫过的区域和制动距离独立检查，被挡时停车等待，畅通后继续，120 秒无进展放弃目标 |

车端 12-24 起前进上限 0.50、倒车 0.30 m/s，guard 上限 0.52 / 0.32 m/s。旧 N10P + AMCL 路线保留为 `lidar:=n10p`。参数、限制与部署见 [MID360 导航接入](docs/MID360导航接入.md)。

## 构建与测试

Jetson 或 Ubuntu（Humble）：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src -r -y
# 从仓库根目录构建，匹配启动脚本的 install 路径
bash scripts/build_ros.sh
source install/setup.bash
```

Mac 首次运行先按[开发环境说明](docs/项目交接文档.md#4-开发环境和可重复检查)安装依赖。

```bash
PYTHON=.venv/bin/python scripts/ci_unit_tests.sh
```

这与 GitHub Actions `unit-tests` 同口径：纯 Python 单测，不含 ROS、硬件、权重和录像。`python3 scripts/check_project.py` 做结构检查，`bash scripts/test_container.sh` 在 Linux ARM64 Humble 容器里编译并运行 ROS 测试。三者都不能代替 Jetson 验证。

已构建的 Humble 环境运行 `bash scripts/test_flow_regressions.sh`，验证主人 10 秒生命周期、播报、运动/识别/定位/晚到语音五项回归及公共接口、舌苔整合。模式切换、手柄和 guard 替换的回归用 `bash scripts/test_demo_container.sh`，导航用 `bash scripts/test_navigation_container.sh`。全部使用隔离 ROS 域和合成输入，不启动真实硬件。

同步到 Jetson 默认只预览差异，核对后追加 `--apply`；不传厂商包、权重、录像和构建产物，也不做远端删除。开机服务使用 `/home/wheeltec/ROSCAR-current`（最近记录指向 `ROSCAR-main-20261214`，之后有逐文件更新；底包和驱动仍引用 `ROSCAR-demo-20261016`，不能删除），不要直接覆盖。验证时同步到新的隔离目录；Wi-Fi 地址由 DHCP 分配，连接前先核对：

```bash
python3 scripts/sync_to_jetson.py --host wheeltec@192.168.2.172 --dest /home/wheeltec/ROSCAR-<隔离目录名>
```

## 代码结构

<details>
<summary>展开目录树</summary>

```text
ros2_ws/src/
  person_interfaces/     TargetState、PersonState 等公共消息
  yolo_person_tracker/   人体检测跟踪、骨架与跌倒、地面与统一定位、ReID
  perception_bringup/    感知启动文件与 pose.yaml 等配置
  roscar_interfaces/     SetControlMode 服务
  roscar_api/            对外统一入口与示例
  motion_guard/          速度保护，唯一 /cmd_vel 出口
  navigation_bringup/    MID360/N10P 导航：Point-LIO 桥接、small_gicp 定位、Nav2、lidar guard
  demo_interfaces/       按需模式、相对运动等服务定义
  demo_motion/           按需运行时管理、模式切换、速度门面与相对运动
  gamepad_teleop/        手柄接管（/joy → /robot/cmd_vel，经唯一 guard）
  joy_rate_limiter/      手柄输入限频与死区处理（/joy_raw → /joy）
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
  astra_body_adapter/    跟随控制函数与早期骨架适配（后者已停用）
  red_object_tracker/    红色目标跟踪（已停用）
  chassis_vendor/ radar_vendor/ mid360_vendor/
                         有许可的第三方包，COLCON_IGNORE，独立脚本构建
scripts/   启动、构建、同步、录制/标注/评估
tests/     本机测试
foxglove/  布局与连接说明
models/    权重来源与哈希；仅 PCB、安全帽两个推理权重经 Git LFS 入库
services/  5060 推理网关（独立于 ROS）
data/      录像与外部数据集（不入库）
docs/      方案、接口、计划；docs/archive/ 为历史文档
```

厂商原包 `JP6.2_wheeltec_ros2_src_20260903/` 和 `淘宝信息/` 只在本地保留，不进 Git。底盘驱动的原厂源码没有再分发许可，`scripts/build_chassis.sh` 会从本机原厂包取用（可用 `WHEELTEC_SRC` 指定位置），校验哈希后打上 `deploy/patches/wheeltec_robot.patch` 再编译。

</details>

## 文档索引

[项目交接文档](docs/项目交接文档.md)汇总架构、部署、验收与回滚。日常使用从[整车操作](docs/demo/README.md)、[导航实测](docs/demo/导航实机调试计划.md)和[接口速查](docs/interfaces/Agent控制接口速查.md)开始。旧版部署、联调和录像实验见[归档目录](docs/archive/README.md)。

<details>
<summary><b>接口</b></summary>

- [ROS 接口使用手册](docs/interfaces/ROS接口使用文档.md)（拍照上传、播报、停车租约、epoch 授权、主人认领、跌倒字段与 CLI/Python 订阅） · [TargetState / OwnerState](docs/interfaces/interfaces.md) · [跟随状态接口](docs/interfaces/跟随状态接口.md)
- [整车按需模式 ROS 接口](docs/interfaces/Demo按需模式ROS接口.md)（语音常开，跟随、导航、ROS 控制与检测按需启动，手柄接管）
- [文字播报 ROS 接口](docs/interfaces/文字播报ROS接口.md) · [执行模式接口与合并约定](docs/interfaces/执行模式模块接口与合并约定.md)
- [云端拍照任务接口协议](docs/interfaces/云端拍照任务接口协议.md) · [云端拍照任务 ROS 接口方案](docs/interfaces/云端拍照任务ROS接口方案.md)
- [底盘物理串口协议](docs/interfaces/物理串口协议说明.md) · [云台跟随设计与串口协议](docs/interfaces/云台跟随设计与串口协议.md)（草案）

</details>

<details>
<summary><b>整车、跟随与导航</b></summary>

入口 [docs/demo/](docs/demo/README.md)

- [Web 导航控制台](docs/demo/README.md#web-导航控制台) · 地图管理、实时车位、规划路径、停车原因与网页手柄，默认仅本机只读
- [导航标定记录](docs/demo/导航标定记录.md) · 尺量、五次录包、三档停车明细、转弯半径和待复核项
- [仿真场地](docs/MID360导航接入.md#mac-上的仿真场地当前地图车端导航程序) · 当前地图加车端导航程序，在 Mac 上试跑，入口 `scripts/run_field_sim.sh`
- [导航实机调试计划](docs/demo/导航实机调试计划.md) · 已有地图定位、[离线标定](docs/demo/导航实机调试计划.md#只读采集与离线标定)与 [Webots 绕障对照](docs/demo/导航实机调试计划.md#webots-本机绕障对照) · [MPPI 实时仿真](docs/demo/导航实机调试计划.md#mppi-实时仿真) · [横穿与四腿椅结果](docs/demo/导航实机调试计划.md#2026-12-18-仿真结果)
- [导航/跟随双切换设计](docs/demo/导航跟随双切换设计.md) · [MID360 导航接入](docs/MID360导航接入.md) · [导航与自动绕障](docs/导航与自动绕障.md) · [N10P 雷达接入](docs/N10P雷达接入.md)
- [内存性能优化与进度](docs/demo/内存性能优化与进度.md) · [相对运动 ROS 接口](docs/demo/相对运动ROS接口.md)
- 跟随：[阿克曼跟随与测距核对](docs/demo/20261019阿克曼跟随与测距核对.md) · [跟随请求超时修复](docs/demo/20261019跟随请求超时修复.md) · [主人连续跟随与丢失找回](docs/demo/主人连续跟随与丢失找回.md) · [主人找回优化](docs/demo/20261019主人找回优化.md) · [ReID 确认链修复](docs/demo/20261019ReID低帧率修复.md)
- 跌倒：[跌倒暂停与静止延续验收](docs/demo/跌倒暂停与静止延续验收.md)

</details>

<details>
<summary><b>视觉感知与跌倒检测</b></summary>

- [视觉感知实现与验收](docs/方案C实现与验收.md)：入口、模型、参数、骨架与跌倒首版
- [跌倒检测整体逻辑](docs/跌倒检测整体逻辑.md) · [跌倒检测评估记录](docs/跌倒检测评估记录.md)
- [统一定位与三维姿态](docs/方案C统一定位与三维姿态.md) · [单目地面定位独立验收](docs/方案C单目地面定位独立验收.md) · [身份 ReID](docs/方案C身份ReID接入与验收.md) · [单目标跟踪联动](docs/方案C单目标跟踪联动.md)
- [多源融合设计](docs/方案C多源人体感知融合设计.md) · [文献与开源项目评估](docs/方案C文献与开源项目评估.md)
- 数据：[重拍视频要求](docs/重拍视频要求20261010.md) · [Gemini 彩色偏蓝排查](docs/Gemini彩色偏蓝排查20261010.md) · [现场实测要求](docs/现场实测要求20261008.md)

</details>

<details>
<summary><b>拍照推理与云端任务</b></summary>

- [5060 推理服务启停](docs/5060推理服务启停.md)：`roscar-infer` 启停/状态/日志、开机自启、隧道端口占用处理
- [云端推理部署与迁移](docs/云端推理部署与迁移.md)：新电脑部署三个模型、SSH 迁移、小车推理/上传端口与 token 更新
- [拍照推理接口返回值](docs/拍照推理接口返回值.md)：车端三类真实 JSON、图片与状态解释 · [仓库内推理模型](models/inference/README.md)：Git LFS 资产、来源、大小和 SHA256
- [拍照推理闭环实现与验收](docs/拍照推理闭环实现与验收.md) · [执行指南](docs/拍照推理闭环执行指南.md) · [推理网关使用说明](services/inference_gateway/README.md)
- [云端拍照任务实现与验收](docs/云端拍照任务实现与验收.md)

</details>

<details>
<summary><b>语音与舌苔</b></summary>

- [语音控制说明书](docs/语音控制使用说明书.md) · [语音入口与回退](docs/语音入口与回退.md) · [固定语音规则与离线验收](docs/固定语音规则与离线验收.md) · [端侧 ASR 候选实测](docs/archive/端侧ASR候选实测.md)
- [语音舌苔整合与验收](docs/语音舌苔流程整合与验收.md) · [舌苔检测模式开发与部署](docs/舌苔检测模式开发与部署说明.md)
- [语音优化无车验收](docs/语音优化无车实施与验收.md)

</details>

<details>
<summary><b>公共与其他</b></summary>

- [完整方案](人体跟随感知方案.md) · [架构](docs/architecture.md) · [分阶段计划](docs/roadmap.md) · [开发工作流](docs/development.md)
- [人体检测实现与验收](docs/方案B实现与验收.md) · [motion_guard](ros2_ws/src/motion_guard/README.md)
- [构建与部署](deploy/README.md) · [Foxglove](foxglove/README.md) · [原厂代码索引](docs/vendor_inventory.md) · [工作记录](WORKLOG.md) · [归档](docs/archive/README.md)

</details>

## 许可

ROSCAR 自有的代码、文档和图片采用 [PolyForm Noncommercial 1.0.0](LICENSE)，**禁止商业使用**。个人学习、科研、教学等非商业用途可以使用、修改和再分发，须附上许可证和 `Required Notice` 版权行。源码公开，但它不属于 OSI 定义的开源许可证。

第三方代码和模型不受此许可证约束，各自的许可见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。使用前请特别注意：

- 人体检测依赖 Ultralytics YOLO，为 AGPL-3.0 / Enterprise 双许可。
- Point-LIO 目录内含 GPL-2.0 代码。
- WHEELTEC 的底盘驱动、科大讯飞的库和舌诊模型没有再分发许可，不在仓库内，需要自行取得。

## 致谢

[Ultralytics](https://github.com/ultralytics/ultralytics) · [Point-LIO](https://github.com/hku-mars/Point-LIO) · [small_gicp](https://github.com/koide3/small_gicp) · [small_gicp_relocalization](https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization) · [Livox ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2) · [Nav2](https://github.com/ros-navigation/navigation2) · [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) · [Torchreid](https://github.com/KaiyangZhou/deep-person-reid) · [OpenCV Zoo](https://github.com/opencv/opencv_zoo) · [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) · [Lucide](https://github.com/lucide-icons/lucide)

版式参考 [Best-README-Template](https://github.com/othneildrew/Best-README-Template)。

<p align="right"><a href="#readme-top">回到顶部</a></p>
