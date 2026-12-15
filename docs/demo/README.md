# ROSCAR 整车主线 · Demo 按需模式

Jetson 整车开发与验收以 Demo 按需模式为入口。`scripts/run_demo_onboard.sh` 由 `roscar-robot.service` 启动，开机待命，按需切换 MID360 建图与导航、C 视觉跟随、手柄和 ROS 控制或拍照检测。配置与验收边界见 [按需模式 ROS 接口](../interfaces/Demo按需模式ROS接口.md)和 [WORKLOG](../../WORKLOG.md)。

过往跟随实录和跌倒离线实验见[归档目录](../archive/README.md)。

| 文档 | 内容 |
|---|---|
| [导航实机调试计划](导航实机调试计划.md) | 已有地图定位、手柄接管、分段试跑与随车测量记录 |
| [导航跟随双切换设计](导航跟随双切换设计.md) | 跟随与 MID360 导航的切换策略、手柄交接及 N1–N5 验收 |
| [内存性能优化与进度](内存性能优化与进度.md) | 2026-11-01 汇总：按需加载、cgroup 回收、深度计算/GPU 跟踪/唤醒优化、历史对比结果及剩余验收 |
| [相对运动ROS接口](相对运动ROS接口.md) | 前进/后退 N 米、左转/右转 N 度：`/demo/move_relative`、`/demo/move_distance`、`/demo/turn_angle` |
| [跌倒暂停与静止延续验收](跌倒暂停与静止延续验收.md) | T2.2–T2.4 行为、配置、ROS 回归与录像结果 |
| [20261019阿克曼跟随与测距核对](20261019阿克曼跟随与测距核对.md) | 同帧测距核对、近距整车停车、远距弧线转向、稳定请求定时与验证边界 |
| [20261019跟随请求超时修复](20261019跟随请求超时修复.md) | guard 接收调度、跟随 CPU 隔离、270 ms 故障复现及静止录制压力检查 |
| [20261019主人找回优化](20261019主人找回优化.md) | 连续主人重新确认与多视角补充；离线候选改善，完整遮挡找回仍待验收 |
| [20261019ReID低帧率修复](20261019ReID低帧率修复.md) | 输出过期误清确认链的复现、修复及真实特征回放对比 |
| [主人连续跟随与丢失找回](主人连续跟随与丢失找回.md) | VitTrack 连续跟随、ReID 仅丢失后找回、多视角更新；已部署，运动关闭待现场验收 |
| [车端部署与补录](车端部署与补录.md) | 独立目录、录制进度播报和现场补录顺序 |
| [Codex任务清单](Codex任务清单.md) | 交给 Codex 的剩余任务：接口编译与运行时测试、固定机位跟随/跌倒优化（倒地后看不到人）及验收 |

新增代码包：`ros2_ws/src/demo_interfaces/`、`ros2_ws/src/demo_motion/`。

## 启动与验证

- `bash scripts/run_demo_onboard.sh`：车端按需开机入口，开机为 IDLE/DISARMED，运行语音、底盘驱动和 camera guard。调用 `/follow/start` 启动跟随，`/robot/set_mode NAVIGATION` 换 lidar guard 并启动导航。LB+START 保留当前模块并接管，LB+X / LB+Y 交还跟随 / 导航。见[按需模式 ROS 接口](../interfaces/Demo按需模式ROS接口.md)。
- 开机可显式设置 `ROBOT_MODE=navigation` 切换整组服务至 [MID360 导航](../MID360导航接入.md)。独立的 `NAV_MOTION_ENABLED` 默认为 false。三种整机入口共用进程锁。Demo 入口内的跟随与导航可以直接切换。

- `bash scripts/run_demo.sh`：沿用板端相机/模型必填环境变量，增加相对运动节点，关闭语音运动适配器。默认运动关闭，跟随自动授权关闭，运动启用时仅目标故障自动恢复；跟随距离默认 1.3 m（用户最新选择）、速度上限 0.35 m/s。相对动作自身仍限 0.2 m/s。开启运动仍需现场授权。
- `bash scripts/test_demo_container.sh`：复用 `roscar-humble-test`，编译相关主动包及接口依赖并运行纯 Python、launch 条件及合成 ROS 回归；容器退出自动删除，证据在 `artifacts/demo-validation/acceptance.log`。测试无硬件，不能作为实车验收。
- `python3 tests/test_demo_entrypoints.py`：验证演示入口默认关闭运动、显式开启也不自动授权跟随。

已接入跌倒暂停、静止延续与主人冻结，详见验收文档。demo 目标运动宽限为 0.6 秒，最终 guard 独立保证跌倒立即输出零速度，运动/里程计失效会作废延续框；停车前已出画的人仍无法靠旧框找回。已部署到板端独立目录，见[车端部署与补录](车端部署与补录.md)；现场标定及新版本实车效果仍待验收。

- [Demo 按需模式 ROS 接口](../interfaces/Demo按需模式ROS接口.md)：包含跟随、导航、ROS 控制、面诊采集及检测的接口。
