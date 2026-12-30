## 2026-12-29 在线共形安全包络 + 扫掠 CBF 引导阿克曼 MPPI 纯 Python 闭环验证

- 新增 4 个无 ROS 依赖的纯 Python/NumPy/SciPy 算法模块（未改动现有运行代码及 `motion_guard` 安全逻辑）：
  - `ros2_ws/src/navigation_bringup/navigation_bringup/online_sysid.py`（延迟对齐**解耦标量 RLS**，消除左/右转交叉干扰，新息突变抬升协方差；含制动减速度快速下探 + `a_brake_lcb` 下置信界、转向增益协方差 `effective_curvature_ucb` 上置信界及无分支 `sinc_half` 加速）
  - `ros2_ws/src/navigation_bringup/navigation_bringup/conformal_envelope.py`（联合纵向/横向 ACI 自适应共形预测动态安全包络，新增速度平方耦合 `v²` 制动裕度 `kin_brake_gain` / `extra_stopping_m(speed)`）
  - `ros2_ws/src/navigation_bringup/navigation_bringup/swept_cbf.py`（与 `motion_guard/safety.py:sweep_hit` 同口径的连续有符号扫掠净距；基于前缀弧单调性的**向量化批量 `project_safe_cmd`**，消除双层循环 P95 尖峰）
  - `ros2_ws/src/navigation_bringup/navigation_bringup/cbf_mppi_core.py`（向量化 3 圆 EDF 加速 + 0.30 s 反应切向与圆弧制动前瞻 CBF 引导 MPPI + 转向 UCB 角速度惩罚 + 有界 2 阶段安全脱困倒车，支持基线/消融/完整模式统一对比）
- 新增单测 `ros2_ws/src/navigation_bringup/test/test_conformal_cbf_mppi.py`（**9/9 通过，0.57 s**）：验证 RLS 收敛与静止有界、制动骤降下探与 `a_brake_lcb`、ACI 分布突变下覆盖率、`v²` 动能裕度缩放、与 `motion_guard.safety.sweep_hit` 符号等价、向量化 `project_safe_cmd` 单次 `< 2 ms` 且保安全、以及 MPPI 求解耗时。现有 `motion_guard` 32/33 通过（1 项为 Windows 无 `os.O_DIRECTORY`）、`navigation_bringup` 非 ROS/非 cv2 用例 78/80 通过（2 项为未改动 `last_pose.py` 的 Windows 文件替换/`HOME` 差异）。
- 闭环基准脚本 `scripts/run_conformal_cbf_mppi_exp.py`（调用真实 `motion_guard.safety.PathMotion` 与 `sweep_hit` 作为最终独立闸门，仿真 `mini_akm` 不对称转向、50/115 ms 延迟与带宽失配）。共修正 3 处仿真失真：deque 造成的虚假 500 ms 延迟、`cmd_queue` 少 1 拍延迟、以及零速滑行时仍叠加转向增益导致方向盘自锁跑偏的 bug（现改为保持物理舵角），并补充换向切面跨越判定及终点后墙制动余量。
- 最终 48 次仿真结果（4 场景 × 4 方法 × 3 种子，147.3 s 完成，**48/48 零碰撞**，产物在 `artifacts/conformal_cbf_exp/`）：
  - `narrow_s_corridor`：`Full_Conformal_CBF` 3/3 到达、用时 `17.68 → 14.38 s`（-19%）、guard 拦停 `18.0 次 / 7.92 s → 0.7 次 / 0.08 s`（-99%）、jerk `10.73 → 7.57`（-29%）、覆盖率 `0.934`、均耗 `11.8 ms` / 最大 P95 `17.4 ms`；辨识结果 `α_r=1.17 / α_l=0.96 / a_b=0.33`（真值 `1.19 / 0.95 / 0.36`）。
  - `tight_uturn_cusp`（三点掉头，2 次换向）：`Baseline_Reactive` 仅 `1/3` 到达（`43.48 s`，拦停 `34.22 s`），`Full_Conformal_CBF` `3/3` 到达、`11.82 s`（-73%）、guard 拦停 `0.0 次 / 0.00 s`、覆盖率 `0.929`、均耗 `9.9 ms` / 最大 P95 `13.0 ms`。
  - `dynamic_stepin`（动态加塞）：`Full_Conformal_CBF` `3/3` 到达、用时 `14.72 → 12.30 s`（-16%）、guard 拦停 `20.0 次 / 5.35 s → 2.0 次 / 0.67 s`（-87%）、最小净空 `0.027 → 0.065 m`、jerk `12.30 → 6.74`（-45%）、覆盖率 `0.923`、均耗 `11.2 ms` / 最大 P95 `15.2 ms`。
  - `sim2real_shift`（弯中突发 `α_r 1.19→1.35`、`α_l 0.95→0.85`、`a_brake 0.36→0.18 m/s²`）：`Full_Conformal_CBF` `3/3` 到达、用时 `23.78 → 19.82 s`（-17%）、guard 拦停 `28.7 次 / 10.03 s → 0.0 次 / 0.00 s`（-100%）、最小净空 `0.004 → 0.166 m`、覆盖率 `0.946`、均耗 `12.3 ms` / 最大 P95 `17.3 ms`；辨识结果 `α_r=1.41 / α_l=0.85 / a_b=0.17`。
- 诚实消融边界：修正零速滑行转向 bug 后，`Ablation_NoSysID` 与 `Ablation_NoCBF` 亦全部 `12/12` 到达且零碰撞，且因无 UCB/LCB/ACI 保守余量，在耗时和 jerk 上略优于 `Full_Conformal_CBF`（后者在动态加塞最小净空 `0.065 vs 0.039 m` 及突发失配零拦停上更稳）。说明当前合成工况下最大收益来自“扫掠包络与控制器紧耦合”，`SysID + ACI` 的独立不可替代性需在更强失配、实车录包回放及 Webots `field_sim` 中进一步验证。
- 以上仅为本机 Windows Python 3.11 纯 Python 闭环物理仿真与单测，不含 ROS 节点接入、Webots 仿真或 Jetson 实车验证。

### 本机 Webots R2025a 与 Docker 导航仿真环境就绪

- 本机安装：Webots `R2025a` 安装至 `E:\Webots`（已验证 `.venv` Python 3.11.9 可导入 `E:\Webots\lib\controller\python\controller`）；Docker Desktop `4.103.0` 安装至 `E:\Docker\Docker`，WSL2 数据根目录配置为 `E:\DockerData`（`E:\DockerData\disk\docker_data.vhdx` 7.16 GB；剩余磁盘 `C:` 18.3 GB、`D:` 43.6 GB、`E:` 79.4 GB）。
- 原生 `linux/amd64` 镜像构建（未改仓库 Dockerfile）：使用 `ROS_IMAGE=docker.m.daocloud.io/library/ros:humble-ros-base-jammy` 构建 `roscar-humble-test`（2.33 GB）；基于该镜像改用中科大源并去除 DEB822 `deb-src` 构建 `roscar-navigation-test`（3.52 GB，含 Nav2 / MPPI / Slam Toolbox）。
- 容器核验：`colcon build --packages-up-to demo_motion motion_guard navigation_bringup` **14 个包全部编译通过**（46.1 s）；`tests/nav_test_clock.c` 编译生成 `nav_test_clock.so` 通过；Linux 下 `motion_guard` 单测 **33/33 通过**（1.33 s）；`navigation_bringup` 除需 `scipy` 的 `test_conformal_cbf_mppi.py` 外，在未挂载 `install/` 的独立容器中 **159/161 通过**（其余 2 项仅缺已编译的 `person_interfaces`）。注：`roscar-navigation-test` 基础镜像未安装 `scipy`，后续把 `cbf_mppi_core.py` 接入容器运行前需安装 `python3-scipy`。
- Windows 启动适配：修改 `scripts/field_sim/scene.py`（Windows 无软链接权限时自动回退复制 `meshes/`，`runtime.ini` 使用正斜杠路径），新增 `scripts/run_field_sim.ps1`；本地 `tests/test_field_sim.py` **5/5 通过**（0.44 s）。真实点云 3D 场地仿真仍待从同事处拷贝 `artifacts/map-join-1219/` 与 `artifacts/webots-indoor-refined-20261208/` 后启动。

### Windows 拉取 PR #49 与真实点云场地 Webots 自检通过

- 拉取 `origin/main`（PR #49，`0b5f568`，跳过 Git LFS 推理模型），`simulation/maps/SHA256SUMS` 全部 5 个真实扫描地图/点云文件 SHA-256 校验 `OK`。
- Windows 最小兼容：`simulation/prepare_vehicle.py` 的 `link_meshes` 在无软链接权限时自动回退复制 `meshes/`（保留 POSIX 软链接行为）；`scripts/field_sim/scene.py` 的 `runtime.ini` 写入正斜杠 Python 路径；`scripts/run_field_sim.ps1` 适配 PR #49 新 `simulation/` 布局、`-Smoke` 匿名编译卷与退出清理。
- 运行 `powershell -ExecutionPolicy Bypass -File scripts\run_field_sim.ps1 -Smoke`（Webots R2025a + Docker `roscar-navigation-test`，总耗时 1m31s，含容器编译）：成功生成 `26.9 × 13.9 m` 真实点云场地并跑通 3 m 直行自检：`reached=true`、`contacts=0`、`error_m=0.055`、`seconds=12.0`、`guard_held_s=0.0`、实时倍率 `rate=0.84`；退出后 `docker ps -a` 与 `docker volume ls` 均为空。注：`tests/test_field_sim.py` 6/7 通过，1 项仅因测试自身在无开发者模式的 Windows 上调用 `symlink_to`（`WinError 1314`）。本结果仍为仿真，不含实车验收。

### 接入真实点云 Webots `field_sim` + Nav2 + `motion_guard` 的 9 场景对比与消融

- **核心模块升级（零新增容器依赖，兼容 OpenCV 距离变换）**：
  - `ros2_ws/src/navigation_bringup/navigation_bringup/cbf_mppi_core.py`：优先使用 `cv2.distanceTransform` 并锁定 `cv2.setNumThreads(1)`（避开 WSL2 下 32 线程开销，仿真倍率由 `0.20` 恢复至 `0.91`），无 OpenCV 时回退 SciPy；合并单次 `_eval_clearance` 消除重复 SDF 采样；新增 `enable_internal_escape`、`stop_tol_m`、`max_pad_m`、`yaw_margin` 及可选实时点云 `scan_points_body`；rollout 加入 `|v * k_cmd_t * k_ucb_scale|` 带宽协调偏航惩罚。
  - `ros2_ws/src/navigation_bringup/navigation_bringup/swept_cbf.py`：`project_safe_cmd` 新增带宽协调偏航检查 `max(|v_c|, |v_meas|) * |k_real_ucb| <= yaw_cap`，并在候选集中加入 `k_yaw_safe` 与 `0.5 * k_yaw_safe` 放宽曲率，减速入弯时自动开舵避免触发 `wheel_feedback_outside_clearance_model` 或冻结。
  - 新增 `ros2_ws/src/navigation_bringup/navigation_bringup/conformal_cbf_bridge.py`：以 opt-in 方式接入 `shield_only` / `no_sysid` / `full_cbf_mppi` 三种模式；缓存 5 Hz `OccupancySDF`、直接消费实时 `/scan`、`/odom`、`/cmd_vel`（0.55 s 承诺弧缓冲）、按 `armed_epoch` 重置在线辨识状态、轻量 `_fresh_view()` 校验、修复段尾 `_extract_active_leg` 及单点接近终点蠕行，并发布只读 `/navigation/conformal_debug`。
  - 默认关闭不改变现有路径：`velocity_adapter.py` 与 `navigation.launch.py` 新增可选参数 `conformal_cbf_mode`（默认 `'off'`）；`scripts/field_sim/start.sh`、`bridge.py`（仅只读遥测）、`scripts/run_field_sim.ps1` 透传 `FIELD_CONFORMAL_CBF`。`motion_guard` 全程未改动，仍为唯一最终 `/cmd_vel` 发布者与独立安全闸门。
  - 新增 `scripts/run_field_sim_benchmark.py`（支持 `--methods`/`--scenarios`/`--merge` 增量落盘、汇总表与论文图）。
- **构建与单测核验**：
  - Docker `roscar-navigation-test` 内 `colcon build --packages-up-to demo_motion motion_guard navigation_bringup` 全部编译通过（无 SciPy）；`test_status_validation.py`、`test_goal_safety.py`、`test_mppi.py` 全过；`motion_guard/test` **33/33 通过**（2.83 s）。
  - `test_conformal_cbf_mppi.py` 新增带宽协调偏航夹逼测试，共 10 项中 8 项功能测试通过（仅 2 项硬性墙钟耗时断言在本机/容器高波动负载下偏慢）。
  - `FIELD_CONFORMAL_CBF=full_cbf_mppi` 冒烟测试通过（1m0s，`rate=0.91`，`reached=true`，`contacts=0`，`error_m=0.027 m`，无报错/无 `wheel_feedback` 故障）。
- **9 场景 × 4 方法 = 36 次真实点云 Webots R2025a + Nav2 + `motion_guard` 闭环基准结果**（场景：`straight` / `long` / `turnaround` / `rock` / `uturn` / `side` / `stepin` / `gap` / `closed`，产物见 `artifacts/field_sim_benchmark/`）：
  - `baseline`（原版 `Nav2 MPPI + velocity_adapter`）：`8/9` 到达（`long` 100.1 s 超时差 `5.796 m`，因静态启发式在微偏航走廊压速至 `0.07 m/s`）、`0` 碰撞、均时 `43.7 s`、guard 拦停 `4 次 / 1.6 s`、换挡 `7 次`、偏航故障 `0.0 s`、Jerk V `1.45`。
  - `shield_only`（SysID + ACI + Swept-CBF 盾挂接原 Nav2 C++ MPPI）：`9/9` 到达、`0` 碰撞、均时 `28.9 s`、guard 拦停 `3 次 / 1.3 s`、换挡 `7 次`、偏航故障 `0.0 s`、Jerk V `1.03`、求解 `2.3 / 4.8 ms`（极轻量即插即用方案）。
  - `no_sysid`（消融：固定 `aL=aR=1.0`，关闭 SysID 与 ACI，仅保留 Swept-CBF MPPI）：`9/9` 到达、`0` 碰撞、均时 `28.9 s`、**guard 拦停飙升至 `16 次 / 3.7 s`**（其中 `side` 7 次、`uturn` 4 次、`stepin` 3 次）、**换挡增至 `13 次`**、`uturn` 耗时 `67.1 s` 且误差 `0.104 m`、求解 `9.5 / 20.1 ms`。
  - `full_cbf_mppi`（完整：在线不对称 SysID + ACI 共形包络 + Swept-CBF MPPI）：**`9/9` 到达、`0` 碰撞、均时 `27.4 s`（较 `baseline` -37.3%）**、**guard 拦停 `4 次 / 1.3 s`（较 `no_sysid` 拦停次数 -75.0%、拦停时长 -64.9%）**、**换挡 `7 次`（较 `no_sysid` -46.2%）**、偏航故障 `0.0 s`、终点误差 `2.1–4.4 cm`（优于 `baseline` 的 `5.7–9.2 cm`）、求解 **`10.2 ms` 均值 / `21.7 ms` 最大 P95**。在线辨识在长弯道逼近 Webots 真值（`RIGHT=1.19/0.92`、`LEFT=0.95/0.92`）：如 `turnaround` `aR=1.30 / aL=0.96`、`uturn` `aR=1.17 / aL=1.03`、`side` `aR=1.17 / aL=1.02`、`stepin` `aR=1.23 / aL=1.01`。
  - 诚实边界与权衡：`side` 场景 `full_cbf_mppi` 耗时 `56.7 s` / 3 次换挡（慢于 `baseline` 的 `52.3 s` / 1 次换挡，但终点误差 `0.022 vs 0.081 m`）；部分单次跑次存在随机采样波动（如 `gap` 下 `full_cbf_mppi` 产生 1 次 `0.1 s` 短暂拦停）。本组结果全部来自 PR #49 实测点云 Webots R2025a + Docker ROS 2 Humble 仿真，不含 Jetson Orin Nano 算力基准或实车硬件验收。
- **实车前适配补充（默认关闭，未修改 `motion_guard`）**：
  - `swept_cbf.py` 新增纯 NumPy `transform_scan_points(...)` 平面外参变换（`test_conformal_cbf_mppi.py` 新增 `test_transform_scan_points_planar_mount`，本地 **11/11 通过**）；`conformal_cbf_bridge.py` 接入 `tf2_ros.Buffer/TransformListener` 动态解析并缓存 `base_frame <- scan_frame` 水平外参（未就绪前安全回退 costmap SDF）。
  - `velocity_adapter.py` 与 `navigation.launch.py` 暴露 `conformal_cbf_samples`（默认 `200`，范围 `[40, 600]`）与 `conformal_cbf_horizon`（默认 `20`，范围 `[8, 40]`），便于 Jetson Orin Nano 按实测算力调参。
  - `scripts/run_demo_module.sh` 在 `NAV_CONTROLLER=mppi` 下可选透传 `NAV_CONFORMAL_CBF_MODE`（默认 `off`）、`NAV_CONFORMAL_CBF_SAMPLES`、`NAV_CONFORMAL_CBF_HORIZON`（保持纯 LF，`bash -n` 通过）。
  - 验证：Docker 内 `colcon build`、`navigation_bringup` 全套含 ROS **169/169**、`motion_guard` **33/33**、`test_entry_paths` / `test_demo_entrypoints` / `test_sync_to_jetson` 全部通过；Webots `field_sim -Smoke`（`full_cbf_mppi`）**46 s 完成**，`rate=0.94`、`seconds=7.5`、`error_m=0.0123 m`、`contacts=0`、`guard_held_s=0.0`。本结果仍为仿真，未连接实车。
- 已清理临时构建卷 `roscar-field-bench-build`，确认无残留容器或 Webots 进程。

## 2026-12-29 Webots 仿真可从 GitHub 独立部署

- 两套导航场景的必要资源移到 `simulation/`。当前场地保存编辑后的栅格和 XYZ 点云，走廊从栅格重建定位参考点云。两个入口使用同一车模生成器，提交项目自制外观和上装，原厂八件 STL 只支持本地指定并核对哈希。运行记录、录包、虚拟环境和临时镜像均不提交。
- 增加 `scripts/prepare_sim_env.sh`、当前场地的 `--smoke` 直行检查和[新机部署说明](docs/demo/Webots仿真部署.md)。保留原启动命令、车端配置和控制逻辑。
- Mac 独立目录从零创建 Python 3.12 环境，复用本机 Webots R2025a 和 Humble 导航镜像。场地世界与原文件一致，走廊六种场景的参考图一致。自动直行实际运行 Webots、Nav2、MPPI、网关与 guard，3 m 目标停稳误差 4.88 cm，零接触。仅仿真，未连接实车。
- 从 GitHub 按部署文档稀疏克隆，五个地图输入哈希匹配。复用导航基础镜像，通过临时 APT 镜像源和已校验的包缓存编译 Livox、Point-LIO、small_gicp。新副本的直行和四腿椅绕障均到达并停稳，误差分别为 5.67 cm 和 7.43 cm，零接触。绕椅期间扫描一次不可用约 0.58 s 后恢复。Mac 的 Webots 在直行结束时打印了一条纹理警告。未在第二台物理电脑或其他系统上验证。
- 清理时发现 Docker 强制移除容器后仍保留直行检查的匿名卷。退出时按本次容器 ID 显式回收匿名卷，交互模式继续保留命名卷。

## 2026-12-24 停车判定的断流漏洞

- 用户指出 `scripts/fit_stopping_distance.py` 确认静止 0.2 秒时不检查断流。已复现：滑行中出现一个零速采样后断流，22.5 cm 的滑行被算成 13.5 cm，偏向低估。
- 现在断流检查覆盖到确认静止结束。新增 2 项回归，旧代码失败、新代码通过。10 个录包重算，55 次停车逐次相同，拟合建议不变，车端参数未改。
- 更正：达到脚本高速门槛（0.468 m/s）的停车只有 1 次，此前写成 2 次。
- `docs/MID360导航接入.md` 补充卷尺测量、立板停车验证，以及各高度障碍的雷达盲区推算。未在实车运行。

## 2026-12-24 README 加入实车画面

- 新增 `docs/media/`：两段 12-24 跟拍短视频（原视频第三段的 18–33.5 秒和 52–62 秒）及其动图、一张小车截图、一张 12-17 的网页控制台截图。去掉声音和元数据，裁掉画面顶部的墙牌，避开有人脸的片段；只调亮和压缩，未加速。
- 第一段与录包核对：车减速到 0，后退最快约 0.15 m/s，再绕行；导航状态一直是自主行驶，没有手柄消息。
- README 的导航状态和车端速度更新到 12-24。

## 2026-12-24 窄处顿挫、手柄断开重连、停车距离分析（未部署）

- 上一批改动已随 PR #45 合并到 main（`abf4a27`），本批在分支 `codex/nav-narrow-gamepad-brake-1224`。
- 窄处顿挫：MPPI 的局部轮廓由车身每侧加 5 cm 改为 1 cm，规划和 guard 不变；控制失败后在任务内重新规划再继续，最多 2 次。说明和对比见 `docs/MID360导航接入.md`。
- 过程中的问题：重试最初沿用旧路线，起步场景白等 5 × 5 秒（60 秒，旧代码 34 秒），调头在终点旁 10 cm 处挪动到超时；改为先重新规划后恢复到与旧代码相当。
- 窄门成功率没有提高（新旧各 5 次都到达 3 次），到达时用时和换向减少。曾怀疑是终点朝向导致规划失败，离线换 12 个朝向都能规划，未做该改动。
- 手柄：`gamepad.launch.py` 在读手柄的进程退出 2 秒后重建进程和其中两个组件，关机时不重建。原先 `respawn` 在 Humble 只会拉起空进程。新增 `tests/test_gamepad_input_restart.py`（崩溃信号和强杀各一次，2.1 秒后恢复）。测试镜像没有 `joy` 包，恢复的证据是同进程的限频组件；真实接收器拔插未测。
- 停车距离：新增 `scripts/fit_stopping_distance.py`，从 10 个录包找到 53 次停稳。0.50 m/s 附近滑行约 26 cm，算上最坏延迟需要约 76 cm，现在预留 109 cm。建议值 1.55 秒 / 1.00 m/s²，因高速样本只有 2 次，没有改任何参数，待实车补测。
- 更正文档：`docs/demo/README.md` 中车端导航速度仍写 0.18，改为 12-24 起的 0.50 / 0.30。
- 仿真中另见一次：某次启动的仿真里，局部代价地图帧晚到，适配器按 0.75 秒过期归零，`long` 场景 89 秒内一直一顿一顿（正常 32 秒）。重开后未再出现，根因未查清。实车录包里没有这种归零，但有一帧晚到 0.43 秒。MPPI 模式下把该地图的发布由 2 Hz 提到 5 Hz，留出余量。
- 仿真验证：含 5 Hz 改动的最终代码在标准地图跑 10 个场景各 1 次，全部到达、无碰撞；`rock`、`uturn`、`side` 和窄门的新旧对比是在 5 Hz 改动之前跑的。
- 测试：ci_unit_tests、check_project、test_demo_entrypoints；Humble 容器中导航单测、gamepad_input_restart、demo_gamepad、nav_gamepad、joy_rate_limiter、nav_estimate_launch、ackermann_maneuvers、navigation_bridges、costmap_live_obstacles、mppi_yaw_overshoot、gears_rpp 3 种、navigation_gears 2 种、directional_clearance 4 种、obstacle_wait 4 种、nav_follow_switch 2 种、runtime_manager 通过。本次未跑 `test_navigation_stack`（上一条已记录它不稳定）。未在 Jetson 或实车运行。

## 2026-12-24 跟拍视频分析（只分析，未改代码）

- 三段 Osmo Action 5 Pro 视频的 720p 预览版在 `artifacts/nav-run-20261223/video-20261224/`（不入库，已与相机卡逐字节核对），原片只在相机卡里。
- 按车的动作对时：相机时钟比车快约 6 分 40 秒（误差约 1 秒）。第三段对应录制 `nav-20261224-115142` 的第 42–245 秒；第二段结尾接上录制开头约 10 秒；第一段是录制前约 5 分钟的另一趟，没有车上数据。
- 碰撞：第三段 111.8–113.4 秒，车把平放在地上的泡沫板推动并转了方向（以地砖对齐画面确认）。板倒在车旁后，`/scan` 左侧距离从 0.26 m 变为约 2–3 m，即雷达看不到它，guard 未停车。雷达离地约 25 cm、向下只看 7°，按此推算 10 cm 高的物体在约 1.2 m 以内看不到（推算，板厚未量）。
- 第一段 95–98 秒，前轮压上地上的橙色电缆，随后有人把车搬开。电缆低于扫描的 5 cm 最低高度，本来就不会被当作障碍。
- 上一条里“最近约 3 cm”的未建图物体是现场放的泡沫板（立着时雷达能看到，车停下、后退、绕开，画面中未见碰到）；约 6 cm 的一处是搭着衣服的椅子。
- 来回挪在第一段也出现，73–95 秒约 20 秒，周围有空地，与规划造成的判断一致。

## 2026-12-24 起步和终点来回挪（未部署）

- 更正上一条分析：来回挪不只是换向点多。每段 8.7 cm 短于 MPPI 换向点容差 0.10 m，局部路线退化成一个点，车离换向点约 3 cm、朝向差约 37°，没有转向指令。
- 改动：规划 `change_penalty` 0.15 → 5.0；`maneuver.py` 增加换向点原地转到位；`ackermann_smoothing.py` 去掉终点摆正车头的急弯。说明见 `docs/MID360导航接入.md`。
- 过程中的问题：转到位逻辑最初在终点也生效，车在终点旁打转 15 秒，已限定离目标 0.5 m 以外。只改前两项时调头段最慢 99.7 秒，偏出终点 11 cm 后反复挪动；加上终点修正后为 55–62 秒。
- 仿真（Webots，前进 0.50 / 倒车 0.30）：录下的障碍图上最终代码跑起步 4 次、调头 2 次、侧廊 2 次，全部到达；标准地图 9 个场景全部到达，用时 11.9–55.4 秒；均无碰撞。`room` 窄门新旧代码各 3 次都只到达 1 次，另有一次新代码用时 88 秒，未解决。
- 验证：导航单测 161 项、ci_unit_tests、check_project、test_webots_navigation、test_demo_entrypoints；Humble 容器 estimate、ackermann_maneuvers、directional_clearance 4 种、navigation_gears 2 种、gears_rpp 3 种、mppi_yaw_overshoot、costmap_live_obstacles、navigation_bridges、obstacle_wait 4 种、nav_gamepad 通过。未在 Jetson 或实车运行。
- `test_navigation_stack` 不稳定：全新容器中，新代码 5 次通过 3 次，关掉本次改动 3 次通过 2 次；失败多为请求超时或输入未就绪，另在复用的容器中见过 AMCL 收不到初始位姿。两边都会失败，未见与本次改动有关，原因未查清。
- 终点坐标改为与目标完全一致（最后一行改动）之后，重跑了导航单测、ackermann_maneuvers、navigation_stack、ci_unit_tests 和 check_project；仿真和其余容器测试是在这之前跑的。
- 复现起步问题用的地图在 `artifacts/field-rec-1224/rec.yaml`（原地图加录下的未建图障碍，不入库），用 `FIELD_MAP` 指定。
- `scripts/field_sim/trial.py` 新增 `rock`、`uturn`、`side` 三个来自这次行驶的起点。

## 2026-12-24 首次 0.50 m/s 实车行驶分析（只分析，未改代码）

- 录制 `nav-20261224-115142`（254 秒，两端 SHA-256 一致，quick_check ok），本机在 `artifacts/nav-run-20261223/`。
- 结果：6 段目标全部到达，误差 0.05–0.09 m；前进 62.1 m、倒车 3.3 m，任务内平均 0.28 m/s，最高 0.52 m/s。无 FAULT/ESTOP，无需人工恢复授权。定位修正单步最大 0.055 m，累计 0.01 m，未跑飞，因此自动恢复未触发。
- 起步慢：第 1 段 51:50–52:04 在约 ±0.1 m 内来回挪，角速度约 0。首条规划在最初 0.35 m 内有 5 个换向点；控制器超时报 `Failed to make progress` 后重新规划才转出去。
- 窄处顿挫：`Optimizer fail to compute path` 共 8 次，每次中止任务、停车约 0.4–1 秒再重试。guard 另有多次 0.05–0.16 秒的零速，主要在 53:25–53:27，障碍点位于检查边界（半宽 0.16 m）附近，判断反复切换。
- 净空：按 0.34×0.22 m 车身计算，最近约 3 cm（地图系约 (-4.35,-3.55)、(-5.07,-1.70)、(2.9,0.15)），这几处物体都不在已存地图里。
- 刹车：0.50 m/s 时指令归零，约 0.2 秒后开始明显减速，0.8 秒降到约 0.14 m/s，已走约 0.27 m；当时指令随后恢复，没有完整停下。推算停车约 0.3–0.35 m，而安全配置按 1.09 m 预留。单次数据，不能据此修改参数。
- 录制启动时车已在导航，51:46–51:49 出现 5 次 Point-LIO 间隔 0.31–0.62 秒并短暂停车，时间上与录制启动重合，之后 4 分钟没有超过 0.25 秒的间隔。以后先开录制再授权。
- 电池 10.58 → 10.47 V。

## 2026-12-24 定位跑飞后自动恢复（已部署，故障恢复未实车验证）

- 现象：车静止时网页报 `lio_pose_jump`。录制 `nav-20261224-110826` 显示轮速为零、IMU 平稳；11:10:22–24 雷达和 IMU 数据晚到或缺失，11:10:25 Point-LIO 输出跳变并锁存，之后自身位置漂到 z=0.73 m。推断为 CPU 卡顿导致，只能重启模块。
- 原状态：故障期间 `/robot/state` 仍显示 ACTIVE、已定位，车不动，需用户手动定位。人工重定位还会先在坏掉的模块上白试约 25 秒。
- 改动（`demo_motion/runtime_node.py`）：订阅 `/navigation/lio_state`，车停稳 2 秒后自动重启导航并从上次位置定位，成功后仍需用户授权。手动驾驶、建图、FAULT/ESTOP 时不动作；10 分钟最多 3 次，失败不重试。故障时人工重定位直接重启模块。开关 `DEMO_AUTO_RELOCALIZE`，Demo 默认开。网页补充中文提示。
- 修正 test_demo_nav_follow_switch 默认场景的旧失败（`manual_publisher_conflict`）：测试没有设置 `NAV_MAP`，导航被当成建图。
- 验证：本机 ci_unit_tests、check_project、test_demo_entrypoints、test_nav_console；Humble 容器 test_demo_nav_follow_switch（默认和 --map-actions，后者新增自动恢复场景）、test_demo_runtime_manager、test_nav_gamepad_runtime、test_nav_estimate_launch 通过。均为合成测试，定位进程为替身，未用真实 Point-LIO 或实车验证。
- 部署：用户确认后，先停车撤权，替换 `ROSCAR-main-20261214` 的 `runtime_node.py`（源码与 install）和 `run_demo_runtime.sh`，重启 `roscar-robot.service`。备份 `~/ROSCAR-backups/auto-relocalize-20261224-114101`。启动后参数为 true、`/robot/state.auto_relocalize=true`，预热后从 11:41:46 起约 15 秒定位成功，保持 DISARMED。真实跑飞后的自动恢复尚未发生过。

## 2026-12-24 监控台卡顿：低优先级订阅者丢包（已部署）

- 现象：监控台的小车和雷达最长 10–20 秒才更新。Mac 服务约 2 ms 返回，SSH 控制通道正常，车内 `/tf` 延迟约 0.1 秒。
- 原因：Foxglove 桥 nice 19、录制 nice 15，CPU 忙时来不及收包。桥的 UDP 接收缓冲堆到 7 MB，`/tf` 到网页时已旧约 10 秒；本机回环约 10 万包/秒、每秒丢约 1.9 万包，推断为可靠传输反复重发。先试 nice 5，无效。
- 改动：`run_demo_runtime.sh` 的桥和 `record_navigation_run.sh` 的录制都改为普通优先级。只重启了桥和录制，未重启 `roscar-robot.service`；每次都先确认车静止、无任务。旧桥不响应 SIGTERM，用 SIGKILL 结束。旧脚本备份 `~/ROSCAR-backups/run_demo_runtime.sh.20261224`。
- 结果：网页收到的 `/tf` 0.8 → 15.9 Hz、`/scan` 4.4 → 9.5 Hz；丢包约 1.9 万 → 750/秒，CPU 空闲 9% → 30%。导航 ready 占比（25 秒对照）：桥 nice 5 为 88.9%，nice 0 为 97.8%；录制也改后 30 秒为 93.4%。均为车静止时测得，行驶中未验证。
- `nav-20261224-105500` 录制不完整（`/tf` 4.2 Hz、最长缺 8.9 秒），无行驶内容；新录制从 11:08 开始（`nav-20261224-110826`）。
- 通过：`tests/test_demo_entrypoints.py` 7 项、脚本语法检查。

## 2026-12-24 首次试跑前：录制中断与网页控制延迟

- 录制 `nav-20261224-104538` 在 10:49:56 被 SIGABRT 终止，共 254 秒，数据完整（quick_check ok），没有行驶内容。终止时刻正在用脚本读取同一个 sqlite 文件，推断为数据库锁导致录制程序异常。录制期间不要读取正在写入的 db3，看状态用 `status` 或直接订阅话题。已重新开始录制。
- 急停为重启前保留的锁存（`persisted_estop`），不是网页断线造成；断线只触发普通停车。用户已自行复位。
- 车上未检测到手柄接收器，`/joy` 无数据。
- 用户关闭了车端 Wi-Fi 省电（重启后恢复）。ping 平均 15–18 → 13–14 ms，最高仍为 81–115 ms，尖峰没有改善。网页虚拟摇杆 160 ms 无输入即停车，仍可能中断。

## 2026-12-24 提速与转弯改动装车（未实车行驶）

- 按用户“直接上 0.50”的决定，把 `deploy-nav-050.tgz`（sha256 abd60bf8…）装到 `ROSCAR-main-20261214` 并重启 `roscar-robot.service`。安装前 guard 为 ESTOP，车空闲。
- 核对：预期外的差异只有 `relative_motion.yaml` 一行注释；车端 `cloud_map_recorder.py`、`mapping_resume.py` 仍为旧版，未动。被替换的文件没有车端独有改动。
- 车上读回：前进 0.50、倒车 0.30、角速度 0.50，guard 上限 0.52、反应 1.35 s，路径检查开启，规划半宽 0.16 m，等待服务 20 s。启动后导航已预热，未定位，急停锁存保留，未授权。
- 备份 `~/ROSCAR-backups/nav-050-20261224-104111`；回退 `bash ~/deploy-nav-050-20261224/car.sh rollback <备份目录>`。
- 以上只证明程序和参数已装上，制动、转弯和 Jetson 上的规划耗时待实车行驶确认。

## 2026-12-24 转弯限速放开，规划轮廓收窄（未部署）

- 用户反馈转弯太保守。原因：限速预判量的是车头正前方的净空，且把半个车宽算了两次，车头朝向墙或人就降到 0.10 m/s。
- 改动：预判改看规划弧线上的净空，实际指令再按当前舵角核对能否停下（`mppi.py`、`speed_profile.py`、`velocity_adapter.py`）；侧向加速度上限 0.16 → 0.25 m/s²。motion_guard 未改。
- 约 0.6 m 宽的门口（`room`）新旧代码都卡住。原因是 Nav2 轮廓比 guard 检查的车身每侧多 4 cm。`navigation.launch.py` 新增 `path_clearance`，由 `NAV_PATH_CLEARANCE` 传入，开启时轮廓收窄 2 cm。改后跑一趟到达，但换向 9 次，仍慢。
- `nav2.yaml` 的 `wait_for_service_timeout` 1 → 20 秒：启动慢时 bt_navigator 会永久放弃，每个目标都被拒。
- 仿真对比见 `docs/MID360导航接入.md`“动态速度与换向”。最终代码九个场景各一趟，均到达、无接触。
- 通过：navigation_bringup 与 motion_guard 共 189 项、ci_unit_tests、结构检查；运行时测试 启动参数（新增轮廓检查）、MPPI 两档、RPP、横摆上限、贴墙、绕行、等障、数据中断、阿克曼、方向检查四种、导航栈、代价地图、手动接管、换挡两种、导航手柄、扫描恢复、运行时管理、切换 `--map-actions`、`test_demo_entrypoints`。
- 部署包重建：仍是 13 个文件，另在车端 `scripts/run_demo_module.sh` 加一行 `path_clearance`，保留该文件其余内容。断网容器演练通过：已授权时拒绝、失败自动还原、安装、手动回退，还原后哈希一致。systemctl 与 guard 状态为模拟，车端尚未安装。

## 2026-12-24 仿真网页改三维，更正堵路场景（未部署）

- 用户反馈网页太抽象。`page.html` 改为 WebGL 三维画面，无外部依赖：真实车模（车轮转动和舵角按车速、角速度推算）、按地图立起的墙、人形行人、影子、规划路径和雷达点，俯视图留作小地图。`web3d.py` 在启动时由车模、地图和点云生成网格。墙和地面颜色为示意。
- 更正：原 `closed` 场景两人之间留了约 1 m，车从中间穿过，没有测到堵死，改名 `gap`。新 `closed` 用四人堵死走廊。
- 结果（前进 0.50、倒车 0.30、最大转向 0.84）：堵死两趟 28.2、28.9 秒，停车等待，人离开后 1.8、1.2 秒自己起步；突然有人两趟 30.7、30.2 秒；绕过站立的人 18.6 秒。均到达、无接触。
- 未解释：绕人场景有一趟目标没有被导航接收，车原地 30 秒未动。连发 60 个目标、停车重新授权再发 31 次均未复现。桥接已加目标投递记录。
- 仅本机仿真，没有改车端程序和部署包。

## 2026-12-23 动态速度、倒车提速与换向横跳修正（未部署）

- 用户反馈：倒车慢、被挡后规划慢、反复横跳，要求接上动态速度。先在仿真场地量，再改。
- 动态限速原已接好，被 0.18 m/s 上限压住。仿真上限改为前进 0.50、倒车 0.30 m/s，停车模型改用 12-17 实测余移（反应 1.35 s、减速 0.30 m/s²）。
- 横跳原因：规划只要换向 1 次，执行时换了 3–7 次。换向点附近局部路径只剩一点，适配器给零；MPPI 低速时正反样本相消，指令在 ±0.02 m/s 间翻转；guard 每次换向固定等约 2.8 秒。
- 改动：新增 `navigation_bringup/maneuver.py`（倒车段和急转沿规划弧线走）；guard 在路径检查下按车轮实测停住结束换向等待；限速预判改用 guard 的停车距离；失败后清实时障碍并 0.4 秒重试；路径检查 2 Hz；进展判定 5 秒；舵角按车速放开。参数、原因和对比表见 `docs/MID360导航接入.md`“动态速度与换向”。
- 发现幽灵障碍：1° 扫描在 5 m 外漏扫 5 cm 格子，人离开后残留，目标落在其中时每次规划耗满 2 秒并失败。
- 仿真结果：直行 13 m 96 → 32 秒，掉头 68–83 → 18–20 秒，突然有人 66 → 31 秒。最终代码 13 趟均到达、无接触。
- 仿真工具：可并行两套，新增 long、stepin、closed 场景和换向、站立指标；去掉 FIELD_BEFORE；滑行距离改按实测。
- 通过：navigation_bringup 144 项、motion_guard 23 项、ci_unit_tests、结构检查；运行时测试 guard 方向检查四种、手动接管、等障、绕行、贴墙、阿克曼、MPPI 两档、RPP、横摆上限、导航栈、代价地图、换挡两种、导航手柄、扫描恢复、运行时管理、切换 `--map-actions`。
- 未解释：数据中断测试 5 次中 1 次在 60 秒内未到终点（停在 x=3.93，状态正常），同样负载下重跑未复现，走的是 RPP。横摆上限测试在整机卡顿时出现过一次 0.519（上限 0.5）。
- 部署包（车未开机，尚未安装）：`artifacts/deploy-nav-050/`，用户决定直接用前进 0.50、倒车 0.30 m/s。`car.sh check|install|verify|rollback`：核对车端差异、要求未授权、备份、替换 13 个文件（src 与 install）、由现有私有安全配置生成 `safety_nav_050_20261223.yaml`、改 robot.env 三项（两个速度、安全配置路径）并重启；中途失败自动还原。不清急停、不授权。
- 底盘驱动把角速度硬限在 0.50 rad/s，因此 guard 上限取 0.84（指令 0.50），不用 0.85。仿真默认值同步改为 0.84，12-24 用 0.84 重跑了有阻挡的场景。
- 断网容器中用旧版代码演练：已授权时拒绝、服务起不来自动还原、安装、手动回退，还原后文件和 robot.env 哈希一致。systemctl 与 guard 状态为模拟，不代表车端安装成功。
- 附带变化：车端已开手柄高速档，导航加载时手柄不再被限在 0.20 m/s，高速档可到前进 0.50、倒车 0.30 m/s。

## 2026-12-23 文档同步当前导航路线

- README 新增“导航技术路线”，状态更新到 12-23。同步 MID360 导航接入、交接文档、整车操作、实机调试计划、架构、路线图、导航与自动绕障说明和 navigation_bringup 包说明。
- 改掉的过时内容：MPPI 只做过零速待机、制动未确认会阻止授权、手柄断流修复未部署、导航只走前进路线、雷达离地 8.6 cm，以及 README 和 AGENTS 中 ROSCAR-current 的旧指向。
- 车端数值取自已有部署记录，本次没有连车核对，没有改代码。雷达地面可见起点约 2 m 为几何推算。

## 2026-12-23 仿真场地与脱困触发修正（未部署）

- 新增 `scripts/run_field_sim.sh` 与 `scripts/field_sim/`：由当前拼接地图和点云生成 Webots 场地（26.9×13.9 m），容器内运行车端导航程序。用法和不含项见 `docs/MID360导航接入.md`。
- 可信度核对：扫描与地图投影误差中位数 1.8 cm。掉头到朝向目标，录包约 53 s，仿真（新版）55、53、42 s。
- 仿真发现脱困的缺陷：轮廓离墙 3.75–6.25 cm 时规划失败，但未到触发线，车一直不动。`escape.py` 的触发线与脱困线统一为 1.25 格。修正后贴墙场景 2 次均到达，用时 34、32 s。
- 旧行为（`FIELD_BEFORE=1`）对比：掉头一次 48 s，一次 75 s 内未完成；连同贴墙一趟，Failed to make progress 合计 19 次。贴墙一次 46 s 到达，未复现实车的长时间卡住。样本少，10 s 判定的收益仍须实车确认。
- 仿真中修正的失真：雷达安装转角漏算；虚拟机校时回拨；扫描与坐标同时到达时 Nav2 坐标更新停住（改用录包延迟和车端 UDP 配置后未再出现，根因未逐一隔离）。
- 启动时出现过一次 guard 未发现 /chassis/cmd_vel 发布者、一次运行测试报 /cmd_vel 发布者缺失，重启或重跑后正常，原因未查明。仿真启动已改为依次进行。
- 通过：navigation_bringup 138 项（容器），`--wall` 单独重跑 2 次，ci_unit_tests，结构检查，场地测试 4 项。均非实车验证。

## 2026-12-23 贴墙脱困与掉头进展判定（未部署）

- 新增 `navigation_bringup/escape.py`；`goal_navigator` 在同一位置连续两次失败且轮廓贴障碍时慢速退开，`velocity_adapter` 只在目标有效、已授权、状态新鲜时发出，限 0.08 m/s；控制台显示原因。
- MPPI 进展判定由 4 s 改为 10 s。录包显示 18:24:12、18:24:21 两次都在车刚起步时被 4 s 判定打断。10 s 能否完全避免，须实车确认；把转角计入进展对录包几乎无改善，未采用。
- 录包回放：366 帧代价地图中只有 18:21:14–18:23:02 的 71 帧判为贴障碍，方案为倒车 0.075–0.10 m。
- 仿真（真实 Nav2，断网 Humble 容器，guard 用路径检查）：`test_obstacle_wait_navigation_runtime.py --wall` 关闭脱困时规划失败 28 次、车不动；开启后退 0.10 m 并到达目标。guard 用整块区域检查时倒车被拦，车保持停止。
- 通过：navigation_bringup 137 项单测、ci_unit_tests、控制台与入口 25 项、启动参数、等障/绕行/数据中断、阿克曼、路径检查、MPPI 两档与 RPP、横摆上限、导航栈、桥接、代价地图、运行时管理、导航手柄、换挡、切换 `--map-actions`。换挡 `--hold` 并行时失败一次，单独 5 次均通过。
- 切换默认场景仍失败（manual_publisher_conflict），改动前代码结果相同，为已记录的旧问题。
- 部署时替换：navigation_bringup 的 escape.py（新文件）、goal_navigator.py、velocity_adapter.py、mppi.py、launch/navigation.launch.py。

## 2026-12-23 实车录包 nav-20261223-181726 分析

- 录包 18:17:33–18:26:54，已拷至 `artifacts/nav-run-20261223/`，SHA-256 与车端一致。两个目标到达，第三个 (7.36,-2.88) 剩 3.7 m 时用户在网页点了急停，非故障。
- 18:19:51 定位数据晚到，保留授权和目标，约 1 s 后自动继续并到达：自动恢复首次实车生效。
- 10 次 Failed to make progress：MPPI 配置为 4 s 内净位移 0.06 m（`mppi.py`），换向等待常占其中 37–62%，掉头挪车被误判并反复重规划。
- (-7.6,-1.2) 停约 100 s：走廊中有地图外物体，车从物体与墙之间穿行，停下时规划轮廓一角压到墙的一格。18:22:40 前物体已离开，仍持续报 Starting point in lethal space。18:23:02–18:23:04 位姿移动约 0.17 m 而速度指令为零、轮速几乎为零，判断为被人挪动后才恢复，不是自动脱困。
- (2.3,-0.25)：地图外物体出现在车头左前约 0.3 m，车停下后倒车绕行成功。

## 2026-12-23 普通故障停车后自动继续

- 现场：17:48 起实车导航，到达 (-4.75,-2.98) 和 (-10.20,-0.38) 两个目标，前往 (7.22,-3.02) 途中三次“找不到路”。17:52:29 第三次规划用时约 2.07 秒，速度适配器的首次规划等待上限为 2 秒，超时后发出无效时间戳，guard 锁存 request_timestamp。当时车静止。
- 规划失败原因：用故障后取回的代价地图离线重放，16 条全部成功，最慢 0.023 秒，规划表 20/10/5 m 无差别，不是提速改动造成。在车前约 0.9 m 放直径 0.5 m 障碍时 8 条全部失败，放在更远两处均可绕行。推断当时近处有人或物，没有录包，不能确定。
- 内核日志：手柄 USB 17:44:35 断开，到 17:54 取日志时没有重连记录。这趟行驶期间手柄很可能不在线，此前“手柄 17:20 后没再断过”的说法不对。断开原因未查明。
- 用户要求锁车后能及时自动恢复。guard 新增 auto_resume（Demo 用 DEMO_AUTO_RESUME，默认 true）：指令、雷达、轮速、TF 或发布者短暂缺失时输出零速、保留授权，恢复后继续，原因写入 /control/state.holding。急停、B、模式切换、第二个 /cmd_vel 发布者、配置错误、来源自报故障（零时间戳）不变。
- 导航：blocked_wait_s 大于 0 时，输入缺失不再取消目标，报 waiting_for_inputs 并停车，120 秒无进展放弃。恢复位置与停车前相差超过 0.5 m 或 0.5 rad 时报 localization_jumped 并停。速度适配器 hold_on_gap 用新鲜零速代替无效时间戳。
- 手柄：断流先输出零，1 秒内恢复且仍按住 LB 直接继续，1–5 秒需油门回空挡，超过 5 秒撤权。读取进程崩溃后的自动重启仍未做。
- 验证（Humble 容器，非实车）：navigation_bringup 106 项、纯 Python CI 通过。真实 Nav2 合成车行驶中分别中断雷达、定位和车轮数据 3 秒以上，均停车，恢复后 0.7 秒续行，同一目标和授权到达。绕障、等人、方向保护五种组合、MPPI、角速度、阿克曼、手柄、调度、模式切换、启动参数回归通过。test_navigation_bridges 并行时失败一次（目标数据过期），单独重跑通过。
- test_navigation_gears_runtime 在旧代码上同样失败：手柄消息缺时间戳，补上后仍受虚拟机校时影响，改用稳定时钟后 6 次全过，Demo 设置（--hold）1 次通过。test_navigation_stack 与 test_costmap_live_obstacles 也通过。
- 更正：17:48–17:52 的行驶没有录包，录制在 17:43 被停止。已有三段录包均无自动导航行驶（最多为手柄试动约 0.1 m）。文字日志显示 8 次 Failed to make progress，其中 3 次在 (-6.3,-0.8)、至少 4 次在 (-9.5,-0.8) 附近，原因不明。
- 部署：经用户授权，18:16 替换 motion_guard、navigation_bringup、gamepad_teleop 共 8 个文件（src 与 install）和 scripts/run_demo_guard.sh，SHA-256 一致，备份 ~/ROSCAR-backups/auto-resume-20261223。18:16:47 重启，18:17:17 导航预热完成，guard auto_resume、适配器 hold_on_gap 为 true，IDLE/DISARMED。18:17:26 开始录制 nav-20261223-181726（30 分钟），已确认文件增长。此时车上没有识别到手柄。自动恢复尚未实车验证。
- 数据：今天三段录包和日志存于本机 artifacts/car-data-20261223、artifacts/nav-flicker-20261223，录包 SHA-256 与车端一致。

## 2026-12-23 网页车位闪烁

- 现象：定位成功后网页车位反复消失。停录制后 30 秒内仍消失 3 次，当时导航 ready、LIO ok，只有 /tf 到网页超过 1.2 秒的显示时限。车端 ready 本身要求定位 TF 不超过 0.5 秒，因此不是定位丢失。/tf 迟到的底层原因未查明，录包中 /tf 也只收到约 2 Hz、延迟中位约 10 秒，而同进程的 /navigation/lio_odom 约 9.5 Hz（录制进程优先级低，数值含其自身延迟）。
- 改动（仅 Mac 网页）：车端 ready 新鲜时保留最后车位，最长 6 秒，超过 1.2 秒在坐标旁显示延迟秒数；车端未就绪或状态过期仍按 1.2 秒隐藏。重定位结束时清掉旧 TF，不把旧位置当成结果。
- 另有真实的 ready 闪断：录包 244 秒内 8 段，都在 17:39:47–17:41:06，与在车端启动 ROS 查询工具的时间接近；之后 155 秒没有。重启网页后约 2 秒也出现一次。推断是新节点或新连接接入时 CPU 和通信突增，具体哪项输入超时没有直接记录。行驶中出现会停车，尚未处理。
- 验证：test_nav_console 18 项通过。实车静止连续采样 45 秒，除重连后的那一次外未消失。

## 2026-12-23 导航开机预热、定位复用已加载模块、规划器启动提速

- 起因：每次定位都会重启导航模块，规划器 configure 在车端要 40–60 秒。用户要求像预热一样提前加载。
- 规划器：耗时来自 Smac Hybrid 启动时计算的距离表（lookup_table_size 20 m）。用车端实际启动参数和拼接地图在 Humble 容器中对比 20/10/5 m，configure 为 4.0/1.1/0.4 秒。26 条路线（含往返 (7.15, −3.50)）全部成功，平均长度 11.37/11.38/11.40 m，最长规划时间 15/25/23 ms。改用 5 m。车端耗时按比例估计约 6 秒，未实测。
- 复用：模块在运行、非建图、所载地图文件与当前所选一致时，重定位只发布新位置并重新核对，不重启。失败原因属于重启可解决的几类时，自动重启再试一次，两次合计不超过 170 秒。核对标准不变。
- 预热：DEMO_NAV_PRELOAD 默认 true。开机完成后切到雷达 guard 并加载导航，保持 IDLE/DISARMED、未定位，可被任何请求打断。代价是空闲时 CPU 和耗电增加，手动驾驶从开机起就使用导航的速度上限（本机私有配置为 0.2 m/s，相机 guard 下为 0.5 m/s）。显式 IDLE 或跟随卸载后不再自动预热。
- 换地图仍要求先退出模块：曾尝试在预热状态下允许换图，但网页会继续显示旧图，点选的位置可能对错地图，已撤回。
- 验证：test_demo_nav_follow_switch --map-actions 新增复用、失败重启一次、不可解决原因不重启、地图变更重启、预热不授权、预热被手柄接管打断。test_nav_gamepad_runtime、test_demo_runtime_manager、test_nav_estimate_launch、test_costmap_live_obstacles、test_mppi_yaw_overshoot、test_obstacle_wait_navigation_runtime 两种场景、test_demo_entrypoints 和 ci_unit_tests 通过。定位程序在这些测试中由替身代替，真实点云配准复用只核对了代码。
- 部署：12-23 17:37 经用户授权替换 runtime_node.py、switching.py、nav2.yaml、global_relocalize.py（src 与 install）和 scripts/run_demo_runtime.sh，旧文件在车端 ~/ROSCAR-backups/nav-preload-20261223/，重启 roscar-robot。实测规划器 configure 8.8 秒（此前 58–60 秒），重启后约 48 秒导航全部激活，保持 IDLE/DISARMED、未定位。17:39:22 网页位姿定位直接复用已加载模块，7 秒成功，未重启导航。

## 2026-12-23 手柄 USB 断开与导航启动等待

- 17:15:28 手柄 USB 接收器断开，gamepad 输入容器在 SDL 内段错误（joy::Joy::eventThread → strdup(NULL)）退出，不会自动重启，手柄失效。用户重插后，17:19:55 经授权重启 roscar-robot，17:20:21 起约 55 秒内 /joy 47 Hz、最大间隔 28 ms，LB+START 接管成功。17:19:31、17:20:17 又各断开一次，17:20:26 重连后到 17:23 未再断开，断开原因未定。掉线后自动恢复尚未实现。
- 17:21:18 网页位姿定位没有再误判静止，79 秒后因 navigation_not_ready 失败。规划器 configure 用了 60.3 秒，导航在放弃后约 2.3 秒就绪。历次 configure 为 40–60 秒，原来的 45 秒等待余量不足。录制进程当时约占 0.37 个核心，已停止。
- 改动：等待导航就绪由 45 秒改为 75 秒，定位程序总时限由 100 秒改为 125 秒，仍在控制台 180 秒之内。ci_unit_tests 通过。
- 部署：经用户授权只替换车端 global_relocalize.py（src 与 install），未重启服务，每次定位会重新加载它。旧文件在 ~/ROSCAR-backups/nav-ready-wait-20261223/。车端 runtime_node.py 的总时限仍是 100 秒，尚未替换。

## 2026-12-23 定位不再把消息晚到当成车动了

- 现象：17:07:30 网页指定位置后定位开始，31 秒后以 stationary_disarmed_required 取消。录包显示期间 /odom 速度一直为 0，guard 一直 DISARMED/IDLE。
- 原因：run_localization 每 0.05 秒要求轮速 0.3 秒内、guard 状态 0.5 秒内有新消息，单次不满足就取消。导航启动时 CPU 很忙，录包中 /odom 最长间隔 1.7 秒（录制进程 Nice 15，自身也可能延迟；取消瞬间具体是哪条超时没有直接记录）。
- 改动：按用户意见去掉定位过程中的消息时效门限，只在真的动了（轮速消息显示运动，或轮式里程计位置偏移超过 5 cm）或授权状态改变时取消。消息长期中断由定位程序处理，它确认位姿时仍要求雷达、里程计、guard 和导航状态都是新的，超时即失败。开始定位前的静止确认不变。global_relocalize 搜索完成后的一次性检查改为最多等 3 秒新消息，位移检查不变。
- 验证：新增策略单测；test_demo_nav_follow_switch --map-actions 增加两例，轮速中断 1.7 秒时定位继续并成功（同一时刻旧条件不成立），轮子转动时立即取消。test_nav_gamepad_runtime、test_demo_runtime_manager、navigation_bringup 单测和 ci_unit_tests 通过。均为合成 ROS。
- 部署：12-23 17:14 经用户授权，车端停着、未授权时替换 runtime.py、runtime_node.py、global_relocalize.py（src 与 install 各一份），旧文件备份在车端 ~/ROSCAR-backups/relocalize-stale-20261223/，重启 roscar-robot。重启后 IDLE/DISARMED，手柄有数据，录制未中断，电压 11.67 V。修复后的定位尚未在实车上跑过。
- 录制中断：17:09:01 录制进程以 database is locked 退出，因为排查时用 SQLite 直接读取了正在写入的录包。17:05:33 到约 17:08:59 的数据保留（约 17 MB）。随后重新开始录制，脚本注明须先停止再读取。
- test_mid360_relocalization 在本次容器中未能运行（small_gicp 未在其中构建），该测试不覆盖本次改动。

## 2026-12-23 导航转向指令为轮速超调留余量

- 问题：12-22 返程右转时轮速反馈 v=0.167、yaw=-0.521，超过 guard 上限 0.5 并锁存。先前“把上限降到 0.42”的建议无效：导航指令已受 0.5 m 转弯半径约束，0.18 m/s 时最多 0.36 rad/s。超出来自实际转弯比指令急，那次折算半径约 0.32 m，超调至少 1.45 倍。当时没有录包，指令值未直接测得。
- 数据：重算 12-17 的 5 份实车录包。稳态右转的曲率中位数比指令大 10–16%，p95 约 3.2 /m（半径 0.31 m），左转基本准确。指令曲率不超过约 2 /m 时，轮速与最近 1 秒最大指令之比 p99 为 1.24，最大 1.68（1926 个样本，手动驾驶）。
- 改动：MPPI wz_max 和速度适配器的角速度上限取 guard 上限的 1/1.68（0.5 → 0.298 rad/s）。适配器等比缩小线速度，最急弯保持 0.5 m 半径，速度由 0.18 降到约 0.149 m/s。guard 上限不变。路线停车检查的最大曲率由 1/0.35 收紧为 1/0.30，此前会把实测的 0.32 m 急弯按 0.35 m 估算，扫过区域偏小。
- 验证：新增单元测试与 tests/test_mppi_yaw_overshoot.py（真实 Humble MPPI、右转直角弯、按 1.68 倍超调）。新限制 5 次均到达，轮速最高 0.437，耗时与旧限制相同（约 15 s）。旧限制在该仿真中也没有越线，因此仿真只证明能正常转弯，没有复现实车故障。仿真中两种限制都会切弯约 0.35 m（空代价地图）。
- 回归：MPPI 两档、方向保护、启动参数和 ci_unit_tests 通过。test_obstacle_wait_navigation_runtime 曾连续失败 4 次，guard 失去授权，故障原因没有抓到；重启容器后两种场景共 12 次全部通过。该测试不走这次改动的代码，按未查明的偶发失败记录。
- 部署：12-23 16:59 经用户授权，车端空闲、静止时替换 mppi.py、navigation.launch.py、safety.py（src 与 install 各一份），旧文件备份在车端 ~/ROSCAR-backups/yaw-limit-20261223/，重启 roscar-robot。用车端安装包和私有安全配置计算，guard 上限 0.5、指令上限 0.298、停车检查半径 0.30 m，启动文件可加载。重启后 IDLE，电压 11.93 V，未检测到手柄。
- 未实车行驶验证，导航模块重启后尚未加载。

## 2026-12-22 导航录包脚本

- 新增 scripts/record_navigation_run.sh（start [分钟] / stop / status）：只订阅，最低优先级，默认 30 分钟、最长 60 分钟自动停止，剩余不足 5 GB 时拒绝，用 SIGINT 正常关闭数据包。录控制、速度、里程计、扫描、TF、路径、代价地图、行为树和日志，不录原始点云。
- 车端脚本与数据放在 ~/ROSCAR-recordings/，没有改运行目录或服务。静止试录 16.6 s：3.9 MB、3808 条，ros2 bag info 正常。行驶中的录制尚未验证。

## 2026-12-22 障碍高度修复后的实车导航

- 由用户操作，日志事后读取，没有录包。13:21 从上次位置自动定位成功（60 s）；车挪动后，网页指定位姿一次失败（registration_not_confirmed）、一次成功（95 s）。
- 13:26:46 从 (3.57, 0.06) 出发，13:28:11 到达 (-5.01, -3.08)，约 85 s，途中两次重试。经过了上次卡死的位置。13:29 回读，全局代价地图里静态图以外的障碍为 807 格，修复前为 0。
- 13:28:29 返程目标 (6.00, -0.02)，13:28:48 guard 锁存 wheel_feedback_outside_clearance_model：轮速反馈 v=0.167 m/s、yaw=-0.521 rad/s，上限 0.5。MPPI 的 wz_max 同为 0.5，guard 对线速度反馈留了余量，对角速度没有。尚未修改。
- 日志与代价地图快照存本机 artifacts/nav-stuck-20261222/（不入 Git）。

## 2026-12-22 全局代价地图看不到实时障碍，导航贴障碍卡死

- 现场：定位、授权、导航均成功，车从 (3.82, 0.02) 行驶到 (-2.14, -0.52) 后停住。guard 为 ARMED_MANUAL/clear，没有拦车。MPPI 连续报 Optimizer fail to compute path，每约 1.2 s 重试，120 s 后 goal_failed:path_blocked。车左侧 0.25–0.4 m 有地图上没有的实物，边缘点跳到 0.16–0.25 m，碰到 Nav2 车身轮廓（半宽 0.176 m），所有候选轨迹都判为碰撞。
- 根因：nav2.yaml 的障碍层没有配置高度上下限，Nav2 默认都是 0，只接受 z 恰好为 0 的点。车端实测 map->odom 的 z=0.067 m 且有小倾角，雷达点变换到 map 后全部被丢弃。车端参数回读为 0/0；全局代价地图里静态图以外的障碍为 0 格。规划器因此一直不知道地图外的障碍，不会提前绕开。局部代价地图在 odom 系，z=0，不受影响。
- 改动：nav2.yaml 两个代价地图的障碍层和 scan 源显式设高度 -2～2 m。雷达点此前已按离地高度切片，不会引入地面。
- 验证：新增 tests/test_costmap_live_obstacles.py，用真实 planner_server 和车端记录的 TF：默认配置标记 0 格（复现），新配置 200 格，障碍离开后清零。断网容器中 navigation_bringup 92 项、launch 参数、绕行与等待、阿克曼换向、方向保护两种配置通过。
- 部署：用户授权后，13:18 替换车端 nav2.yaml（源码与 install 两处，sha256 5fffb9be）并重启 roscar-robot.service，旧文件在车端 ~/ROSCAR-backups/costmap-height-20261222/。重启后 IDLE/DISARMED，输出为零，地图选择与上次位置保留。没有启动导航模块，全局代价地图实车标记障碍与绕行尚未验证。电压 10.25 V。

## 2026-12-22 控制通道断线后不重连、显示旧地图

- 现场：车断电充电后重新开机，网页显示旧图，定位不可用。车端选择仍为 indoor_outdoor_both_doors_edited。原因在 Mac 控制台：SSH 控制通道随车断电退出，只启动一次、不重连；没有车端选择时退回 Mac 默认的 map_20261211_181052_final。
- 改动（仅 Mac 端 link.py、server.py、app.js）：控制通道每 3 秒自动重连；新连接收到首个 ticket 前拒绝发送，避免指令滞留后延迟执行；记住最后的车端选择，未知时不显示地图；启动时车未开机则连上后自动补取车端地图；提示定位不用先开导航。不自动恢复手动接管。
- 验证：tests/test_nav_console.py 17 项（新增重连与地图回退两项）、ci_unit_tests、git diff --check 通过。真实车端待机未授权时，中断 Mac 侧 SSH 后约 5–6 秒恢复，期间地图保持拼接图，车端只有一个 relay。没有改车端文件、重启车端服务或运动。

## 2026-12-22 记住上次位置，未定位时不授权导航

- 现场：重启后用户未定位直接按 LB+Y。导航模块刚开始加载，负载约 13.7，授权成功后 guard 锁存 request_timestamp，导航同时为 ready=false。速度适配器在授权后没有记录无效请求，推断是请求延迟超过 0.5 s，没有直接测得延迟。runtime 开机时 localization_required=false，允许了这次授权。
- 改动：已配置地图时，开机和导航模块卸载后 localization_required=true。goal_navigator 在 runtime 确认定位、各输入新鲜时，把位姿写入 ~/.local/state/roscar/last_pose.json（移动 5 cm 或转 2° 才写，附地图文件标识）。未定位时申请 NAVIGATION：有该位置就后台重定位，不授权，成功后再次申请才授权；没有则返回 relocalization_required 并播报。未定位时轮速累计移动 0.3 m、或配准不确认即删除该位置。guard 处于 FAULT/ESTOP 时重定位直接返回 guard_reset_required。跟随后可以直接重定位，会先停车并卸载相机模块。
- 一并修复：全局重定位的 worker 一直用 robot.env 的 NAV_MAP，没有使用网页选择的地图。车端当前 NAV_MAP 是 map_20261211_181052_final，所选为 indoor_outdoor_both_doors_edited，已在车上核实。此前走廊全局搜索失败的结论受此影响，不能单独归因于走廊相似。
- 验证：断网 Humble 容器：test_demo_nav_follow_switch --map-actions（新增：无位置拒绝、上次位置不确认后删除、确认后仍不授权、再次申请才授权、移动后忘记）、test_demo_runtime_manager、test_demo_gamepad_runtime、test_nav_estimate_launch、nav_console_ros_check，以及 navigation_bringup 102 项、demo_motion 36 项、roscar_api 13 项通过；本机 ci_unit_tests 通过。均为合成测试。
- 部署：用户确认后，在车静止、guard FAULT/IDLE 时停服务，替换 runtime_node.py（sha256 前缀 7f3c8f06）、switching.py（892aad31）、goal_navigator.py（c4809d24）、navigation.launch.py（7488b39f）、phases.py（49cdf262）的源码与 install，新增 last_pose.py（c1580eb4）。旧文件备份在 ~/ROSCAR-backups/last-pose-20261222/，新增文件列在其中的 NEW_FILES。重启后服务与 camera guard active，localization_required=true、last_pose=false，解析到的地图为 indoor_outdoor_both_doors_edited，/cmd_vel 单一发布者且输出为零。核对时用户已用手柄接管（ROS_CONTROL）。首次手动定位、位置记录和自动定位尚未实车验证。
- 边界：断电或手推抬动时轮速无记录，无法察觉车被搬动，只能靠配准和 1.0 m、20° 容差。相似走廊仍可能误配，授权前须看地图核对。

## 2026-12-22 导航停车保护改为检查实际路线

- 现场：窄通道内网页发目标后车不动。Nav2 有路径和速度请求，约 0.03–0.09 m/s，guard 最终输出全为零，原因交替为 requested_direction_blocked、stationary_near_obstacle。原方向保护按配置最高车速和最大转向取矩形，0.20 m/s 时要求前 0.69 m、两侧各 0.51 m；通道内两侧回波离车中心最近约 0.4 m。上限降到 0.10 m/s 时 151 帧仍全部被拦，因此上午的降速配置不能解决窄通道。
- 10:46:50 另有一次 localization_tf_stale，速度适配器发零时间戳，guard 锁存 request_timestamp。当时负载约 14，正逢本机启动只读采样，采样可能加重了负载。导航时不再运行这类采样。
- 改动：motion_guard 新增 path_clearance（默认 false，需方向保护和后轴位置），检查车身沿当前请求、轮速反馈、最近 0.5 s 已发指令及转向过渡各弧线到停下为止扫过的区域，四周加 margin_m。扫描、轮速、时效、换向等待、授权与急停逻辑不变。NAV_PATH_CLEARANCE 经 run_demo_guard.sh 传入，仅 lidar profile 生效。
- 现场 151 帧离线核算（后轴 x=-0.07）：直行与倒车 0.10、0.18 m/s 全部放行；0.10 m/s、0.2 rad/s 左转 135 帧、右转 151 帧；0.18 m/s、0.36 rad/s 左转 0 帧、右转 92 帧。
- 验证：motion_guard 单测 31 项，含 1500 组随机障碍与独立运动积分核对，放行的均未碰到车身。断网 Humble 容器：方向保护五种组合、手柄越权、扫描恢复、请求调度、导航启动参数、模式切换地图动作通过；本机 ci_unit_tests 通过。均为离线或合成测试。
- 部署：用户确认后，在车静止、guard FAULT/IDLE 时停服务，替换 motion_guard 的 node.py（sha256 前缀 79fcc0b9）、safety.py（f31f8625）、navigation_guard.launch.py（11362a35）的源码与 install，以及 run_demo_guard.sh（b96c310f）。私有 robot.env 增加 NAV_PATH_CLEARANCE=true，safety_nav_020_20261222.yaml 增加 directional_rear_axle_x_m: -0.07。旧文件和旧配置备份在 ~/ROSCAR-backups/path-clearance-20261222/。先在隔离域 199 用真实配置构造 guard 成功，再启动服务。启动后 IDLE/DISARMED，camera guard，/cmd_vel 单一发布者且为零，网页控制台已连接。lidar guard 要加载导航后才启动，新检查尚未在实车导航中运行。回退：NAV_PATH_CLEARANCE=false 后重启服务。
- 边界：减速度 0.114 m/s² 是低速滑行估计；车身框 0.34 × 0.22 m 以雷达附近为中心，实测车头在前 0.177 m，前向实际余量约 2.3 cm。从静止起步时不检查车轮上一次停留的转角。

## 2026-12-22 网页授权后找不到发车按钮

- 现场：网页定位成功（94 s，拖动位姿 (4.562, 6.661)，配准结果约 (4.57, 6.29)，位置相差约 0.37 m），LB+Y 授权成功，但选点后没有「确认导航到此点」。原因：Mac 端 server.py 在 /robot/state 的 generation 变化时清空全部栅格，授权本身就会改变 generation；导航地图是锁存话题，只发布一次，之后不再到达，网页退回「车端已选」副本并隐藏按钮，且不提示原因。
- 修复（仅 Mac 端，车端未改）：导航模块未变且不在建图时，模式切换保留 /map；模块变化时清除。导航就绪而缺 /map 超过 3 s 时退订并重新订阅。选点后不能发车时，预览框显示具体原因。新增两项单测，test_nav_console 15 项通过。重启 Mac 控制台后，网页收到实时 /map，发车条件满足。尚未发送目标，实车导航仍未验证。

## 2026-12-22 导航降速、位姿由车端保存、重定位中断原因可见

- 起因：全项目检查。导航巡航 0.50 m/s、Guard 上限 0.52 m/s、减速度 0.114 m/s²，前进停车包络四周约 2.07 m，室内会被 obstacle_in_stopping_envelope 拦住。人工位姿由网页 relay 进程锁存，重定位要先重启导航模块约 1 分钟，SSH 一断位姿就丢失，worker 会改用全局搜索。runtime 中止重定位时不写日志。
- 车端私有配置（用户同意）：新增 `safety_nav_020_20261222.yaml`，只把 max_linear / max_reverse 改为 0.20，车身、反应时间和减速度不变；robot.env 改 NAV_SPEED_MPS=0.18、NAV_REVERSE_MPS=0.18、NAV_SAFETY_CONFIG 指向新文件、DEMO_FOXGLOVE=true（用户要求恢复开机启动）。其余键未动，权限 600，备份在 ~/.config/roscar/backups/nav-speed-foxglove-20261222/。计算包络为前 0.69 m、后 0.30 m、两侧各 0.51 m。副作用：lidar guard 下手柄同样限 0.20 m/s。速度配置在下次加载导航时读取，Foxglove 在下次重启服务或开机时启动。
- 代码：runtime 订阅 /navigation/operator_pose 并保存 10 秒、只用一次，作为参数传给 worker；/robot/state 新增 operator_pose、localization_required、localization_error。relay 和 relocalize_at.sh 等 runtime 报告已收到同一时间戳后才调用 /robot/relocalize，否则报 operator_pose_not_received。每次撤销 ticket 都记录原因，重定位被中断时返回 cancelled_by_*；worker 的失败原因经 stdout 传回 runtime。manager.log 记录开始、耗时和失败原因。网页显示中文原因，定位未成功时标明不能授权导航，并禁用「导航授权」。
- 验证：本机 ci_unit_tests、check_project 通过，导航单测 97 项（容器）通过。断网 Humble 容器：test_demo_nav_follow_switch --map-actions（新增位姿保存、发送端消失、worker 失败原因、停车中断）、test_demo_runtime_manager、test_nav_estimate_launch、nav_console_ros_check（新增车端未收到位姿、等待时停车）通过；新速度配置通过 MPPI 限速检查，旧 0.50/0.30 搭配新 Guard 会被拒绝。网页三种状态用构造数据在浏览器核对。均为合成测试。
- 部署：用户确认后，在车 IDLE/DISARMED、轮速为零时停 roscar-robot.service，替换 runtime_node.py（sha256 前缀 581aa29d）、global_relocalize.py（963bb33b）的源码与 install，以及 relay.py（24ec5950）、relocalize_at.sh（6883e1fd），再启动服务。旧文件备份在 ~/ROSCAR-backups/pose-hold-20261222/。启动后服务与 camera guard active，IDLE/DISARMED，/cmd_vel 与 /chassis/cmd_vel 各一个发布者、输出为零，/robot/state 已有新字段，Foxglove bridge 随服务启动（8765）。Mac 控制台重启后显示小车在线、控制已连接。没有加载导航模块，低速配置、重定位新流程和实车导航尚未验证。
- 检查中另发现、未处理：续建地图的 mapping_resume.py 未部署，车端 cloud_map_recorder.py 与 main 不一致；test_demo_nav_follow_switch 默认场景仍失败（manual_publisher_conflict，旧问题）。

## 2026-12-21 网页重定位放宽位姿容差、控制台不再中途停车

- 部署等待修复后，用户网页重定位两次。第一次位姿 (4.603, 6.579, -90.2°)：Nav2 就绪后，small_gicp 收敛到实际约 (4.60, 7.00, -88°)，与给定位姿相差 0.42 m，超过 0.35 m，判 registration_not_confirmed。第二次 (4.634, 6.678)：控制台 relay 的 pending 超过 95 s，调用 halt()，向车端发 /robot/stop，runtime 因此中止重定位。halt 不记日志，网页只显示「手动会话已结束」。随后用户 LB+Y 被拒，原因是 relocalization_required。
- 已在车端执行 relocalize_at.sh 4.60 7.00 -88，即当时已收敛的位置：relocalization_ok，Global pose confirmed。车仍未授权。
- 修复（已部署）：global_relocalize 对人工位姿的确认容差改为 1.0 m、20°，全局搜索候选仍为 0.35 m、6°；small_gicp 仍须从该种子收敛并通过自身拟合门限。relay 的 pending 超时由 95 s 改为 180 s，覆盖模块重启约 60 s 加上 worker 最长 100 s。文档同步更新。验证：本机 ci_unit_tests、check_project 通过；断网容器域 197 的 nav_console_ros_check 通过，容差常量可导入。
- 部署：用户确认后，在车 IDLE/DISARMED、无导航任务时替换车端 global_relocalize.py 的源码和 install（sha256 前缀 b042dc5b）以及 relay.py（4c872fa8），旧文件备份在 ~/ROSCAR-backups/relocalize-tolerance-20261221/。重定位 worker 每次以新进程启动，不需要重启服务；重启 Mac 控制台后车端只有一个新 relay，网页显示控制已连接、已定位，车位 (4.61, 7.00, -88°)。

## 2026-12-21 指定位姿重定位等待 Nav2 就绪

- 用户在网页上用位姿 (4.559, 6.697, -88.4°) 重定位，返回 registration_not_confirmed。车端日志：重定位重启导航模块时 Point-LIO 段错误后被拉起。worker 在 671.5 s 发出位姿，12 s 后判失败；Nav2 生命周期却到 703 s 才激活。confirmed() 要求 /navigation/state ready，所以这次失败只是时间不够，与位姿无关。事后 small_gicp 已收敛到 (4.60, 6.99, -87.9°)，与用户给的位置相差约 0.3 m、0.5°，localization_health 约 16.7 Hz，nav ready。但 runtime 仍要求重定位成功后才允许进入 NAVIGATION。
- 修复：global_relocalize 发出初始位姿后，先最多等 45 s 让 /navigation/state ready，超时报 navigation_not_ready，再用原来的 12 s 和原判据（0.35 m、6°）确认。runtime 的重定位 worker 上限从 65 s 改为 100 s。全局搜索路径同样受益。判据没有放宽，不增加跳过配准的强制模式。
- 验证：本机 ci_unit_tests 通过；容器内 test_demo_nav_follow_switch --map-actions、test_demo_runtime_manager、test_global_match 通过。均为合成测试。
- 用户确认后部署：车端源码与 install 的 global_relocalize.py（sha256 前缀 089427ff）、runtime_node.py（8f48ce76）均已替换，旧文件备份在 ~/ROSCAR-backups/relocalize-wait-20261221/。先确认车速 0、/robot/stop，停掉临时 Foxglove 桥和网页控制台，再重启 roscar-robot.service。重启后服务和 guard 均 active，IDLE/DISARMED，camera guard，新 runtime 已加载 LOCALIZATION_WORKER_S。之后按 ROS 域 182 和 runtime 的 DDS 配置临时重开 Foxglove 桥（nice 19，不归服务管理），Mac 控制台连上，显示车端已选 indoor_outdoor_both_doors_edited。尚未实际重试重定位。

## 2026-12-21 网页控制台指定初始位置

- 用户要求在网页上指定初始位置。控制台地图工具新增「定位」（L 键）：在车所在处按下、拖向车头方向，预览坐标和朝向后点「按此位姿重定位」，经确认框发送 locateAt。服务端 check_pose 要求页面显示的是车端已选导航地图的文件副本，或导航已加载时的实时 /map；非建图状态；位姿有限，朝向在 ±π 内；落在已知空闲栅格。车端 relay 锁存发布 /navigation/operator_pose，调用 /robot/relocalize，调用返回后销毁发布者。普通「全局重定位」也会先撤掉残留的位姿发布者。后续的 small_gicp 确认、静止要求和不自动授权都沿用 operator pose 的既有规则。
- 验证：本机 tests/test_nav_console.py 共 13 项通过，其中新增位姿校验 1 项。断网 Humble 容器（域 197，仅回环）运行 tests/nav_console_ros_check.py 通过，新增覆盖非法位姿拒绝、锁存位姿的帧和数值、调用时发布者存在且调用后为 0、普通重定位时没有位姿发布者、建图中拒绝。在内置浏览器连接实车完成拖动预览和确认框检查，随后取消，没有向车端发送重定位。
- 车端部署：scripts/nav_console/relay.py（sha256 前缀 1c2f99e6），旧文件备份在 ~/ROSCAR-backups/web-pose-20261221/。控制台依赖 Foxglove 桥，而桥已关闭开机启动，这次以 ROS 域 182 和 runtime 的 DDS 配置临时手动启动（nice 19），不归服务管理，重启后不会自启。第一次手动启动漏了 ROS_DOMAIN_ID，网页连接超时；改正后正常。另观察到 polkitd 瞬时约 82% CPU，原因未查。

## 2026-12-21 导航下手柄接管不受雷达拦截

- 用户在车左侧贴近障碍时手柄接管成功，但推杆无效。原因：lidar guard 对所有 EXTERNAL 指令按最高车速 0.52 m/s、减速度 0.114 m/s² 计算刹车包络，要求四周各约 2.07 m 无障碍；当时左侧障碍离车身仅约 4–15 cm，即使上限降到 0.10 m/s 也会被拦。另测得 runtime_manager 约 40% CPU，主要是 rclpy 处理消息的固定开销：同等实体数、每秒约 75 条消息的空节点在 Jetson 上即占 20–28%，没有发现死循环。
- 按用户要求“手柄接管为最高权限”：motion_guard 新增 manual_override（只用于 lidar guard），runtime 在 source=manual 且为 lidar/mapping guard 时，把转发指令的 frame_id 设为 base_link_manual。guard 对这类指令不检查扫描发布者、时效和刹车包络，其余检查不变。导航指令仍为 base_link，照常检查。NAV_MANUAL_OVERRIDE 默认 true，runtime 与 guard 两个脚本都做取值校验。新增 tests/test_guard_manual_override.py（已加入 test_demo_container.sh），并更新入口测试和导航 guard 启动测试。
- 验证：本机 ci_unit_tests、check_project、test_demo_entrypoints 通过。roscar-navigation-test 容器内通过：新测试、motion_guard 单测（27）、test_gamepad_scan_recovery、test_demo_runtime_manager、test_nav_estimate_launch、test_demo_gamepad_runtime、test_demo_nav_follow_switch --map-actions（连续 3 次）。test_demo_nav_follow_switch 默认场景报 manual_publisher_conflict，改动前的 HEAD 同样失败，属既有问题，未处理。均为合成 ROS 测试，不代表实车验证。
- 车端已部署：guard node.py、runtime_node.py、navigation_guard.launch.py、run_demo_guard.sh、run_demo_runtime.sh，源码与 install 均已替换（sha256 前缀 73ceef69 / 97b0f039 / 21c5684a / ab3c0712 / fa5c58cd），旧文件备份在 ~/ROSCAR-backups/manual-override-20261221/。runtime_manager 属服务核心进程，需重启 roscar-robot.service 才生效，待用户确认。

## 2026-12-21 车端部署手柄断流修复

- 现象：开机后用 LB+START 接管成功，约 0.5 s 后 gamepad_teleop 报 joy_lost 并停车，连续两次。原因：车端 ROSCAR-main-20261214 仍是 affc58c 之前的手柄链路，joy_node 自带 5% 死区且不重发。摇杆停在死区内读数不变时不产生事件，0.5 s 内无 /joy，即判输入中断。
- 用户确认后部署 main 7026c79 的 gamepad_teleop 与 joy_rate_limiter：车端两包源码、install、build 备份到 ~/ROSCAR-backups/gamepad-fix-20261221/before.tgz，旧日志另存为 gamepad-before.log。源码按 git archive 替换，聚合 blob 哈希与 main 一致。用上次相同参数在 Jetson 编译两包（底包 ROSCAR-demo-20261016/install），JoyRateLimiter 与 joy::Joy 组件均注册成功。
- 只重启手柄进程，未重启 roscar-robot.service。第一次重启脚本误把自身命令行计入进程匹配，旧进程已退出但新进程未拉起，手柄短暂不可用。随后用 runtime_manager 进程的环境变量和原参数手动拉起；high_gear_enabled=true，域 182。新进程不在服务的可选进程列表里，重启 roscar-robot.service 前须先结束它，避免两个手柄发布者；整机重启则无此问题。
- 验证：车静止、DISARMED，摇杆未动时 /joy_raw 约 1108 Hz、/joy 约 52 Hz，二者均唯一发布者，驱动死区为 0。接管实测见下条。回退：解压 before.tgz 覆盖后，在车上重新编译两包并重启手柄进程。
- 随后用户一次接管被 motion_not_ready:obstacle_in_stopping_envelope 拒绝，期间无 joy_lost。雷达显示车左侧 0.15–0.29 m、右侧 0.34–0.54 m 有回波。用户要求在导航开着、旁边有东西时也能手柄接管。run_demo_guard.sh 的 lidar 配置改为默认开启 mapping_zero_handoff（新开关 NAV_ZERO_HANDOFF，默认 true，可设 false）：静止零速、车轮反馈新鲜时，可在近障碍旁保持或取得授权，进入车身静止包络或朝请求方向的运动仍被拦截，依赖方向停车保护。运动保护代码未改，扫描车身裁剪和停车模型均未放宽。车端旧脚本备份为 run_demo_guard.sh.before，新脚本 git blob 076cb615。
- 部署后申请 NAVIGATION 返回 relocalization_required（开机后那次重定位被取消），全局重定位又报 global_match_failed，因此新 lidar guard 尚未在车上启动验证。
- 之后车端日志出现 ARMED_MANUAL、reason=stationary_near_obstacle：新 lidar guard 已运行，静止贴近障碍可接管。但接管后仍多次因 joy_timestamp 被停，/joy 接收年龄 200.3–204.2 ms，超过 200 ms 上限，另有一次 scan_timestamp 故障锁存。原因是 Jetson 满载，平均负载约 14：runtime_manager 约 40–47%，Foxglove 桥约 41%，Mac 控制台在车端的 relay.py 约 30%，另有 Point-LIO、导航、运动保护、手柄容器等。
- 按用户要求：停止 Foxglove 桥进程，并在 robot.env 末尾加 DEMO_FOXGLOVE=false 关闭开机启动，原文件备份到 ~/.config/roscar/backups/foxglove-20261221/，其他键未变；同时关闭 Mac 控制台和 relay。停桥后 30 s 内 /joy 年龄中位 2.2 ms、p95 8.4 ms、最大 192 ms，无超时。再按用户要求把 gamepad_teleop 的 /joy 年龄上限（回调与 20 Hz 输出两处）由 200 ms 放宽到 350 ms，常量 MAX_JOY_AGE_NS，仍小于 joy_timeout_s 0.5 s。车端 logic.py / node.py 源码与 install 已替换（git blob 72f10e22 / b3df0b7a），旧文件备份在 gamepad-fix-20261221/age350/。先 /robot/stop、确认车速为 0，再按进程组只重启手柄进程，新进程同样不在服务的可选进程列表里。runtime_manager 高 CPU 未处理：它只订阅 /control/state、/robot/state、/odom 等 20 Hz 话题和 4 Hz、约 51 KB/s 的 lio_cloud，占用偏高的原因待查。

## 2026-12-21 车端关闭 LIO 倾斜/高度门禁

- 用户在知晓影响后要求直接关闭 lio_odom_bridge 的 lio_nonplanar_pose 门禁。车端日志此前触发 4 次，最近一次在 14:30 前后，z 0.28 m、横滚 6.2°、俯仰 −10°，疑为没电后搬车。
- 只改车端私有 ~/.config/roscar/mid360_topdeck_trial_20261210.yaml 的 lio 段：max_height_m 0.15 → 1000.0，max_tilt_deg 6.0 → 180.0，均加行内注释，新 SHA-256 前缀 fdf82941。原文件备份在 ~/.config/roscar/backups/lio-tilt-gate-20261221/，前缀 387bfbfa，与外参替换后一致。保留 lio_pose_jump（1.5 m/s、3 rad/s）检查，包内配置与代码未改。
- 修改时整车处于 NAVIGATION，正在运行的模块仍用旧阈值，下次加载导航或建图模块时生效。关闭后，车被抬起、倾翻或驶上坡道都不会因姿态停车，平面里程计在倾斜时可能失真。回退：把备份复制回原路径，再重新加载模块。

## 2026-12-21 室内外拼接图上车与人工指定位姿重定位（已部署，未实车确认）

- 用户要求加载导航测试。先传 12-19 edited2 三件套到 ~/ROSCAR-maps/ 并选用；随后用户更正为其修改的室内外拼接图 indoor_outdoor_both_doors_edited。拼接图原只有栅格，按 artifacts/map-join-1219/fit.json 的同一变换（偏航 −95.11°、平移 (4.586, 6.617) m、z −0.094 m）把 181052_final 与 edited2 点云合成，5 cm 去重后 193447 点。墙点与栅格吻合度同原图量级。三件套 SHA-256 前缀 d5c8d29c / ff9207e3 / bba8670e，传车后核对一致，经 nav_console/selection.py 设为导航地图。
- 按用户“先默认已测完”的决定，把车端私有 safety_mppi_standby_20261218.yaml 的 stopping_model_confirmed 临时置 true，并在行内注明为临时值；原文件备份在 ~/.config/roscar/backups/safety-stopping-20261221/。高速制动实测未完成。用户要求把车载 USB 声卡 PCM 从 0 dB 调到 −24 dB（约原来的 20%），未持久化。
- 拼接图在室内右侧长走廊上全局重定位多次报 ambiguous_global_match，次优候选与最优只差约 0.07–0.09。改动：global_match.first_clear_match 只对 weak / ambiguous / insufficient_geometry 换全新扫描重试，最多 6 次，总时限 28 s，其他错误与最后一次拒绝原样抛出。新增话题 /navigation/operator_pose（PoseStamped，map 系，锁存，10 分钟内有效），收到时跳过全局搜索，仍须新鲜配准、TF 与导航状态在 0.35 m、6° 内连续确认。新增车端脚本 scripts/relocalize_at.sh X Y 朝向°。
- 车端部署：备份原 global_match.py / global_relocalize.py 的源码与 install 副本到 ~/ROSCAR-backups/relocalize-retry-20261221/（附 SHA256SUMS），已部署重试版。部署指定位姿版时用户中断，随后车辆没电。充电开机后核对，车端源码与 install 均为本提交版本（global_match d5b697d2、global_relocalize 0d14b3e5），已补传 scripts/relocalize_at.sh（b2e567d1）；/tmp 临时文件随重启清除。开机后整车 IDLE、无模块、DISARMED，已选拼接图；音量因未持久化已恢复原值。指定位姿流程尚未在车上跑过。现场排查：重定位重启模块后，运行时偶发 stationary_disarmed_required，平时 /odom 与 /control/state 最大间隔约 0.08 s，未改该保护。
- 用户确认车位于候选 1：拼接图右侧走廊顶端，约 (4.72, 7.05, −85°)，局部配准对此位置收敛。车端停在 IDLE、DISARMED、导航模块已加载，从未申请授权。
- 本机：check_project、ci_unit_tests（test_global_match 4 项，含重试 2 项）、git diff --check、bash -n 通过。未做 colcon 编译或 ROS 运行时测试，指定位姿流程未实车验证。

## 2026-12-21 车端雷达外参替换

- 用户确认后，车端 IDLE / DISARMED、无模块、无雷达进程时，备份 ~/.config/roscar/mid360_topdeck_trial_20261210.yaml 至 ~/.config/roscar/backups/mid360-mount-20261221/（SHA-256 c2653623…），原地替换为 xyz (−0.0027, 0.001, 0.250)、rpy 不变的版本（387bfbfa…），权限 600。robot.env、服务和 ROSCAR-current 未改，未重启、未动车。
- 下次加载导航或建图模块时生效。需现场复核朝向、已选地图重定位和地面裁剪。回退：把备份文件复制回原路径，再重新加载模块。

## 2026-12-21 雷达外参与转弯半径接入

- 用户确认 12-17 的雷达离地 20.3 cm 是安装面，点云原点取 0.250 m。车端只读确认 robot.env 的 MID360_CONFIG 仍为 mid360_topdeck_trial_20261210.yaml，xyz (−0.0085, 0, 0.307)，服务 IDLE / DISARMED。
- 隔离域 184 只启动 MID360 驱动约 30 秒，统计 120 帧与 IMU 重力。最低仰角约 −4.6°，3.5 m 内照不到地面。+60° 方位 4–5 m 墙根地面在原点下方 0.258–0.264 m，12-10 同向 0.258 m。仅单向一致性检查。驱动已退出，车端临时文件已清理，证据在 artifacts/mid360-floor-20261221/。
- 接入值 xyz (−0.0027, 0.001, 0.250)，rpy 沿用。x 按后轴前 6.7 cm 与车模后轴偏移 6.97 cm 换算。已在本机生成车端私有配置 mid360_mount_20261221.yaml，未安装。转弯半径保持 0.40 m，按 12-17 轮速记为可达、非机械最小值，只改注释。
- 更新标定记录、调试计划与交接文档。修正 tests/test_nav_console.py 依赖本机私有地图导致 PR #41 CI 失败，改用合成地图。check_project、ci_unit_tests、verify_navigation_calibration 通过。未做实车运动，换外参后的重定位与地面裁剪待现场复核。

## 2026-12-19 接手复核与提交（未部署）

- 接手后审查转向断流修订、断点续建和控制台改动，未发现需修改的问题。交接文档第 1、6、9 节补充这两项入口和排查字段。
- Mac check_project、ci_unit_tests（gamepad_teleop 51 项、navigation_bringup 53 项）、git diff --check、控制台 JS 语法检查通过。断网 roscar-navigation-test 容器构建 13 包，JoyRateLimiter 组件注册，限频器运行测试 1130 Hz 入、51 Hz 出、保留 80 个边沿；域 191 续建检查匹配 (1.027, -0.993) m；域 197 控制台检查通过。该镜像无 joy 包，joy::Joy 组件加载沿用 pad-gap-1219 的 launch.log（晚于最后源码改动）。
- 仅本地提交，未推送、未连接或改动车端，未做实物或行驶验证。

## 2026-12-19 建图转向时两次 joy_lost 停车（本地修订，尚未部署）

- 用户确认 17:15:30、17:16:46 正在转向或来回推杆。车端 artifacts/demo-runtime/gamepad.log 两次分别于 .561 和 .012 记录 joy_lost，随后释放并 STOP 成功。Guard 轮速日志为 mapping_diagnostic，时间窗内未见 USB 枚举变化。17:23 定位异常和 17:29 用户关机不计入。旧日志没有逐帧输入和首个超时原因，无法唯一归因。事后只读 12 秒观测 /joy 最大间隔约 71 ms，非事故时段。
- 参照 ROS joy 3.3.0 的 handleJoyAxis，死区后数值未变会抑制事件。把原 5% 死区移到限频器，joy::Joy 和 JoyRateLimiter 使用同进程组件，保留事件原时间戳、按键、十字键、50 Hz 输出、200 ms 行驶输入时效、0.5 s 失联与重连接管要求。不启用缓存重发。增加上下游时间差、失效路径日志。
- Mac 51 项手柄单测通过。隔离 Humble 构建 25 包并在组件改动后重编两包，核对 launch 参数与两个插件加载。限频器测试约 1260 Hz 输入、50 Hz 输出，保留 80 个边沿。Demo 正反向断流停车、急停、扫描复位、导航交接、存图合成测试通过。虚拟 SDL 手柄搭配 joy 3.3.0 对照，连续大幅转向两版均未超时。方向保持再反向，叠加另一轴小幅真实模拟事件，旧路径出现 4 个超过 200 ms 的间隔，最大 370.96 ms，新路径 0 个，最大 24.8 ms。设备完全静默仍停止发布。首次虚拟拔插试验发现 SDL 拔出时还会发事件，改为保持连接停止输入单测静默，不能据此证明实体无线或 USB 失联行为。
- 证据 artifacts/demo-validation/pad-gap-1219。仅只读接车，后续车辆已关机。未改动实车，未实测射频、硬件失联与行驶。后续配套更新 gamepad_teleop 和 joy_rate_limiter，隔离复验后再评估。

## 2026-12-19 保存现场建图并接入断点续建

- 车端零速、DISARMED 时调用 /navigation/save_map 和 /slam_toolbox/serialize_map。保存 ~/ROSCAR-maps/map_20261219_172756，250 × 238、67,531 点。YAML、PGM、PCD、posegraph、data 已复制至本机 artifacts/mapping-checkpoints/20261219_172756，五项 SHA-256 与车端一致。保留原图。故障后没有有效 LIO 的路段无法补录。
- 控制台地图管理新增断点续建。新会话在旧图覆盖处通过 /navigation/resume_mapping 以当前点云匹配原图，按本次 odom 坐标系融合旧栅格和点云，/mapping/merged_map 提供预览。保留障碍，保存时写新文件。不反序列化旧位姿图，不改变现有导航地图、运动授权或定位故障处理。
- 本机 42 项测试与两份 JS 语法检查通过。断网 Humble 容器 colcon 构建 navigation_bringup、demo_interfaces、gamepad_teleop 通过。域 191 tests/mapping_resume_ros_check.py 使用上述存档裁剪后旋转 90°、平移 (1, -1) m 的合成输入，匹配平移 (1.027, -0.993) m。核对不完整输入、非法路径、重复合并、扩图、另存重读和原件不变。域 197 tests/nav_console_ros_check.py 验证控制台转发及既有功能。临时容器随测试清理，未影响共用环境。
- 备份完成后 Jetson 离线。尚未部署或验证独立实测数据续建，未重启实车、未发运动指令。操作及接口见 docs/demo/README.md 和 docs/interfaces/Demo按需模式ROS接口.md。

## 2026-12-19 建图定位异常显示

- 17:23:11 车端 LIO 报 lio_nonplanar_pose，估计横滚 −6.40° 超过 6°。控制台仍接收 /map，但缺少有效车位。网页分开展示定位锁存、等待车位和正常建图，未定位时标注地图仅供参考。未更改车端、授权或故障处理。
- 本机 node --check、5 项显示逻辑检查、11 项控制台测试通过，8787 返回脚本与工作区一致。只读比较当时栅格与 17:19:01 存档，599 格不同，其中 492 格由未知变已知。未重启建图，未验证故障后续建。

## 2026-12-19 项目交接、文档归档与开发分支交付

- 新增 docs/项目交接文档.md，串起整车、导航、控制台、视觉、语音、拍照推理、开发验证、失控证据、备份和回滚。同步 README、部署入口、开发说明、路线图和标定时点。5 份旧任务、需求和部署记录移入 docs/archive，保留历史引用并登记原因。
- 本次交付包含工作区中的手柄与建图调整、MPPI、Webots、控制台、标定工具、摘要及相关 ROS 接口和测试。结构检查补列 joy_rate_limiter 并覆盖脚本子目录，纯 Python 回归加入控制台和 CDR 依赖。
- 本机结构检查通过（25 包、562 个 Python 文件）。ci_unit_tests.sh 成功，pytest 汇总 2402 通过、11 跳过、1 项弃用警告，另有 unittest 46 项通过。5 份标定录包离线复核一致。检查变更脚本语法、项目 Markdown 本地文件引用、敏感信息特征及暂存差异。mid360_vendor 自带文档 10 处既有路径未解析，未改厂商文件。
- 本轮未重建 ROS、重跑仿真或部署实车，未授权或发运动指令。高速制动与无线失联复验仍未完成。交付分支 codex/calibration-mppi，未合并 main。

## 2026-12-19 建图手动三档匹配

- 新建图 Guard 随现有 DEMO_GAMEPAD_HIGH_GEAR 接入 EXTERNAL 前进 0.50、倒车 0.30 m/s 上限。手柄继续负责档位，未启用三档时保留 0.20/0.10，已有地图导航、建图规划参数和失联处理不变。未引入额外授权条件。
- 本机 58 项测试、ShellCheck、差异检查通过。Jetson 域 191 隔离构建 navigation_bringup 和 launch 参数测试通过。读取实际手柄配置，用合成输入核对 TeleopLogic 与 manual_command，三档前进 0.10/0.30/0.50、倒车 0.10/0.10/0.30 m/s 均未截断。未向实车发送速度，未实测轮速或制动。证据存放在 artifacts/demo-validation/mapping-gears-1219。
- 已按确认同步 Guard 启动脚本和 launch 源码、安装副本，备份 ~/ROSCAR-backups/mapping-gears-20261219-21209。重启一次，核对启动参数仅新建图启用 mapping_high_gear，网页手动高档也共用该上限。服务 active/enabled，手柄和网页在线，6 秒 IDLE/DISARMED，115 帧串口、120 帧里程计均零。已清理隔离目录，未启动实车建图或接管。

## 2026-12-19 建图轮速模型误差处理

- 切中档约 1.9 秒后 Guard 记录 wheel_feedback_outside_clearance_model，旧日志缺触发帧，不能确定具体轴。按用户确认只在 mapping_zero_handoff 与 ignore_near_returns 同时启用时，将超出近障制动模型的线速度和角速度改为诊断。未改变指令限速、轮速时效、侧向、曲率、换向和导航保护。反馈异常仍拒绝，沿用项目最大范围 1 m/s、2 rad/s 作为异常值边界，不是实测安全速度。
- 另存 map_20261219_170711（90×43、12278 点）。本地和 Jetson 各 27 项单测，车端域 188 隔离测试验证四种配置组合、异常反馈、扫描恢复和手柄接管。备份及日志 ~/ROSCAR-backups/mapping-feedback-20261219-13884。授权重启一次，服务 active/enabled，网页已连接，6 秒 IDLE/DISARMED，114 帧串口输出和 120 帧里程计均零。已清理隔离目录。未上车行驶或复测触发工况。

## 2026-12-19 事件驱动手柄部署与控制台

- 用户确认重启一次只回待机。Jetson 重新隔离构建，51 项单测及 Demo 手柄合成测试通过。测试进程 PASS 后报告 Destroyable 销毁异常，退出码 0，日志与原文件保存在板端 ~/ROSCAR-backups/pad-20261219-9799。校验源码和安装目录共六份文件，清理临时构建目录。
- 服务 active/enabled。黑鲨手柄已连接，实读 joy_node.autorepeat_rate 为 0.0。重启后 6 秒 IDLE/DISARMED，164 帧手柄输入、99 帧串口 TX，速度和轮速均为零。恢复本机控制台。未接管、未发实车目标，未做无线断连实测。建图近障自动停车仍关闭。

## 2026-12-19 手柄连续推杆与事件驱动

- 去掉 0.5 秒固定油门、0.05 轴变化和 2 秒连续推杆判断，关闭 joy_node 定时重发。保留时间戳检查、输入丢失停车和重连后重新接管。
- 本地与 Jetson 隔离各 51 项单测通过。域 229 整车合成测试覆盖正反向持续 2.4 秒、断流撤权和恢复输入不自行起步。域 191 只读手柄采样，关闭定时重发后约 4.71 秒收到 12987 条事件，最大间隔约 7.3 ms。未做实物无线失联或运动验证。日志在 artifacts/demo-validation/pad-events-1219。此阶段未改运行服务。

## 2026-12-19 手柄失联修复部署

- Jetson 隔离域 229 构建 gamepad_teleop，51 项单测通过。最初回拨测试取消定时器发生竞争，再跑时手柄先撤权。改为仅回拨 Guard 接收时钟，保留故障锁存和零速断言。整套 Demo 手柄合成 ROS 测试通过，覆盖前后油门冻结、输入中断、急停和复位。
- 按最新授权备份车端源码及安装副本至 ~/ROSCAR-backups/pad-20261219-1559，保留构建和测试日志，校验 node.py 与 logic.py 共四份文件，重启一次。服务 active/enabled，手柄已识别。重启后 6 秒内手柄 304 帧、串口 TX 116 帧，IDLE/DISARMED，速度指令和轮速均为零。清理本次隔离目录与此前空目录。
- 未实车接管或验证无线冻结，未改建图近障设置。稳定推杆和连续非零超时仍是临时保守策略。实物失联验证须隔离驱动动力。

## 2026-12-19 手柄失控排查与隔离验证

- 12 月 18 日 18:01:20 手柄接管。用户先遇到失控再抬车，18:01:55 LIO 姿态锁存、18:02:05 xpad USB 断开、18:02:06 STOP(joy_lost) 成功。无事故当时同步的原始手柄、请求、串口 TX 与轮速录包，无法确认无线端行为、是否存在其他底盘故障或实际刹停时刻。
- joy_node 以 20 Hz 重发缓存，旧节点把每帧当作新输入。本地手柄节点增加时间戳、稳定时钟和油门变化检查，超时发零、释放并请求停车。200 ms 输入年龄、0.5 秒固定油门、0.05 轴值变化和 2 秒连续非零均为临时保守值，正常长推也会停车。未改导航、串口或 Guard。
- Mac 51 项手柄单测通过。无网络、无硬件的 Humble 容器构建，手柄接管、扫描恢复、导航切换、地图保存、限频五组 ROS 测试通过。初次测试缺 roscar_api 后补建；导航拒绝目标测试先松杆保持接管，避免固定油门超时覆盖拒绝原因。重复 LB 与油门并更新时戳，仓库 057823f 的手柄包 1.5 秒观察结束仍授权非零，新版已 IDLE/DISARMED 且零速。证据见 artifacts/demo-validation/pad-*.log。
- 车端 SSH 无法建立连接，未部署、未重启、未恢复运动。此前创建的空目录 ~/pad-isolated.BLev0L 待上线后清理。重新上车前须隔离驱动动力验证无线掉线、USB 拔插和重连，核对串口与轮速。建图近障自动停车此前已在板端关闭。

## 2026-12-18 手柄建图近障设置

- 用户决定取消建图近障自动停车。另存车端 ~/ROSCAR-maps/map_20261218_175613（112×42，9086 点）。仅将板端私有 NAV_MAPPING_IGNORE_NEAR_RETURNS 改为 true，原配置备份在 ~/ROSCAR-backups/mapping-175613。建图时需操作者主动停车。未更改车身尺寸或引入动态包络。
- 截取启动参数核对，建图忽略近障，已存地图导航保留近障检查，两者保留扫描时效和超时检查。授权重启一次，6 秒待机未授权、速度和里程计全零。未主动复位、接管、启动建图或做运动测试。

## 2026-12-18 整车重启语音误报

- 两次建图中重启，systemd 先停止 Guard，等待建图退出约 10 秒后才停止整车。旧运行时期间报告 guard_lost_or_conflict。仅语音观察器在确认整车 stop/restart 任务等待或执行时跳过这条播报。其他错误、查询失败及意外掉线仍告警，运行时和停车逻辑未改。
- 本机与 Jetson 各 12 项通过，临时 systemd 服务重启和恢复检测通过。备份 ~/ROSCAR-backups/voice-restart-39698，授权重启一次，播报进程已更新，6 秒待机未授权、速度与里程计零值，清理隔离目录。旧进程退出仍用旧逻辑，未重复重启做实机听测。

## 2026-12-18 建图零速接管

- 右侧约 0.29–0.32 m 回波落入旧估计车身静止保护范围。仅建图 Guard 允许方向保护下无残余制动方向、零速零角速度时近障接管。继续检查完整扫描、轮速、TF 和授权。非零请求与制动保护不变。
- 本地 64 项通过，ShellCheck、差异检查通过。Jetson 隔离构建 motion_guard、navigation_bringup，27 项通过。现场 22 帧离线对照，原零速全拒、新零速全通过，正反向及残余制动全拒。未实车接管或行驶。
- 另存 ~/ROSCAR-maps/map_20261218_174654（110×42，8735 点）。备份和验证日志在 ~/ROSCAR-backups/mapping-zero-20261218-1747，清理隔离目录。按授权更新重启一次，服务 active/enabled，网页连接正常，4 秒 IDLE/DISARMED，速度和里程计为零。

## 2026-12-18 建图实时显示与手柄接管

- 网页补收 /tf_static 的 mid360_scan 安装位姿，仅在新鲜建图状态下采用该模式的 map → odom 恒等关系。建图默认隐藏代价层，独立保留导航图层。重启前 Safari 确认实时栅格 107 × 41、360 个雷达点。另存车端 ~/ROSCAR-maps/map_20261218_173301.{yaml,pgm,pcd}，未替换导航地图。
- 新建图曾继承未确认高速制动的 MPPI 配置，手柄接管被拒。建图模块与 Guard 改用原 safety_estimate.yaml（前进 0.20、倒车 0.10 m/s，估计参数），接管和普通停车保持，重新加载已存地图切回导航配置。未放开高速制动校验。
- 本地 48 项通过，检查 JS 语法、ShellCheck、差异。Jetson 隔离构建 demo_motion 和 36 项测试通过。额外核对启动参数时打印命令未提前退出，误入相机分支，采集 launch 因任务参数为空失败，已核对无残留进程。备份 ~/ROSCAR-backups/mapping-20261218-1735，更新后按授权重启一次，服务 active/enabled，网页已连接。4 秒 IDLE/DISARMED、速度与里程计全零，未接管、未发目标、未进行运动验收。清理隔离构建目录。

## 2026-12-18 删除 MPPI 独立待机开关

- 用户要求删除额外开关，允许重启一次回待机。移除车端私有配置的 NAV_MPPI_STANDBY 项、启动脚本覆盖及对应 launch 参数，未引入替代开关。导航沿用原整车运动开关及 Guard 制动校验，前进 0.50、倒车 0.30 m/s 保留。高速制动模型仍未确认，未解除该校验。
- Jetson 隔离构建、87 项单测、启动参数检查通过。备份在车端 ~/ROSCAR-backups/nav-cleanup-20261218-1729，已清理隔离目录。重启前复查两次轮速为零。整车服务重启一次，开机自启保留，回到 IDLE、DISARMED，导航已卸载，当前 camera Guard 的 motion_enabled 为 true。重启后 4 秒轮速与指令均为零，网页控制连接正常。未接管、未授权、未发目标或行驶指令。

## 2026-12-18 恢复导航网页手柄控制连接

- 旧网页进程仍能读 Foxglove，但 SSH 控制子进程已退出。仅按原参数重启本机网页服务，12 次连续采样均有数据连接及新控制票据，未接管、授权、发送运动或目标。当前实现不会自动重连中断的 SSH 子进程。
- Jetson 的 joy_node 仍在运行，未找到手柄输入设备，3 秒内 /joy 消息为零。待机 guard 保持 DISARMED 和输出关闭。最新八帧点云只读匹配仍报 ambiguous_global_match，网页显示相对定位。

## 2026-12-18 Jetson 按需导航部署 MPPI 动态调速，保持零速

- [车端配置和限制](docs/MID360导航接入.md#demo-已有地图启用-mppi)。原路径及整车进程不变，保留自启动、地图、手柄和串口设置。备份及构建、测试、激活记录在车端 `~/ROSCAR-backups/mppi-20261218-1651/`。隔离域 191 构建 navigation_bringup，87 项单测和启动参数检查通过。更新源码、安装包、按需模块和 guard 启动脚本。保留原安装前缀，清理临时构建目录。
- 通过静止重定位入口加载导航，无运动授权和目标。现场读回 MPPI、规划器及行为树 active，动态指令前进 0.50、倒车 0.30 m/s，guard 0.52/0.32，实际角速度上限 0.50 rad/s。独立待机配置 motion_enabled=false、stopping_model_confirmed=false，未将低速减速度估计作为高速验收结果。
- 全局匹配因 ambiguous_global_match 拒绝，未确认地图位姿。82 秒采样 1553 帧最终指令、1619 帧轮速，线速度与偏航角速度峰值均为零。激活后再检查 6 秒，IDLE、DISARMED，所有速度仍为零。未验证行驶、制动或避障。

## 2026-12-18 Demo 已有地图导航接入可选 MPPI

- [部署与回退](docs/MID360导航接入.md#demo-已有地图启用-mppi)。默认 RPP。仅已配置地图的按需导航可显式选 MPPI。与 Webots 共用基础参数、弯道速度和倒车换向计算，实车适配使用 odom 系当前段、LIO 里程计、局部代价地图。保留唯一 guard、授权、故障与请求时效。未连接或部署小车。
- 本机断网 Humble 容器构建 10 包，导航单测 87 项及 launch 参数检查通过。实际 controller_server 搭配合成 TF、里程计、扫描和目标，低速及合成高上限 MPPI 前进、倒车、取消归零通过，测试域无 /cmd_vel 发布者，原 RPP 三档回归通过。高上限测试不代表达到峰值或验证了制动。另有 60 项本机回归通过。Webots 共享代码复测 160614-vyeguX，直路 11.20 秒到达、无接触采样。
- 尚未验证 Jetson 插件安装和负载、真实制动、后向感知或整车绕障。按现有安全配置建议只做 0.10/0.08 m/s 低速验证。

## 2026-12-18 Webots 动态速度与倒车换向复测

- 仿真 MPPI 动态倒车上限 0.30 m/s，前进上限 0.50 m/s。按局部路径、后方净空和换向余量限速，微调倒车上限仍为 0.08 m/s。调整定位库加载、回调调度、侧向预判、进展判据。未修改实车。
- 前端跨场景跟踪最新日志，显示换向余量、当前上限、指令和反馈。只读服务在最后一帧后约 180 秒自动退出。离线回放保留。
- 60 项测试及 ShellCheck 通过。[仿真复测](docs/demo/导航实机调试计划.md#动态规划的减速与换向复测)三场均到达、无接触采样。封路换向 36.48 → 6.53 秒，仍有 3 次控制器重试，障碍前半秒最大降速增加。绕椅耗时增加。实测仿真倒车反馈峰值约 0.16 m/s，未验证满速倒车。

## 2026-12-18 MPPI 连续前进速度规划

- 仿真快捷入口默认按路径弧长、曲率、终点、换向点和雷达余量连续规划，参考上限 0.10–0.50 m/s。保留停车与更低速度，固定低速可对照。仅生成的仿真模型提高轮电机转速上限。未改实车。实时和离线前端显示速度曲线，在 Firefox 核对实时规划、反馈和路径。
- [结果与局限](docs/demo/导航实机调试计划.md#mppi-连续速度规划)及[逐轮指标](docs/demo/data/20261218/dynamic.json)保留只限速原型绕椅超时、侧方减速调整和最终对照。最终直路、绕椅、封路均到达，接触采样为零。直路反馈峰值 0.501 m/s。封路仍有 45.50 秒低速静止及 3 次控制器重试。无高速实车制动依据。
- 55 项单测通过，检查 ShellCheck、差异空白、动态回放脚本语法、参考范围和拦截时零请求。通过直接启动仿真脚本执行试验，快捷入口另做静态检查。已停止 Webots 和 Colima，保留原始记录与回放。

## 2026-12-18 MPPI 仿真、动态封路与实时显示

- 复用 Humble 的 MPPI 插件，在 Webots 隔离域验证 Ackermann 模型、全局重规划和换向分段。新增横移封路场景、转向变化代价对照和快捷入口 `scripts/open_mppi_simulation.command`。实车、通用启动器的控制器默认值及实车保护未改。
- [试验说明](docs/demo/导航实机调试计划.md#mppi-实时仿真)与[六轮结果](docs/demo/data/20261218/mppi.json)记录两轮椅子、三轮横移封路和一次横穿。均到达且零接触采样。两轮封路各有一次无进展重试。最后一轮提高转向变化代价，53.25 秒到达，仍倒车 21.52 cm。横穿用时高于 RPP，未认定整体更优。
- 只读前端在 Webots 端口 18769 的 /live 显示全局规划、MPPI 最优预测和真实仿真轨迹。Firefox 实时核对跨场景重连、车速、规划及 80 个预测点。五份离线 HTML 的脚本语法通过。首轮未记录预测。控制台、仿真、标定、地图、CPU 布局及入口 49 项单测通过，ShellCheck 排除容器内 source 路径提示，快捷脚本已检查语法，仿真试验直接使用 run_webots.sh。
- Webots 已退出，确认无运行中容器后关闭 Colima。保留原始试验、配置与回放。

## 2026-12-18 Webots 车辆模型、动态避障与导航控制台回放

- 仿真车身、轴距、轮距和 MID360 位置接入尺量数据。调整 RPP 仿真规划更新与膨胀参数，在仿真桥用扫描点群双边缘预测横穿。转弯和减速仍为近似，未改实车配置、授权或服务。
- [试验和限制](docs/demo/导航实机调试计划.md)及[试验指标](docs/demo/data/20261218/results.json)保留各次结果。同尺寸横穿原策略 4 帧接触，最终试验无接触，估算最小间距 13.3 cm。四腿椅最终试验无接触，仍误让行 1 次。扫描与位姿短缺、规划重试待复测，不能作为实车验收。
- Mac 导航控制台新增只读仿真回放，导出三次轨迹和桥接事件，场景时序重建障碍物。实车连接断开时按原参数重载 Mac 控制台。Chrome 验证本地文件及 HTTP 的场景切换、关键帧、播放暂停、跳转和窄屏布局。导航控制台、仿真、标定、地图、CPU 布局及入口测试合计 45 项通过。
- 已退出 Webots、停止 Colima 并清理本轮临时构建及测试缓存，保留仿真环境、原始轨迹与验证证据。

## 2026-12-17 导航标定数据与开发交接

- [导航标定记录](docs/demo/导航标定记录.md)集中收录车身尺量、MID360 参考点、五包摘要、三档制动与同速左右弯。数据目录为 `docs/demo/data/20261217/`，含分析器输入、全部停车与弧段观测、最新 11 次前进明细。保留原包与报告，未更改车端、保护阈值或标定判据。
- 更新首页、整车索引、实机计划、双切换设计与接口文档，区分手柄、网页与自主导航档位。修正拍照文档两处失效锚点。12 月 10 日试用配置高度与本次尺量差 10.4 cm，未据此改写 TF。
- 五个 SQLite 库完整性检查通过。复算 61 次候选停车、25 次完整停车，标准结果与旧报告一致。低中高档合格数 1/2/0，仍缺 2/1/3 次。实测输入可生成标准报告，标定单测 14 项通过。检查项目自有 Markdown 相对链接与锚点，未改厂商目录。
- 新增 [五包复核脚本](scripts/verify_navigation_calibration.py)，从本地原包复算标准结果、8 段同速弯与最新 11 行停车明细。正常复算通过，在隔离副本检查缺包、摘要不符和 CSV 数值变化均被拒绝。

## 2026-12-17 手柄回弹修复与三档部署

- 实体杆直接反向先归零，连续新输入满 60 ms 才允许换向，中立持续 100 ms 清除旧方向。保留原始回中检查、松 LB 停车、断联保护，网页虚拟杆沿用原逻辑。17:11:39 实车录包的两次回弹分别离线回放三档和 50 种定时器相位，共 300 组无反向输出。73 项单测通过。
- 用户确认后先停车撤权，Jetson 临时目录 colcon 构建通过，域 229/230 仅回环合成 ROS 测试通过。备份和验证记录保留于板端 ~/pad-backup-20261217-T5NYfX4z。更新手柄源码、安装副本、配置及网页 relay 兼容改动，未改私有环境或软链接。整车用户服务重启一次，已启用且 active。核验七个文件哈希，手柄节点唯一，三档参数 0.10/0.30/0.50，唯一最终发布者 motion_guard。IDLE/DISARMED，48 帧轮速、43 帧最终速度、47 帧串口发送均零。已清理临时构建。未实车授权或做运动验收。

## 2026-12-17 手柄三档与松杆停车分档统计

- 实体手柄接管仍从低档开始，启用手动换挡时 LB+RB 依次切换前进 0.10、0.30、0.50 m/s，倒车 0.10、0.10、0.30 m/s。网页手动维持原两档，导航授权和限速不变。标定页与报告按稳定直线前进速度统计零指令后余移，B 键另计。
- 60 项本地测试、JS 语法检查和两包离线报告生成通过。先前两包均无符合三档稳定直线条件的完整样本。Jetson 临时目录、仅回环 ROS 域 229/230 合成手柄与导航交接测试通过，未部署到运行服务，未发实车指令。

## 2026-12-17 车身与 MID360 尺量记录

- 现场尺寸记入 docs/demo/导航实机调试计划.md。核对车长、前后悬及雷达中心相对后轴的坐标换算。用户确认车宽 18.3 cm 含轮胎最外侧，最新更正为前后轴距 14.4 cm、左右轮距 16 cm，推算前悬 10.3 cm。底盘坐标原点仍待核实。未改运行配置、故障锁存或授权，未发运动指令。

## 2026-12-17 网页标定与自动分析

- Mac 127.0.0.1:8788 提供开始采集、结束并分析、历史结果和报告；导航控制台新增链接，双击 scripts/open_navigation_calibration.command 也可打开。车端以独立临时用户服务复用录制脚本，10 分钟上限，停止仅针对本次录制。自动取回、分析，不改车辆参数。未启动实车新录包或更改授权。
- 已导入用户 15:37:17 的 45 秒录包。901 帧轮速、841 帧速度指令均静止，无 /joy。页面显示未测到。单独在 Jetson 隔离域 197、仅回环验证空包提示与 64 帧合成静态里程计的 HTTP 启停、取回、分析，测试数据不出现在实车页面。21 项单测、JS 和 shell 检查、Chrome 桌面和 390px 视口通过。截图 artifacts/nav-console/calibration.png。

## 2026-12-17 打开标定采集终端

- 新增 scripts/open_navigation_calibration.command，Mac 终端等待回车，经 SSH 直接使用仓库采集脚本，不依赖车端已有该文件。只读核对 /joy、/odom、/cmd_vel、/scan 和控制状态发布者，4 秒订阅窗口内收到 43 帧 /navigation/lio_odom。车端原本已授权，未改变授权或模式、未开始录制。已做 bash -n、隔离 SSH 命令构造检查和 Mac 分析依赖导入检查。

## 2026-12-17 网页手动换挡

- 按用户要求，在现有 --vehicle-maps --control-ssh 基础上加 --manual-high 重载本机控制台及 SSH 会话。未更改默认启动参数、导航档位或整车服务。状态回读 allowHigh=true、high=false，IDLE / DISARMED，无手动接管，轮速和指令均为零。仅验证功能开关，未实际换挡或动车。

## 2026-12-17 网页方向按键和手动接管退出排查

- 车端回执 stopped、operator_stop，无故障锁存。既有日志无法还原每次播报来源。原页面多个失焦和错误分支使用无条件全局停车，心跳依赖慢速地图状态刷新。改用独立读取的车端接管代次与一次性票据，自动退出只针对本页当次接管。保留 160 ms 驾驶输入、450 ms 心跳超时和真实停车播报，记录自动退出原因。方向按钮和键盘替换拖杆，单按转向不驱动。
- Mac 44 项单测通过。断网容器域 197 的 ROS 回归覆盖过期及跨页面退出、输入中断与旧票据。Chrome 通过隔离 ROS 完成六方向、W/S 与方向键组合等 12 次按下/松开，模拟状态晚到 560 ms 后重复通过，12 次归零、连续失焦和关面板共一次停车调用。实车未进行运动验证。
- 备份 ~/ROSCAR-backups/directions-20261217-1522，更新网页及 SSH relay，重载控制台，未重启整车。实车 IDLE、DISARMED，轮速与最终速度为零，控制通道已连接，未接管或发目标。截图 artifacts/nav-console/directions.png。

## 2026-12-17 车端部署与导航地图选择

- 用户允许备份更新并重启一次，只回待机。Jetson 在隔离域构建 gamepad_teleop，备份在 ~/ROSCAR-backups/web-20261217-1455/，更新手柄源码及对应安装文件、网页控制台和按需模块启动脚本。车端旧导航不接收 nav_gears 参数，启动脚本仅在显式启用时传入。保留默认低速、手柄原配置、私有 robot.env、ROSCAR-current 指向和现用 nav-20261214/map_20261211_181052_final。未启用导航三档或网页手动高速。
- 地图管理新增车端地图选择。静止、无模块、未授权时由 Jetson 校验地图三件套，原子保存独立配置，下一次按需加载时重验摘要，建图路径不受影响。实际车端 3 套地图均通过文件校验。临时 HOME、域 197 和无硬件启动替身逐一验证选择、非待机拒绝、加载参数及建图隔离。未在正式配置切换地图，也未测试实车定位与运动。
- 整车用户服务只重启一次，开机启用且整车和 guard 均 active，无额外重启。Mac 127.0.0.1:8787 已启用 --vehicle-maps --control-ssh。只读核对网页与 ROS 图，控制通道唯一，/cmd_vel 唯一发布者 motion_guard，/robot/cmd_vel 无发布者。IDLE / DISARMED、实测与指令零，未发目标、未授权。Chrome 禁止 POST 检查显示 1 个当前选择和 2 个可切换项，截图见 artifacts/nav-console/maps-enabled.png。10 项控制台测试通过，JS、Shell、diff 检查通过。

## 2026-12-17 Web 手柄、地图管理、路径和决策

- Mac 控制台保留默认只读。当前以 --vehicle-maps 运行，车端 SSH 仅读取地图，实收本机 4 份和车端 3 份（含同名副本），逐份核对 ZIP 内 YAML 与栅格图。新增搜索、预览、浏览器别名、导出，未切换或改写车端地图。全局和相对轨迹分开，路径面板显示全局、接收、参考、局部、碰撞检查与实走轨迹，区分路径长度、剩余里程、实际输出和停车原因。
- --control-ssh 单独启用时，通过 SSH 标准流接到已有 ROS 服务，手动使用 /robot/cmd_vel，确认点使用 /clicked_point。导航换挡经新版 gamepad_teleop 转交唯一发布者。说明见 docs/demo/README.md 和 docs/interfaces/Demo按需模式ROS接口.md。实车没有开启控制通道、发布目标或速度、授权、部署或重启，末次只读核对 IDLE / DISARMED，轮速和指令为零。
- 本机控制台与手柄逻辑共 43 项单测通过。复用 roscar-webots:humble，容器断网、域 197、仅回环，构建 demo_interfaces 后以 tests/nav_console_ros_check.py 配合合成整车服务和真实手柄节点核验。覆盖接管、正反向、回零、断流停止、过期票据与旧授权拒绝、导航点、换挡、取消、急停、建图、重定位、跟随、待机与保存调用，不连硬件。
- Chrome 对接隔离 ROS 时以 docker exec 替代 SSH，发现快速松手可能复用已消耗的请求凭据而多发停车。改为仅当前接管页同代次可立即回零，清理旧票且不延长接管。复测连续 12 次拖动和松开均归零并保持接管，关闭面板只发一次停车。桌面和 390px 页面、只读拒绝 POST 和跨来源拒绝已检查，既有隔离 Nav2 路径的 100 个点均命中画布。未验收实车控制、真实导航路径、自动绕障或高速。静态检查与 git diff --check 通过，截图在 artifacts/nav-console/*17.png。

## 2026-12-16 室内静止复核与相对定位视图

- 车端经 /robot/relocalize 加载导航，整车回 IDLE，模块 NAVIGATION，保护 DISARMED。室内与原走廊地图匹配失败（weak_global_match），没有注入位姿、授权、发实车目标或重启整车。监测期间轮速与最终指令均为零。
- 修正控制台待机时隐藏已加载导航数据、实时栅格缓存问题。未全局定位时单独展示 odom 下的相对位姿与扫描。Chrome 实收 /map 和局部雷达，切到全局图后没有室内车位和扫描残留。6 项单测、JS 语法和 diff 检查通过。
- Mac 复用 Webots 镜像，禁用容器网络，在域 197 单独运行地图与 Nav2 Smac Hybrid 规划。原点按该配置不可用，改用走廊内显式起终点，/plan 的 100 个路径点在独立浏览器页面逐点核对通过。未验证实车全局定位、规划或绕障。证据在 artifacts/nav-console/relative.png、isolated.log 和 plan-standalone.png。

## 2026-12-16 Mac Web 导航控制台（只读）

- 新增 scripts/run_nav_console.sh 和 scripts/nav_console/，本机 127.0.0.1:8787 使用现有 Foxglove Bridge 的 foxglove.sdk.v1 只订阅白名单。无发布和服务调用入口，地图点击只生成本地预览。页面支持图层、测距、收藏、状态变化导出、决策原因、速度对照与原始状态。使用 Lucide 图标，许可随附。入口见 docs/demo/README.md。
- 只读核对车端 NAV_MAP 与本地栅格和 YAML 的 SHA256 一致。待机未授权，实收整车、保护、电压、轮速和速度指令。无实时导航位姿时使用已保存地图，不在原点假画车辆。未切换车端模式、授权、发目标、部署或重启。实时导航图层尚待运行中核验。
- 4 项本机测试通过，覆盖只订阅、坐标变换、扫描、过期数据、目标清理和栅格方向。离线解析 12-14 录包的 map → odom → base_footprint，未向 ROS 回放。Chrome 验证桌面及窄屏界面、选点收藏删除、图层测距、状态详情和页面断连恢复。无页面访问时确认订阅连接释放。截图保存在 artifacts/nav-console/。

## 2026-12-15 导航只读标定与 Webots MPPI 对照

- 新增 scripts/record_navigation_calibration.sh 只读录包和 scripts/calibrate_navigation.py 离线分析。分开统计 B 键、持续零速、轮速停稳、减速段与余移，检查左右轮速半径和后轴 LIO 圆拟合。可输入尺量轮廓、雷达位置、静态纸箱、直线位移及地图基准，生成 Markdown、PNG 和 JSON。仅供交叉复核，不写实车参数。入口见 docs/demo/导航实机调试计划.md。
- 复用 Mac 既有虚拟环境和 Webots R2025a。Colima 的虚拟机已失效，恢复原实例后复用 roscar-webots:humble。隔离域 173、无网络的临时容器用合成输入验证 720 条 ROS 2 消息录制和离线分析。昨天的 timing_0.db3 能解析，缺 /joy 和有效制动段，不能据此标定。证据见 artifacts/nav-cal-1215。标定数值测试 11 项通过，本地 ci_unit_tests.sh 退出 0，既有用例跳过 11 项。ShellCheck 与最小审查完成。
- scripts/run_webots.sh 默认 RPP，WEBOTS_CONTROLLER=mppi 仅修改临时容器内配置。实跑 Humble MPPI Ackermann，核实 0.50 m 约束。域 183、容器回环，使用已有走廊地图与 MID360 模拟点云，动态物体未写入参考地图。保留仿真桥原有倒车能力，未启用实车 guard。无实车连接、运动、授权、部署或实车参数改动。
- 首轮椅子测试出现接触并失败。采样时扫描有回波但代价地图未标出椅子。仿真显式设置层与扫描源高度范围 −0.05 至 1.2 m 后，两张代价地图可见椅腿，RPP 和 MPPI 均能绕行。这个对照不能认定实车停下的原因，也不能说明 MPPI 一定优于 RPP。后续仿真开启无回波清除并提高局部更新频率至 10 Hz。多轮仍提示控制器位姿过期，未放宽时效检查。椅子复测有一次容器构建时钟偏差警告，实际控制器已启动并到点。
- 横穿场景曾在起点占用时耗尽两次重试，状态 6，无接触。仿真行为树改为最多 12 次、间隔 1 秒，不主动清图。输出明细在 artifacts/webots-roscar/20261215-* 与 artifacts/nav-cal-1215/webots-summary.json。仅为仿真对照，实际车身、制动、转向、外参及定位误差仍待测量。
- 最后两轮横穿均通过仿真门槛，终点误差 7.3、8.0 cm，接触采样为零。按物理轨迹纵向负速度积分，分别后退约 20、28 cm，途中连续低于 0.01 m/s 最长约 0.90、0.96 秒。前者仍见位姿过期提示。四腿椅、突出墙角和窄通道最近一轮误差分别为 6.3、6.4、6.3 cm，均未记录接触。仿真未证明无停顿或无倒退，实车仍使用原配置。已恢复默认本地场景、清理临时容器并保留轨迹证据。

## 2026-12-15 项目快照和文档归档

- 整理前的源码、测试和文档已保存至分支 codex/navigation-and-docs-20261215 的 2091994。
- 归档 12 份旧版交接、选型、联调和录像实验记录，保留原始内容和验证边界。更新根目录、整车、归档索引与相关引用。未修改车端服务。

## 2026-12-15 整车 ROS 外部调用文档核对

- 统一 README、接口索引、Agent 速查、整车和通用手册的入口。区分 /robot/cmd_vel 与调度器独占的 /chassis/cmd_vel，补充导航授权、目标反馈、取消、建图与保存、停车与卸载差异。修正远程加载步骤，SetRuntimeMode.srv 注释补列 NAVIGATION，字段及运行逻辑不变。
- 本机 demo_motion 运行与切换策略 18 项通过。核对源码服务注册、示例自定义 srv 文件、文档本地链接及 git diff --check。未构建 ROS、未连接或变更车端、未做实车验证。

## 2026-12-14 导航三档与语音反馈（仅本机隔离测试）

- 用户指定低速 0.10、中速 0.30（默认）、高速 0.50 m/s。Demo 已有地图导航的 NAV_SPEED_GEARS 开关默认关闭，启用后 LB + RB 单次循环切档。新授权默认中速，同一授权的短暂状态缺失不把低档改成中档。沿用手动档操作，不切换模式、不申请授权、不重发目标。
- Nav2 接收绝对限速，适配器再限制实际请求，保持曲率、慢速接近、倒车限速和原指令时间戳。升档需新指令，巡航加速按 0.4 m/s² 限制，降档同时限制缓存。已接受的变档通过 /navigation/speed_gear 触发 /voice/say，心跳不播报。保留原有时效、障碍和急停保护。
- 本机断网 Humble 容器构建和 84 项导航测试、启动参数检查通过。真实 Nav2 RPP 在合成走廊同一 FollowPath 任务中按 0.30 → 0.50 → 0.10 → 0.30 输出。合成手柄到速度适配器和语音服务替身的联调通过，核对文本、去重、弯道、倒车、停车、重新授权。36 项手柄与档位逻辑测试、手动接管及扫描恢复 ROS 回归通过，脚本语法与 diff 审查通过。记录在 artifacts/nav-field-20261214/nav-speed/。
- 车端保护上限为 0.12 m/s，尚无 0.30 和 0.50 m/s 实测制动数据。按用户要求未部署、未解除保护、未实车运动、未用真实扬声器验收。现有车辆仍为 0.10 m/s 固定巡航。

## 2026-12-14 手柄重定位、新建图和保存（已部署，撤权待机）

- Demo 手柄水平轴 6、垂直轴 7。摇杆回中，LB 加左或右保持一秒，通过 /robot/relocalize、/robot/new_map 停车、撤权、取消目标，核对静止后重建导航模块。左键成功后需 LB+Y 新授权和新目标。右键只覆盖本次子进程的地图选择，建图就绪后 LB+START 手动接管，B 停车保留模块，LB 加上或下保持一秒按原接口保存，不切换导航地图。重复右键不清空建图。重定位会卸载当前会话，先存图。同步项目入口、接口和 MID360 使用说明。
- 全局搜索用 8 帧静止点云按高度分层，在空闲栅格搜索位置和全周朝向，细化多个候选，拒绝低支持、弱几何和歧义。只发一次 /initialpose，需三次新配准、TF 一致与导航输入复核。失败和中断不自动授权。相似走廊仍可能误匹配，无现场绝对位姿真值。
- 本机 49 项组合键、切换和匹配测试、7 项入口测试通过。Jetson 隔离构建四包，81 项导航测试通过。断网隔离 ROS 合成手柄和模块验证建图、重复请求、歧义失败、成功返回待机和零速。另测保存两套 YAML/PGM/PCD，不覆盖旧文件。板端合成切换测试通过后清理阶段有一次 rclpy Destroyable 警告，本机复测正常。Jetson 使用现有地图、静止实车点云和里程计隔离回放，模拟撤权和 Nav2 服务就绪，真实执行全局搜索和 GICP，支持分 0.899、次选 0.733，三次配准和 TF 复核通过。未做实车搬移、走图或运动验收。
- 经确认先切 IDLE，备份 ~/nav-map-actions-backup.FTCQC1gD，部署 27 项文件并重启，开机自启保留。两个服务均已发现，原地图三件套 SHA256 不变，多次五秒核验 IDLE/DISARMED、串口和轮速均为零。未发运动或实车目标。检查时车端未枚举手柄，未实按。证据在 artifacts/nav-field-20261214/relocalize/ 和板端 ~/nav-glob.laM6P1aj/，临时容器、构建和安装副本已清理。

## 2026-12-14 MID360 中途停车排查与车端修复（重启待机，未做运动验收）

- 旧版 21:38:28.847 和 21:47:54.905 两次 GICP 未收敛，约 40 ms 和 66 ms 后分别取消导航。第一次 TF 外推报错在取消后约 325 ms。完整静止采样中 758 次导航状态有 149 次未就绪，全部对应最近一次配准失效。隔离测试验证定位失效会导致导航取消、速度适配器发出无效时间戳零请求，保护端可表现为 request_timestamp。没有故障瞬间全链路包，不能排除并发抖动。
- 初始配准仍用 1 m 对应点搜索半径。有效跟踪用 0.15 m，仅在有限、内点数足够但不收敛且旧结果仍新鲜时以 0.10 m 对同批数据重试一次，每次最多 20 轮。移除未使用的点云索引。map→odom 配合新鲜 LIO 里程计时间发布，健康证据只按通过配准的点云时间更新。保留原收敛、残差、内点、时效及停车保护。记录导航首因、速度请求异常和 LIO 首次姿态越界数值。
- 板端扫描到手柄节点复位及重新授权后，已终止当时的并行回放。旧版另报 lio_nonplanar_pose，缺少当时姿态分量，不能区分高度、横滚、俯仰或估计漂移。隔离网络仍共享 Jetson 算力，负载影响未排除。后续经用户确认切 IDLE 撤权后单独回放，未发送运动或目标、未恢复授权。
- Jetson 原生构建、79 项导航测试、启动参数检查通过。合成 ROS 复核错误初值、配准拒绝、点云断流时停止 TF、恢复及严格同戳通过。隔离网络回放静止实车数据 46 秒，按前 2 秒后 1 秒剔除边界，统计 429 个里程计样本等待地图 TF 追平的时间。旧版整段拒绝 15 次，等待 P95 为 485 ms，21 次超过 500 ms。新版部署前拒绝 0 次，P95 为 90 ms，超过 500 ms 为 0 次。回放计时相位和主机负载不同，未启动真实 Nav2 action 或控制底盘。
- 备份 ~/nav-localization-backup.7YL13xvm，保留共享 MID360 安装，车端独立覆盖 ros2_ws/gicp_install，未改私有配置或 ROSCAR-current 指向。19 份文件核对一致，14 份源码、清单、脚本和测试与本机 SHA256 一致。重启后整车与 guard 服务运行，开机自启保留。待机检查 IDLE/DISARMED，底盘请求、最终输出、串口发送与轮速均为零。证据位于本机 artifacts/nav-field-20261214/nav-test/timing-*.log 和板端 ~/nav-timing.2pbcBDml/。
- 正式安装复验核实加载新动态库，整段配准拒绝 0 次，TF 等待 P95 37 ms、最长 88 ms，超过 500 ms 为 0 次。859 次输入检查均通过定位、里程计和 TF，止于预期的无 action 服务。静止时校正平移 X 极差仍约 0.20 m，未验收定位精度。复验后再查 5 秒保持撤权零速。已清理临时构建、安装副本和测试容器，保留原始包及记录。

## 2026-12-14 Foxglove 单击地图导航（已部署）

- 经用户确认停车、解除授权、更新并重载导航后恢复授权。已核对 Foxglove 实际发布 /clicked_point，类型 PointStamped，map 系且保留历史消息。MID360 已有地图经网关授权时按每次授权新建 VOLATILE 订阅，拒绝授权前、重复、零时间戳或时差超过 2 秒的点。用已校验的 map 到 base_footprint 位姿计算目标朝向，沿用 /navigation/goal_pose 的授权、定位、替换与取消逻辑。手柄接管、建图和未授权时不接受点击。
- 本机与板端独立构建，77 项导航测试及启动参数检查通过，隔离 ROS 真实话题配模拟 action 客户端确认缓存点未执行，新点触发一次请求，撤权取消。更新包与文档，板端备份 ~/nav-click-backup.eQzSls1T。临时容器与板端构建已清理。
- 首次重载后无目标时 request_timestamp 锁存，具体原因未定。确认零速、定位及请求连续稳定后显式复位该普通故障一次，重新进入 NAVIGATION。实查 Foxglove 一个发布者，navigation_goal_navigator 一个订阅者，授权一致、ready、无活动目标、轮速 0。未发实车测试目标，等待用户自行点击。证据 artifacts/nav-field-20261214/nav-test/ 下 click-* 和 jetson-click.log。

## 2026-12-14 实车 2 米目标点导航

- 用户确认现场清空、可随时急停并允许 0.10 m/s 单点测试。核对地图与连续 6 次扫描后选车头右偏 4°、距离 2.0 m 的目标，map 坐标 (2.918, -0.404) m。Nav2 从 (0.94, -0.12) 出发，19.03 秒后报告成功。轮里程计净位移 1.744 m，停稳时地图定位 (2.728, -0.355) m，剩余 0.197 m，在 0.25 m 容差内。记录到 51 次控制循环未达到 20 Hz 的警告，未锁存故障。此次为空场测试。已执行 /robot/stop，确认 IDLE/DISARMED、轮速 0，保留导航模块。记录 artifacts/nav-field-20261214/nav-test/field-far.log。

## 2026-12-14 Jetson 部署与三点实车导航

- 用户分别确认只测待机零速的部署重启，以及落地、现场清空、可急停后 0.10 m/s 逐点实车短测。使用已校验的 67 文件包，Jetson 独立目录构建 motion_guard、navigation_bringup，unshare 仅 lo，导航 72 项与 guard 16 项、启动接线和五轮断流探针通过。初次并发测试人为断流已锁存，预期 request_timeout 实得 request_timestamp，两次复跑通过。按原路径更新源码、已构建应用文件和四个脚本，保留 colcon 前缀，旧版和私有配置留在板端 ~/nav-backup-1214.kjovn1V7。切换私有 NAV_RESUME_ON_CLEAR=true、NAV_BLOCKED_WAIT_S=120.0，保留手柄、高挡及串口跟踪。重启后自启有效，ip_serial_sender 禁用且未运行。重启前后均确认零速，使用实机配置离线核对请求上限 0.5 s，LIO 1.0 s。
- 只读复核旧包 nav-20261214-201502。以导航 fault 消息时间戳为零点，串口发送跟踪约 +407 ms 首次为零。按车轮 /odom 位置从 +6 ms 的 0.4329 m 到 +1434 ms 的 0.5258 m 共约 9.3 cm，其中首次串口零速后约 5.4 cm。旧 14.5 cm 不能当作物理制动距离。LIO 在故障附近有明显到达延迟。两种里程计和接收时间不可混用。
- 通过 /robot/set_mode NAVIGATION 及 /navigation/goal_pose 依次发三个 map 目标 (0.179,-0.131)、(0.683,-0.099)、(1.133,-0.112) m。Nav2 三次成功，峰值请求 0.10 m/s，轮里程计每段净位移 0.438、0.479、0.444 m，定位距目标 0.198、0.206、0.198 m。普通前进容差 0.25 m。三段分别有 16、16、12 次控制器未达到 20 Hz 的日志，采样出现短暂零速，均自行继续，无锁存。末次成功约 11 秒后代价地图短暂出现扫描时间早于 TF 缓存的丢帧提示。未测试实车动态避障或大角度转弯。结束执行 /robot/stop，保留导航模块，IDLE/DISARMED，复核 4 秒最终输出、串口与车轮均为零。
- 证据 artifacts/nav-field-20261214/nav-test/ 下 release-check、jetson-*、bag-timeline、deploy-standby、field-1、field-1-nav2 日志。临时容器及板端隔离构建已清理。

## 2026-12-14 优化地图导航速度短时断流（本地，未部署）

- MID360 定位目标导航经 runtime_gateway 时，适配器仍只转发 200 ms 内收到的非零速度。短时缺帧期间，状态正常、授权相同且唯一速度发布者仍在时只发带新时间戳的零速。新指令才可继续。持续断流按安全配置 request_timeout_s 从最后一条指令计时，最多 0.5 秒，到期或授权异常发无效时间戳零速并由 guard 锁存。无速度回调期间与下一回调均检查到期，迟到指令不得掩盖故障。不改 guard、手柄、跟随、建图及显式零速逻辑。包内 0.2 秒配置不新增零速间隔。
- 复用隔离 Humble 容器构建，导航 72 项与 guard 16 项单测、启动参数、请求并发与导航桥接回归通过。合成 ROS 话题探针用 0.5 秒配置，指令中断 320 ms 时首条零速约 217 ms，新指令恢复，长断流约 552 ms 收到故障信号且迟到速度未恢复。另用真实 guard 类与注入时序验证短缺帧保持授权、长断流锁存。50 ms 检查周期及调度有延迟，结果仅为软件时序，非实车刹停数据。记录 artifacts/nav-field-20261214/nav-test/gap*。
- release/navigation-20261214.tar.gz 更新并逐项校验 67 文件。临时容器已清理。SSH 超时，未切换、重启或发实车命令，待核对车端私有参数、控制负载与停车距离。

## 2026-12-14 删除导航恢复计时（本地，替代下条部署包）

- 按用户要求删除近障解除后的 2 秒等待、重规划后连续 2 秒前进指令检查、超过 200 ms 重计时及对应订阅。配地图时 NAV_RESUME_ON_CLEAR=true，障碍仍在则停车，检查通过且有新鲜有效请求即可继续。保留速度指令自身时效、急停、雷达、定位、车轮反馈及 120 秒无进展退出。雷达 guard 在手柄接管时共用，保持推杆时清障也可立即恢复。
- 旧 NAV_OBSTACLE_WAIT_S 未迁移时默认关闭自动续行。更新 release/navigation-20261214.tar.gz 与配置迁移脚本，改为替换旧字段并设 NAV_BLOCKED_WAIT_S=120.0。67 文件逐项校验，容器中验证旧配置、迁移、权限与备份保留、重复运行及拒绝歧义配置。SSH 超时，未部署、未重启、未向实车发指令。
- 隔离 Humble 构建完成，64 项导航与 16 项 guard 单测、参数接线、两次清障再挡、故障锁存和请求并发回归通过。合成扫描与车体配合 Nav2 测试通过，绕行横向偏移 0.40 m，近障撤除后 0.78 s 恢复，全堵撤除后约 2.1 s 恢复（含代价地图更新、重规划及重试，无固定清障延时）。非实车验收。记录 artifacts/nav-field-20261214/nav-test/clear-*.log，临时容器已删除。

## 2026-12-14 导航绕行与清障续行（本地，待上线部署）

- 已有 Nav2 扫描代价地图和 1 Hz 重规划支持绕行。车端首轮私有配置把等待两项覆盖为 0。用户要求恢复。待部署 NAV_OBSTACLE_WAIT_S=2.0、NAV_BLOCKED_WAIT_S=120.0。guard 从首次通过检查开始计时，重新阻塞、检查失败或间隔超过 0.2 秒都重计。Nav2 中止后同一授权每秒重试，新增连续有效前进控制 2 秒的要求，期间保持零速。Humble 的 ABORTED 无详细原因，规划或控制失败也可能触发有限时重试。撤权、取消和故障仍停止。未改速度、制动模型与传感器门限。
- BT 循环从 10 ms 调到 25 ms，控制器仍 20 Hz，Demo Foxglove 以 nice 19 启动。模拟日志仍有节拍超时，未证明 Jetson 稳定性或实车停车距离。按需导航默认前进模式到达容差沿用 0.25 m，0.08 m 参数仅调头机动模式使用。
- 隔离 Humble 构建成功，导航 64 项、guard 16 项及启动、方向停车、请求并发回归通过。虚拟机墙钟曾回拨约 0.25 秒触发保护，多进程测试改用仅测试进程共享的单调 ROS 时间，生产保持原样。真实 Nav2 + 合成扫描、里程计、车体，开启进度检查。持续障碍在 x=2.6 m 处从 y=+0.43 m 绕过，5 m 目标到 x=4.74 m。另一次通过 0.9 m 门，通道全堵停车，撤障约 4.0 秒恢复，近障突入停车余距约 0.20 m，原 7 m 目标到 x=6.74 m。两次各只发一个目标，授权未变。证据 artifacts/nav-field-20261214/nav-test/final-*.log。非车端实测。
- 多次 SSH 超时。artifacts/nav-field-20261214/release/navigation-20261214.tar.gz 含两包源码、启动脚本、测试、SHA256SUMS 和 enable_nav_wait.py，逐文件校验完成。后者默认只检查，--apply 限本人 0600 文件，备份后原子替换两项，已用临时文件验证拒绝歧义及重复执行。上线先比对板端差异，在隔离目录构建，合并上一条无效时间戳停车和 LIO 修改，核对已关闭录包和实际参数。切换、重启和实车运动按约定另行确认。本次未改板端、未发实车命令。

## 2026-12-14 导航取消后无效请求停车修复（本地）

- 更正下条归因。MID360 目标导航订阅 /navigation/lio_odom，车轮 /odom 的 156 ms 接收间隔不能证明 LIO 新鲜。按 0.10 m/s 持续 0.33 s 算仅约 3.3 cm，不能把 14.5 cm 全归于请求超时或限速调整。车端 SSH 多次超时，本机没有 nav-20261214-201502，待核对已关闭录包中取消、两个请求话题、/cmd_vel、串口发送、车轮与 LIO 反馈的时间线。
- motion_guard 收到当前来源无效时间戳后立即清除缓存，已授权时在回调内发零并锁存 request_timestamp。请求回调和周期最终发布互斥，防止旧快照再次输出。保留来源隔离、急停优先和显式复位。MID360 目标导航里程计时限改为 1.0 s，定位 TF 仍最多 0.5 s，异常时记录话题、接收年龄、消息年龄和坐标系。未改扫描、车轮反馈、请求时限或限速。
- 本机隔离 Humble 容器构建完成（有时钟偏差警告），46 项测试、导航启动参数、并发请求、跟随宽限和导航手柄 ROS 合成回归通过。新增 0.10 m/s 后空时间戳、并发旧快照、恢复有效消息仍锁存、里程计与 TF 独立时限用例。日志 artifacts/nav-field-20261214/nav-test/invalid-stamp-final.log。容器已自动清理。未部署、未重启、未发实车命令。

## 2026-12-14 首次实车导航行驶 0.48 m

- goal_navigator 新增 `state_timeout_s`（默认 1.0 s，原硬编码 0.3 s）与授权丢失诊断日志，Jetson 构建、16 项导航安全测试、隔离域 230 导航手柄回归通过。按用户要求改由我直接调用 `/control/reset_fault` 与 `/robot/set_mode NAVIGATION`（与手柄同路径）授权，不再要求现场按键；去掉我额外加的周围净空等待。
- 一次起步后 0.9 s 因车左后方 0.24 m 扫描点（推测为站人腿部）触发 `obstacle_in_stopping_envelope`；一次因 Nav2 控制器卡顿（TF 外推失败、错过节拍）使请求年龄超 0.2 s 而 `request_timestamp`。随后私有安全配置 `request_timeout_s` 0.2→0.5，nav2.yaml RPP `transform_tolerance` 0.2→0.5（本地与板端 install 同步，板端备份在 nav-test-1214）。
- 重载后实车按目标方向直行 0.481 m、横向 1.4 cm、偏航 1.5°，约 0.10 m/s。5.0 s 时 goal_navigator 判 `odometry_stale_or_frame_mismatch` 取消目标；录包中 /odom 接收间隔最大 156 ms、时间戳年龄最大 153 ms，判定仍为节点自身处理延迟（同期 BT 节拍超时、控制器错过节拍，CPU 饱和）。取消后适配器发无效时间戳零速，guard 拒收无效请求并沿用最后有效 0.10 m/s 直至 0.5 s 请求超时（0.33 s 后锁存），车多滑行约 14.5 cm：放宽请求时限的直接副作用，需让 guard 收到无效请求时立即零速。录包 `~/nav-bags/nav-20261214-201502`。

## 2026-12-14 首个实车导航目标两次起步即停

- 用户确认后在 0.5 s 扫描时限下发首个 1 m 直行目标（当前车头方向，0.10 m/s）。第一次因导航节点尚未收到新 epoch 被拒（`select_navigation_mode_first`），车未动；检查脚本此后要求导航与 guard 的 epoch 一致。期间一次 `obstacle_in_stopping_envelope` 为用户走近车左后方至 0.21 m，属正常保护；用户选择首轮仍保持障碍锁存（私有 env 的 `NAV_OBSTACLE_WAIT_S=0.0`、`NAV_BLOCKED_WAIT_S=0.0` 覆盖了代码默认的 2 s/120 s）。
- 两次目标被接受后都在约 0.3–0.7 s 内停车：guard 先后输出 4 帧和 13 帧 0.10 m/s，里程计最大 0.013 m/s，位移不足 1 cm。完整录包 `~/nav-bags/nav-20261214-194908`（已正常结束、有 metadata）显示：Nav2 控制器实际约 0.1–0.25 s 出一次指令（多次报 missed rate），适配器转发的请求年龄最大 159 ms，仍在 0.2 s 内；`/control/state`、`/robot/state` 唯一发布者、间隔不超过 75 ms，guard 保持 ARMED_MANUAL / clear。134.489 时 goal_navigator 自行判定 `motion_guard_authority_lost` 并取消目标，适配器随即按设计发出无时间戳零速，guard 锁存 `request_timestamp`。初判为 goal_navigator 内部状态时效（0.3 s，按回调处理时刻计）误判，具体是回调延迟还是发布者计数抖动尚未确认。
- 两个早期录包都是在我以只读方式打开 sqlite 时被锁库弄崩的（`database is locked`），已停止在录制中读包。Foxglove 桥接调为 nice 19。车始终未离开起点，最终 FAULT / 未授权。证据 `artifacts/nav-field-20261214/nav-test/`。

## 2026-12-14 导航扫描时限 0.5 s 与手柄复位改为单按

- 首次授权后约 4 秒、刚开录包时，guard 因 `scan_timestamp` 锁存，目标未发、车未动。扫描送达时已约 115 ms，再加 100 ms 周期，guard 看到的年龄常在 215 ms，余量仅约 85 ms；首个录包 105 秒中 10 帧超 300 ms，最大 455 ms。该录包 19:22 无日志退出、缺 metadata，库文件保留待补索引。
- 按用户决定，导航 lidar guard 改用私有 `~/.config/roscar/safety_urdf_scan05_20261214.yaml`：`scan_timeout_s` 0.3→0.5，按 guard 约束 `reaction_s` 0.86→1.05（0.12 m/s 时停车包络约多 2.3 cm），经私有 env `NAV_SAFETY_CONFIG` 指向，原 env 备份在 `~/.local/state/roscar/nav-test-1214/`。包内配置与 camera guard 不变。重新加载后参数实查为 0.5/1.05，但导航刚激活 0.4 秒又因启动负载锁存；稳态 40 秒实测扫描最坏年龄 270 ms。Foxglove 桥接调为 nice 10，新录包 `~/nav-bags/nav-20261214-193124` 以 Nice=10 运行。
- 右摇杆漂移使 LB+A 两秒复位反复失效，按用户要求改为按住 LB 再按一下 A 即复位，不计时、不查摇杆；复位仍只回 DISARMED、不授权，同时按 B/BACK 以停车为准。同步 AGENTS 与手柄、导航文档。本地手柄单测 31 项通过；板端备份旧包后部署 gamepad_teleop 五个文件（含此前未部署的去回中确认与 joy 合并 8 ms），板上编译、单测通过，隔离域 229 整车手柄回归通过。用户此前已同意手柄更新重启；在 DISARMED、零速下重启整车服务，回到 IDLE / DISARMED、无故障。/joy_raw 仍约 2400 Hz，合并参数未明显降频，待查。

## 2026-12-14 导航定位锁死排查与重新静止定位

- 接手时整车 IDLE / DISARMED、导航模块保留，`ready=false`。18:56:44 前后（约为第一次手柄接管时）Point-LIO 位姿漂到高 −0.23 m、俯仰约 6°，LIO 桥接锁存 `lio_nonplanar_pose`，此后不发 odom→base_footprint 和 `/navigation/lio_cloud`；重定位无点云、定位健康无消息，代价地图丢弃全部扫描。原因未定。
- 现场同意按计划推进。调用 `/robot/set_mode IDLE` 卸载导航，guard 回 camera、DISARMED、无故障，唯一 `/cmd_vel` 发布者。临时用户单元 `roscar-nav-static-view`（域 183、8766、UDP 配置、运动关闭、不连底盘）加载 final 地图，三件套哈希与 Mac 一致。
- 60 秒静止观测：LIO 始终 ok，导航 ready、未激活、不允许运动；map→base_footprint 117 次采样，x/y 跨度 3/1 cm，偏航跨度 0.14°，约 (−0.44, 0.00)、−8.7°。扫描年龄中位 116 ms、最大 146 ms，无超 300 ms。现场对图、整车授权与运动尚未进行。
- 现场确认对图后停止查看单元，MID360 与 8766 释放。现场 LB+Y 约 24 秒进入 NAVIGATION / ACTIVE：guard lidar、EXTERNAL / ARMED_MANUAL、新 epoch，LIO ok，定位 (−0.43, −0.01)、−8.6°；15 秒内最终速度 302 帧全零，扫描年龄最大 231 ms。板端 `roscar-nav-bag` 开始录包至 `~/nav-bags/nav-20261214-192037`（含 /chassis/serial_tx）。尚未发目标。
- 本地新版手柄（去掉接管后回中确认）仍未部署，板端运行旧版。证据 `artifacts/nav-field-20261214/nav-test/`。

## 2026-12-14 恢复整车运动总开关

- 按用户要求恢复按需授权能力，停止临时静止定位释放 MID360 和 8766，板端私有配置只改 MOTION_ENABLED=true，重启整车，保留自启及手柄、高档、发送跟踪设置。厂商 IP 串口服务仍停用。整车与 guard active，8765 监听，实际底盘 accept_velocity_commands=true，唯一速度发布者 motion_guard。
- 启动后约 12 秒采到 187 条最终速度、234 条串口发送跟踪、239 条里程计，速度均为零。急停通道健康、IDLE / DISARMED，未切模式、未签发导航授权、未下发目标。右摇杆横轴偏量仍超过 0.12，回中保护保留。未验证实车运动。记录 artifacts/nav-field-20261214/restore-motion/result.log。

## 2026-12-14 恢复主线自启并开始静止导航测试

- 车端重启后执行 systemctl --user enable --now roscar-robot，确认 enabled、Linger=yes、整车和 guard active，未再次重启 Jetson 验证。延续只发零速，MOTION_ENABLED=false、IDLE / DISARMED，厂商 IP 串口服务仍禁用。整车 Foxglove 8765。独立临时 roscar-nav-static-view 在域 183、8766 留作静止对图，切换整车导航前须先停止该临时服务释放 MID360。
- final 地图三件套哈希一致，实收 728×216 栅格、0.05 m/格。约 61 秒观测到 1150 条发送跟踪和 1204 条里程计均零速。119 次 map 到 base_footprint 采样 x/y 跨度 3/1 cm，偏航跨度 0.174°。导航 ready 有波动，最终 true，扫描和 LIO 里程计最大接收间隔 0.60/0.81 秒，27 条消息丢弃日志。未验证绝对位置、动态导航或落地运动。证据 artifacts/nav-field-20261214/nav-ready/。

## 2026-12-14 架空真实底盘零速启动与重启

- 用户授权仅发零速。MOTION_ENABLED=false，CHASSIS_SERIAL_TX_TRACE=true。真实 roscar-robot 启动一次、重启 3 次，每轮检查独立新 PID、底盘串口单一占用、禁用速度订阅、IDLE / DISARMED。观测约 108 秒，1766 条 /chassis/serial_tx、1492 条 /cmd_vel、1821 条 /odom 速度分量均为零。发送跟踪为成功写入后的 ROS 报告，非独立总线抓包，不覆盖重启发现空窗。
- 每次旧进程停止均记录 143 和 failed，第二、三次 guard 停止期间旧管理器短暂报告 ERROR。每次新实例均正常待机，最终服务与 guard active，last_fault 为空，accept_velocity_commands=false。观察器已退出，/cmd_vel 一发布零订阅。整车开机自启仍禁用，厂商 IP 服务保持停用，未切模式或授权。证据 artifacts/nav-field-20261214/raised-zero/。

## 2026-12-14 架空只读复验

- 用户确认四轮悬空。真实底盘串口仅以 O_RDONLY 独占接收，未启动会写零帧的整车驱动，未发运动指令。重启前 CH343 多次报 failed to set dtr/rts、未收到数据，用户现场重启后恢复。早先临时静止导航随重启退出。
- 重启后约 624 秒，末次统计 12468 个有效底盘反馈帧，开头一次帧同步失败，最大接收间隔 0.051 秒。前后和横向速度全零，启动后单调时间 64.626、64.676 秒两帧角速度 +0.002 rad/s。首次断网预检因非零退出，现场确认重启、反馈连续归零超过两分钟后重新开始，以历史两帧为基线，新增非零或断流即停止后续轮次。WiFi 单独 5 次，手柄 USB 逻辑去授权再授权单独 5 次，联合 3 次，无新增非零反馈。最后 10 分钟包含重连测试。
- 重启后隔离域 197 仅 joy_node 与订阅器，两段共 7946 条 Joy，无按键，前后轴死区内，横向转向轴持续约 +0.143 至 +0.146，超出 0.12，Linux js0 原始轴 3 也有偏量。未改死区。未覆盖无线配对、真实驱动发送、整车服务重启、授权和落地运动。未排除 USB 故障或下位机问题。WiFi、js0 恢复，测试退出，整车及厂商 IP 服务仍停用。证据 artifacts/nav-field-20261214/raised-rx/。

## 2026-12-14 恢复静止导航查看

- 现场未独立切断电机动力，真实下位机尚未复验。保留整车 stopped（原 failed）/disabled、MOTION_ENABLED=false 和厂商 IP 服务停用。地图三件套与本机 SHA256 一致。Jetson 临时用户服务 roscar-nav-static-view 在域 183、8766 运行已有地图静止定位，先加载 mid360_install 解决 Foxglove 原始雷达消息定义缺失。切回整车前用 systemctl --user stop roscar-nav-static-view 释放雷达。
- 10 秒收到 94 条 scan、94 条 lio_odom、165 条定位健康消息，同时日志有 23 次丢消息和 5 次 GICP 拒绝。复查 ready=true、active=false、allow_motion=false、无授权，cmd_vel 零订阅，真实串口无占用。未发目标，未恢复运动，未确认实际对图或动态导航。

## 2026-12-14 断网、手柄重连隔离验证

- Jetson 保持整车停用、MOTION_ENABLED=false、ip_serial_sender 禁用。确认真实底盘串口无占用后临时将权限由 0660 改为 000，用 inotify 监视打开和修改事件。板端独立 ROS 域 197 仅本机运行真实手柄、限速器、遥控节点和独立 PTY 底盘驱动，模式请求由拒绝授权的测试服务记录，未连接整车调度器或真实电机。
- xpad 驱动解绑重绑一次，USB 接收器逻辑去授权再授权一次。两次 js0 消失后恢复，joy_node 均重新打开。另用 NetworkManager 主动断开 Wi-Fi，14 秒后开始重连，断开至重新激活约 32.7 秒，SSH 恢复。早先一次 SSH 不通期间接口仍 up，未计作断网。
- 约 170 秒内 8080 条 /joy，无按键、驾驶轴越过死区、模式或速度请求。虚拟串口 2924 帧逐字节均为零速，真实串口未观察到打开或修改，观察器不统计被拒绝的尝试。测试进程已退出，恢复原串口权限，整车仍未运行。证据 artifacts/nav-field-20261214/reconnect/。未测试手柄无线重新配对、带授权控制或真实下位机，不能据此排除硬件异常。

## 2026-12-14 无操作倒车与底盘串口冲突

- 复查确认 ROSCAR-current 已切至 ROSCAR-main-20261214，整车服务于 17:26:35 启动，私有配置 MOTION_ENABLED=false。该次启动手柄日志只有就绪，无接管。17:32:05 无线网络掉线，17:32:18 重新获取地址。ip_serial_sender 在无线和有线地址切换时两次打开 /dev/wheeltec_controller，先一批完成 100/100，17:32:27 又开始发送。17:32:28 驱动出现不完整写入，最终停车帧也失败，17:32:29 服务退出。同一 USB 分支的音频设备随后重置。早期启动阶段也有 IP 发送和手柄接管，不能把两次倒车都归因于手柄。
- 核对厂商程序源码，IP 帧和速度帧同长度、帧头尾及异或校验，类型不同。IP 前两字节落在速度字段，若固件未分流将解作负值。缺少当时串口抓包、底盘固件分支与同步轮速，不能证明实际解码和唯一根因。原 ROS 驱动只锁 /tmp 文件，厂商程序锁真实串口，互不排斥。
- 停用系统 ip_serial_sender.service 并隔离原程序，已核对 inactive/disabled。整车自启动临时禁用，保留失败记录，MOTION_ENABLED=false。板端原始日志、源码和程序备份在 ~/.local/state/roscar/serial-incident-20261214/。不要恢复 IP 直写。重新启用整车或实车运动须另行确认。
- 运行入口拒绝冲突服务或占用，运动关闭时底盘不订阅速度。Linux 串口加设备 flock 和 TIOCEXCL，退出时避免在 ROS 上下文失效后继续 spin。更新 SOURCE_MANIFEST。Jetson 独立构建 3 包，当前版本使用独立 chassis_install，旧链接另存。用隔离域 197 的 PTY 对照，旧版允许另一进程打开并锁定同一设备，新版拒绝前置占用与二次打开，正常退出后可重开，两个空载场景分别仅有 8 个零帧。证据 artifacts/nav-field-20261214/serial-*。未启动真实底盘，未做实车复验。后续先断驱动动力、独立监听串口，核查网络切换、串口中断、供电、控制器失联停车及独立急停，再评估能否恢复。

## 2026-12-14 手柄异常倒转排查与主线部署

- 用户报告手柄连接后意外倒转。板端旧服务日志有 ROS_CONTROL 接管、启动后系统时间大幅跳变与 request_timestamp 故障，随后观测 /joy 约 2000 Hz。缺事发瞬间的手柄、串口写帧和轮速同步记录，不能认定原因。经 /robot/estop 锁存急停并核对零速。现场随后手动复位并再次接管，切换前确认手柄松开、速度为零，/robot/stop 返回成功。
- 新增接管和松开 LB 后的二次确认。全部按键松开、驾驶轴回中至少 0.3 秒，再单独回中按 LB 后才接受推杆。越界轴和非法按钮无效。更新手柄接口与长期操作说明。Mac 手柄单测 33 项通过，隔离 Humble 容器导航单测报告 57 项 OK（进程退出卡住，回收容器），另跑整车手柄、扫描恢复与导航手柄合成回归均通过，覆盖持续按 LB 及偏杆重按不发车。
- Jetson 新目录 ROSCAR-main-20261214 校验 671 个文件，编译 motion_guard、navigation_bringup、demo_motion、gamepad_teleop、joy_rate_limiter、roscar_api 六包，复用原底包与驱动。final 三件套传至 ~/ROSCAR-maps/nav-20261214/ 且哈希一致。备份位于板端私有 ~/.local/state/roscar/nav-20261214/。已将运动启动开关置 false，保留手柄、高档和串口跟踪开关。用户已允许切换和重启，禁止动车。切换期间 Mac 换网，最后收到停车成功，仍需复查当前软链、服务、保护状态与串口零速。未进行实车运动验证。

## 2026-12-13 导航实机调试计划

- 新增 [导航实机调试计划](docs/demo/导航实机调试计划.md)，同步根目录与整车文档索引。仅覆盖已有地图导航，先隔离静止定位，再经现场确认授权，分段试跑并记录停车与转弯数据。
- 核对查看脚本、按需入口、手柄映射、导航话题和最终栅格候选点。仅文档和本机静态核查，未部署、重启或实车操作。

## 2026-12-13 本机 Webots 走廊仿真

- 新增 `scripts/run_webots.sh`、`scripts/webots/` 和本地快捷入口 `data/maps/启动走廊仿真.command`。复用 12-08 mini_akm 物理模型与交互桥，用 12-11 final 栅格生成 250 块墙体；按假定墙高 2.4 m 和水平地面生成 118426 点参考云，未改动现场地图或原始 PCD。用法见 `docs/MID360导航接入.md`。
- 恢复失效的 Colima 虚拟机，安装 Webots R2025a，复用 Humble 导航基础镜像编译 Livox 消息、Point-LIO、small_gicp 三包，保留运行镜像 `roscar-webots:humble`。下载及构建临时文件已清理。每次启动用独立容器编译当前导航依赖 10 包，退出 Webots 时自动回收。
- 复核 WBT 反投影与 3605 个占用格逐格相符、10 个网格引用有效、ShellCheck 通过。运行参数实查 0.10 m/s、规划半径 0.50 m。小地图发目标 (1.50, −0.25) m，Nav2 成功，16.0 秒行驶 1.462 m，后轴真值停车误差 6.09 cm，末秒速度低于 0.001 m/s，墙体接触采样为零，已恢复可选点。到达后两张代价地图偶发丢弃时间戳早于 TF 的扫描，定位仍持续更新。记录在 `artifacts/webots-roscar/20261213-122817-YEG3te/`。
- 只验证本机仿真短程转向，未覆盖全部岔路，未接实车、硬件驱动或 motion_guard。地图、模型及桥接资产是本机依赖，不随 Git 分发。

## 2026-12-12 导航近距停车、障碍等待与手柄降载

- 用户要求缩小停车距离、被挡后自动继续，并按 URDF 取车身尺寸。新增 `safety_urdf.yaml`，仅在 Demo 配置已有地图时默认启用，同时启用方向停车和 0.10 m/s 巡航。由厂商网格算得车身 x −0.103～0.169 m、y ±0.095 m。行驶时离车身约前 23、侧 17、后 17 cm。
- `motion_guard` 新增默认关闭的 `obstacle_wait_s`：EXTERNAL 下障碍停车不再锁存，连续畅通后在原授权继续，其他故障照旧锁存。`goal_navigator` 新增 `blocked_wait_s`，无路时每秒重试原目标，限时放弃。速度适配器在 Nav2 以明确零速结束后最多保持零速 2 秒，避免误锁存。启用等待时代价地图用无回波方向擦除已离开的障碍。
- 新增 C++ 包 `joy_rate_limiter`：`joy_node` 改发 `/joy_raw`，限到 50 Hz 再发 `/joy`，按键和十字键变化立即通过。针对 12-11 实测手柄 1000 Hz 以上刷屏、`gamepad_teleop` 占满一核。
- 验证（本机 Humble 容器，合成数据）：相关包编译通过；guard、导航、手柄单测通过；限速器 1244 Hz 输入、50 Hz 输出，80 次按键变化全部保留；真实 Nav2 加模拟小车通过 0.9 m 门口，被人墙挡住后停车等待、人走后 3.8 秒继续，途中有人踏入时停在 0.20 m 外，全程一个目标和一次授权到达。Demo、导航、倒车及方向保护回归通过。`test_ackermann_follow_runtime` 偶发失败，改动前代码同样出现。
- Colima 虚拟机系统时钟约每 10 秒回跳 0.46 秒，会误触发时戳故障；本次在容器内用单调时钟替代后测试。
- 未部署、未实车。上车前核对：裁剪框缩小后雷达是否扫到车身外的线和支架，以及实际刹停距离。

## 2026-12-11 整理用户涂改后的地图

- 用户用编辑器涂好 `map_20261211_181052_edited`。在此基础上整理边框，另存 `map_20261211_181052_final` 三件套（`data/maps/`，不进 Git），涂改版与原图不动：墙线拉直并统一为约 10 cm 粗、外围完全封闭、去掉毛刺和窄于 25 cm 的杂物缝隙。
- 核对：墙面外移不超过 7 cm，按 0.25～0.40 m 半径检查起点到左右两端和两条岔路均连通；按 map_server 的阈值换算，没有能走的格子紧邻未知区。仅在 Mac 上处理，未传到车上，未做导航实测。

## 2026-12-11 地图编辑器与未知区域阈值

- 按用户要求新增 Mac 本机地图编辑器 `scripts/edit_map.py`（浏览器界面 `edit_map.html`，仅标准库、仅监听 127.0.0.1）：画笔、直线、方框、撤销重做，原图不改，另存 `_edited` 三件套。
- 核对 Nav2 Humble 源码发现：map_saver 默认 `free_thresh: 0.25` 会让未知灰色 205 在加载时变成能走。存图脚本、`/navigation/save_map` 和编辑器改用 0.196。已存的两份原图 yaml 仍是 0.25。**板端未更新**（小车已关机），下次开机需同步 `mid360_core.py` 与 `save_navigation_map.sh`。
- 验证：编辑器文件处理 11 项、建图核心 26 项单测通过；在地图副本上用浏览器实测涂改、撤销、保存，落盘像素与画面一致，原图未变。阈值结论来自源码和换算，未在板端加载验证。

## 2026-12-11 手柄保存地图与 guard 修复上车

- 按用户要求新增手柄存图：建图时两摇杆回中，按住 LB+十字键上或下一秒，由 `cloud_map_recorder` 的新服务 `/navigation/save_map` 在板端 `~/ROSCAR-maps/` 写出同名 yaml/pgm/pcd，不覆盖旧图，失败不留残件，播报结果。不改变模式和运动。修复 `save_navigation_map.sh`：`grep -q` 提前关闭管道叠加 `pipefail`，会误报没有点云服务而只存栅格。
- 保存了本轮地图（36.4 × 10.8 m）：`map_20261211_180237` 与重启前的 `map_20261211_181052`，板端 `~/ROSCAR-maps/` 和 Mac `data/maps/` 各一份，哈希一致，不进 Git。
- 板端按最小补丁替换 11 个安装文件并重启 `roscar-robot.service`（PID 1583 → 33920），含 `2ba2eb2` 的 guard 订阅修复，试用开关未动。板端源码目录未同步，从那里重新构建会丢掉本次补丁。回退文件在 `~/.local/state/roscar/save-map-backups/20261211-181121/`。
- 验证：纯 Python CI 通过；新写图函数与 map_saver 保存的栅格逐像素一致；Jetson 隔离 ROS 域内手柄存图、扫描恢复接管回归通过。guard 请求调度回归新旧版都偶发失败：前五轮各失败 1 次，后十轮旧版 0 次、新版 1 次。查看到的新版失败原因为 `request_timestamp`，当时板端负载约 10，旧版那次原因未留。旧版在板上未复现 `request_timeout`，**因此不能证明该修复解决了 17:32 的误报故障**。真实手柄按键存图和重启后的建图尚未实测。

## 2026-12-11 README 统一为一条整车路线

- 按用户要求，README 不再区分 Demo、C、B，只写一条整车路线，启动入口仍为 `scripts/run_demo_onboard.sh`。脚本名、文档路径和代码未改。原先按通用入口写的 ReID、语音急停和主人丢失时长，改为整车入口的实际默认值。AGENTS.md 同步这条约定。
- 最小审查核对了 README 链接和残留的路线称呼。只改文档，未运行测试，未动小车。

## 2026-12-11 Demo 按需整车确立为项目主线

- 以 `scripts/run_demo_onboard.sh` 和 `docs/demo/README.md` 作为 Jetson 整车与联调入口。同步 README、协作约定、架构和分阶段计划。C 作为 Demo 的视觉感知模块，B 保留为通用感知的默认选项。
- 本次提交归集 MID360 建图和导航、方向保护、手柄恢复、UDP 启动恢复、Foxglove 布局及两套 mini_akm 仿真模型生成器。将扫描故障接管回归接入 Demo 测试入口，更新阿克曼运行时测试替身以接受 Point-LIO 的启动选项。
- 纯 Python 回归、两套 URDF 重新生成及网格引用核对、脚本静态检查和 Markdown 链接检查通过。复用 Humble ARM64 镜像，15 个包构建通过，46 项导航单测以及手柄接管、方向保护、Nav2 倒车和平滑、导航桥回归通过。日志在 `artifacts/demo-mainline-20261211/`。此次整理在本机进行，实车状态与验收范围沿用下方联调记录。

## 2026-12-10 恢复导航启动与 MID360 出图

- 实车 LB+Y 后运转模式返回 `navigation_start_timeout`，新起的导航组件未就绪。保留原 ROS 域和节点，仅改变探针传输配置复查，同一只读探针使用原 Fast DDS 共享内存配置时卡在节点创建，切换 UDP 后立即收到 `/robot/state`。
- Demo 的导航子服务和 guard 可用 `DEMO_MOTION_FASTDDS_PROFILE` 指定通信配置。Jetson 启用了仓库的 `fastdds_robot_udp.xml`，继续使用原有域。仅通过运行时重新加载导航子服务与 guard，整车 PID 58629 保持运行。启动脚本回退文件位于板端 `~/.local/state/roscar/nav-udp-backups/20261210-214924/`。
- 新启动的实车导航进入 NAVIGATION/ACTIVE 并实收 33 帧扫描和栅格地图，Point-LIO 报告正常，观测的 633 帧最终速度指令均为零。Nav2 生命周期节点全部激活，Foxglove 无线连接另收到 7 帧二维地图和 26 帧三维点云。未下发导航目标。两份证据位于 `artifacts/nav-start-recovery-20261210/`。

## 2026-12-10 板端启用建图试用开关与一键接管

- 按用户确认先保存当前二维地图。Jetson 同时保留 21:16 的旧三维点云；当次导出前建图模块已退出，当前内存中的三维点云未能另存。Mac 副本位于 `artifacts/gamepad-scan-recovery-20261210/maps/`。21:37 的栅格为 333 × 192、分辨率 0.05 m，旧点云为 35,026 点。
- 在原板端版本上部署本次 9 个文件的最小补丁，按摘要核对候选与安装产物。私有环境启用 `NAV_MAPPING_IGNORE_SCAN_TIMEOUT=true`、`NAV_MAPPING_CHECK_LIO_POSE_JUMP=false`、`NAV_CHECK_PROGRESS=false`。整车服务从 PID 14636 重启至 58629。代码回退文件在板端 `~/.local/state/roscar/teleop-backups/20261210-214212/`。
- 板上隔离 ROS 域用实际调度器、手柄节点和 guard 复现扫描断流。数据恢复后持续停车，新的单次 LB+START 获得新授权，回中状态下最终速度全为零。正式服务重启后实收 158 帧零速度指令及手柄数据，系统处于 IDLE/DISARMED。随后观测实车手柄的一次接管和 B 停车，全段最终速度 393 帧为零，其中接管期间 107 帧；按 B 后回到 IDLE/DISARMED。日志位于 `artifacts/gamepad-scan-recovery-20261210/`。

## 2026-12-10 建图门限试用开关与手柄重新接管

- Demo 新增三个默认关闭或保持原判定的试用覆盖项。可跳过已有扫描的 300 ms 接收间隔检查、关闭建图模式下 Point-LIO 的平面位姿跳变锁存、关闭 Nav2 的 15 秒进度检查。速度指令的 200 ms 时效与手柄的 500 ms 失联检查保留，用于停止输出之前收到的非零指令。
- 建图保留且停车时，扫描恢复后可按一次新的 LB+START 复位 `scan_timeout` / `scan_timestamp` 并请求接管。接管确认后须先收到新的摇杆回中帧，随后推杆才允许非零输出。扫描恢复本身不会复位或启动小车。
- 本地 76 项专项单测和 2 个子测试通过。Jetson 独立本地域验证扫描间隔开关、指令超时、手柄接管回中以及急停和失联回归，另通过 Nav2/LIO launch 参数检查。测试未驱动实车。此阶段保留原板端部署，后续启用记录见上。

## 2026-12-10 手柄建图试用跳过扫描时间戳年龄上限

- 近距回波开关确认生效后，实车再次因 `scan_timestamp` 锁存。12 秒内 125 帧扫描中 3 帧年龄超过 300 ms，最大 552 ms。用户要求去掉该判定。新增默认关闭的 `ignore_scan_age`，Demo 仅在未配置已有地图的建图入口读取 `NAV_MAPPING_IGNORE_SCAN_AGE`。板端已设置为 true，继续校验扫描接收间隔、正向有效时戳、TF、速度请求和急停。
- Jetson 隔离 ROS 域使用实际 lidar guard 启动脚本，关闭运动并注入零速、静态 TF 与扫描。550 ms 的扫描时间戳可通过，未来扫描时间戳、扫描断流、过期速度请求分别因 `scan_timestamp`、`scan_timeout`、`request_timestamp` 被拒绝。Shell 语法、部署 Python 编译与差异检查通过。
- 当前地图先存至板端 `artifacts/demo-runtime/maps/pre-scan-age-change-20261210-211628.yaml/.pgm/.pcd`，点云 35,026 点。核对停车状态后复位本次扫描时戳故障并经运行时退出至 IDLE/DISARMED，唯一速度发布者已核对。整车服务 PID 14636 未变，下次手柄进入建图加载新开关。

## 2026-12-10 手柄建图试用跳过近距回波判定

- 用户要求先由现场人工遥控把握避障。新增默认关闭的 `ignore_near_returns`，只跳过已有有效回波的制动包络判断，继续检查扫描完整性、时效、帧和 TF，并沿用速度限幅、急停和失联处理。Demo 只有未配置已有地图的建图入口读取 `NAV_MAPPING_IGNORE_NEAR_RETURNS`。板端私有 `robot.env` 已为本次试用设置为 true。
- 本地 14 项 guard 专项测试及 2 个子测试通过，覆盖默认就近拦车、试用忽略有效近距回波、无效扫描仍拒绝。板端按部署版本适配同一最小改动，在隔离域、运动关闭的 guard 中读取到 `ignore_near_returns=true` 和 `radar_required=true`。
- 板端先保存原会话的 `artifacts/demo-runtime/maps/pre-return-gate-20261210-210626.yaml/.pgm/.pcd`，点云 43,848 点。检查车辆静止后只复位这次近距回波的 FAULT，经运行时退出建图至 IDLE/DISARMED，唯一最终速度发布者仍在。整车服务未重启。下次由手柄进入建图时加载新选项，现场遥控尚待用户操作。

## 2026-12-10 Foxglove 无线建图布局

- 用户现场按 LB+Y 后，模式切换约 21 秒返回成功。板端采样 6 秒收到 62 帧原始点云、19 帧 Point-LIO 点云及 5 帧栅格，Foxglove 无线布局实测显示左侧初始栅格和右侧三维点云。建图模块持续运行，Point-LIO 状态正常。运动保护另因 `obstacle_in_stopping_envelope` 锁存，在 34 帧扫描中均有 0.64 m 以内回波，最近约 0.44 m，方位约 −148°。车辆回到 IDLE，建图模块保留。
- 新增 `foxglove/mid360-mapping-layout.json`。全局二维栅格和三维 Point-LIO 点云分别固定在 `map` 和 `odom`，原始点云默认关闭。底部显示车辆模式、Point-LIO 状态、停车保护和速度曲线。
- Mac 经 Wi-Fi 连接 `ws://192.168.2.172:8765`，WebSocket 协商 `foxglove.sdk.v1`，实收 `/robot/state`、`/control/state` 和 `/odom`。Foxglove Desktop 3.7.0 已导入并打开新布局，实测显示车辆状态和速度曲线。布局的六个面板引用通过 JSON 结构核对。检查时车载建图模块未启动，地图和三维点云显示待现场开始采集后确认。

## 2026-12-10 启用 MID360 顶板试用外参

- 用户同意结束实测核对，先按尺量和模型估算试用。Jetson 新建私有配置 `~/.config/roscar/mid360_topdeck_trial_20261210.yaml`，`xyz = [-0.0085, 0, 0.307]` m，`rpy = [-0.00396158, -0.00595330, -1.57079633]` rad。横滚、俯仰取最后一批静止 IMU 初值，偏航按照片里的接头朝向，前后偏移来自尺量和模型。点云高度核对仍未形成可靠的地面或箱顶参照；试用配置中的 `confirmed: true` 仅用于通过启动器的配置门槛。
- 板端 `robot.env` 新增 `MID360_CONFIG` 指向试用文件。新 shell 加载整车环境后读回了试用路径，已用部署版本的 YAML 加载器、外参构造器和 launch 参数检查核对其可读取，确认雷达 +X 在车体参考系朝右。整车服务 PID 14636 未变，导航模块尚未启动，下次启动模块时读取。移除 `robot.env` 的该覆盖项即可恢复此前默认配置。

## 2026-12-10 MID360 箱体高度参照复测

- 用户将高 150 mm 的箱子放在距车头约 1.5 m 处。独立域分两次采到 108 / 105 帧点云，最终速度和轮式里程计位移均为零。前方在距雷达约 1.71 m 识别到与该位置相符的窄纵深回波。前壁附近的高度峰换算为雷达离地约 278–280 mm，但对应区域沿前后只有约 30 mm。按前壁剖面向后取点，主回波沿前后从距雷达 102 mm 变到 85 mm，未形成可作为箱顶使用的稳定水平面，无法据此确认 307 mm 或用它替代尺量值。
- 候选 `~/.config/roscar/mid360_topdeck_20261210.yaml` 仍待验证，整车运行入口保持现有配置。实测记录见 `artifacts/mid360-mount-20261210/box-150mm.json` 和 `box-150mm-surfaces.json`。

## 2026-12-10 MID360 圆罩高度与原始点云复核

- 用户现场补量蓝色圆罩最高点约 320 mm，与金属底面 260 mm 和 Livox 60 mm 整机高度一致。两条尺量换算均得到点云原点约 307 mm。追加 118 帧静止点云，确认 Livox 驱动成功选择毫米分辨率的 32 位坐标，驱动外参为单位变换。轮式里程计及最终速度均为零。
- 过滤点云置信度后，前方 258 mm 附近仍有 5,771 个正常回波，307 mm 附近有 515 个，另一次接近估计高度的平面拟合为 288 mm。无法将多个平面中的任何一个直接确认为轮下地面。导航入口仍指向原配置，候选待用已知离地高度的纸箱水平顶面复核。证据 `artifacts/mid360-mount-20261210/origin-height-recheck.txt`。

## 2026-12-10 MID360 平地静止复测

- 用户将小车停在前方约 3 m 开阔的平地。独立 ROS 域两次采到 121 / 100 帧真实点云，轮式里程计和最终速度全程为零。按静止 IMU 重力筛选接近尺量值的回波，两批拟合距离分别为 288.1 / 287.2 mm。分方向复核时，前方稳定回波的高度峰值为 258.1 mm，100 帧的前后半段一致，距尺量折算的 307 mm 约 49 mm。当前点云不足以确认哪个平面对应该车四轮所在的地面。
- 按用户提出的复测通过后启用条件，候选仍为 `confirmed: false`，正式导航入口未改。检查退出后 MID360 临时监听已释放，整车服务 PID 不变。请用户补量地面至光学圆罩最高点，独立复核此前的底面读数。复测证据 `artifacts/mid360-mount-20261210/openfloor-retest.json`。

## 2026-12-10 MID360 顶板安装外参初测

- 实测地面到雷达底面 260 mm，加 Livox 图纸标注的 47 mm，点云原点估计高度 307 mm。照片标注顶板前缘到雷达 100 mm、后缘到雷达 65 mm。结合实物参考模型的顶板前后缘 x = +124 / −106 mm 和 65 mm 雷达机身长度，两侧均推得雷达中心 x = −8.5 mm。用户现场确认左右基本居中，暂用 y = 0。照片车头朝上、接头在左，按官方坐标图换算 yaw = −90°。
- Jetson 用独立 ROS 域启动传感器检查，两批共 156 帧 MID360 点云（约 10 Hz），同采样窗口内实车轮式里程计无位移、最终速度指令均为零。第一批最明显的近水平面距雷达约 71 mm。第二批按 IMU 重力对齐后，307 ± 25 mm 带内仅 666/98,800 个采样点，候选拟合距雷达约 335 mm，分布狭长，地面与倾角待在开阔平地复测。IMU 静止重力换算得到 roll ≈ −0.79°、pitch ≈ +0.19°，暂作复测初值。
- 板端私有候选配置 `~/.config/roscar/mid360_topdeck_20261210.yaml` 已写入并通过外参解析，网络、扫描、里程计及点云建图参数与原配置一致。候选保留 `confirmed: false`，正式导航入口仍指向原配置。证据 `artifacts/mid360-mount-20261210/static-findings.json`。

## 2026-12-10 Jetson 底盘串口映射恢复与手柄检查

- 用户确认新 USB 线直连底盘控制板。Jetson 新增 `/etc/udev/rules.d/99-roscar-wheeltec-controller-local.rules`，按 VID/PID `1a86:55d4` 和序列号 `5C98182216` 将底盘映射到 `/dev/wheeltec_controller`，当前指向 `/dev/ttyCH343USB1`。仅触发该 tty 的 udev 事件，核对 `wheeltec:dialout`、`0660` 和服务账号读写权限。原厂规则保留，麦克风序列号 `0004` 仍走原映射。
- 整车服务于 20:06 CST 启动，底盘串口成功打开，`roscar-robot.service` 和 `roscar-demo-guard.service` 运行中。核对 `joy_node` 打开的输入设备与 Xbox 模式手柄的 udev 链接同为 `/dev/input/event6`，`gamepad_teleop` 已订阅 `/joy`，`/robot/set_mode` 已上线。5 秒内接收 105 条 `/joy`（8 轴、11 键）、101 条 `/odom`，唯一 `/cmd_vel` 发布者为 `motion_guard`，101 条速度采样均为零。车处于 `IDLE / DISARMED`，验证覆盖串口收包和手柄输入链路，接管按键和实际运动留待现场测试。

## 2026-12-08 阿克曼保护包络计入后轴离障位移

- 方向保护可选使用私有安全配置中的实测后轴位置和最小转弯半径下界。将后轴朝离障方向的最小位移从车身角部的反向扫掠中扣除，并覆盖后轴偏置和观测余量。用示例半径 0.35 m、后轴 −0.07 m 和估计车身，前进时后向边界从 46.6 缩至 37.0 cm。前向与侧向继续覆盖保守转向包络。默认估计配置未启用收紧，输入或轮速超出配置曲率边界由 guard 拒绝。
- 最小审查核对车头与车尾镜像、后轴坐标和转弯角部扫掠。23 项 guard 单测及 2 个子测试通过，Humble ARM64 `colcon` 构建通过。真实 guard 合成 ROS 联调分别用后方 0.50 m 和 0.40 m 验证前进放行、倒车受阻、换向等待和倒车遇障锁存。真实 Nav2 联调中 0.40 m 后方回波下输出前进，轮速断流后停止并取消目标。证据 `artifacts/ackermann-trailing-clearance-20261208/`。实车标定与部署尚未进行。

## 2026-12-08 MID360 导航按行驶方向检查停车范围

- 实车导航与 Demo 的 lidar guard 接入 `NAV_DIRECTIONAL_CLEARANCE=true`。开启后 Nav2 用静止车身加余量，guard 根据实测轮速输入、最近输出方向、当前扫描和配置上限计算制动包络。按现有估计参数，停稳的矩形半宽约 0.34 m；前进检查的后向范围约 0.47 m，原全向圆约 0.64 m。前进转弯时仍覆盖车身侧边和尾部扫掠。
- 仅待执行方向有障碍时发零速并保留授权；换向先等待旧方向制动。已在制动范围内的障碍、轮速失效、扫描异常照常触发停车及故障锁存。功能默认关闭，急停、时效和授权机制沿用原实现。
- 复用 Humble ARM64 镜像完成构建与导航 45 项、guard 21 项测试。真实 guard 进程逻辑用同一单调 ROS 时钟验证车后 0.50 m 拒绝倒车并允许前进、换向先发零速、在倒车过程中遇障碍锁存。真实 Nav2 联调确认相同后障碍下能输出前进，轮速断流取消目标；原全向配置的倒车与停车回归通过。较早联调曾触发请求时戳、里程计或请求时效保护，日志保留，复测沿用原时效阈值。证据 `artifacts/directional-clearance-20261208/`。
- 核对独立导航和 Demo 共用配置、前后制动边界、锁存与调用入口；ShellCheck 与 `git diff --check` 通过。两路板端 SSH 超时，本轮未部署或启用。实车车身、MID360 覆盖与制动模型仍需实测。测试临时容器和构建输出已回收，原导航镜像保留。

## 2026-12-08 实车导航入口加入阿克曼倒车

- Demo 按需导航与独立实车导航入口接入 `NAV_ACKERMANN_MANEUVERS=true`，默认仍需显式启用。MID360 目标点导航开启 Reeds–Shepp 与 RPP 倒车，倒车按 guard 配置限速并缩放角速度以保持曲率。采用 KTH 的分段最小 jerk 平滑，使用实车规划轮廓、车体半径参数与最新代价地图核验，保留换向点和目标位姿，校验失败沿用原 Smac 路径。Webots 小地图桥的固定距离腾位留在仿真。
- 路径失效时重规划。Nav2 中止时导航适配器保持零速，在同一授权下最多重试两次。定位、扫描、授权失效仍走原停车保护。默认 8 cm 是 Nav2 到达容差，实车 10 cm 停稳误差尚待现场测量。
- 复用本机 Humble ARM64 导航镜像，`colcon` 构建 16 包，导航单测 45 项和启动参数核查通过；原导航与桥接运行时回归通过。在真实 Nav2、适配器、guard 进程中注入扫描、地图和里程计，实际验证平滑 33→81 个位姿、不可达目标零速重试、倒车原始指令 −0.20 限到 −0.10 m/s、车后障碍触发故障并持续停车。旧 TF2 0.25.22 有一趟在 costmap 退出阶段卡住，隔离容器升级 0.25.24 后复测进程正常退出。保留证据 `artifacts/ackermann-board-nav-20261208/`，移除任务临时容器与构建输出，停用任务启动的 Colima。
- 最小审查核对实际入口、限速与曲率、权限和重规划边界，ShellCheck、XML 校验与 `git diff --check` 通过。已知板端 Wi-Fi 和有线 SSH 均超时，本轮停在本地源码与验证，未同步 Jetson、切换服务或发实车运动指令。

## 2026-12-08 KTH 阿克曼轨迹优化对照

- 参考东北大学 T-DT `tdt-nav-kit` 的走廊约束与最小 jerk 思路，在本机 Webots 增加可选 `WEBOTS_ACKERMANN_SMOOTH=1`。保留 Smac Hybrid-A*、Reeds–Shepp、模拟 MID360 定位、RPP 和 8 cm 到达容差。优化器把原路径按前进和倒车分段，保持换向点和目标位姿，按路径距离优化三阶导数；每次提交前核验 0.4 m 最小转弯半径、原路径走廊和最新全局代价地图上的车身扫过区域。未知格与墙体拒绝，未通过的路段保留原 Smac 路径。用实际规划探针和合成用例检查端点、曲率、换向点及墙体/未知格拦截。
- KTH 同一起点 `(2.50, -5.40) m`、同一精确目标 `(0.862886, -8.170400) m`。优化器首次规划对 51 个原始位姿中的第 0–45 个应用曲线，最大采样曲率 2.331 /m，末段换向和短倒车保留原路径；一次重规划回退原路径。比对先前同配置成功基线 `kth-drive/goal-03.json` 与优化版 `kth-opt/optimized/goal-01.json`，首次倒车前两前轮角速度绝对值 P95 从 23.27 降至 21.09 °/s，全程运动样本从 50.52 降至 44.80 °/s，峰值基本相同；停车误差 5.55 → 5.88 cm，导航用时 49.44 → 52.64 s，两趟均无墙体接触、末秒低于 0.001 m/s。当天新跑的原版因定位失效按保护停车并取消，距目标 7.40 cm（`kth-opt/baseline/goal-01.json`）；取消记录单列。`kth-opt/comparison.json` 保存统计口径，`turning-comparison.png` 对照真实仿真后轴轨迹与前轮角度。优化版在 KTH 小地图停稳，实车入口保持原配置。

## 2026-12-08 KTH 实测重建场景小地图

- 用户选中 `(0.862886, -8.170400) m` 后，车在目标附近持续以约 0.05 m/s 前后换向。定位估计最接近 6.40 cm，仍在 KTH 原 6 cm 到达容差之外，控制器报进度不足并重试。用小地图的停车接口取消并停稳（`kth-drive/goal-02.json`），随后只将 KTH 仿真的 Nav2 位置到达容差提高到 8 cm，保留 Webots 后轴真值的 10 cm 验收口径。实查运行参数为 0.08 m；恢复原起始位姿并提交同一精确目标，Nav2 在一次进度重试后成功，49.44 s，停车实测误差 5.55 cm，末秒实速低于 0.001 m/s，零墙体接触采样（`kth-drive/goal-03.json`）。小地图仍在原址，已停稳可继续选点。
- 新增 KTH 交互场景 `artifacts/webots-indoor-refined-20261208/worlds/kth_measured_drive.wbt`，沿用实测占据栅格和近似碰撞体，加上 mini_akm 及其模拟 MID360。保持实测 XY 坐标，场景与实测参考点云同步把地面抬到 Z=0；Point-LIO 和 small_gicp 使用模拟回波与实测参考配准，Webots 真值只用于停稳评分和界面车身标记。Nav2 加载 206 × 269、5 cm 的实测栅格，仍拒绝占据格及未知格。
- KTH 小地图独立使用 `http://127.0.0.1:61687/`，支持负数地图原点、按比例显示、轨迹和上次停车结果。验证了未知格拒绝、有效点提交及小地图显示。由 `(2.50, -5.40) m` 导航至 `(-1.45, -7.70) m`，直线穿过已有占据格，实际行驶 5.79 m 绕过去，零墙体接触采样，末秒实速低于 0.001 m/s，后轴真值停车误差 4.24 cm。证据 `kth-drive/goal-01.json`。复位到原试跑起点，保留上次分数供用户自行点选。
- 复用原车间容器已构建的 Humble 环境，用隔离容器、ROS domain 和 TCP 入口运行 KTH 场景。原车间仍使用 61686；两个窗口关闭时分别回收临时容器，KTH 临时运行镜像随其回收。已有 URDF、导航参数及实车部署保持原状。

## 2026-12-08 Webots 精细场景与公开 MID360 地图

- 新建 `artifacts/webots-indoor-refined-20261208/`。以原 15 × 15 m 布局和墙线为基线，把厂区隔墙升至 2.35 m，建模墙裙、踢脚线、混凝土地坪、工作台、柜体、托盘箱、立柱与低障碍。静态模型、Nav2 占据图与参考点云从同一批几何生成，旧地图与运行配置单独保留。精细栅格为 600 × 600、2.5 cm，新增 5167 个占据单元；参考点云 504868 点。全局代价地图用 2.5 cm，局部代价地图继续用 5 cm。Webots R2025a 实际加载并读到模拟 MID360 回波，保存全局截图；Nav2 和 small_gicp 实际加载同一场景的两类地图。
- 另以 KTH DynamicMap Benchmark 的 [Twofloor](https://zenodo.org/records/10886629) 为真实 MID360 样本（CC BY 4.0）。从 ZIP 前缀读取 143 帧并逐项核对 CRC，沿用发布方的世界坐标拼接后按 2.5 cm 体素采样；截取低层一段得到 426332 个实测点。按地面与车体占据高度切出 5 cm 栅格，未观测位置保留未知，地图 37882 个已观测空闲单元、1891 个占据单元、15641 个未知单元。产物、配准帧清单和数据归属位于 `public-map/`。该真实切片用于核对建图输入和栅格生成，车间闭环使用独立的 Webots 仿真地图。
- 将这份实测切片生成 `worlds/kth_measured_level.wbt`，把 5 cm 图上的已占据格合并为 1044 个碰撞体，按回波高度估计其垂直范围，并叠加抽样实测点。保留原扫描坐标与地面标高，已在 Webots 加载用于几何预览。未知区域仍以二维导航图为准。
- 精细车间使用 `goal-26.json` 的起点、朝向及同一小地图目标，单次提交。Point-LIO、small_gicp、Nav2 实际闭环，先自动倒车约 0.29 m，再绕墙行驶；全程 4.52 m、导航用时 52.32 s，无墙体接触。停稳后轴误差 6.62 cm，末秒速度小于 0.001 m/s（`webots-indoor-refined-20261208/goal-01.json`）。旧场景同口径单次结果为 7.60 cm。精细版小地图在原地址供继续选点。

## 2026-12-08 Webots 原生地图选点

- 用户要求只提交一次原目标并验证自主倒车。仿真桥在发车前检查 Nav2 起步路径，若相邻换向点过近，先用含静态墙体与模拟 MID360 障碍的最新局部代价地图检查车身后撤扫过的区域。确认畅通才低速后撤，停稳后用同一次选点保留的原目标重新规划；前后两段可用原停车按钮取消。对换向阈值、后方未知/占据区域及两段交接时的取消做了针对性检查。Webots 恢复 `goal-16.json` 的原后轴位姿 `(2.228589, 6.301920, 0.671264)`，只提交一次原目标 `(4.347947612, 7.824229356) m`。车自动倒出 0.29 m，随后绕墙，全程行驶 4.82 m，墙体接触采样为零。按后轴真值测得停稳误差 7.60 cm，末秒实速低于 0.001 m/s（`goal-26.json`）。小地图留在可选点状态。
- 排查小地图导航停在途中的问题。`goal-15.json` 原目标是 `(2.590241, 6.248602) m`，里程计与地图的变换时间短暂不重叠，随后重规划无可行路径，离目标 36.56 cm 停车。随后提交的 `(4.347948, 7.824229) m` 当时从停住的位置规划失败（`goal-16.json`）。本机仿真把局部代价地图投影到同一 `map` 坐标系，保留原点云注册时效门限。Nav2 保留仍有效的路径，失效时重规划，失败后有界等待与重试。复跑前一条时恢复原 Webots 后轴起点与朝向，初始点云配准种子仍有小偏差。第一次复跑经过原超时路段，未触发坐标变换超时，但窄弯末段偏离停车范围并开始绕圈，因此取消（`goal-17.json`），将仿真的 RPP 前视距离缩短并重跑。
- 通过小地图的同一目标接口按原始精确坐标复跑。第一个点恢复原后轴起点 `(6.656606, 4.989203) m` 和原朝向，行驶 9.27 m，未记录碰墙，停稳误差 3.83 cm（`goal-18.json`）。小地图继续使用原本机地址。
- 复跑后来提交的目标时，发现新 Nav2 action 可能沿用行为树中上一目标的路径。仿真行为树改为每个新目标先规划，再检查路径是否仍有效。局部代价地图同时使用同一静态栅格与实时雷达，仿真规划允许低速倒车。从 `goal-16.json` 的原位姿直接发车仍在窄弯被避障拦停（`goal-21.json`、`goal-22.json`）。恢复原位姿后，先用单独的导航目标倒出 0.29 m（`goal-24.json`），再从小地图提交原目标 `(4.347947612, 7.824229356) m`。第二段走了 4.54 m，停稳误差 7.13 cm（`goal-25.json`），两段均未记录墙体接触，停稳末秒实速均低于 0.001 m/s。停车误差按 Webots 后轴真值计算；导航闭环仍使用模拟 MID360 点云定位。Webots 和小地图留在可选下一目标的状态。
- 用户要求小地图，新增与本机 Webots 控制器同生命周期的二维选点面板，使用原 Nav2 的 `smoothers_world.pgm`、0.05 m 分辨率及地图原点。浏览器单击选点，按「出发」提交，按「停车」取消。蓝色车标使用 MID360 定位，橙色标记显示已发送目标。面板只绑定回环地址，沿用原导航目标和取消链路。核对了地图图片、墙内目标拒绝、状态失效后拦截发车。实际在小地图点击 `(6.606, 4.996) m`，验证发车、途中停车（`goal-13.json`）和再次从同一面板发车。第二趟从停车位置绕过长墙，行驶 7.48 m，未记录墙体接触，停稳误差 5.14 cm（`goal-14.json`）。
- 用户再次遇到按 G 无反馈。原生 Webots 地图启动即采样鼠标，左键第一次选中，第二次在约 0.22 m 内确认，黄点跟随鼠标，行驶或停稳期间不接收新选点。保留 S 确认、C 取消和 R 恢复全图。点选坐标根据当前 Webots 相机位置和朝向投射到地面，覆盖视角倾斜。回归覆盖无 G 的两次点击、长按不重复、点击另一处、移动跟随、行驶拦截、取消以及倾斜视角。已在实际 Webots 会话中验到视口尺寸校准、点云定位和 Nav2 可选点。
- 用户反馈黄色选点标记不跟鼠标。旧逻辑在左键点击后始终优先显示锁定点，后续鼠标位置虽变化却不能更新黄点。改为左键和移动都更新同一个当前指针坐标，黄点在 Webots 基本仿真步更新，只在按 S 时提交，方向键微调后再次移动鼠标即可恢复跟随。控制器回归模拟左键后连续移动四次，黄点逐步移动，并核对了 G、S、C。已重启全图 Webots 并确认仿真定位与控制器正常更新。
- 用户再次报告要连按 G 且 C 无效。旧运行日志显示 G 多次重置正在进行的选点。改为 G 只进入一次，后续按 G 保留黄点。C 或 Esc 清除候选点，优先于同一帧的提交，行驶中由 Webots 向仿真桥发送取消请求、停止下发速度并取消当前 Nav2 action。用控制器按键测试核对了重复 G、C 与 S 同帧以及取消后重选。通过共用取消处理的仿真 ROS 服务实跑，Nav2 返回取消，Webots 停稳，最后一秒速度低于 0.001 m/s（`goal-11.json`）；随后以新目标验证可再次导航，停车误差 0.24 cm（`goal-12.json`）。Webots 全图保持运行。
- 用户在 Webots 原生地图手动提交目标 `(10.267, 5.618) m` 的日志和 `goal-09.json` 均存在。该趟行驶 3.78 m，未记录碰墙，停稳误差 1.83 cm。随后反馈再次选不上时，界面已进入 `G` 选点状态，但未产生新的有效候选点。选点改为鼠标移到地图上即显示黄色候选点，`S` 可以直接确认；左键可锁定候选点。画面尺寸迟到时保留点击坐标并重试获取尺寸，仍保留方向键和取消。用控制器测试复核了悬停、尺寸迟到时的点击、方向键和取消。新实例已回到起点，继续使用上次验证的 TF2 和导航配置。
- 用户再次选点未能出发。GDB 在现场控制器的两个线程中确认 `Buffer::waitForTransform` 和 `BufferCore::testTransformableRequests` 等锁，雷达障碍层的异步 TF 查询因此卡住。临时 Humble 容器原本混装 `tf2 0.25.22` 和 `tf2_ros 0.25.24`，统一到包含上游修复的 0.25.24，恢复标准 `map→odom→base_footprint` 与带实时雷达的局部、全局代价地图。保留位姿时效与停车距离复核。选点面板要求实际选中点后才接受 `S`，避免未点击时提交车身当前位置。
- 统一 TF2 后第一次复跑同一目标，行驶 6.21 m，墙角避障提示前方碰撞并中止，未记录墙体接触，停稳距目标 2.14 m（`goal-07.json`）。仿真轮廓改用以 Webots 后轴为原点的模型碰撞包络及余量 `x=[-0.08, 0.32] m`、`y=±0.15 m`，局部与全局代价地图均实查生效。
- 最终使用同一地图和原选点 `(6.599073, 4.942012) m` 从起点复跑。小车从长墙左端绕行，走了 7.79 m，未记录墙体接触，后轴真值停稳在 `(6.577457, 4.931183) m`，位置误差 2.42 cm，最后一秒实速低于 0.001 m/s。雷达扫描保持接入代价地图，控制器 TF 持续更新，`goal-08.json` 存档。Webots 保持全图实时运行并显示可选下一目标。本次只验证本机仿真。
- 核对用户按 `S` 提交的目标 `(6.599, 4.942) m`，Webots 和 Nav2 均有接收记录。原运行中控制器读到过期的 `map↔odom` 变换，坐标转换失败却返回到达。车没有移动，Webots 后轴真值距目标 4.886 m。原始证据为交互场景的 `goal-02.json` 和 `before-tf-retry.*` 日志。
- 仅更新本机交互仿真。试用 Cyclone DDS，并将局部代价地图切到 `map`，通过独立 TF 话题向 Nav2 提供点云定位组合变换，保留时间戳。复跑原目标，`goal-06.json` 记录车行驶 1.76 m 后触墙，控制器因未取得进展中止，停稳距目标 3.74 m。此时点云 TF 仍更新，控制器的局部轮廓位姿时间戳停在仿真 2.496 s。仿真桥增加该时间戳检查，过期时保持停车并提示，且复核 Nav2 的到达结果。证据位于 `artifacts/webots-mid360-pick-20261208/`。
- 用户反馈点击无响应。原会话停在选点状态且没有提交目标，里程计报 `lio_nonplanar_pose` 并停止发布。恢复原场景和起点，锁定仿真地板、墙体和车身，防止从界面拖动。用全图俯视下的鼠标屏幕坐标投影替代三维图形拾取，黄色标记预览位置，`S` 才发送目标，`C` 取消。脚本复核了屏幕坐标换算、预览、确认和取消，重启的 Webots 实例已重新取得合格的 MID360 定位，留给用户选点。
- 用户要求自己在 Webots 里选点。建立本机独立场景 `artifacts/webots-mid360-pick-20261208/`，保留上一轮的地图和 MID360 点云定位控制链。Webots 收到 `G` 进入一次选点，左键取得地面坐标，经本机桥接交给 Nav2。新目标暂用地图 +X 朝向，墙内或地图外的坐标会拒绝。俯视画面用蓝色标车、橙色标目标，停稳后可继续选点。
- 确认 Webots 已显示 `Ready: press G, then click the map`，ROS 已加载原地图且持续收到合格的点云定位。此次打开会话并留在起点供用户选点。关闭本次 Webots 窗口后，启动脚本回收临时容器和挂载。

## 2026-12-08 模拟 MID360 三维点云闭环绕墙停车

- 复用 Webots R2025a、实拍版 mini_akm、原 `smoothers_world` 栅格及墙体、起点 `(10.50, 2.00, π)` 和目标 `(11.20, 5.50, 0)`。在新版 URDF 的估计外参处添加 Webots 三维雷达与 IMU。雷达水平 360°，筛选 −7° 到 +52° 的回波，约 10.4 Hz，用快照近似扫描并加距离噪声。参考 PCD 由同一地图的地面、墙面和墙顶采样，157080 点。核对了 PGM/YAML 与上次逐字节一致。
- 在临时 Humble 容器编译项目的 Livox 消息、Point-LIO 和 small_gicp，用仿真点云、IMU 和统一仿真时钟接入正式定位入口，关闭硬件驱动。给小幅偏离起点的初始种子 `(10.53, 1.97, π−0.02)`，使用正式配准质量门限。Nav2 通过项目 LIO 里程计和 small_gicp 发布的 TF 定位，局部障碍扫描同样来自模拟雷达。传输给 ROS 的包只含仿真时间与传感器读数，Webots 后轴真值在仿真端评分。为这次运行在临时配置里显式指定 map_server 的地图和 Nav2 节点的仿真时钟。
- Nav2 成功，从长墙左端绕过，未记录壁面接触。跑了 12.91 m，用时 69.66 s，停止后最后一秒速度低于 0.001 m/s。以 Webots 后轴真值 `(11.14710, 5.47581)` 对原始目标测得误差 5.82 cm，点云定位估计距目标 6.02 cm，停稳时定位估计与真值相差 0.25 cm。全程采样均可取用通过门限的定位，输出证据和 30 fps 全图回放位于 `artifacts/webots-mid360-20261208/`。本次仅验证理想化参考图和近似传感器下的闭环，未作真实 MID360 或实车精度验收。

## 2026-12-07 新版 mini_akm 在 Webots 绕墙停车

- 在 Apple Silicon 本机临时运行 Webots R2025a，复用原 Humble 容器跑 Smac Hybrid-A* 和 Regulated Pure Pursuit。新版车通过 URDF 转成 PROTO，保留轮组及前轮独立转向，后轮驱动。两端通过本机 TCP 传 Webots 后轴真值、仿真时钟和 Nav2 指令。沿用原 `smoothers_world` 地图，核对 PGM/YAML 字节一致，Webots 的 82 块墙体碰撞几何与 Fortress 一致。
- 起点 `(10.50, 2.00, π)`，目标 `(11.20, 5.50, 0)`，规划最小半径 0.4 m、速度上限 0.20 m/s、目标检查器位置容差 0.04 m（相对规划终点）。高速模式下指令跨仿真时钟超时，改为实时模式后连跑两次，均从长墙左端绕行，未记录墙体接触。对原始目标测得停车误差分别为 6.43 cm、6.46 cm。录像这趟跑了 12.85 m，Nav2 用时 69.15 s，停稳后后轴中点 `(11.1404, 5.4750)`，前轮最大转角左 14.9°、右 18.7°，最后一秒的平面速度低于 0.001 m/s。
- 场景与证据保存在 `artifacts/webots-around-wall-20261207/`，含 Webots 近景录像、由同一趟实测轨迹制作的 30 fps 全图回放、停车误差图、原始坐标与日志。本次使用仿真真值定位，未测试 MID360 点云定位或实车停车。用完关闭本次容器及 Colima、卸载临时 Webots 磁盘映像。

## 2026-12-07 实拍版 mini_akm 三维模型

- 按四张实拍重建车身上部。沿用厂商底盘、防撞条、轮组和阿克曼转向关节，新增两层打孔板、圆立柱、分层电路板和线束。MID360 安装在顶层靠车尾的位置，沿车身横向居中。点云原点估计在 `base_footprint` 原点后方 38 mm、离地 225 mm，安装朝向按照片中接头的位置推定。车身尺寸和雷达外参待实测。
- 生成入口为 `scripts/build_mini_akm_photo_urdf.py OUTPUT`，依赖 NumPy 和 mapbox-earcut。URDF、相对网格压缩包、可旋转的 Blender 文件和两张渲染图保存在 `artifacts/mini-akm-photo-20261207/`。原版模型重新生成后逐字节一致。
- 核对了 15 个 link、14 个 joint、原有 6 个运动关节、网格路径及打孔板的 51 个贯穿孔。压缩包解压后通过复核，Webots R2025a PROTO 转换成功，Blender 重新打开文件后保留自由透视视角。仅完成模型验证，未运行导航闭环或三维雷达仿真。

## 2026-12-06：mini_akm 顶置 MID360 仿真车模

- 基于本机厂商 mini_akm URDF 与网格，生成 `artifacts/mini-akm-mid360-20261206/mini_akm_mid360.urdf`、配套 STL、可编辑 Blender 文件和预览图。去掉原相机和旧雷达，源车模本身无云台关节。MID360 安在轴距中点附近和车体中心线上，新增高于控制板的顶板及支撑，保留原车轮和转向几何。使用标称 65 × 65 × 60 mm、265 g 的雷达外包络和距底面 47 mm 的光心，光心模型高度约 189 mm。支架、质量分布和驱动限值为仿真假设。
- 新增 `scripts/build_mini_akm_mid360_urdf.py` 用于从保留的厂商原包生成可携带模型。URDF 解析通过，13 个链接、12 个关节，网格引用齐全，四轮转动及两前轮转向保留。已用 urdf2webots 转换为 R2025a 格式并用 Blender 实际加载网格及渲染。Webots 传感器输出和行驶验证仍需接入；正式 MID360 参数沿用实车配置。

## 2026-12-06：EasyNav 仓库地图与 Foxglove 离线预览

- 下载 EasyNav Summit Playground 提交 `341b9319255fa1789e6f0d2ae086b4ec5577f885` 的 `warehouse.pcd`、`warehouse.pgm`、`warehouse.yaml`，保留原文件。在 `artifacts/easynav-warehouse-20261206/` 生成可用 Foxglove 打开的 ROS 2 MCAP 和双视图布局。逐字节核对回读点云与栅格，占据图 318 × 467 格、每格 0.05 m，点云 300,674 点，均标为 `map` 坐标系。预览直接读本地文件，Colima 保持停止。
- TIERS IndoorOffice1 的公开版本为 4.47 GB 录包，含 MID360 PointCloud2、IMU 和室内动捕位姿。用于真实传感器回放；自主运动仿真需另行重建碰撞场景并接入虚拟雷达。

## 2026-12-06：Foxglove 绕墙目标标记

- 用户要求重置 Gazebo 小车并自己点选原测试目标。保留手动试跑日志，重新启动隔离仿真，虚拟车回到 (10.50, 2.00)。在现有 `/simulation/mini_akm` 可视化话题增加橙色圆圈、朝 +x 的箭头与坐标标签，标出 (11.20, 5.50)。标记只用于显示，用户仍通过 Foxglove 的 Publish Pose 发送目标。

## 2026-12-06：Gazebo 停车误差复测

- 按用户要求，只在本地 Fortress 仿真中将 Nav2 到点位置容差从 0.25 m 收紧到 0.04 m。参数保存在 `artifacts/navigation-sim-20261205/fortress/parking.yaml`，启动时修改容器内构建的配置副本。实车配置、地图、规划与跟踪参数、车模和物理参数沿用原值。
- 通过 Foxglove WebSocket 复跑同一起点 (10.50, 2.00) 与目标 (11.20, 5.50)。Nav2 报告成功，约 70.3 秒、12.86 m，停在 (11.1462, 5.4729)，离指定目标 0.0603 m，满足本次 10 cm 指标，较基线 0.2661 m 减少约 77%。停稳后末秒速度小于 0.01 m/s。近终点时 Smac 路径末点 (11.175, 5.475)，与指定目标相差 0.0354 m。保存基线与复测轨迹、参数读回、日志及停车位置对比图。仿真结果采用 Gazebo 真值位置和估计物理参数。

## 2026-12-06：Gazebo Fortress 与 Foxglove 绕墙仿真

- 复用本机 Humble ARM64 导航镜像，增量安装 Fortress 6.18、ros_gz 与 Foxglove Bridge，磁盘增量约 0.62 GB。仿真文件与复跑入口保存于 `artifacts/navigation-sim-20261205/fortress/`。从现有 Nav2 测试地图生成实体墙，复用厂商 mini_akm 网格、惯量和关节布置，以圆柱轮胎、底盘盒和估计摩擦/加减速度跑物理仿真。使用隔离 ROS 域和 Gazebo 平面真值，Foxglove 暴露于本机 8766。此轮覆盖单车静态地图规划、物理跟踪和停车，未模拟 MID360 或验证实车保护链路。
- 首次通过 WebSocket 选点后，虚拟机内重规划的动作应答超时。仅仿真行为树的动作应答等待调整为 300 ms，复跑成功。真实 Nav2 Smac + RPP 从 (10.50, 2.00) 到 (11.20, 5.50)，约 66.7 s、12.67 m，停在 (10.935, 5.477)，距指定坐标 0.266 m。左右前轮峰值 10.8° / 12.7°，最后非零速度采样点至静止约 0.012 m。保留试跑日志、轨迹图和逐帧数据。
- 验证通过 Foxglove WebSocket 实际发布 PoseStamped，接收地图、规划、轨迹、TF、关节状态、车体标记和 CAD 网格。验证后重置虚拟车至原起点并保留仿真容器供交互。只使用本机仿真环境，未变更板端服务。

## 2026-12-06：阿克曼绕墙闭环仿真

- 本机隔离 Humble 容器中，Nav2 RPP 通过 FollowPath 跟踪已有 Smac 绕墙路径。Python 运动学自行车模型以 40 Hz 更新平面位姿与里程计，轴距 0.14325 m、限速 0.2 m/s、转弯半径下限 0.4 m。采用理想定位、无滑移及即时速度响应，控制器直接驱动虚拟底盘，未验证 MID360、动态避障、guard 或物理制动。
- 单次行驶约 64.4 秒、12.68 m，估计车体矩形按采样位姿检查与地图占用格重叠 0 次。动作成功，末次指令为零并静止观察约 2 秒。停车距路径尾点 0.2466 m、距原指定目标 0.2733 m；路径尾点本身与目标相差 0.0354 m。录像、采样与复跑入口保存在 artifacts/navigation-sim-20261205/。已核查录像时长、编码、末端误差与退出状态。

## 2026-12-05：通用室内地图导航预检

- 用户准备另行采集 MID360 室内地图，先借用厂商包所带 Nav2 `smoothers_world` 基准地图（15 × 15 m、0.05 m/格）。复用 `safety_estimate.yaml` 的矩形规划轮廓和 0.4 m 最小转弯半径，在本机现有 Humble 容器中运行实际 Smac Hybrid-A*。开阔直行 1.80 m、绕墙 12.92 m、越界目标返回无路径。复跑入口、轨迹图与运行日志在 `artifacts/navigation-sim-20261205/`。
- 既有导航合成回归通过，覆盖 SLAM 栅格生成、RPP 指令、授权、取消与语音停车，以及旧链路的 AMCL 初始化。通用地图预检使用固定 TF，只验证二维路径规划；待用阿克曼运动模型做闭环跟踪，再用同次采集的 `.yaml`、`.pgm` 和 `.pcd` 检查现场地图与 MID360 定位。未改变导航配置或板端服务。

## 2026-12-06：远端 PR 审查

- PR #38 已合并。纯 Python CI 与本机 rsync 通过，核对了预览、中文及带空格文件名、Git 忽略文件排除和保留目标目录原有文件。未连接小车。
- PR #39 复核通过。现有 Humble 容器构建 15 个包并通过完整 Demo 合成回归，覆盖慢检查期间的请求处理、真正断流的故障锁存和零速度输出。合入最新 main 时保留两条 PR 的日志，合并树纯 Python CI 通过。验证记录保存在本机 artifacts/pr-review-20261206/。未部署到 Jetson。
- PR #37 暂缓合并。开机 Foxglove 桥接沿用了默认开放的服务调用和话题发布权限；手柄逻辑本机复现 BACK 一直按住时 LB+A 仍会发出 RESET 请求。

## 2026-12-04：Foxglove 随开机服务启动

- 用户问能否可视化建图和导航，并要求把 Foxglove 加进开机服务。`run_demo_runtime.sh` 新增 `DEMO_FOXGLOVE`（默认 true，须为 true/false），以可选进程启动 `scripts/run_foxglove.sh`（端口 8765，日志 `artifacts/demo-runtime/foxglove.log`）：退出不停核心，随核心一起停止；bridge 只转发话题与点选目标，不发运动指令。`test_demo_entrypoints.py` 新增结构检查，纯 Python CI 通过。
- 部署：两个文件覆盖前核对与分支版本一致，复制到板端 `ROSCAR-switch-20261203` 并重启 `roscar-robot.service`；8765 在监听，bridge 与运行时同为 ROS 域 182，已看到导航话题。重启时用户正在车上用手柄操作（急停已由用户用 LB+A 复位，接管成功，LB+Y 导航因 `obstacle_in_stopping_envelope` 被拒后重试），重启可能打断了操作；此后不再在用户现场操作时重启服务。

## 2026-12-04：手柄复位急停/故障

- 用户问手柄为何不设复位并要求加上。原设计 BACK 锁存急停、复位只走 `/control/reset_estop`，避免误触清掉急停。新增 `reset_button`（默认 -1 关闭）与 `reset_hold_s`（默认 2 s，限 1–5 s）：按住 LB 并按住复位键持续满时长、两摇杆回中、`/joy` 不中断才触发一次，松开后才能再次触发，B/BACK 会重新计时，启动时已按住的键不算。手柄节点读 `/control/state`，ESTOP 调 `/control/reset_estop`、FAULT 调 `/control/reset_fault`，其他状态不调用；guard 复位后为 DISARMED，不授权，开车仍需 LB+START。Demo 入口与独立导航入口设 `reset_button:=0`（A）。播报器在 guard 报 `estop_reset_disarmed` / `fault_reset_disarmed` 时说「急停已解除」/「故障已复位」。
- 验证：纯 Python CI 通过；`gamepad_teleop` 逻辑测试新增 4 项及配置校验用例，`test_phases.py` 共 10 项通过；Humble 容器 `test_demo_gamepad_runtime.py` 用真实 guard 验证短按 LB+A 不复位、按住两秒后 ESTOP→DISARMED（原因 `estop_reset_disarmed`，持久锁存文件清除，未授权）、随后可 LB+START 接管。切换播报断言改为只要求结果按序出现：接管时的「跟随已暂停」会按设计与下一状态合并，不再强制。`test_demo_nav_follow_switch.py` 本次 9 次中 1 次在原有故障场景段（`module_exited`）偶发失败，不含改动的 main 同期 4 次全过，暂未定位。
- 部署：9 个文件覆盖前核对与分支版本一致，复制到板端 `ROSCAR-switch-20261203`，单独构建 `gamepad_teleop`、`roscar_api`，板上测试 28 + 10 项通过，重启 `roscar-robot.service`；手柄节点日志显示 `hold 4+0 2 s RESET`。车上急停仍为锁存，未代为复位；手柄实际复位待用户现场操作确认。

## 2026-12-04：模式切换语音播报

- 用户问切换模式是否有语音提醒：原播报器只读 guard 的 `/control/state`，导航加载、手柄接管、停车和切换失败都不出声。按用户要求补上并部署。
- `roscar_api` 新增 `RuntimeTransitions`，阶段播报器订阅 `/robot/state`，同一次切换只报一次：加载模块时「正在加载导航/跟随，请稍候」，就绪时「导航已就绪」「手柄已接管」，导航或手柄模式停车时「已停车」，失败时「导航启动失败／跟随启动失败／手柄接管失败」加原因（停车包络内有障碍、需解除急停或复位故障、主人认领、模块、guard）。跟随开始/暂停和急停仍由原 guard 状态播报；修正 camera guard 以 FOLLOW/DISARMED 启动后回 IDLE 时误报「跟随已暂停」（开机和导航切回时会出现）。急停期间的停车不再报「已停车」。只观察状态、走唯一 TTS 队列，不调用模式或运动接口。
- 验证：纯 Python CI 通过；`test_phases.py` 新增 4 项，共 9 项通过；Humble 容器 `test_demo_nav_follow_switch.py` 接入真实播报节点和假 `/voice/say`，用真实 guard 进程走完手柄切换全流程，实际播报顺序为「开始跟随 / 跟随已暂停 / 手柄已接管 / 开始跟随 / 跟随已暂停 / 正在加载导航，请稍候 / 导航已就绪 / 手柄已接管 / 导航已就绪 / 已停车」，已加入 `scripts/test_demo_container.sh`。同一脚本中的 `test_guard_request_scheduling_runtime.py` 报 request_timeout，不含本次改动的 main 原样代码在同一容器中同样连续失败，属既有问题，未处理。
- 部署：只把 `announcements.py`、`phases.py`、`test_phases.py` 复制到板端 `ROSCAR-switch-20261203`（覆盖前核对与 main 原文件一致；未做整目录同步，因白名单会带上本地 Git 忽略的 `wheeltec_mic_aiui/AIUI/cfg/aiui.cfg`），在该 overlay 单独构建 `roscar_api`，板上 9 项测试通过，重启 `roscar-robot.service`。急停锁存下通过 `/robot/set_mode NAVIGATION` 实测：播报器发出「正在加载导航，请稍候」「导航启动失败，请先解除急停」，全程 `/cmd_vel` 为零，随后 IDLE 卸载导航并换回 camera guard。TTS 日志不逐句记录，是否实际出声待用户在车边确认；急停未复位时每次开机会播「已紧急制动」。

## 2026-12-04：开机服务切换到导航/跟随双切换版本

- 用户要求把当前导航设为开机启动。`ROSCAR-current` 从 `ROSCAR-demo-20261016` 改指 Codex 隔离部署的 `ROSCAR-switch-20261203`（`VALIDATED_COMMIT` 为 `7cfa334`，已在 main），`roscar-robot.service` 单元和私有 `robot.env` 未改。开机仍是 IDLE/DISARMED 的按需入口，导航由 LB+Y 或 `/robot/set_mode NAVIGATION` 按需加载，未设成开机自动进入导航。
- 首次重启失败：新目录缺底盘独立构建 `ros2_ws/chassis_install`（Codex 隔离验证未启动底盘和语音），立即切回旧目录恢复服务。随后补齐指向旧目录的链接：`chassis_install`（`chassis_vendor` 源码与旧目录一致）、`.venv-yolo`、9 个 ReID/VitTrack 权重及清单；核对 `robot.env` 中 8 个路径在新目录下均存在（只核对存在性，未输出内容）。
- 第二次重启后服务 active：底盘串口打开，Qwen3-ASR 与 Matcha TTS 加载，手柄识别（LB+X 跟随、LB+Y 导航），camera guard 运行，`/robot/state` 为 IDLE / guard camera / 无模块，/cmd_vel 唯一出口。guard 为 ESTOP 锁存（`persisted_estop`），锁存文件在切换前 15:11 已为 true，属原有状态；启动器按约定不清急停，复位需用户确认后调用 `/control/reset_estop`。
- 未验证：LB+Y 加载导航、手柄在 lidar guard 下驾驶、跟随 ↔ 导航切换均未上车实测；Gemini 未接通时跟随不可用；lidar guard 估计停车包络约 0.64 m。依赖整合（链接改为新目录内的实体）仍待办。

## 2026-12-04：修复 guard 请求调度回归的根因

- 背景：`tests/test_guard_request_scheduling_runtime.py` 在 `roscar-humble-test` 容器里未改动的 main 上也每次失败（FOLLOW 中锁存 `request_timeout`/`request_timestamp`，偶尔授权即被拒），导致 `scripts/test_demo_container.sh` 退出 1。
- 根因在 motion_guard 的执行器调度，不在超时阈值：rclpy 默认给每个订阅加一个“QoS 不兼容”事件等待对象。Humble Fast DDS（rmw_fastrtps 6.2.10）下，订阅里的消息已派给工作线程但还没被取走时，该事件对象让 `rcl_wait` 立即返回且什么都没就绪，spin 线程空转（270 ms 慢检查期间约 5000 次空唤醒，正常约 21 次），抢占 GIL，空闲工作线程拿不到请求任务，整个进程停顿 0.2–0.5 s，原样保留的 200 ms 请求看门狗随即锁存假故障。用 /proc 线程状态、`sys._current_frames` 与等待集记录逐步确认；另测得 Colima 虚拟机墙钟约每 10 秒回拨约 0.2 s，会让同进程的生产者时间戳落到 guard 的“未来”。
- 修复：`MotionGuard.create_subscription` 默认不建 QoS 事件处理器（含其 TF 监听订阅），只少一条不兼容 QoS 的告警日志；不兼容的发布者照样收不到消息，输入超时照常停车。超时、时间戳/新鲜度检查、FAULT/ESTOP 锁存和执行器线程数均未改。测试按 `test_demo_nav_follow_switch.py` 的做法，把同进程所有节点的 ROS 时钟换成共享单调时钟，只隔离虚拟机墙钟回拨，guard 的检查本身不变。
- 验证：容器内 colcon `--packages-up-to demo_motion motion_guard yolo_person_tracker` 构建，`ROS_DOMAIN_ID=222` 连续 5 次通过；仅 guard 修复、测试保持原样也连续 5 次通过。完整的 `scripts/test_demo_container.sh` 退出 0（含本测试、motion_guard 单测与导航/跟随切换等全部合成回归），纯 Python CI 本机通过。均为合成 ROS，非板端或实车验证；板端 guard 也是两线程执行器，修复同样适用，但未在 Jetson 上复测。

## 2026-12-04：同步脚本跳过 Git 忽略文件

- 12-04 部署前的同步预览会把 Git 忽略的厂商语音配置 `ros2_ws/src/wheeltec_mic_aiui/AIUI/cfg/aiui.cfg` 和多个 `.pytest_cache/` 传上车，当次只好逐个复制文件。`scripts/sync_to_jetson.py` 改为先用 `git ls-files --cached --others --exclude-standard` 列出白名单内 Git 跟踪或未被忽略的文件，再交给 rsync `--files-from`；被忽略的文件（含嵌套 `.gitignore` 与 `.git/info/exclude`）、本机已删除的跟踪文件和子仓库目录都不传，原有排除规则在列表和 rsync 两处保留。不在 Git 工作区时拒绝同步。默认 dry-run、`--apply` 才写、无远端删除、白名单路径均不变；强制加入 Git 的 `data/catalog` 仍会同步。
- 新增 `tests/test_sync_to_jetson.py`（纳入 `ci_unit_tests.sh`，无需 ROS）：临时仓库套用项目真实 `.gitignore`，验证 aiui.cfg、`.pytest_cache`、`__pycache__`、嵌套忽略、`local.*` 与权重不在计划内，跟踪和未忽略的新源码在；当前仓库计划不含被忽略文件；命令默认 dry-run 且无任何删除参数。`docs/development.md` 同步说明。
- 最小审查：主工作区（本机确有 aiui.cfg 和 `.pytest_cache`）的计划为 1657 个文件，均不含二者；用本机 openrsync 按同样的 `--files-from` 复制到临时目录得到同样 1657 个文件，随后删除临时目录。纯 Python CI 全部通过。未连接小车，未运行 `--apply`，未查看 aiui.cfg 内容。

## 2026-12-04：更新 README

- 按用户要求更新 README：PR #34 已合并到 main（`8adb2e7`），开机服务仍为 10-19 部署、新代码只做过板端隔离验证；状态表改为 12-04，新增 Demo 按需入口、手柄、导航、拍照推理行，C 跌倒行补 10-19 现场确认但非系统验收；快速入口加 `run_demo_onboard.sh`，测试补 Demo/导航容器回归，同步示例改为当前 Wi-Fi 地址和隔离目录；目录补 demo_interfaces、demo_motion、gamepad_teleop、mid360_vendor、services。文档索引按接口 / Demo 与导航 / C / 拍照推理 / 语音与舌苔 / 公共重排，补入此前漏登记的 5 份现行文档。`docs/demo/README.md` 同步改为“已合并”。
- 最小审查：现行 docs 全部在索引中，README 相对链接均存在，`git diff --check` 通过。只改文档，未编译或连接小车。

## 2026-12-04：PR #34 合并后的收尾

- 用户要求处理收尾。PR #35（接口文档集中）合并最新 main 与 `claude/mid360-navigation` 剩余两条导航记录，解决 README、接口目录与本日志的冲突，补入 Codex 的 PR #34 合并记录，修正仍指向旧接口路径的链接；Markdown 相对链接检查与纯 Python CI 通过。
- PR #35 合并后关闭 PR #33（其提交已经由 #34/#35 进入 main），删除已并入 main 的远端与本地分支（`claude/nav-follow-switch`、`claude/mid360-navigation`、`claude/docs-reorg`、`demo/showcase-20261016`、`codex/5060-inference-service-demo`、`codex/inference-models-demo`），删除前逐个核对为 main 的祖先。
- Codex 工作区 ROSCAR-mid360-demo（`7cfa334`，已在 main，自 12-03 21:17 起无改动、无进程占用）的 `artifacts/` 38 个验证日志并入本工作区 `artifacts/`，同名不同内容的 `demo-validation/acceptance.log` 另存为 `acceptance.from-mid360-demo.log`，随后移除该工作区。本地只剩 ROSCAR 一个工作区，停在 main。
- 板端仍待办：切换 `ROSCAR-current` 与重启 `roscar-robot.service`（需用户确认）、整合 `robot.env` 与跨目录依赖、Gemini 相机恢复后用新代码测跟随、lidar guard 估计包络（约 0.64 m）导致拒绝授权的现场复核。

## 2026-12-03：整理车上家目录

- 用户要求整理车上目录。先逐项核对正在运行的进程（工作目录、命令行、AMENT/PYTHON/LD 路径、打开的文件）、各部署 `install` 的底包链、目录内符号链接、私有 `robot.env` 和用户 systemd 单元，再按用户确认的方案处理。全程 `roscar-robot.service` 与 Codex 的 `roscar-switch-check*` 保持运行。
- 归档：13 个无人引用的旧部署或临时目录（ROSCAR-C、ROSCAR-red、matcha、asr-switch、interface-update、voice-network、voice-validation、yolo-validation、pr33-review、gamepad-trial 及三个旧备份）、指向旧底包的 `ROSCAR-current-before-matcha-20261014` 链接、旧压缩包、雷达测试和 09-23 构建日志，共 863 MB，移到 `~/ROSCAR-archive/`（附 README）。用户查看清单后要求删除，同日已永久删除整个归档目录（余量 38 GB）。
- 删除：按用户选择删除当前部署 `data/demo-trials` 中 7 段烟测、CPU 对比、guard 压力和就绪检查录制（7.7 GB，永久删除）；跟随、跌倒等 19 段（47 GB）保留在车上。硬盘从 88%（余 29 GB）降到 84%（余 37 GB）。
- 保留：`ROSCAR-current`→`ROSCAR-demo-20261016`（运行中）；它通过 `robot.env` 和符号链接引用的 `ROSCAR-c`（YOLO Pose 引擎、`.venv-yolo`、Gemini 驱动）、`ROSCAR-integration-20261013-ca34985`（Gemini 标定、ReID 引擎与配置）、`ROSCAR`（Foxglove 工具）；integration 工具链接所指的 `ROSCAR-current-before-20261013-main-follow` 及其底包 `ROSCAR-priority-test`；`ROSCAR-offline`（语音模型）；导航链 `ROSCAR-mid360`→`ROSCAR-nav-101167a.N5EPhX`→`ROSCAR-nav-gamepad-20261203`；Codex 的 `ROSCAR-switch-20261203`；拍照推理与舌苔试运行服务各自的目录；`ROSCAR-backups`。家目录里厂商镜像自带的内容（autoware、anaconda、opencv、安装包等）未动。
- 待办（用户选择随 Codex 下次部署一起做）：把模型、标定、Python 环境和工具收进新部署目录，改 `robot.env` 后只重启一次服务；验证通过后归档 ROSCAR-c、ROSCAR-integration、ROSCAR、before-main-follow、priority-test。

## 2026-12-03：整理本地工作区与远程分支

- 用户要求把散乱的本地文件夹和分支规整成一个。本地四个文件夹 ROSCAR、ROSCAR-demo、ROSCAR-mid360、ROSCAR-mid360-demo 原是同一仓库的四个工作区。用户确认整体方案、未合并分支打存档标签、课程材料移出仓库。
- 保留内容：ROSCAR-demo、ROSCAR-mid360 的 `artifacts/` 验证日志并入本工作区 `artifacts/`（只追加新文件，同名不同内容的 `navigation-test.log` 另存为 `navigation-test.from-mid360-worktree.log`）；ROSCAR-mid360 未提交的 12-02 导航预览部署记录提交到 `claude/mid360-navigation`（`732e3fd`）；主工作区未提交的接口文档集中与 11-02 PPT 记录提交为本分支并合并最新 main，修正 main 新增文档里的旧路径，全仓 Markdown 相对链接检查通过（PR #35）。ROSCAR-demo 的未提交改动逐行核对已在 PR #34 的 `2e8aae1` 中（`gamepad.launch.py` 为合并时改写的等价实现）。
- 第十六组 PPT/视频（「PPT and Movies」「最新ppt和文档」，81 MB）移到仓库外 `~/Documents/ChatGPT/ROSCAR资料/`，旧日志中的路径以此为准。
- 移除 ROSCAR-demo、ROSCAR-mid360 两个工作区。远程删除 21 个已全部并入 main 的分支，以及打标签存档后的 `a`（`archive/a`，旧 A 路线雷达）和 `claude/admiring-cerf-9gqpe4`（`archive/urdf-viewer`，URDF 导出与 3D 查看器，未合并）。本地删除已合并分支和过期的 PR #1 预合并引用；09-16 的 stash 与 Codex 内部引用未动。
- 剩余：本地 ROSCAR（main）与 Codex 正在用的 ROSCAR-mid360-demo（`claude/nav-follow-switch`）；远程 main 加 6 个分支。PR #34 合并后删除 `claude/nav-follow-switch`、`demo/showcase-20261016`、`codex/5060-inference-service-demo`、`codex/inference-models-demo`、`claude/mid360-navigation`（PR #33 关闭）和 ROSCAR-mid360-demo 工作区，再合 PR #35 后删 `claude/docs-reorg`。PR #34 还需合入 `origin/claude/mid360-navigation` 新增的两个文档提交。
- 只涉及 Git 操作和文件移动，没有代码改动、编译或板端操作。

## 2026-11-02：motion_guard 改为通俗说法“安全闸门”

- 用户反映 motion_guard 难懂。PPT 与效果展示版视频中可见的 motion_guard 统一改称“安全闸门”（仅新增解释页的方框保留 motion_guard 小字作对照），跟随画面 HUD 同步重新渲染。
- PPT“跟得稳”一节新增第 15 页“安全闸门：小车动不动由它说了算”：用教练车刹车作比喻，示意跟随算法 / 语音口令 / 外部接口只能申请速度、由闸门唯一放行到底盘，列出默认不放行、随时刹停、急停锁死、有限自动恢复四条规则和 0.6 s、三层限速两个数字；技术细节与来源写在备注。共 26 页，路线图页码自动更新。检查方式：脚本确认可见文字中 motion_guard 只剩解释页一处，LibreOffice 渲染查看相关页，视频抽帧查看。

## 2026-11-02：PPT 按一条故事线重排

- 按用户要求把完整版 PPT 融合为一条主线“看得见 → 认得准 → 跟得稳 → 护得住 → 听得懂 → 帮得上”，工程落地收尾。新增第 2 页“项目主线”路线图（各环节页码自动计算），各内容页标题加环节标签（如“认得准｜ReID 身份锁定与丢失找回”），原检测、测距、卡尔曼、目标绑定页分别并入对应环节；技术路线底栏改为主线说明；总结页改为六个环节各一个关键数字加落地一栏。共 25 页，覆盖输出 `最新ppt和文档/第十六组_完整版.pptx`，生成脚本 `ppt-assets/build/build_story.py`（上一版仍可由 build_complete.py 重建）。
- 最小审查：列出 25 页标题核对顺序与页码、扫描可见文字无日期或阶段字样、LibreOffice 渲染查看路线图与总结页；未在 PowerPoint 中检查。

## 2026-11-02：PPT 与视频去掉日期和阶段标注

- 按用户要求，完整版 PPT 页面上不再出现“阶段一/二/三”和日期：build_complete.py 末尾统一清理标题前缀与正文日期（如“10-19 走廊实录”改为“走廊实录”，“10-10 B”改为“目标 B”），删除第 5 页“截至 2026-09-28”页脚；备注里的来源日期保留，便于追溯。扫描全部可见文字确认无残留。
- 跟随视频画面顶部的“2026-10-19”一并去掉，重新渲染两段跟随片段及 PPT 内嵌 720p 视频；效果展示版视频的说明文字与片尾“2026 年 10 月”同步去掉并重建。

## 2026-11-02：PPT 融合语音与推理，生成完整版

- 将用户提供的 `最新ppt和文档/第十六组_更新版_语音与推理.pptx`（语音交互、车端资源、舌诊、安全帽、PCB 共 5 页）原样并入效果展示版，作为“阶段三”第 18–23 页。新增“拍照推理闭环”过渡页：任务流程、RTX 5060 推理耗时 p50/p95（舌诊 295/698 ms、安全帽 34/60、PCB 21/44）、车端整任务 17–24 s、拍照全程速度 0；数据来自 main 上 10-15/16 的记录，口径（无标准实物准确率、舌诊 GPU 与 CPU 结果有数值差、WSL 侧无开机自启）写入备注。
- 封面、硬件、“整体技术路线”（增加交互与推理分支）和“项目总结”改为完整项目表述，共 24 页，输出 `最新ppt和文档/第十六组_完整版.pptx`；生成脚本 `artifacts/presentation-20261020/ppt-assets/build/build_complete.py`，原有各版 PPT 不变。只用 LibreOffice 渲染逐页查看，没有在 PowerPoint 中检查。

## 2026-11-02：课程视频与 PPT 效果展示版

- 按用户要求以“展示效果、突出技术”为主更新 10-20 汇报材料，原件不覆盖：新增 `最新ppt和文档/第十六组_效果展示版.pptx`（18 页）与 `最新ppt和文档/课程视频_效果展示版.mp4`（132.8 s，1080p/30）。源在 `artifacts/presentation-20261020/`：PPT 由 `ppt-assets/build/build_showcase.py`（复制自原 build.py）生成，视频由 `video/timeline_showcase.json` + `build_video.py` 生成；原 timeline.json、build.py 与旧成片未改。
- 去掉错误演示：原逻辑跟错（红框）对比改为 ReID + 跟踪联动在两人同框时锁定主人的单栏片段；删除二维骨架 0/20、三人偏色 3–24%、“仍会漏报/误报”“下一阶段”等页面内容，跌倒页改为三种配置效果表（含 10-19 快速确认 19/20、延迟中位 0.24 s）。实车段改用 10-19 gpu-follow60 两段（39–60 s 跟随→倒地停车；64–72 s 起身后自动恢复），HUD 文案改为“0.6 s 宽限内保持”等。新增板端加速卡片和 10-20 收音自愈。
- 口径与局限没有删除：写入相关 PPT 页备注（离线复评同批调参、实车两次为现场演示、未做避障/制动/卷尺测距、遮挡后主人找回待验收）。所有数字沿用既有记录，没有新的实测。检查方式：LibreOffice 渲染 PPT 逐页查看、视频抽帧拼图查看；未在 PowerPoint 中实际播放内嵌视频。

## 2026-10-13：集中接口文档目录

- 将 9 份现行接口手册/契约/通信协议移到 `docs/interfaces/`，新增目录 README，同步项目 README 索引、AGENTS 长期目录约定和各处引用。历史归档未移动，文档内容与验证边界保留。
- 最小审查检查移动后相对链接、旧路径引用与 diff 空白；仅调整文档及源码注释中的文档路径，不修改运行逻辑、Git 分支或板端状态。

## 2026-12-03｜PR #34 合并到 main

- 用户确认合并 PR #34。GitHub 合并提交为 `8adb2e7`，本机 main 已快进到同一提交。
- 核对 main 上由合并提交触发的 GitHub Actions，`unit-tests` 运行 #47114718393 通过。板端切换与现场验收待 Gemini 接好后安排。
## 2026-12-03｜审查补充：guard 替换时复核急停锁存

- ESTOP 文件写入失败时禁止卸载仍持有急停的 guard。已锁存时更换 guard 后复核新进程的 ESTOP 状态，复核失败进入 ERROR。新增真实 guard 进程回归，通过占用隔离锁存临时路径复现写入失败。
- 最终代码的 Humble 双切换及急停专项通过。全量 Demo 回归曾通过，后续复跑既有的 guard 请求调度测试间歇性失败。同一镜像对照 `f831c3e` 原 guard 已复现相同的 `request_timeout` 与时间戳问题，记录到注入阻塞期间虚拟机内合成请求发送间隔超过 200 ms。保留失败日志及诊断时序，未调整时效阈值或跳过测试。
- Jetson 在同一隔离域重新单任务构建 demo_motion。验证写入失败时保持原 camera guard 的 ESTOP，随后正常锁存并跨 camera → lidar → camera 保持。全程运动关闭，858 条最终指令均为零。已撤掉临时测试单元、测试锁存文件和构建目录，保留证据，确认正式服务主进程和 current 指向。

## 2026-12-03｜N5：准备 PR #34 审查及 Jetson 隔离验证

- 更新 README、AGENTS.md、Demo 文档与 ROS 接口说明，记录 Demo 和 MID360 导航一起提交至 main、按需切换的入口及现行按键。历史验证记录保留。审查 Markdown 新链接、ROS 包清单和 Git 差异。
- 白名单先预览后同步至 `/home/wheeltec/ROSCAR-switch-20261203`。复用板上 ROS、MID360、Gemini 和 Foxglove 环境，单任务原生构建 motion_guard、navigation_bringup、demo_motion、gamepad_teleop。核对本机和板端关键源码 SHA-256。隔离使用 ROS 域 191、仅本机 DDS、独立 systemd 单元和急停路径，关闭运动，不启动底盘、语音和手柄读取。
- 启动 camera guard 后切 lidar，并用真实 MID360 扫描启动建图栈和 Nav2，确认 Smac 规划器 active。现场扫描触发 `obstacle_in_stopping_envelope`，NAVIGATION 和 ROS_CONTROL 的授权均未建立。STOP 保留导航，显式 IDLE 卸载并切回 camera。导航复验采集 2,095 条最终速度均为零。补齐隔离目录依赖后，PERCEPTION 可启动、IDLE 可卸载，357 条最终速度均为零，两个试验中 `/cmd_vel` 和 `/control/state` 发布者各最多一个。Gemini 驱动发现 0 台设备，板端验证仅覆盖进程和切换，现场跟随、实际手柄和导航运动待验收。
- 停止全部隔离单元，清理临时构建目录与试验环境文件，保留隔离源码、安装和验证日志。核对 `ROSCAR-current` 仍指向 `ROSCAR-demo-20261016`，`roscar-robot.service` 主进程未重启，板端私有 `robot.env` 沿用原文件。PR #34 本轮转为可审查，服务切换和合并仍须另行授权。

## 2026-12-03｜N4：Humble 双切换合成回归

- 新增独立 ROS 域回归，使用真实 guard 进程、真实调度器和手柄节点，以及合成相机/扫描/速度输入。覆盖跟随 → 手柄 → 跟随 → 导航 → 手柄 → 导航 → B → IDLE，逐步检查唯一速度出口、切换零速、旧 epoch 拒绝、模块保留、lidar 手动高档上限与原始导航时间戳。追加导航发布者冲突、接管期间模块退出及扫描故障保持、guard 断开期间 BACK、跨 guard 的 ESTOP 锁存和 guard 意外退出。
- 首轮发现独立 `/clock` 到达偏差可触发既有未来戳保护，测试改用容器内跨进程共享的单调时钟，保留既有手柄回归的主动回拨用例。另修复 camera guard 换回时仍选中未授权 FOLLOW 的问题，新 guard 在加载模块前也确认 STOP / IDLE。导航扫描退出会锁存 FAULT，回归显式复位后才更换配置。
- 接入 `scripts/test_demo_container.sh` 和 `scripts/ci_unit_tests.sh`。本机纯 Python CI 通过。Humble 构建 15 个包、双切换合成回归和既有 Demo 回归通过，估计配置 launch 检查确认拆分前后使用相同 lidar guard 参数。早期失败与复验日志保留在 `artifacts/demo-validation/`。容器为合成输入，板端验证另见 N5。

## 2026-12-03｜N3：运行时执行双切换与手柄交接

- 接通 `switching.plan()`，用同一个速度门面管理 FOLLOW、NAVIGATION、ROS_CONTROL 和普通停车。切换先切断转发并确认 STOP，必要时卸载模块和替换 guard，再用新 epoch 显式授权。FOLLOW 交还可沿用仍在保留期的主人，导航交接取消旧目标。导航速度原样转发，多发布者停车。
- `/robot/state` 新增 module、guard、source、authority_epoch。手柄入口启用 LB+X / LB+Y。B 保留导航，显式 IDLE 卸载并回 camera。BACK 由常驻门面转交 guard，覆盖 guard 替换的服务空窗。现有 FAULT 在显式复位前阻止换 guard，避免通过替换进程清除故障。
- 手柄上限取当前 guard 公布的 EXTERNAL 上限及当前转弯半径。保留模块异常退出时，ROS_CONTROL 也停车。最小审查包含纯 Python CI、Bash 与 Python 语法、差异检查。真实 ROS 进程的切换回归见 N4。

## 2026-12-03｜N2：接入独立导航模块与 lidar guard

- `navigation.launch.py` 增加默认开启的 `with_guard`。关闭后仍校验外参与安全配置。Demo 导航模块独立启动 MID360、定位或建图、Nav2 和速度适配器，速度进入运行时门面。拆分后的 lidar guard 与独立导航入口调用同一参数函数。估计外参、停车参数和 `allow_infinite_clear` 沿用用户指定配置。
- 最小审查：Humble 导航镜像单任务构建 navigation_bringup 及依赖，两个 launch 的参数枚举通过。构建输出包含 VM 时钟偏差警告，命令最终退出 0。Bash、Python 语法及差异检查通过。构建与参数枚举证据保留于 `artifacts/demo-validation/n2-launch-20261203.log`。

## 2026-12-03｜N1：独立管理 Demo guard

- 按需运行时通过与整机服务绑定的临时用户单元 `roscar-demo-guard.service` 启动 camera guard。启动前核查 `/cmd_vel` 和 `/control/state` 无发布者，沿用 `XDG_STATE_HOME` 下的急停锁存，并保留原跟随及高速档参数。guard 异常退出、状态超时或发布者数量异常后关闭转发并进入 ERROR。lidar 配置随 N2 接入。
- 最小审查：demo_motion 32 项纯 Python 测试、Bash 语法、Python 语法与 Git 空白检查通过。ROS 进程切换及跨 guard 急停凭据验证安排在 N4。

## 2026-12-03：导航 / 跟随双切换框架

- 用户要求把导航并入主分支、做导航与跟随的双切换并让手柄随时接管，随后说明只搭框架、实现交给 Codex。用户选择 demo 分支连同导航一起并入 main，手柄接管时保留正在运行的感知或导航模块、之后可交还。
- 新分支 `claude/nav-follow-switch`：先提交导航入口手柄与估计配置（`5b2d92c`）；再把车上正在运行、但只存在于 ROSCAR-demo 工作区未提交改动里的手柄高速档、guard/调度器 EXTERNAL 限速和串口写帧诊断作为 `2e8aae1` 带进来，与导航手柄的 `follow_mode` 参数合并了冲突。ROSCAR-demo 工作区本身没动。
- 框架：`demo_motion/switching.py` 纯函数给出每次切换的步骤（模块、唯一 guard 的 camera/lidar 配置、授权、速度来源），停 guard 总在起 guard 之前，授权总在最后；手柄新增默认关闭的 `navigation_button`。运行时仍拒绝 NAVIGATION，开机行为不变。设计与 Codex 任务 N1–N5 见 `docs/demo/导航跟随双切换设计.md`。
- 验证：switching 单测 11 项、手柄单测 20 项、demo_motion/motion_guard 单测通过；只有纯 Python 测试，没有 ROS 容器回归、编译或上车。没有合并 main，没有部署或切换车上服务（等 Codex 完成 N1–N4 后再按 N5 做）。

## 2026-12-03：导航入口接手柄，估计配置打开限制

- 用户要求把手柄接进导航入口、打开 `allow_infinite_clear`，外参、车体尺寸、转弯半径、刹车距离先用占位并打开限制，按 URDF 估计，以后再补实测。新增包内 `mid360_estimate.yaml`、`safety_estimate.yaml`（标注“估计，非实测”），导航入口默认改用它们并默认开启矩形规划轮廓；原 `mid360.yaml` 与 motion_guard `safety.yaml` 仍全部未确认。URDF 推得轴距约 0.143 m、转向限位 0.39 rad、后轴最小转弯半径约 0.35 m（软件仍用 0.4 m）；车身框没有照搬 URDF 裸底盘（约 ±0.095 m），而是按点云中雷达左侧约 0.25 m 内的自车回波取 0.5×0.5 m，与扫描裁剪一致。反应时间 0.86 s、减速度 0.5 m/s² 为猜测；guard 停车圆盘约 0.64 m，规划轮廓约 1.1 m 见方。
- 新增 `demo_motion nav_runtime`：导航入口在 `NAV_GAMEPAD=true`（默认随 `DEMO_GAMEPAD`）时作为唯一 `/chassis/cmd_vel` 发布者，提供 `/robot/*`，模式 IDLE / ROS_CONTROL / NAVIGATION，各自显式申请 EXTERNAL 并绑定新 epoch；速度适配器改发 `/navigation/cmd_vel_request`，只在 NAVIGATION 原样转发；目标点导航节点按 `runtime_state_topic` 只在 NAVIGATION/ACTIVE 且 epoch 一致时接受目标。手柄新增 `follow_mode` 参数，导航入口映射 LB+Y 为 NAVIGATION。运动仍需 `MOTION_ENABLED=true`，不自动授权。
- 验证：纯 Python CI 除推理网关一次 socket 超时外全部通过，该测试单独重跑两次通过（未改动）；新增估计配置单测（含 guard 盲区规则、0.234 m 自车回波被裁剪），首轮发现 `reaction_s: 0.85` 因浮点小于 0.3+0.55 会让 guard 拒绝启动，改为 0.86。Humble 容器中新回归 `tests/test_nav_gamepad_runtime.py`（真实 guard、nav_runtime、手柄、目标点导航节点，合成 `/joy` 与模拟适配器）连续 3 次通过，原 Demo 手柄回归通过；Nav2 镜像按估计配置展开 `navigation.launch.py` 通过。日志在本机 `artifacts/nav-gamepad/`。估计值不能当作标定或制动验收。
- 板端隔离部署（用户要求“同步到车上”）：按白名单同步到 `/home/wheeltec/ROSCAR-nav-gamepad-20261203`（`DEPLOYED_COMMIT` 记源提交 874f3c4 + 未提交差异摘要），底包沿用 `ROSCAR-demo-20261016/install`，MID360 overlay 链接已有导航隔离目录的构建；Jetson 上单任务构建 navigation_bringup、demo_motion、gamepad_teleop、offline_voice 成功。没有改 `ROSCAR-current` 或 `roscar-robot.service`（current 仍指向 demo 部署，其 robot.env 含手柄高速档等不在本分支的改动）。
- 板端运动关闭验证（域 190、无底盘、无语音、无 Foxglove、`NAV_GAMEPAD=true`）：全部节点启动；guard 实际参数为估计值（三项确认与 `allow_infinite_clear` 为 true、motion_enabled false、0.5×0.5 m、反应 0.86 s、base_link）；适配器输出 `/navigation/cmd_vel_request`、R=0.4，目标点导航节点读 `/robot/state`；`/chassis/cmd_vel` 唯一发布者为 `nav_runtime_manager`；`/robot/state` 起始 IDLE，申请 ROS_CONTROL/NAVIGATION 均因 `motion_not_ready:scan_timeout` 被拒，FOLLOW 不触发切换，`/cmd_vel` 为零。当时 MID360 驱动 bind 失败（雷达未接通），`/dev/input/js0` 不存在（手柄未插）。这只是启动与参数验证，不是导航、手柄或实车验收。
- 验证中发现：Ctrl-C 与监督进程各发一次 INT 时，第二个信号会打断入口的清理，留下 nav_runtime、手柄、点云记录和 MID360 扫描进程（已手动清掉）。清理改为期间忽略 INT/TERM；板上复测连续两次 INT 后 1 秒内无残留，`roscar-robot.service` 全程保持运行。

## 2026-12-02｜车载手柄 ROS_CONTROL 试运行与正式接入

- 用户要求检查车上手柄并接入 ROS。板端（Wi-Fi 192.168.2.172）识别 Xbox 360 兼容手柄 413d:2104（xpad 8 轴/11 键，`/dev/input/js0`），`ros-humble-joy` 已装；只读读取 js0 静止值，未启动任何节点或运动。试运行前核对开机服务运行本 demo 运行时，guard IDLE/DISARMED，`/chassis/cmd_vel` 唯一发布者为调度器。
- 厂商 `wheeltec_joy` 直接发布 `cmd_vel` 会绕过 guard，未采用。新增 `gamepad_teleop`：LB+START（摇杆回中）调用 `/robot/set_mode ROS_CONTROL`，接管后发布 `/robot/cmd_vel`，按住 LB 才输出非零速度，右摇杆按 0.4 m 半径曲率转向（零速不转），B 调 `/robot/stop`，BACK 调 `/control/estop`；`/joy` 中断 0.5 秒或调度器离开 ROS_CONTROL 即发零/释放，发布者仅在接管期间存在。不改 guard、调度器或限速。
- `run_demo_runtime.sh` 新增 `DEMO_GAMEPAD`（默认 false），作为可选模块启动，退出不重启核心；接口文档补 3.1 节，项目自检登记新包。曾在旧分支 `codex/onboard-integration-20261013` 试做 guard TELEOP 来源，发现板端运行 demo 后已全部撤回，旧工作区无残留。
- 软件验证：手柄纯逻辑单测和结构检查通过。Humble 容器内 guard、调度器和手柄节点的合成回归（`tests/test_demo_gamepad_runtime.py`）连续 3 次通过。此前 5 次中有 1 次在 B 停车后第二次进入 `ROS_CONTROL` 时，调度器返回成功，guard 随后处于 `FAULT` 并停车。原始日志 `artifacts/demo-validation/gamepad.log` 未记录故障原因。补充故障诊断输出后的 3 次回归未复现。正式接入前复跑原用例捕获到 `request_timestamp`。原故障在第二次授权成功后约 6 ms 与 Colima 校时重合（日志记录偏差约 128 ms），新捕获的同类故障期间也有校时（约 107 ms）。用例改用同进程共享的单调 ROS 时钟，并另行回拨 130 ms，复现 guard 拒绝未来戳、输出归零、恢复时钟及普通 STOP 均不会清除锁存。回归已接入 `scripts/test_demo_container.sh`。没有改变板端时钟、guard 的时效检查或授权逻辑。
- 正式接入提交前审查：Humble 构建 11 个相关包并检查已安装的 launch 参数，全量纯 Python CI、结构检查及 Git 差异检查通过。单调时钟首次试跑仍出现一次 `request_timestamp`，缺少当帧龄期诊断，未确定同因。此后加诊断连续 8 轮、还原原版 guard 后连续 5 轮手柄回归均通过，每轮含预期的回拨停车。保留失败及复验日志于 `artifacts/demo-validation/gamepad-*-20261202.log`。
- 现场试运行：在板端 `/home/wheeltec/gamepad-trial/` 手动启动 `joy_node` 和手柄节点，接入已运行的 demo 调度器。用户确认 LB+START 接管、按住 LB 行驶、松开 LB 归零、B 停车退出。最终 `/cmd_vel` 指令前进 0.15 m/s 时，`/odom` 为 0.14～0.15 m/s，后退指令 −0.10 m/s 时里程计约为 −0.10 m/s。右摇杆横向为 `/joy` 轴 3，满舵角速度指令绝对值约 0.34～0.375 rad/s，受 0.4 m 软件最小转弯半径约束。里程计角速度在无转向指令时也有波动，前进转向方向和倒车时的转向符号仍需现场目测，机械转弯半径仍待 T1.6 标定。
- 正式接入：手柄实现与测试提交 `432a09c` 已推送 demo 分支。先通过 `/robot/stop` 确认 guard 回 IDLE/DISARMED，再停止 `/home/wheeltec/gamepad-trial/` 的临时手柄进程组。仅将该提交的手柄包及启动脚本同步到 `/home/wheeltec/ROSCAR-current`，在 Jetson Humble 构建并装入现有 `install/`，校对部署脚本和节点源码的 SHA-256。板端私有 `robot.env` 已启用 `DEMO_GAMEPAD=true`，原配置与安装入口备份在板端私有目录。
- 重启验收：`roscar-robot` 已启用且运行，进程从 1639 切到 26980。ROS 图中只有一组 `joy_node` / `gamepad_teleop`，收到真实手柄 `/joy`（8 轴、11 键），空闲时 `/robot/cmd_vel` 零发布者、`/cmd_vel` 只有一个发布者，采集的 65 条最终速度均为零，guard 为 IDLE/DISARMED，调度器为 IDLE。证据见 `artifacts/demo-validation/gamepad-board-20261202.log`。这是服务重启验证，前进转向方向与倒车转向符号由用户现场确认。
- 补充审查：已有 guard 调度回归在 Colima 系统时钟下也遇到 `request_timestamp`，改用稳定时钟复验通过。已有调度器回归第一次在释放模拟节点时遇到 rclpy InvalidHandle，重跑通过。相关日志保留。清理了本次诊断容器与板端临时构建目录，保留正式安装、源码、试运行日志及部署备份。

## 2026-12-02｜现场手柄前后响应测量

- 板端只读同步采集 `/joy`、`/robot/cmd_vel`、`/chassis/cmd_vel`、`/cmd_vel`、`/odom`，统一按板端单调接收时间比对。用户操作 3 次前进、3 次倒车，摇杆均满量程。首轮由静止起步，随后多为车未停稳即换向。guard 全程 ARMED_MANUAL，未报告故障。原始证据见 `artifacts/demo-validation/gamepad-latency-live-20261202.jsonl`。
- 以摇杆越过死区到同方向速度达到 0.005 m/s 为起点判据，摇杆到最终速度指令约 79～114 ms，最终指令到同方向里程计约 0.54～1.19 s。首轮静止前进为 98 ms + 743 ms。回中后最终速度归零约 60～106 ms，里程计回零约 0.64～0.90 s。检查 `/odom` 唯一发布者为 `wheeltec_robot`，数据约 20 Hz，尚未单独测量串口写帧、下位机处理、电机响应与反馈延迟。
- 手柄前进/后退上限为 0.15/0.10 m/s，无档位切换按键。实测最终输出达到两项上限。仅采集和核对数据，无运行配置、软件或服务变更。

## 2026-12-02｜底盘串口写帧时序诊断

- 增加可选 `/chassis/serial_tx`，在底盘完整串口写入返回后记录时间戳与线上实际量化速度。默认关闭，best-effort 发布。只观测成功写入，包含看门狗零速帧。写成功表示主机串口写操作完成，下位机接收和执行由后续测量确认。保留原速度限幅、发送周期、看门狗和授权。
- Jetson 用独立临时目录编译三个底盘包，板端停车并确认 IDLE/DISARMED 后，备份并更新原底盘驱动和启动入口，私有环境启用 `CHASSIS_SERIAL_TX_TRACE=true`，重启 `roscar-robot`。只读验收收到真实零速写帧，唯一最终速度发布者，guard IDLE/DISARMED，启动现场采集。构建和部署证据保留，清理临时构建目录。更新接口 3.2 节和厂商来源清单。

- 本轮现场取得 6 段可配对满量程输入，判据为摇杆越过死区以及同方向速度达到 0.005 m/s。摇杆到最终指令 71～104 ms，最终指令到串口完整写入 3～47 ms，写完成到车端里程计同向起报 252～1164 ms。两次静止前进从写入到里程计为 252/658 ms。四次未停稳换向为 800～1164 ms，混有原方向减速；本轮没有从静止倒车的有效样本。反馈直接来自底盘串口，Jetson 发布的线速度仅作单位转换和比例修正，采样仍无法从下位机测速/回传中分离机械起转时间。
- 回中至最终指令归零 67～101 ms，至串口零帧 89～148 ms，至里程计接近零 549～854 ms。采集期间 guard 无故障。保留主采集 `artifacts/demo-validation/serial-latency-live-20261202.jsonl`，无现场视频。没有调参；串口诊断板端仍开启。

## 2026-12-02｜STM32 下位机固件与调参只读核查

- Jetson 运行参数为 `mini_akm`、115200、命令及反馈看门狗各 0.5 s、线速度限幅 0.2 m/s、里程计 X 比例 1.0。运行节点和基础 11/24 字节协议没有 STM32 版本读取、速度 PI、起步补偿、减速斜坡或换向等待的调参字段。USB 的 1a86:55d4 / 0443 是 CH343 串口桥标识。实物历史 OLED 为 Akm，控制板硬件版本和 STM32 当前固件版本待确认。
- 对照 09-14 记录，曾核对的 C30D 2.0 GMR 固件列出 Mec、4WD、MecV、4WDV，基础协议匹配，但缺少实物 Akm 分支，不能用于确认本车参数。[轮趣 Mini 系列手册 V3.5 第 16 页](https://static1.squarespace.com/static/5e76e0c52a318c0c1a850442/t/629ecb41f4ccbd019090c07e/1654573983116/2.STM32%C2%A0Moving%C2%A0Chassis%2BDevelopment%2BManual_Mini%2BSerial_2021.04.01.pdf#page=16) 记载 MiniBalance 蓝牙调试可读取/调整车速和速度 PI，第 41 页示例为编码器闭环增量 PI。已查资料未给出本车的起步阈值、减速方式和换向等待，也未确认本车是否支持相同蓝牙调参入口。
- 复查主采集的四次未停稳换向，以反向帧写完为起点，里程计第一次进入 |v| < 0.02 m/s 约 0.30～0.47 s，其后约 0.50～0.80 s 才达到反方向 0.02 m/s。这两个区间是反馈特征，不能反推固件内有固定等待。只读核查了源码、公开手册、串口桥身份和 ROS 参数，未打开占用中的串口、未发送底盘帧、未改板端配置或固件。

## 2026-12-02｜手柄高档上车配置

- 按用户确认，遥控低档前进/倒车上限保持 0.15/0.10 m/s，高档设为 0.50/0.30 m/s。已接管、两摇杆回中时按住 LB 点按 RB 切档。退出和重新接管回低档。高档配置默认关闭，板端私有配置显式启用。调度器和 guard 分别校验前进/倒车速度，物理串口上限为 0.50 m/s。FOLLOW 和相对运动各自仍限 0.20 m/s。未更改加速、角速度、急停、看门狗或 STM32 固件。
- 最小审查：全量纯 Python CI 通过。Humble 容器构建 11 个相关包，实际 guard、调度器和手柄节点的隔离 ROS 回归连续 3 轮通过，含未回中禁止升档、最终前进 0.50/倒车 0.30、松开归零、重新接管低档、掉线、STOP、时钟回拨和 ESTOP。Jetson 构建三个更新包通过。
- 板端切换前 STOP 后发现旧 guard 有 `request_timeout` 锁存，原因未定。只读确认请求、串口帧、最终指令与底盘反馈持续为零且新鲜超过 2 秒后，调用显式故障复位回 DISARMED。保留回退备份并重启服务。确认仅一组手柄节点、guard IDLE/DISARMED、唯一最终速度发布者、16 条最终指令和 39 条实际串口帧为零，实际启动参数与限速逐项对照。未发送实车非零指令，最高档实际速度、停车距离和换向表现待现场验收。构建和验证日志见 `artifacts/demo-validation/gamepad-high-gear-*-20261202.log`，临时构建目录已清理。

## 2026-12-02｜高档车速和松开 LB 现场测量

- 只读采集完整 95.6 秒，包括摇杆、手柄与调度器请求、最终速度、串口写帧及里程计。实车高档最终/串口速度达到前进 0.500、倒车 −0.300 m/s，里程计峰值分别为 0.494、−0.307 m/s。较长的前进及倒车样本末 0.4 秒里程计速度中位数为 0.485、−0.301 m/s，此为车载里程计反馈。
- 完整停车窗口取得一段倒车样本，松开 LB 前里程计约 −0.288 m/s。该次先回中，最终指令在松开 LB 前约 23 ms 已为零。松开 LB 后 15 ms 串口写出零帧，之后里程计在松开 LB 后约 1.12 s 进入 |v| ≤ 0.005 m/s 且持续至少 0.30 s。其他有车速的松手样本很快重新按住 LB，未形成可单独计时的前进停车样本。现场退出后 guard IDLE/DISARMED，全程无故障。
- 对照符号、峰值、停稳窗口及最终状态。保留原始 `artifacts/demo-validation/gamepad-high-gear-live-20261202.jsonl`，本轮无控制参数或服务变更。

## 2026-11-01：内存性能优化说明与当前进度汇总

- 按用户要求新增 `docs/demo/内存性能优化与进度.md`，结合 `61d6de8` 源码及既有记录整理按需加载、systemd cgroup 完整卸载、仅 RGB 采集、语音常驻边界、深度小洞数组/统计优化、VitTrack FP32 TensorRT 缓冲复用和完成唤醒机制。
- 汇总 10-19 可用内存 2.2→3.8 GB、深度 7.34→5.56 ms、VitTrack 16.08→7.95 ms、离线总处理 140.26→123.62 ms 及静止结果年龄 127.08→88.38 ms，逐项注明测试条件，不把历史快照或静止/离线改善当作当前在线状态、固定内存收益或运动效果因果证明。补充 10-20 收音恢复与最后服务核对结果，明确今天未连接小车。
- 更新任务清单顶部最新状态和根/demo README 索引，区分早期计划与当前入口/速度/目标宽限；保留面诊模型、旧上传 404、T1.6 标定、量化场景、切换内存压力及断电开机验收待办，可选功能不误记为必须交付。未改变长期规则，无需更新 AGENTS.md。
- 本轮只更新 Markdown；最小审查核对源码/历史数字、相对文件链接、Git 空白和改动范围。未执行编译、CI、实车运动或服务重启，不宣称新增运行时验证。没有新环境/下载/构建产物，源码与验证证据保留；仅 demo 工作区，main 不动。

## 2026-12-02：Demo 开机入口接入 MID360 导航

- 合入 PR #33 导航后端；Demo 入口默认仍启动按需模式，显式 `ROBOT_MODE=navigation` 改走共享导航入口，独立使用 `NAV_MOTION_ENABLED`（默认 false）。两者与固定跟随整机共用进程锁，切换由整机服务重启完成。
- 验证开机脚本的模式分派、导航运动默认关闭与非法模式拒绝。软件回归与板端隔离验证见下方导航记录；当前 Demo 板端服务未切换。

## 2026-12-02：Jetson MID360 导航部署与 Foxglove 点选准备

- 按用户要求把 PR #33 的 `101167a` 部署到隔离目录 `/home/wheeltec/ROSCAR-nav-101167a.N5EPhX`。原生构建导航、语音入口和 small_gicp，复用此前已构建的 MID360 驱动和 Point-LIO；板上已安装 OMPL 1.7.0 和匹配 Smac，动态库可解析。现有 Demo、底盘和系统启动入口保持现状。
- 临时用户服务 `roscar-navigation-preview.service` 使用独立 ROS 域 189，固定运动关闭、不打开底盘或语音。Foxglove 监听 8766，客户端只可发布点选预览目标，经标准 `ComputePathToPose` 计算，预览节点没有速度或导航运动出口。预览布局与本次检查日志位于本机 `artifacts/`。
- Wi-Fi 上已验证 WebSocket 握手和点选消息到达预览节点。首次启动雷达驱动记录 `bind failed`，现场复核以太网口无载波、MID360 地址未绑定；当前服务先等待雷达网络可达，再启动静止建图和规划。实时地图及非空路线待网线与供电恢复后复核。
- 仍使用用户已授权的虚拟安装外参做静止预览；开车前须完成真实外参、制动与车体参数验证。清理已完成构建的临时输出，保留安装目录、代码、配置和验证日志。
- 网线与供电恢复后预览服务自动上线。Mac 通过 Foxglove WebSocket 收到时间戳连续更新的实时 `/map`（148×72）和 `/scan`；经该连接发送 3 个预览目标，真实 Smac 都因当前起点落在致命代价区拒绝规划。最近有限回波约 0.234 m，尚未确认来源。Guard 为 DISARMED/IDLE、运动开关 false，采样速度均为零，隔离域无底盘订阅者。保留原扫描裁剪、车体轮廓和保护参数。

## 2026-12-02：PR #33 导航后端与停车回归

- small_gicp 在配准通过收敛、内点数、比例与残差门限后才输出有效地图定位。失败、断流和重新设初值撤销有效性；两个导航任务同时检查独立的配准证据时间和 TF。目标点导航绑定 guard 授权 epoch，涵盖已排队、异步接收和执行中的旧目标。
- 整机导航语音保留 STOP/DISARM/ESTOP 路径，关闭语音速度适配器及语音授权。速度适配器只在首次非零速度前沿用有界零速规划等待，首次运动后命令失效仍正常锁存。新增默认关闭的 Gemini 深度障碍标记与矩形 Nav2 轮廓，以及可配置实测最小转弯半径。guard 的扫描和停车包络保持原有算法。整机入口互斥，支持不连接底盘的运动关闭验证。
- Mac 全仓纯 Python CI 通过。Humble 容器修正固定的 `map→odom` 测试夹具和 DDS 授权时序后，实际 Smac、RPP、目标点导航授权、取消归零及 AMCL 跑通。导航包新增回归覆盖三类旧目标、配准失效及深度投影与时间戳。
- Jetson 在隔离目录以单任务原生构建 small_gicp 和导航包。运行真实 small_gicp + 合成点云确认初始无效、拒绝、断流和恢复。另用真实 MID360 静止保存 104×170 栅格和 14,398 点 PCD，在运动关闭、无底盘、无语音的隔离入口读取有效配准、最终速度为零；通过临时解包官方 ARM64 OMPL 解决该次 Smac 加载，系统包和现有 demo 服务未改。
- 正式服务依赖升级及部署、实测外参、转弯/制动参数、移动重建地图和现场避障待验收；默认关闭 Gemini 深度与矩形轮廓。车端回归的虚拟外参仍仅供静止验证。

## 2026-12-02：Nav2 改为阿克曼，视觉跟随 / 导航二选一（框架）

- 用户要求把导航改成适配阿克曼底盘，并让视觉跟随和导航可以只开一个以节省资源；导航模式选“去指定地点”（不需要相机）。用户中途说明：只搭框架，后续交给 Codex。
- **Nav2 规划控制**：全局规划改为 Smac Hybrid-A*（DUBIN，只前进，最小转弯半径取启动参数 `min_turn_radius_m`，默认 0.4）；局部控制改为 RegulatedPurePursuit（不原地转、不倒车）；到达只按位置判定。`velocity_adapter` 新增 `ackermann_limit` 兜底：|ω| ≤ |v|/R 且不超过最大角速度，|v|≈0 时 ω 置 0，只输出平面速度。
- **目标点导航**：`navigation.launch.py` 新增 `task:=goal`、`min_turn_radius_m`、`emergency_kws_required`。新节点 `goal_navigator` 只在 guard 处于 ARMED_MANUAL/EXTERNAL 时接受 `/navigation/goal_pose`；里程计、定位或授权失效时取消目标并锁存故障，`/navigation/cancel_goal` 清除。goal 模式下速度出口为 `/chassis/cmd_vel`（base_link），guard 的 base_frame 改为 base_link，launch 静态发布 base_footprint→base_link。原 `task:=follow` 不变。
- **二选一入口**：`run_robot_onboard.sh` 新增 `ROBOT_MODE=follow|navigation`，默认 follow，行为不变。`scripts/run_navigation_robot.sh` 启动底盘、MID360 目标点导航、可选语音和 Foxglove，不启动相机、感知和跟随器；与 `start_project.sh` 共用同一把锁。Foxglove 布局的 Publish pose 指向 `/navigation/goal_pose`。
- **验证**：
  - 本机纯 Python CI 通过（新增阿克曼约束和目标点校验测试）。
  - 容器测试 `test_navigation_stack.py` 增加了 Smac 路径约束、RPP 只前进且不原地转、goal 任务 EXTERNAL 授权与取消归零的断言。本机 Docker 实跑结果：首轮因本地 `launch/__pycache__` 被 `setup.py` 的 glob 收进 data_files 而编译失败，已改为只收普通文件；第二轮单元测试 33 项通过，SLAM 通过，**Smac Hybrid-A* 路径绕墙、无尖点且满足 R=0.4 m 的断言通过（59 个位姿）**。随后 NavigateToPose 失败：控制器缓存里 `odom→base_footprint` 与 `map→odom` 都停在发目标前约 4.6 s，RPP 报 TF 外推后误判到达，20 s 内没有原始速度输出。原 DWB 版本的同一夹具是通过的，疑似夹具 TF 中断或时序问题，没有定论，交给后续排查；goal 任务的端到端断言因此还没跑到。
  - 板上隔离域 183（真实 MID360、虚拟外参、运动关闭、无底盘）：RPP 控制器创建成功，guard base_frame=base_link，适配器半径 0.4、输出 `/chassis/cmd_vel`，base_link TF 存在，goal_navigator 在未授权时拒绝目标。
  - **Smac 在板上加载失败**：缺 `libompl.so.18`（ros-humble-ompl 1.6.0 与 smac 1.1.20 不匹配），planner_server 未激活，待用户 sudo 升级 ompl。随后用户升级了 ompl（1.7.0）；在隔离域里用静态 TF 复测，Smac Hybrid-A* 插件创建并激活，Nav2 报 Managed nodes are active。用真实雷达复测时 MID360 网口没有链路（DOWN，ping 不通），所以真实点云下的规划还没测。
  - 测试结束无残留进程，demo 服务保持 active。
- **未做**：`ROBOT_MODE=navigation` 整机没有在板上启动；实车 RPP 参数、真实转弯半径、footprint 和 demo runtime_manager 接入均待后续开发（交接清单见 `docs/MID360导航接入.md`）。

## 2026-11-30：导航雷达换成 MID360

- 用户装好 MID360 并接到 Orin 网口，要求把导航换成 MID360，资料来自 NAS `mid360导航`（pb2025_sentry_nav）。只迁入驱动、Point-LIO、small_gicp_relocalization 和 small_gicp 源码到 `mid360_vendor`（COLCON_IGNORE + SOURCE_MANIFEST）。两处本地补丁：去掉 Humble 不支持的 `USE_SCOPED_HEADER_INSTALL_DIR`；把自带 SDK 动态库安装进 overlay。全向控制器、云台坐标、地形分析没有引入，规划控制仍是 NavFn + DWB + follow_goal + motion_guard。新增 `scripts/build_mid360.sh`，构建独立 overlay，不需要 sudo，不联网。
- `navigation_bringup` 默认 `lidar:=mid360`，N10P 链保留为 `lidar:=n10p`（原容器测试已显式加上该参数）。新增四个节点/模块：
  - `lio_odom_bridge`：唯一的平面 `odom→base_footprint`、`/navigation/lio_odom` 和 odom 系点云；高度、倾角、跳变超限即锁存停发。
  - `mid360_scan`：只用静态外参；裁掉车体回波，按高度带出 1° LaserScan，空格为 +inf。
  - `cloud_map_recorder`：体素点云地图，保存时拒绝覆盖已有文件。
  - `mid360_core`：纯 numpy 的坐标、时钟、扫描、PCD 和 CDR 计算。

  建图时 map→odom 为单位变换，SLAM Toolbox 只做栅格化；定位时用 small_gicp 对齐 `.pcd`。MID360 模式下 guard 默认检查 `/scan`，`allow_infinite_clear` 仍为 false。安装外参未确认时导航入口拒绝启动。`follow_goal` 新增 `odom_topic` 参数（默认 `/odom`，行为不变）。保存脚本会同时保存 `.pcd`。
- 实机网络：用 Livox SDK2 广播发现雷达，SN 47MCN7Q0034902，IP 192.168.1.102。用户在板上执行 nmcli，加了 192.168.1.50/32 和到雷达的主机路由，原 192.168.100.2 保留；ping 2–3 ms。
- 真实雷达测试，在隔离目录 `~/ROSCAR-mid360`、ROS 域 183，运动关闭，不接底盘：
  - 驱动：点云 10 Hz、约 2 万点/帧；IMU 200 Hz，静止加速度 (0.004, −0.012, 0.998) g。
  - 地面拟合：雷达光心离地约 0.086 m，横滚 −0.15°，俯仰 −0.44°（单次估计）。
  - 静止 60 s：LIO 与 bridge 9.9 Hz，时间戳延迟约 57 ms，漂移 3 mm / 0.08°；`/scan` 10 Hz，360 格中 316 格有回波。
  - 首轮问题与修正：Point-LIO 不降采样时里程计约 1 kHz，导致误报跳变，改为每帧发布，跳变检测改用至少 50 ms 前的参考样本。两个 Python 节点各占约 35–45% CPU，改为原始 CDR 订阅点云，并用点云的逐点绝对设备时间代替 200 Hz IMU 校时，降到约 10–12%。CDR 编解码已与板上 rclpy 序列化交叉验证。
  - 完整建图模式：TF 链、`/map`、代价地图正常，`save_navigation_map.sh` 写出栅格和约 2.5 万点的 `.pcd`。
  - 定位模式：small_gicp 载入地图，静止时 map→base 约 1 cm，没有出现不收敛告警。
  - guard 读回参数：`radar_required` true、`scan_frame` mid360_scan、`allow_infinite_clear` false。
  - ComputePathToPose 失败：最近回波 0.23 m，小于由 safety 配置推出的约 0.77 m 机器人半径，原因是测试外参 x/y/偏航为占位值，车体回波没被裁掉。
  - 以上测试使用的外参只写在 `/tmp` 的诊断配置里，仓库中仍为 `confirmed: false`。
- 环境问题：板上 Nav2 lifecycle_manager 缺 `libdiagnostic_updater.so`（diagnostic_updater 4.0.2 与 Nav2 1.1.20 不匹配），所有 Nav2 入口都受影响。本轮测试先手动切换生命周期绕过。之后用户在板上执行了 `sudo apt-get install --only-upgrade ros-humble-diagnostic-updater`（4.0.2→4.0.7）；复测建图模式时 lifecycle_manager 自动报告 Managed nodes are active，lio_odom 9.0 Hz、`/scan` 10.0 Hz，启动阶段局部代价地图等待 odom TF 约 4 秒；测试期间 demo 服务保持 active，结束后无残留进程。
- 事故：19:55 板上用两个并行任务编译 Point-LIO 时内存耗尽，OOM 杀掉了 demo 服务 `roscar-robot.service` 的离线 ASR，服务进入 failed。没有自动重启（该服务会开运动跟随）；20:35 按用户明确要求 reset-failed 后重启：服务 active，底盘、guard、跟随器、runtime_manager、录音、ASR、路由、TTS 进程均已起来，日志无报错。之后的板上编译改为单任务。
- 虚拟外参与 Foxglove：用户要求先用虚拟值联调。板上私有配置 `~/.config/roscar/mid360.yaml`：z/横滚/俯仰来自地面拟合，x/y/偏航为 0，并标注“非实测”；仓库默认配置仍为 `confirmed: false`。新增 `foxglove/mid360-navigation-layout.json` 和 `scripts/run_mid360_view.sh`：在独立域 183 中运行建图（运动强制关闭）和 bridge，脚本拒绝使用域 182，e-stop 锁存文件单独一份，端口被占用时拒绝启动。datasource、`connect_foxglove_roscar.sh` 默认地址和文档中的地址改为 Wi-Fi 192.168.2.172。板上隔离目录的 `tools` 链接到 demo 部署的 foxglove-root。已在板上后台启动（pid 文件 `~/ROSCAR-mid360/mid360_view.pid`）：Mac 经 Wi-Fi 用 `foxglove.sdk.v1` 连接，`/livox/lidar/pointcloud`、`/scan`、`/map`、`/tf`、`/navigation/lio_*`、`/control/state`、`/navigation/state`、`/local_costmap/costmap` 均已发布，实测点云 10 Hz（约 5 MB/s）、scan 9.8 Hz、tf 9.8 Hz、map 1.2 Hz。期间 demo 服务一直 active。协议层确认数据在传输；随后用户确认在 Foxglove 中看到了点云和地图（虚拟外参，车体对齐未核对）。Mac 的 `~/.ssh/config` 中 `roscar-wifi` 仍指向旧 IP，没有修改。
- 本机：纯 Python CI 脚本全部通过（navigation_bringup 26 项，其中新增 23 项），diff 空白检查通过。没有部署到 `ROSCAR-current`，没有改动板上服务。
- 未完成：安装外参 x/y/偏航实测与确认；`allow_infinite_clear` 的现场评估（近处低矮盲区）；实车建图、定位精度、避障与停车距离验收；Foxglove 布局还没加入 MID360 话题。
## 2026-10-19：跟随停顿定位、GPU跟踪与深度计算优化

- 用户授权继续分析优化。19:45授权区间目标无效累计：RGB-D过期2.84秒、深度拒绝3.13秒、选中轨迹缺失0.80秒；原始RGB/深度接收正常，处理有秒级抖动。原图还见贴镜头截断和他人/椅子遮挡，未将其归为单一ReID问题或放宽观测门槛。暂时停止未授权demo，在隔离域/离线模型上验证后恢复服务；没有新物理运动。
- 新VitTrackTensorRT固定双输入/三输出FP32、校验engine及相邻源ONNX哈希与精度清单；显式本地构建脚本，不下载、不隐式构建、不兼容不回退CPU。109组同录像/种子，框差0像素，原输出最大差1.85e-6、score差3.58e-7、门槛决策一致；更新中位16.08→7.95ms。模型仍同一份，桥接/深度/身份条件与时限不变。
- 深度区域计算缓存计数、单次分位统计、仅收集可填小洞邻域，避免重复整块浮点数组；1200边界/随机样本及40真实区域集输出完全一致，区域中位7.34→5.56ms。准备阶段发现基线误拷为新源，废弃相同哈希比较并加断言，最终旧39ffaa56/新7eb9e41b比较通过；保留无效日志，不用于结论。
- 同真实双人静止画面/相同Pose/2,3核预热后单帧处理140.26→123.62ms，worker118.35→101.26ms，仅离线计算改善，不能宣称走动停顿/误跟已解决。无语音静止录制分核探索约9.8fps、87.7/90.1ms，起始短时重叠不作严格A/B，未见收益未采用。
- 8项engine来源与无回退测试、相关53项深度/融合/跟踪及完整纯PythonCI通过；Jetson包构建、安装backend真实109组对比、原2/20秒主人/找回/陌生人拒绝与跌倒/无效告警/手动恢复/ESTOP隔离回归通过。部署私有env仅修改SOT_MODEL_PATH并保留0600备份，实际GPU路径/源码安装哈希确认，8秒78有效感知帧、指令0、DISARMED。距离1.3/上限0.2/感知龄期0.5/宽限0.6与不开自动授权不变。
- 更新既有报告/跟踪入口/任务清单，AGENTS仅补充长期engine入口约定，没有新增/退役文档无需改README索引。模型约1MiB为部署交付物不入Git；源码、原录像与验证证据保留，只清理本轮可重建build，无新环境。源码/文档只推demo，main不动；真人同路线/转弯及多人场景仍待复测。

## 2026-10-19：推理唤醒优化后30秒跟随复测

- 用户授权开始，录制20261019-194555-wakeup-follow就绪后中央认领0:15、显式授权30秒；初期没有新鲜轨迹等待后认领成功。最终STOP成功，独立后续观察202条状态均IDLE/DISARMED，fall_paused=false，不再授权运动。
- 授权区间约30秒601条状态，ready449、目标无效宽限107、目标FAULT45，fall_paused62；有效NONE告警124/无效22，未记录疑似或确认跌倒。最终速度622条，296条非零前进；最大指令约0.200m/s，独立观察最大里程计0.207m/s。确认实车前进、仍有目标失效/停顿；不同路线与动作，不能由前进条数增加声称优化因果或整体通过。保留1.3m与0.2m/s配置。
- 录制57.38秒，SIGINT正常返回0；彩色911、深度1713、人体/告警281、控制1146、里程计1141条，原始资料留车端，时间线及汇总在本机artifacts/live-follow-fall-20261019。最小审查为服务返回、最终状态、独立观察及收尾计数，未改算法，不重复CI；只推送demo记录，main不动。

## 2026-10-19：跟随/跌倒补录联合分析与延迟优化

- 用户要求结束补录联合分析，并强调跟随优先、快速下降即报跌倒。补录20261019-192734-fall-supplement共106.85秒正常结束，彩色1664/深度3194/告警582条，全程IDLE/DISARMED；原始资料保留车端，仅提取小体积时间线与图像证据。两轮跟随录内有效告警均NONE，但有RGB-D过期与深度拒绝，第二轮暂停仍有录前锁存/订阅时序待核对；不将fall_paused等同真实跌倒或把问题都归ReID。
- 新inference_completion_wakeup通用默认false/demo显式true；Future完成只唤醒原串行executor消费，保留状态锁、时效及定时心跳。Jetson安装包隔离ROS证明无轮询也交付，晚结果仍无效、异常撤回；原2/20秒主人及ReID噪声/找回回归通过。静止前后诊断7.0→8.3fps，平均结果年龄127.08→88.38ms，p95 148.28→94.20ms；重启早期全0窗口排除并保留。未授权新运动，不宣称走动效果通过。
- HeightFallConfig允许显式confirm_s=0且在原快速下坠条件首次成立时立即确认，通用默认1秒；demo设0，不降低0.6m下降/0.55m低位门限或放宽边缘/几何限制。新增立即确认/静态低位/失去基线/无高度及参数回归，原验证零值禁用改为负值拒绝以符合新契约。10-10同输入缓存配对20跌倒/19反例，疑似19/确认19、误疑似1/误确认1均不变，逐事件无交换，确认延迟中位1.44→0.24秒；非本次补录现场真值、非泛化评估。
- 本次补录22条疑似/88条确认，40.90秒和49.09秒开始两段确认，画面显示蹲坐/前倾不能直接认定真实倒地。现有报告和任务清单补充证据/剩余边界，无新增文档，无需改README索引或AGENTS。
- 最小审查为完整纯PythonCI、Jetson包构建/隔离ROS/配置与最终未授权状态、diff检查；域215跌倒/失效告警/丢失恢复/持续NONE/手动恢复/ESTOP/主人冻结回归通过。初次误设域230被测试入口断言拒绝，改用其固定隔离域215后通过，没有连接现场域。只更新并推送demo，main保持原SHA；临时可重建build清理，源码、安装与录像/证据保留。

## 2026-10-19：第二轮30秒实车跟随

- 用户再次授权跟随，录制就绪后中央认领0:135、当前epoch显式授权成功；保持1.3m/最高0.2m/s，30秒后STOP成功，另读最终状态为DISARMED/IDLE。
- 编排观察共746条最终指令、98条非零前进，最大前进指令0.199995m/s、最大里程计速度0.177m/s；仍出现target_invalid及目标短暂失效，不能宣称连续跟随或转弯验收完成。观察结果保存至该录像follow-observer.json。
- 车端20261019-192549-ackermann-repeat-follow录制55.72秒，主动SIGINT后writer返回0；彩色926、深度1670、人体/跌倒各265、控制1114、里程计1115条。就绪期间只读标记，收尾后核对元数据；视频/深度留车端。最小审查为真实服务响应、独立速度/最终状态和收尾计数；无算法源码改动，main不动。

## 2026-10-19：阿克曼 demo 首次实车前进短测

- 用户授权打开跟随。同步录制就绪后中央认领0:16；首次授权因输入未就绪被拒并STOP，随后在相同主人、当前epoch及ready条件下有界重试授权成功，运行30秒后STOP成功，最终确认DISARMED/IDLE。没有放宽门槛或自动授权。
- 约10秒独立在线观察收到215条最终指令，其中31条非零前进；最大指令0.131m/s、最大里程计前进速度0.108m/s。期间出现target_invalid/目标宽限与fall_paused；该暂停状态不能直接解释为实际跌倒。证实有实车前进回传，不据此宣称弧线、跟随稳定性或绝对测距验收通过。
- 车端录像20261019-192300-ackermann-live-follow约87.27秒主动SIGINT正常收尾，writer返回0；彩色1349、深度2609、人体400、跌倒399、控制1736、最终指令1779、里程计1741条。就绪仅检查标记/进程，未打开活跃SQLite；仅writer退出后核对计数。录制包含原始深度及follow_state，保留车端证据。运行时编排新增录制中断即停车及授权有界重试，不改项目控制源码。
- 最小审查：授权/STOP真实响应、最终状态、独立指令与里程计观察、录制退出码和消息计数；仅更新测试记录，不重复算法测试，main不动。

## 2026-10-19：阿克曼弧线跟随与测距核对

- 用户授权开始实现三项改进。完整18:48录像958条新鲜有效目标与同帧同track身体深度全部配对，距离0.309–1.040m（中位0.509），目标Z与身体Z差值中位1.5mm/最大54.3mm；抽样四帧均见白衣主人近镜头。固定OpenNI驱动采用DEPTH_1_MM，输入乘0.001一致，未找到单位/坐标混用证据。绝对测距尚无卷尺验收，撤回此前将不前进直接归因测距错误的推测，不改比例或深度门槛。
- FollowConfig新增默认关闭ackermann及正值min_turn_radius_m；demo显式打开，距离≤1.3m两轴停车，远距前半平面内随偏角减速并前进转弯，角速度受v/R与原上限共同约束；不倒车、不强加最低蠕行、背后停车。0.4m沿用既有demo软件暂定值，不作为机械转弯半径验收。通用旧模式默认不变，保留全部guard/跌倒/时效门控。
- 跟随器20Hz请求定时改STEADY_TIME；ROS时钟暂停时仍执行请求/零速，真实接收龄期与传感器时间检查不变。新增/control/follow_state只读JSON说明原因、距离和请求值，录制同步保存；新协议按用户约定置于docs/interfaces并维护索引。
- 新回放脚本audit_follow_control.py比较门控前候选：18:48近距仅转向897→0；16:22新鲜目标533条、53条超过1.3m，前进53→53、仅转向205→0；不是实车动作统计或闭环仿真。
- 40项跟随纯Python测试、4项入口及完整本机CI通过。Jetson2包编译，安装launch的直行/双向弧线/近距与背后停车/曲率约束/目标故障与恢复/STOP/说明状态通过；旧0.5m/s模式兼容回归通过。启动固定3秒断言受冷加载影响，改有界12秒等待实际输出，后续断言不放宽。暂停ROS时钟回归在Jetson与容器通过；容器独立跌倒/急停/主人冻结回归通过，但容器阿克曼整链先request_timeout、后弧线阶段断言失败，明确保留未通过，不称整链全绿或实车验收。
- 已部署demo并核对ackermann=true、半径0.4、距离1.3、现场上限0.2；保持未授权/零速，最终跟随器源码与安装SHA f18e7ccd…9184c一致。持久开机仍运动关闭，运行时试验配置沿用；无新实车运动。源码/原视频/回放与验证证据保留，本轮可重建build目录和自动删除容器清理，未下载新环境。只推送demo，main不变；下一轮需从约2米起步做真实向前跟到1.3米及弧线验收。

## 2026-10-19：正确 demo 入口短测与录制锁冲突修复

- 用户再次授权开始，认领0:1、授权30秒后STOP。独立观察599条控制状态、605条最终指令，43条非零转向（最大约0.438rad/s）、没有非零前进指令，未见request_timeout；目标失效与恢复仍出现，不称完整跟随验收通过。
- 20261019-185235-entry-fixed-follow录制约9秒后SQLite locked退出。授权前直接读取活跃db3聚合消息数可能触发锁竞争，已明确告知用户此检查方式不妥，保留异常录像；主动STOP并确认返回成功。
- 修改record_demo_trial.py：只读自身日志/文件大小确认订阅与至少1MiB增长后创建recording-ready.json，收尾前移除；消息SQL计数仅在writer退出后。后续测试编排必须检查该标记/进程，不得查询活跃db3，录制退出则停止试验。
- Jetson新脚本10秒真实录制20261019-185506-readiness-no-sqlite-read，正常returncode=0、元数据完备，彩色173/深度313/人体与跌倒各41条，关键计数通过；当前未再次授权跟随。最小审查为脚本语法、diff和上述真实录制验证，不重复算法CI；索引沿用既有文档，main不动。

## 2026-10-19：30 秒现场尝试及 demo 运行时入口纠正

- 用户授权测试，认领0:14并授权30秒，结束STOP；原始RGB/深度及状态保存在20261019-184852-guard-fixed-30s。已录窗口1420条请求最大间隔58.7ms、无超过200ms或request_timeout；1432条最终速度和1420条里程计均零，控制状态均FAULT（target_invalid，STOP后idle），不称持续跟随验收通过。bag建盘晚于授权数秒，下一轮先核验建盘/关键消息再授权。
- 查到运行时99-c518-live-test.conf直接启动通用onboard、关闭目标自动恢复，覆盖完整demo配置。保留原覆盖与备份，新增仅运行时zz-demo-follow-trial.conf改用run_demo.sh及demo机位配置，距离1.3m、上限0.2m/s、auto_arm=false，恢复原已确认的目标故障自动恢复；不改变0.6秒宽限或非目标锁存。持久开机仍运动关闭，未再次授权运动。
- 最小审查为授权/STOP日志、bag控制/请求/告警/里程计、实际启动命令和参数核对；本轮仅运行时配置及文档，无新增算法代码，未重跑全量CI。证据车端guard-fixed-30s-observer.json、guard-30s-entry-corrected.json和原bag分析，原录制收尾。更新评估文档，仅demo推送，main不动。

## 2026-10-19：跟随请求超时接收调度修复

- 对齐两段真实 bag：首次故障前 41.8 ms 仍有新请求发送、约 40 ms 前 bag 已收到，但 guard 状态停顿 267.7 ms；另段出现实际发送间隔 313 ms。不能统一归因为 ReID 或跟随器停发，也不能单凭录像确认具体哪次 C/ROS 调用阻塞。
- guard 改双线程执行器，仅请求接收独立回调组；状态、授权、STOP/ESTOP、跌倒、租约和最终输出仍串行。请求与接收时间加短锁，检查/输出用同一消息快照；授权同时核对已验证快照及锁内最新请求均为零。200 ms 请求保护、唯一发布者、龄期、非目标故障锁存及急停不放宽。既有可选 CPU 布局把 follower 移到 guard 所在控制核5，只处理本启动器后代进程。
- 新增隔离 ROS 回归：单线程+270 ms 检查停顿复现误超时；新执行方式保留授权，真正停发仍锁存；非零已验证请求不能被后来零消息绕过授权。Jetson 原生编译/最终回归通过；旧目标宽限/回拨/故障及 TaskHold 回归通过。19 项 guard/CPU 单测及完整 CI 通过。Humble 容器跌倒/急停/主人冻结回归通过；车端负载下该回归在恢复时刻两次断言失败，未改断言、未跳过，也不写成车端负载跌倒恢复验收通过。
- 车端静止彩色+深度录制负载下30秒采样601条请求，发送时间戳最大54.9ms、P95 50.8ms、超过200ms为0；最终速度全零，速度/请求/彩色各单发布者。探针接收仍有349ms停顿，不能称全系统延迟消除，未重新授权运动。最终源码与安装 SHA ce9d9537…820bc 一致，控制核规则生效，保留现有持久 demo 启动与外部临时联调覆盖。
- 更新评估文档、索引和任务清单；测试接入 demo/流程入口。证据本机 artifacts/control-timeout-20261019 与车端 guard-scheduling-*，录像留车端。复用现有环境/镜像，临时容器自动删除；构建目录清理、源码/日志/重要数据保留。仅推送 demo，main 不动；实车短跟随仍待现场验收。

## 2026-10-19：连续主人 ReID 重新确认与多视角补充

- 分析新实录 20261019-173404-reid-fixed-follow：本次确实认领、绑定主人且授权跟随，45 秒后测试脚本 STOP；后续找回失败不能再归因为没有主人身份。提取 346 对同帧真实 OSNet 描述子，复用 295 条 valid 推理事件，OwnerState 近似重建 focus（原段未录 owner_focus），不宣称闭环/准确率验证。
- 新增默认关闭、仅 owner_trial 启用的 owner_continuity_verify：只对 pinned 主人当前连续跟随轨迹，在无重叠时用已有 verify_distance=0.30 重新做三帧确认；真正丢失/异轨迹仍 match_distance=0.25，竞争/互斥/龄期均不放宽。掩码重叠也传入 overlapped，禁止借其学习新视角。
- 同一特征候选 VERIFIED 4→14、REASSOCIATED 0→4、返回轨迹正身份 0→6、额外视角 0→1，质量拒绝 368 不变。人工看完 19 个正身份裁剪均为白衣主人；完整 OwnerSelection 回放仍因重叠打断确认而未找回，不称功能验收通过。未采用更宽松重叠候选，保留现有保护。新增可复现回放入口及评估文档，维护索引、任务清单；录制补齐 owner_focus/performance。
- 329 项感知测试（含 8 subtests）及完整 CI 通过；Jetson 2 包编译、隔离域原 ReID/确认链/2与20秒主人回归通过。首次主人回归因部署测试缺 helper 报错，补齐既有 monotonic_ros_clock 后重跑通过，非跳过验证。
- 已部署 demo 并读取确认新参数 true、阈值 0.25/0.30，速度/相机/ReID 单发布者，126 条速度全零、IDLE/DISARMED。核对发现另有 17:47 创建的运行时 99-c518-live-test.conf 覆盖运动能力为 true（并非本轮创建），持久开机 demo 配置未变；保留外部临时配置、不授予运动，不能把当前 runtime 写成 motion_enabled=false。源码/日志/录像保留；main 不变。

## 2026-10-19：更新并推送 Demo 相对运动调用文档

- 用户要求推送 demo 新调用接口文档。更新相对运动接口的验证状态、车端 overlay/私有通信环境加载、接口发现及运动关闭边界；保持既有调用字段、限速与逐请求授权说明。
- 最小审查对照 demo_interfaces 定义、relative_motion 节点/配置与既有编译/ROS 验证记录，检查文档链接及 diff；本次仅文档，无运动调用、车端修改或 main 操作。不纳入工作区并行 ReID 未提交改动。

## 2026-10-19：默认开机入口切换到当前 demo

- 用户明确授权切换默认开机程序。保留原 current 目标与服务/drop-in 备份，current 指向 ROSCAR-demo-20261016；既有 enabled/Linger 用户服务运行新增 run_demo_onboard.sh。固定运动关闭、IDLE/DISARMED、不自动授权，沿用 1.3 m、20 秒主人保留；保留拍照推理服务，不修改 main。
- 同步最新 ReID 源码，在 Jetson 原生重编译 yolo_person_tracker，新增确认链/OwnerSelection 联合 ROS 回归通过；源与安装 reid_node.py SHA 一致。切换初次启动发现旧 C Python 链接经 current 指向 demo 后失效，已给 demo 补充指向既有 ROSCAR/.venv-yolo 的符号链接，复用环境，无新下载。
- 重启服务验证两项 active；225 条控制状态、226 条 cmd_vel，全部零速度，motion_enabled=false、无故障，相机/ReID/最终速度各单发布者。证据车端 artifacts/deployment/demo-boot-verification.json 与 reid-boot-{build,test}.log；未执行断电重启或真人跟随验收。
- 最小审查：shell 语法、diff 检查、车端编译/隔离 ROS 回归、实际服务与发布者检查；同步长期入口约定、部署和修复报告。

## 2026-10-19：ReID 输出过期误清身份确认链修复

- 用户要求先分析修 ReID，停止跟随服务并收尾 owner20-follow-test 录像；该段启动未就绪，控制 1991 条全 DISARMED、2154 条速度全零。主人绑定一直为空。提取 14801 条元数据，定位 176 次旧 ReID 输出过期把当前关联/待确认计数清零并取消另一条仍新鲜的在途结果。
- 增加真实 ReID 节点受控时序回归，旧代码明确失败；只修输出过期分支，仍撤回输出，不增加代次/清内部确认。每条结果年龄/代次门控、输入无效/释放清理和 max_gap_s 重新确认保留，未放宽时效、质量或匹配距离。联合测试确认身份能进入 OwnerSelection 并完成绑定。
- Jetson 对 518 对精确 RGB/Pose 重算真实 OSNet 特征，按录制有效/无效事件对比，0:1 正身份结果 3→47，VERIFIED 0→45，质量拒绝 372 不变，歧义 52→76。两组空库回放无开录前图库/owner_focus，不当作误认率、真人找回率或闭环跟随通过；同帧输入/模型/缓存哈希和全部证据保留 artifacts/reid-repair-20261019，未下载完整视频或新模型。
- Humble 4 包编译、新复现/联合回归、旧 ReID ROS、2/20 秒主人回归、325 项感知单测及完整本机 CI（2182 pytest、2 跳过，22/12/1 工具 unittest）通过；临时容器自动删除。最小审查覆盖不泄漏过期身份、在途结果年龄、长间隔、无效 Pose/释放与主人绑定。
- 新增分析文档并维护两级索引/任务清单。车端同步/编译尝试因 SSH 再次关闭未确认，不宣称已部署；先提交 demo 修复和证据，保持运动测试停止，不改 main。

## 2026-10-19：部署 ReID 丢失找回与 20 秒主人保留

- 用户明确授权部署，确认车端 IP 仍 192.168.31.145 后本次 SSH 已可达；未修改本机网络或代理。车端剩余约 70 GiB，先备份 demo 原 yolo 源码/安装包及入口配置，更新独立 /home/wheeltec/ROSCAR-demo-20261016，不改正式 current 指向、开机配置或 main。
- Jetson 原生编译 yolo_person_tracker 通过，325 项感知单测、4 项入口测试、实际单调时钟 2/20 秒合成 ROS 回归通过（旧 5 秒后仍可找回、20 秒到期及不自动认领陌生人）。日志保留车端 artifacts/deployment/owner-20s-*，本机镜像 artifacts/owner-recovery-only/jetson。
- 停原 roscar-robot 服务，以临时 roscar-demo-ready-20s.service 启动运动关闭 demo；现场读取确认 ReID 仅丢失后找回、3 帧/0.4 秒、20 秒保留、2 秒清连续性、AUTO_LOCK_SINGLE=false，8+24 特征库及 Matcha 女声。ReID valid 输出持续，主人 UNCLAIMED、控制 IDLE/DISARMED，51 条 cmd_vel 采样全零，速度/目标/ReID 输出均单发布者。
- 最小审查核对本地源码、车端源码和实际安装 Python 哈希，功能提交 028d5b2 一致；更新文档/任务清单部署状态。备份、模型、录像及验证证据保留，清理本轮可重建 yolo 构建树及未使用的临时部署压缩包。真人跟随、转身/异位置找回和特征补充效果待验收，本轮未授予运动权限。

## 2026-10-19：Demo 主人找回窗口改为 20 秒（待部署）

- 按用户“重新认领改为20s刷新”解释为同一次主人丢失保留 20 秒，demo 固定 OWNER_LOST_TIMEOUT_S=20.0；共用 onboard 入口尊重显式覆盖，通用默认保留 5 秒。成功找回后清零本次丢失计时，下次重新计 20 秒；到期仍需人工认领，不启用定时自动换人。
- 2 秒轨迹/VitTrack 清理、0.6 秒运动宽限、跌倒冻结和首次授权策略不变。入口测试覆盖 demo 覆盖旧 5 秒环境、onboard 默认 5 秒/显式 20 秒；更新合成 ROS 测试，验证跨旧 5 秒期限仍可异位置找回、19.7 秒仍保留以及真实 20 秒到期不认领陌生人。
- 4 项入口测试、shell 语法和 diff 检查通过；复用现有 Humble 镜像，4 包编译及真实单调时钟 2/20 秒合成 ROS 回归通过，包含旧期限后返回和到期不自动认领。最小审查确认只改主人生命周期窗口，运动宽限不变。临时容器自动删除，证据保留 artifacts/owner-recovery-only/ros-20s-validation.log。
- 本轮仍按用户安排暂不部署，仅准备并推送 demo 代码文档，不宣称车端已生效。

## 2026-10-19：Demo 连续跟随与仅丢失后 ReID 找回（待部署）

- 用户授权正常跟随用检测/VitTrack、彻底丢失后 ReID 找回；demo 开启找回、关闭 AUTO_LOCK_SINGLE，新增默认关闭的 reacquire_only_after_loss。正常阶段 ReID 不否决/换轨迹；初次身份绑定要求连续干净证据，找回要求同一身份同一新轨迹至少 3 个新鲜结果跨 0.4 秒，候选在证据帧及当前帧均无明显人体重叠。无效/陈旧/歧义/超间隔重计，重复倒序不累计。通用默认保留原 ReID 否决及 2 帧行为。
- 保留原 2/5 秒生命周期，不延长等待窗口；过期后显式人工认领，禁止陌生人自动接替。后台 ReID 多视角更新保留原核验/质量/重叠/新视角门控（8 常规特征+24 主人视角），不换模型，不修改运动授权/速度/宽限/跌倒链路。
- 本机 CI 2182 项 pytest、2 跳过及 22/12/1 项工具 unittest 通过，入口 3 项通过。现有 Colima VM 已失效，确认日志后复用原实例恢复，无新环境下载；Humble 18 包编译、325 项感知单测、新策略真实 ROS 节点合成测试、旧 2/5 秒主人/外观关联及配准启动回归通过，全部证据在 artifacts/owner-recovery-only。容器自动删除，不清其他任务容器/环境。
- 最小审查覆盖连续性/身份分工、帧时间和候选身份一致性、历史/当前重叠、过期后不自动认领与默认兼容。新增策略说明并维护两级索引和任务清单。未做新实拍准确率对比、不宣称真人跟随验收通过。
- 原车端地址 SSH 被关闭；本机网络已在 192.168.2.x 且去往原地址走代理 TUN。用户明确“等会一起部署”，因此本轮只准备代码文档并推送 demo，未同步或重启车端，不改 main。

## 2026-10-19：首段跟随实录分析

- 分析 162219-follow-recovery 的完整 90.34 秒 bag，抽取 12230 条元数据与 6 张样帧，原始约 3.2 GB 留车端。本轮未开启运动或调整运行逻辑。
- 45.056 秒授权窗口内，前进指令约 2.30 秒、仅转向 4.47 秒、零速 38.24 秒，最高 0.2 m/s。纠正此前监测局部“前进为零”为整段前进较少，指令积分不作实测距离。有效目标距离多数小于 1.3 m，人体近距离截断/遮挡/视野变化及深度支持不足是主要诊断线索。
- 全部有效跌倒告警 NONE，23 条无效陈旧告警触发部分暂停，不称为跌倒误报。目标宽限与自动恢复已运行；旧主人丢失 5 秒到期后新认领 0:18，说明关闭 ReID 不会关闭单人重新认领，但未证明换成另一真人。
- 新增分析文档并更新两级索引。最小审查核对 bag 完整性、消息计数、时长加权、零时间戳剔除、事件顺序、样帧与测量值局限；分析脚本与提取时间线/哈希保留 artifacts，未下载整段录像或新增环境。现场建议先复核相机安装与单人稳定路径，再优化过期新认领与延迟；不修改 main。

## 2026-10-19：恢复跟随宽限与目标自动恢复，跌倒独立置零

- 用户明确授权恢复 0.6 秒目标宽限及仅目标 FAULT 自动恢复。demo 首次自动授权仍关闭；运动关闭时自动恢复也关闭，STOP/急停/非目标故障不享受恢复。深度时序门控仍保持补录关闭。
- 最终 motion_guard 复用既有 FallPause 直接接新鲜 FallAlarm：疑似/确认、无效/陈旧告警立即清旧速度并置零，优先于宽限；连续新鲜 NONE 3 秒且目标有效才解除。默认开关关闭，不改通用入口行为；跟随 launch 同时给 follower/guard 配置，移除原不兼容正宽限的限制。
- 增补 ROS 回归覆盖短时目标衰减、超时恢复、宽限中跌倒立即置零；最小审查覆盖只有最终 guard 发布速度、STOP/其他故障不恢复和旧速度不被复用。初轮旧手动恢复断言与新增最终 guard 清除窗口不符，随后区分跟随器请求与最终速度，保留最终输出为零的验证。最终联合 ROS 回归、launch 检查、52 项感知/guard 单测通过，旧宽限回归首次请求 timestamp/timeout 锁存原因断言不同，未改代码复测通过；完整本机 CI 通过。车端独立编译 motion_guard 并重启 demo，旧一次性脚本不再因目标 FAULT 提前 STOP，仍保留测试结束 STOP 和其他故障终止。源码/日志/录像证据保留。

## 2026-10-19：Demo 补录关闭深度时序门控

- 用户要求先去门限补录。只在 demo 固定机位配置关闭现有 `depth_gate_enabled`，恢复已有无时序门控路径；不放开无效/过期测距、急停、看门狗、速度上限或无目标停车，不扩大目标运动宽限。真实深度缺失仍会停车，此改动不承诺解决所有 target_invalid。
- 使用已有开关，不修改检测/跟随代码；核对 demo 配置与通用配置隔离，执行深度滤波相关现有回归。车端同步后重新启动仍 IDLE、不自动授权。

## 2026-10-19：车端 Demo 更新 Matcha 女声

- 核实 demo 安装包仍是 MeloTTS，原因是之前远端合入 Matcha 后未重部署语音包。停 demo 后同步当前 offline_voice 并在 Jetson 独立编译，复用已有 Matcha/Vocos 模型，无模型下载；不修改原 current 或 main。
- 初次单测因系统 Python 缺 sherpa_onnx 全跳过，复用正式语音 venv 依赖后隔离域 26 项通过。重启 demo 后参数确认 model_dir 为 matcha-icefall-zh-baker、vocoder 为 vocos-22khz-univ.onnx，启动日志明确加载 Matcha 中文女声。首次播报遇唯一队列 busy，等待后测试播报 success/completed；控制状态 IDLE/DISARMED，不自动恢复运动。日志有既有词典 shei2 提示，本次测试句正常完成。
- 最小审查核对实际安装包、运行参数、唯一播报队列和运动状态；清理本次 offline_voice 构建输出，保留安装包及编译/测试证据。并提交此前现场录制环境修复与记录。

## 2026-10-19：Demo 现场启动准备与录制通信修正

- 用户授权切换 demo 跟随补录；停原服务，demo 独立运行，上限 0.2 m/s、距离 1.3 m、ReID 重新认领关闭；尚未授予运动权限。补齐共享 Foxglove 运行环境链接。原服务被外部再次启动造成一次串口争用，按用户明确指令停原服务后 demo 正常运行。
- 录制预检因未加载车端 FastDDS 配置及 daemon 发现状态缺话题而退出，修正录制入口复用私有 robot.env，并用无 daemon 的有限发现；不写入私有配置内容。直接 ROS 检查已收到目标/控制状态与全部关键话题，随后录制已成功启动；首次跟随授权后立即 target_invalid 并 STOP，未记录该次授权过程。8 秒采样有 114 条深度拒绝、19 条等待新帧、15 条有效目标，仅作为诊断线索。

## 2026-10-19：Demo 关闭 ReID 重新认领

- 按用户要求 demo 强制关闭 `REID_REACQUIRE_ENABLED`；修正共用 onboard 入口硬编码覆盖，改为可显式覆盖且通用默认仍 true。保留 VitTrack 连续性、ReID 观察输出及原主人超时，不改变速度、距离、暂停或运动授权。
- 入口测试覆盖默认关闭、外部 true 被 demo 覆盖及 onboard 尊重 false；shell 语法与 diff 检查通过。尝试同步车端独立 demo 目录时 SSH 连续被远端关闭，车端更新未确认，待连接恢复后重试；不切换当前旧服务或开启运动，仅推送 demo 分支。

## 2026-10-18：Demo 分支同步最新 main

- 用户明确授权推送 `demo/showcase-20261016`。以远端 demo（`cec24a7`）为基础合入 `origin/main`（`3c99368`）；demo 此前已通过 PR #30/#32 移入拍照推理、模型入库与 5060 推理服务，本次补齐 main 的远程 ROS 接入说明、ASR 运行开关（asr_manager）、Matcha 中文 TTS、10-14/10-15 部署与联调记录等提交。不改 main，不部署板端。
- 冲突三处：README 文档索引保留 demo 入口行；WORKLOG 两侧条目全部保留；`offline_voice.launch.py` 采用 main 的 `asr_manager`，并保留 demo 的 `with_motion_adapter` 开关（默认 true，demo 运动入口置 false）。合并后 offline_voice 的 ASR/TTS 源码与 main 一致。
- 验证：Python 3.10 + CI 固定依赖（含 Pillow 10.4.0）下 `scripts/ci_unit_tests.sh` 全部通过；`start_project.sh` 与 launch 文件语法检查通过。需 ROS 的 `tests/test_demo_launch.py` 本机无 Humble 未运行；未做 colcon 编译、ROS 运行时或实机验证。demo 板端部署如需新语音入口须重新同步构建。

## 2026-10-16：独立车端部署与语音补录准备

- 按用户新地址 `192.168.31.145` 连接（主机公钥匹配已有可信记录），部署到 `/home/wheeltec/ROSCAR-demo-20261016`；未切换 current、未修改开机服务或 main。车端空间由约 85 GiB 开始检查，复用已有模型、Pose Python 和 Gemini 驱动；主程序 23 包、底盘独立 3 包编译成功。
- 新增只录制的 ROS bag 工具，保留 RGB-D、内参、人体/跌倒/主人/运动状态；10–180 秒有界录制、磁盘余量保护、分包、关键话题实录计数检查。可通过唯一 `/voice/say` 播报开始、每 30 秒及结束，最终提示有界等待前一提示。不发布运动、不授权、不打开第二相机。准备入口拒绝与原服务并开，强制运动关闭与 1.3 m demo 配置。
- Jetson 隔离 localhost ROS 域回归验证跌倒暂停/主人冻结、静止延续，通过 demo_motion 17 项单测；本机 demo 入口 2 项、Python 编译及 shell 语法、diff 检查通过。最终 35 秒真实短录含 RGB 700 帧、深度 1055 帧、人体/跌倒各 248 条；三次语音服务返回 completed，全部短录最终速度指令为零。短录使用仍在运行的旧版运动关闭服务，不作为新版实车验收；静态 TF 和延续流未实录，明确写入文档。保留日志和录像证据，清理本次可重建构建目录，保留安装结果及共享依赖。
- 最小审查覆盖无运动输出、旧服务互斥、私有环境不入库、时间/容量边界、录制子进程收尾和播报等待；增加补录顺序及操作说明并更新索引。真人跌倒、跟随移动、机位标定和 1.3 m 盲区效果仍待现场执行。

## 2026-10-16：跟随距离恢复 1.3 m 与下沿出画离线候选

- 用户要求保持 1.3 m，并选择先离线比较再决定判断规则。修改 demo 默认距离及入口测试、当前任务清单和验收说明；没有修改板端服务。
- 新增纯离线下沿候选工具：连续实测高度下降与框向下运动同时成立，再比较提前疑似/丢人后保持（24/48 px × 0.3/0.4/0.5 m，共 12 组），有界保持、只疑似、断流/epoch 失效，不生成虚假检测或确认。
- 20 跌倒/19 反例：疑似/确认检出均仍为 19/20；提前疑似使疑似误报从 1 增至 2–8，部分有未标注告警；丢人候选无新增检出，24 px 甚至未触发。两类均不接入运行链，保留上一轮跌倒判断，明确 1.3 m 出画问题仍未解决，需要专项录像而非声称已验收。代码和报告保留供后续复评。
- 最小审查核对输入指纹、逐事件误报、仅疑似边界、默认距离覆盖及文档链接；12 项离线工具单测、2 项 demo 入口测试通过，完整本机 CI 通过（2134 项 pytest、2 项跳过，22 项录像工具、12 项离线评估、1 项入口路径 unittest）；最终脚本重新运行的 12 组结论一致，文档链接和 diff 空白检查通过。沿用用户授权，仅提交推送 demo 分支。本轮不改 main，不部署，不宣称 ROS 编译或实车通过。

- 推送前远端 demo 已更新至 `980e025`，已变基保留其推理服务与文档更新；本次没有修改这些模块，也没有下载 LFS 模型。补齐缺失的 git-lfs 工具并清理安装下载缓存。整合后 CI 首轮推理服务非法图片测试发生一次 HTTP 超时；未改动该代码，单独 14 项复测及完整 CI 复测均通过（2172 项 pytest、2 项跳过，22/12/1 项 unittest）。失败和复测日志保留在 `artifacts/demo-blindspot/`，不将偶发超时归因为已证实原因。

## 2026-10-16：A2a/A4 离线优化与确认容差

- 逐帧检查坐撑跌倒与主动躺下/坐地；直接放宽触发低位、缩短下降窗口、降低骨架倾斜门限或中间高度停留清基线均出现退化，未采用。
- 增加默认关闭的 `height_confirm_max_m`，仅为已有低位快速下坠候选提供确认容差，不允许静态坐姿启动，不扩大延续测量或绕过站立、缺测及几何门控。demo 设置为 0.75 m，并将 `height_drop_min_m` 从 0.4 提至 0.6；通用配置不变。
- 新增全 8 段四组消融与逐事件防退化检查，重建真实深度关节而非沿用过滤缓存；更新 replay 对显式高度配置的读取，旧 T2.6 脚本固定历史基线。结果疑似 19/20 不变、确认 18→19/20、反例疑似误报 2→1/19、确认误报 1/19 不变，无未标注告警；原命中全部保留，个别告警最多晚 0.24 s。A2a 104.72 s 漏检与 A4 34.20 s 误报仍未解决。
- 更新任务清单、评估文档和入口索引，记录同一开发样本调参、估计几何、无里程计与未实车验证的限制。最小审查覆盖触发/确认分离、默认兼容、参数有效范围、站立证据及延续测量不被放宽；完整本机 CI 通过（2134 项 pytest、2 项跳过，22 项录像工具、9 项离线评估及 1 项入口路径 unittest）。容器首轮骨架测试读到非预期结果，检查发现原测试只固定等待而未逐帧匹配，改为等待对应输入时间戳并使用现有单调 ROS 测试时钟；后续整套测试的一次相对运动服务调用异常中止，未修改运动代码/授权规则，保留失败日志并复跑。最终整套容器复跑通过：9 包 colcon 编译、17 项 demo 单测、367 项感知/跟随/guard 单测、入口检查，以及相对运动、跌倒暂停/主人冻结、静止延续、新确认参数/几何限制、骨架和 2/5 秒主人生命周期合成 ROS 测试。证据保留于 `artifacts/demo-fall-refinement/`；容器自动删除、无新环境/模型下载，文档链接及 diff 空白检查通过。仅推送 demo，不部署、不修改 main。

## 2026-10-16：T2.6 关键点阈值与下沿候选离线评估

- 仅在 `demo/showcase-20261016` 增加可复现六组对比工具；关键点门槛 0.50/0.35 × 下沿 0/8/15 px。重读原始深度、按当前融合参数重建关节，重新计算姿态与高度否决，再合并告警；保留旧回放默认口径。显式阈值/配置的三维回放要求匹配重建缓存指纹，否则重算，避免误用旧阈值关节。
- 8 段人工标注录像（20 跌倒、19 反例）：六组均疑似 19/20、确认 18/20；关闭或 8 px 下沿的误报均 2/1，15 px 为 3/2，并把 A2a 一次确认延迟从 1.20 s 增至 7.64 s。因此不采用降阈值或下沿候选，demo 运行配置保持 0.5。新增评估文档、更新任务清单及索引；T2.6 离线比较完成，现场项仍未验收。
- 最小审查覆盖置信度在深度融合和姿态两处的传递、缓存失效、合并告警保留延续人员、下沿禁用兼容性及人工标注逐事件差异。验证证据：`artifacts/demo-t26/`；重建和复制缓存自动清理，不提交录像/模型。最终脚本完整复跑的六组汇总与首轮逐项一致；完整 CI 通过（2128 项 pytest、2 项跳过，22 项录像工具、7 项新离线评估及 1 项入口路径 unittest），文档链接和 diff 空白检查通过。按用户授权提交并仅推送同名 demo 分支。
- 此次没有修改运行时感知/运动逻辑，没有部署板端，不涉及 main；静止机位、主机时间配对和估计几何仅作离线诊断，不能作为真人/实车验收。

## 2026-10-16：Demo 分支提交与推送

- 用户明确授权将本轮代码、测试和文档提交至 `demo/showcase-20261016` 并推送同名远端分支；不合并或推送 main，不部署板端。
- 推送前核对当前分支及远端：本地 HEAD 与远端分支一致，无需合并；复核最终验证日志、改动清单与 diff 空白。提交范围仅源码、配置、脚本、测试和文档，忽略的录像、模型、构建产物及本机验证日志不入库。

## 2026-10-16：Demo 跌倒暂停、静止延续与主人冻结

- T2.2：跟随器新增默认关闭的 `pause_on_fall`；新鲜疑似/确认告警发零，失效/过期/倒退/断流不解除；连续 3 秒新鲜 NONE 且目标有效才解除暂停。新增 `/demo/resume_follow`，新鲜 NONE 时接受提前恢复请求，但不授权、复位或切模式。demo 固定目标宽限 0，launch 拒绝暂停与正宽限组合，避免 guard 衰减旧速度；guard 源码和通用入口默认不改。
- T2.3：新增默认关闭的 `height_continue_requires_stationary`，以新鲜、递增 `/odom` 验证连续静止 0.5 秒（线速度范数 <0.02、角速度范数 <0.05）。运动/转动/失效/断流作废延续框，停车后必须重新检出；与真实检测交接历史框分开保存。新增固定机位 demo 配置，延续 6 秒；原通用/固定配置不改，延续仍仅发布单独话题。
- T2.4：`OwnerLifecycle.hold()` 冻结丢失及生命周期连续性计时；`owner_hold_on_fall` 默认关闭、demo 开启，告警解除后按剩余时间继续。主动释放清除冻结，不转移旧冻结、不新增运动权限；丢失目标输出仍无效。
- 验证：ARM64 Humble 9 包构建；相关包 361 项单测及原相对运动 17 项、2+6 项入口回归。真实 follower/guard/Tracker 的合成 ROS 验证暂停、告警失效、目标自动恢复不能绕过暂停、显式恢复、ESTOP、实际超过 5 秒主人冻结/余时到期/主动释放；Pose 合成深度验证静止门控、延续确认、运动/转动/旧时间戳/断流撤销及旧框不复活。原 Pose、延续、2/5 秒主人/ReID 回归保留；旧主人测试系统时钟下多处时序断言偶发失败，改用项目已有 MonotonicRosClock 后通过，产品时效保护未放宽。最终整套结果见 `artifacts/demo-fall-validation/final-suite.log`。
- 离线：新增 `evaluate_demo_falls.py` 调用既有回放/评估工具，复用同段缓存并记录哈希，20 次跌倒的疑似/确认 18/17 → 19/18，19 个反例误报仍 2/1，标注外告警 0。录像无 odom，只是固定机位延续诊断，不是门控或实车验证；未做 T2.6 阈值/下沿实验。结果保留 `artifacts/demo-fall-validation/offline/`，复制的可重建高度/地面缓存已删除。
- 最小审查覆盖默认兼容、唯一速度出口、零宽限与锁存、身份释放、静止框坐标时序、参数透传和文档链接；新增验收文档及 README 索引，任务清单同步。未部署/推送，无真人实车验收；清理本轮容器及构建输出，保留既有镜像和证据。

## 2026-10-16：Demo 相对运动接口续接（本机软件验证）

- 在现有 `ROSCAR-demo` worktree / `demo/showcase-20261016` 继续；未改动原 ROSCAR 工作区的未提交文件。完成 T1.1–T1.3：新增 `run_demo.sh`、可重复的 Humble 容器回归、语音 `with_motion_adapter` 开关及总入口装配。运动默认关闭，demo 不自动授权/续跟；跟随距离默认 1.8 m、上限 0.35 m/s，相对运动自身上限仍 0.2 m/s。
- 相对运动节点加入请求发布者冲突拒绝、里程计时间戳/倒退/非有限位姿与四元数校验、时间参数校验、action 接收时原子占位、授权阶段取消检查、外部已有授权的 epoch 绑定与结束撤销。停车确认失败返回 ABORTED；服务取消 action 使用业务 CANCELED + ROS ABORTED，原生 action cancel 使用 ROS CANCELED。
- 验证：既有 ARM64 Humble 镜像中 8 包编译、17 项纯 Python 单测、实际 launch 条件求值通过；新增 2 项 demo 包装器及原 6 项 C 入口回归通过。合成 ROS 使用真实 motion_guard / demo 节点和按最终 /cmd_vel 积分的假里程计，验证前进 0.5 m、后退 0.3 m、左转 90°、右转 45°、两个服务、两种取消、并发拒绝、里程计断流/旧时间戳、STOP/ESTOP、停车确认失败及发布者冲突。使用隔离域 214、单调仿真时钟；早期系统时钟测试触发 request_timestamp，保留日志。最终证据 `artifacts/demo-validation/acceptance.log`，非板端或实车验收。
- 最小审查覆盖唯一速度出口、锁存不清除、动作结束回 IDLE、demo 与通用默认隔离、shell 语法和 diff 空白；AGENTS 仅补新增入口，demo 文档同步。未部署、未推送；T2 跌倒暂停/静止延续/主人冻结与录像复评、现场标定尚待完成。临时容器及其构建输出在收尾删除，保留已有公共镜像及验证日志。

## 2026-10-16：Demo 展示分支基础框架

- 按用户要求从 `codex/onboard-integration-20261013@eac6d9a` 新建展示分支 `demo/showcase-20261016`（独立 worktree，主工作区未提交的文档重组未带入），之后删除、不合并 main。
- 新增 `demo_interfaces`（MoveRelative action、MoveDistance/TurnAngle srv）与 `demo_motion`：前进/后退 N 米、左/右转 N 度，按 `/odom` 闭环，每次请求经 EXTERNAL + epoch 授权，结束 `/control/stop`；guard 仍是唯一 `/cmd_vel` 出口。阿克曼转向为弧线，最小半径 0.4 m 为占位值。接口文档 `docs/demo/相对运动ROS接口.md`，接口手册加第 13 节。
- 跌倒后丢人原因分析写入 `docs/archive/Codex任务清单.md`：27 cm/上仰 15.1°、垂直视场约 56° 时 1.2 m 内地面不在画面中，1.3 m 跟随时站立者头部出画、倒地者贴画面下沿；且跌倒时底盘仍在跟随并可自动续跟。剩余任务（1.8 m 跟随、跌倒暂停跟随、静止门控延续测量、主人身份冻结、可选后退找人）交给 Codex。
- 验证：`demo_motion` 纯 Python 单测 17 项通过，节点/launch 仅做 py_compile 语法检查。未做 colcon 编译、ROS 运行时或实车验证。

## 2026-10-13：板端联调主链 PR 提交（PR #23）

- 已按用户要求发布 codex/onboard-integration-20261013 到远端并创建 [PR #23](https://github.com/Shimmersss/ROS-CAR/pull/23)，范围包括连续输入修复/负载优化、2/5 秒主人恢复、固定机位跌倒播报、正式开机主链、显式 0.5 m/s 和语音急停开关。提交前 fetch 确认 main 无新增待合入提交，diff 空白审查通过；使用既有原生/合成回归及最终2094项纯单测证据，未重启硬件补跑无关测试。工作区新 Agent 控制接口速查草稿及其 README 修改不属于本轮提交，保留原状。PR 不把离线/合成数据、瞬时身份绑定或参数读回描述为现场返回/跌倒/满速制动验收。

## 2026-10-13：关闭当前主链语音自动急停

- 用户明确要求关闭造成底盘锁存的急停开关。当前主链采用 VOICE_ESTOP_ENABLED=false：offline_voice 不启动 emergency_kws，FOLLOW_EMERGENCY_KWS_REQUIRED 同步 false；ASR/VoiceCommand 的 ESTOP 映射普通 STOP，避免另一语音路径继续持久锁存。普通停车、手动 /control/estop、目标/测距/请求失效与串口看门狗保护保留；通用语音默认 true 不变。
- 增加真实 ROS 服务回归，检查关闭后急停文本到 STOP、默认仍到 ESTOP、普通 STOP 保留；新增开机/接口约定记录。板端两包原生增量构建通过；真实 ROS 服务回归通过，首次测试收尾在服务回调未完成便销毁节点产生 InvalidHandle，改为等待实际结果消息后通过，不改产品行为。纯 Python 2094 passed / 2 skipped、8 subtests及录像工具22项/入口1项通过。现有锁存已显式复位一次，set_mode FOLLOW 成功；不添加自动复位。最小审查覆盖默认开启/当前关闭、ASR与KWS两路径、STOP结果动作一致、参数透传和原保护；语法与diff空白通过。
- 30 秒实物观测末帧 ARMED_FOLLOW、目标 1.362 m 有效；图中没有 emergency_kws，相关两项参数均 false，速度/录音/主人发布者各1。线速度请求峰值 .219、角速度请求峰值 .5；这里只确认开关/授权状态，不作为满速或制动验收。

## 2026-10-13：正式主链与最高 0.5 m/s 跟随

- 用户反馈 2/5 秒方案好转并要求正式主链、更高速度/响应，明确选择最高 0.5 m/s。将 current 切换为本轮验证部署的稳定入口，原目录保留备份；保持 1.3 m、无避障、角速度 0.5，距离/转向增益从 0.6/1.2 提高至 1.0/1.6。不改感知新鲜度、0.6 秒运动宽限和急停锁存。
- follow.launch.py 新增可选最高线速度/两项增益，线速度同传 guard；串口入口显式参数同限。厂商迁入补丁允许显式最高 0.5、默认仍 0.2，SOURCE_MANIFEST 追加补丁记录，不改原始厂商包。该部署新增独立底盘 overlay，避免修改 ROSCAR-c 共用依赖。主链暂停后原生底盘三包及 motion_guard 增量构建通过；新 PTY 回归验证 .5 帧、超速限幅、看门狗停车及 >.5 拒绝，原 red/串口完整回归和新高增益 follow.launch 回归通过。补验默认串口仍 .2，通过；单独补跑首次因未 source 主 overlay 而缺 person_interfaces，修正测试环境后通过，未改产品行为。最小审查核对三层限幅、默认兼容、厂商补丁来源、实际依赖链接、锁存与目标期限不变，语法和 diff 空白通过。纯 Python 2094 passed / 2 skipped、8 subtests、录像工具22项及入口1项通过。
- 正式 current 已指向本次部署，旧目录改名保留为 ROSCAR-current-before-20261013-main-follow；服务改用 current 启动，enable/linger 保持。私有 env 显式 .5 / 1.0 / 1.6，首次启动因旧 ROSCAR-c/.venv-yolo、tools 间接指向旧 current 而失败，保留失败日志；新部署补实际 Python 环境链接并将 tools 指向保留的旧目录，避免循环，修复后服务 active；45 秒实物观测末帧 ARMED_FOLLOW、目标 1.265 m 有效，三层参数均 .5、增益1.0/1.6。线速度指令峰值 .34854、角速度指令峰值 .21699；里程计速度分量汇总峰值2.174，原探针混合线/角分量，不能作为实际限速验收。后续8秒分量复核指令与里程计均静止为零，仍未完成满速/制动验收。唯一速度/共享录音/主人发布者各1。该部署独立底盘 install 保留，确认无链接指向后删除可重建 chassis_src/chassis_build；没有删除旧数据或共用 overlay。

## 2026-10-13：主人连续性 2 秒 / 身份 5 秒两阶段重置

- 用户明确选择覆盖此前关闭 ReID：丢失 2 秒清轨迹/VitTrack，保留 ReID 找原主人至首次丢失 5 秒，届时清身份并开放新主人认领。新增可选 owner_continuity_reset_s（通用默认 0），只在固定机位配置设 2 秒/5 秒；原默认十秒不变。线程内跟踪器通过选择代次重置，旧身份待配对帧清除，避免并发重置正在推理的后端。
- 增加独立 reid_owner_trial.yaml：释放主人时删除该主人外观库、清当前关联并作废旧推理代次，避免旧任务重建已释放身份；不改变运动 0.6 秒宽限与其他故障锁存。补 2/5 秒边界/返回取消/再次丢失和外观库清除纯回归，以及真实 ROS 计时的保留主人、ReID 返回、五秒到期和三帧新认领测试。SSH 已恢复，暂停硬件栈后部署并原生增量构建两包通过，新增真实 2/5 秒 ROS 回归、原 SOT 联动和原完整十秒主人/播报回归均通过；纯 Python 2093 passed / 2 skipped、8 subtests，录像工具 22 项及入口 1 项通过。最小审查核对期限单次触发/不延期、恢复取消、精确五秒过期优先、线程代次撤销、主人外观清除和默认兼容；语法及 diff 空白通过。
- 板端服务已恢复，运行参数确认连续性 2.0 秒/主人 5.0 秒/释放删除外观 true。40 秒实物观测绑定主人并一度 ARMED_FOLLOW，末帧人体可见但深度测量拒绝、目标无效，guard 以 target_invalid 停车（目标恢复仍按既有窄范围自动续跟）；未复位/放宽测距保护。唯一速度/音频/主人发布者各 1。无离开返回现场验收，不宣称参数缩短提高识别准确率。

## 2026-10-13：按用户要求关闭板端 ReID 校验

- 固定机位开机入口强制关闭 ReID 节点、身份锁定和外观找回，避免私有 env 旧值重新启用；保留 VitTrack 连续性、十秒主人保留/过期单人三帧认领、0.6 秒运动宽限与急停保护。未新增提前抢占/按最近人换主逻辑；没有外观校验时不能保证返回者身份。同步固定入口约定与部署文档。
- 最小审查确认只关闭外观节点/两种关联选项，不改跟踪仲裁、十秒保留或运动保护；bash 语法、diff 空白通过。板端切换与两项 ROS 回归 SSH 会话 exit 255，网口/Wi-Fi 均由远端关闭连接；未拿到复制、停服、回归或重新启动确认，不能声称板端切换成功。需恢复 SSH 后核对并继续。

## 2026-10-13：网口实机联调、固定机位跌倒与开机入口

- 最终显式 reset_estop 与 set_mode FOLLOW 均成功；20 秒真实观测为 ARMED_FOLLOW，目标末帧 1.3045 m，cmd_linear 峰值 0.00405 m/s / cmd_angular 0，odom 分量峰值 0.214 / 末帧 0，KWS 全健康，唯一速度/共享录音/主人发布者各 1；没有 tongue_mode/执行模式/捕获节点。未重启整机，不替代真人主人返回或跌倒验收。最小审查覆盖启动默认关闭、显式确认/不清锁存、唯一输出、GPU 清单/缓冲/回归、跌倒新鲜与去重及文档链接；语法与 diff 空白通过。已清理任务 wheel、源码传输归档及板端临时基线副本/缓存，保留日志、模型与运行依赖 build/install。
- 新增固定机位开机入口与用户 systemd 服务，已 enable 并启用 wheeltec linger；雷达/舌苔/捕获/辅助定位不进主链。用户明确授权开机 FOLLOW、沿用 10/12 临时 1.3 m / 0.2 m/s / 无避障并复位；仅板端私有 env 打开三项临时确认，仓库默认仍关闭，ESTOP 不由启动器清除。没有进行整机冷启动验收。
- 跌倒上升沿经唯一 TTS 播报“疑似跌倒，请查看”“检测到跌倒，请查看”，新鲜/恢复/编号交接回归通过；实际 SayText 测试文字播放完成。27 cm / 15.1° / 0.5° 显式配置开启高度线索，关闭运动时旧像素框延续；旧标注录像复评 20 次中疑似 18 / 确认 17，19 反例疑似误报 2 / 确认误报 1，无真人现场跌倒验收。
- OSNet x1 TensorRT 原生构建、来源清单校验及真实 GPU 合成裁剪对照通过（特征最大误差约 4.7e-6，约 13–16 ms）；最终静止整链约 4.21 FPS。用户反馈小模型返回仍失败，强模型绑定后暂停复测，主人返回仍未验收。纯 Python 2085 passed / 2 skipped，8 subtests，录像工具 22 项及入口 1 项通过。最新三包增量原生构建通过；满负载整套合成 ROS 在 API 模块 CLI 等待超时，停止硬件后隔离补跑 API 模块通过；随后 API 示例在已返回成功后因固定 1.2 秒退出等待过早失败，改为最多 6 秒等待真实退出且保留成功断言，最终全套前 20 次调用及断点后 4 次调用全部通过（含更新后的接口示例、停车租约、17 场景舌苔和 8 项 SayText）；用户消息切入使长 SSH 输出会话在接口示例处中断，后四项重新独立完成，不能描述为一次不中断的全套运行。保留全部失败证据。

- 用户取消寻找轻量语音分支，改为优化负载；不替换 Qwen3-ASR/MeloTTS。新增显式进程内 CUDA 配准（默认 numpy、环境不支持拒绝），实机 CUDA 上 8 组合成场景包括 NaN/量程/遮挡逐像素深度和彩色结果完全一致，单独均值约 23.49 ms（NumPy 47.64 ms）。整链首次 CUDA 仅 3.13 FPS，分段诊断发现 VitTrack 模型约 20–30 ms，但联动深度测量约百毫秒；不能从单算子测速推断整链收益。
- 深度补洞只处理可填的缺失像素，用最多 9 个样本的排序求中位数，代替整块 ROI 的掩码 nanmedian；独立逐洞 oracle 验证 float32/float64 一致且不修改相机原数组。相关 37 单测通过；板上同一合成深度测距值一致，区域测量均值 47.51→15.32 ms。优化后同配置整链 15 秒约 4.33 FPS、处理均值 169.15 ms、目标龄期 p95 431.14 ms（优化前 3.13 FPS / 247.49 ms / 468.54 ms）；现场图像已绑定持续主人身份并有有效躯体深度，但仍见瞬时失效，3 秒返回实测反馈待用户回复。
- 合入远端后的 21 包 Jetson 原生构建通过；最终硬件暂停且文件状态隔离的 22 次合成 ROS 调用全通过，含最新帧/进程内 ReID/输入连续性新增回归、舌苔及 SayText 8 项。纯 Python 最终回归正在收尾；全套先前错误日志保留，未放宽保护来绕过。临时分段诊断只记录耗时，无音视频内容，板端源码已恢复交付版本；当前进程中诊断随下次重启退出。

- 用户进一步要求同步新远端并精简运行链：`origin/main@d37449a`（PR #22 独立云端拍照/ROS 门面）已合入 `codex/onboard-integration-20261013`，本地 main 同步到该远端版本；现有 ASR/TTS 源码未变，轻量语音分支名称已向用户询问，尚待回复。同步后 579 个文件校验通过，板端隔离目录复用原 overlay，新增包正在原生构建。新增 `PERCEPTION_AUXILIARY=false`/launch `with_auxiliary:=false`，本轮关闭 target_transform、ground/unified、舌苔/执行模式及捕获任务，保留 ReID 找回和必要保护。精简链 15 秒诊断约 4.8 FPS、处理均值 148.71 ms；现场找回仍未通过，不宣称完成。
- 修复连续 RGB-D 在推理忙时被跳过而未计入输入连续性、误作断流重置 epoch 的问题；真实流变化/倒退/间隔仍触发重置，工作期间观察到真正重置时丢弃旧推理结果、下一帧干净重置。新增阻塞模型回归：修复前在保留 epoch/目标断言失败，修复后通过；不放宽 0.5 秒新鲜度或运动宽限。原生小入口回归确认移除三个辅助节点且保留唯一校正图像/ReID，无运动发布者。
- 完整原生合成回归首次在默认 API 守护测试中读到实车持久 ESTOP，默认 IDLE 断言失败；这是同用户状态目录未隔离，增加本轮可删除的 XDG_STATE_HOME 临时目录（ROS domain 隔离并不隔离文件状态），保留生产锁存，最终全套正在复验。

- 从 main@ca34985 部署 525 个白名单跟踪文件到 `/home/wheeltec/ROSCAR-integration-20261013-ca34985`；校验源文件哈希，复用原 Gemini 驱动、底盘 overlay、Pose FP16 engine 与离线语音环境。Jetson 原生 19 包构建完成；修复 execution_mode_interfaces 缺失 ament_cmake 声明后清理该包构建目录并原生重建，包发现和 Python 接口导入通过。源清单和构建/运行日志保留在 `artifacts/onboard-20261013-ca34985/` 及板端 artifacts。
- 先单独运行实物 Gemini/Pose（domain 183，无底盘/跟随），确认真实相机输出和 TensorRT 推理；再在 domain 182 接整套入口，运动关闭、auto_arm=false、几何确认 false、不启雷达。唯一 cmd_vel/共享音频发布者均为 1，已观察指令全零；出现急停音频过期时按原规则锁存。用户确认播报声音正常，但反馈反复丢失，3 秒返回与 10 秒重认领现场测试均失败，尚未验收。
- 增加仅播报层的 0.5 秒丢失确认，短暂恢复不提交丢失/返回两句；不改目标有效性、运动保护或原始 10 秒计时。阶段纯单测和独立 domain 185 主人完整十秒合成 ROS 回归通过，用户曾确认静止使用时不再反复播报，随后返回测试失败仍继续排查。
- 对比隔离试运行的进程内配准、OpenCV 单线程、Fast DDS 16 MiB 共享内存及 CPU 核分配，效果不一致，未设为项目默认；分配核后的无 ReID 20 秒指标约 5.55 FPS、目标龄期 p95 349.54 ms，仍见播报期间瞬时失效，不能宣称稳定验收。KWS 捕获过期音频 0.23–0.59 秒，增加无敏感内容的年龄/序号诊断，保持原 0.2 秒保护。
- 为验证离开后的身份找回，显式复制已校验本地 VitTrack/OSNet 小模型，复用 Pose venv 安装 onnxruntime 1.23.2；合成图的真实模型运行测速 VitTrack 均值约 22 ms、OSNet 约 19 ms，只是运行能力验证。ReID 尚未稳定绑定现场主人，实机找回未通过。
- 改图像订阅为 latest unread（DDS depth=1）减少陈旧队列；进程内配准发布每次完成推理对应的原时间戳校正 RGB，供 ReID 精确配对且不受可视化限帧影响；更新入口允许二者共用，禁止相同原始/输出话题。新增原生 ROS 回归通过两种深度单位下的最新帧处理、校正像素一致性/时间戳/关闭可视化仍输出、同入口 ReID 订阅正确且唯一图像发布者。仍在排查完整链延迟，舌苔实物流程与语音唤醒未验收，实车运动未开启。

# 工作记录

## 2026-10-14：按用户选择改用 Matcha 中文女声

- 在独立本地分支 `codex/matcha-chinese-tts` 实施，不向仍开放的 ASR PR #25 混入 TTS 改动。源码默认从 Melo 改为 Matcha-baker 的 `model-steps-3.onnx` + Vocos 22 kHz 声码器，保留 CPU 两线程、语速 1.0、唯一队列、`/voice/say`、SpeakText、播放状态及取消语义。模型/声码器缺失明确失败，加载失败销毁节点并清理原队列线程。
- 同步语音/整机启动文件预检、官方模型准备脚本、README、当前入口/接口手册和长期约定。`--include-tts` 默认准备 Matcha + Vocos 并记录模型哈希；历史合成工具仍使用原 Melo，历史复现命令显式加 `--tts-model melo`。没有更改权重或添加音频后处理；模型与生成音频均留在忽略的缓存/artifacts。正式小车此时仍运行此前 Melo，本轮未上传或重启车端服务，也未推送 GitHub。
- 本机私有 Humble x86_64 环境三包（roscar_interfaces、offline_voice、roscar_api）原生构建通过，**1619 项相关单测通过**，包含六种缺失模型文件和原生加载异常后的队列线程清理。真实 Matcha + ROS SayText/SpeakText/唯一队列、模拟 ALSA sink 的专项验证通过：ASR 关闭时播报 completed、空文本拒绝、action 取消确认并关闭 sink、取消后的新播报 completed。实际项目节点生成 22.05 kHz 单声道音频约 5.57 秒，数字样本为 `artifacts/matcha-migration-20261014/matcha-project.wav`。
- 首次专项运行使用旧 underlay 的 roscar_interfaces，缺少 SayText；已补构建当前接口后通过，保留失败日志。官方词典加载提示四个含 `shei2` 的短语 token 未知；单字“谁”有合法 `shui2`，本次常用提示及取消回归完成，不把这些检查记为完整多音字/真人识别/实车听感验收。Matcha-baker 的数据用途限制已链接官方说明。
- 最小审查核对默认模型路径/声码器、启动依赖、模型准备与历史复现、取消/完成状态及线程回收；Python/Bash 语法、下载计划、文档链接及 Git 空白检查通过。证据为 `artifacts/matcha-migration-20261014/validation.log`、`runtime-result.json`，验证专用挂载已清理。没有新增文档入口，README 索引无需新增条目。

## 2026-10-14：ASR 开关板端部署与验证通过

- 用户重新开机后恢复 `wheeltec@192.168.31.145` 连接。沿用 Windows 已知主机密钥和 SSH 密钥登录；WSL 缺少该主机的信任记录，没有绕过校验。分支仍为 `codex/asr-runtime-switch`，按用户要求实机通过后再通过 WSL 推送 PR。
- 在独立目录 `/home/wheeltec/ROSCAR-asr-switch-20261014-e12e389` 原生构建 offline_voice、voice_command_router、roscar_api 三包通过。板端首次单测缺少模式配置 fixture，导致 1 失败/3 错误；补齐现有 modes.yaml 后 **1614 项单测和 6 项隔离 ROS 开关回归全部通过**，未为此更改产品源码。原始失败与成功日志均保留。
- 确认 `/control/stop` 返回成功后暂停原主链，domain 195 上使用原有真实 Qwen3/Silero 和 MeloTTS/ALSA。两轮模型 RSS 1,283,348 / 1,252,860 KiB，加载 7.37 / 6.77 秒，关闭 0.684 / 0.683 秒；关闭成功后 PID 消失、worker RSS 为零。ASR 关闭时正在播放的 `/voice/say` 正常完成，随后新的播报也完成；第二轮重载后的合成数字音频识别到“停止。”。这是板端真实模型与播放软件完成确认，未取得本轮人工听感或真人识别准确率验收。
- 部署前逐项校验车上原文件与 origin/main 基线及待部署文件哈希一致，只替换 10 个语音/启动相关文件；备份为 `/home/wheeltec/ROSCAR-backups/asr-switch-20261014-e12e389/source-before.tar` 及 manifest。没有改变 current 指向、私有服务配置、跟随/急停参数、相机或模型权重；正式目录三包原生增量构建通过。
- 正式 `roscar-robot.service` 重启后立即确认 STOP，domain 182 上复核关闭释放、关闭期间真实麦克风继续流式采集与 `/voice/say` 完成、重载后监听/取消和播报通过。新模型 PID 与旧 PID 不同，CPU 亲和性为 0、1；`/cmd_vel`、`/voice/audio`、`/voice/asr_text`、`/voice/tts_state` 发布者均为 1，观测速度峰值为 0。显式取消监听产生原识别器的 `Listening cancelled` 日志，服务返回成功，模型仍可用，未修改原取消实现。
- 测试收尾正式服务 active，ASR ENABLED，车辆 IDLE/DISARMED，无残留隔离模型/TTS 进程。此前拍照门面服务重启后本就 inactive，本轮保持该状态；云端地址仍暂缓配置。同步接口表、入口说明和 README。证据为 `artifacts/asr-switch-20261014/board-{build,retest,real,deploy,main-smoke}.log`、`board-real-result.json`、`board-main-result.json`，同样保存在车端隔离目录。最小审查覆盖基线/备份、唯一音频与速度出口、CPU 继承、内存释放确认及验证边界；本次不进行运动、真人识别准确率或云端拍照验收。

## 2026-10-14：ASR 开关板端测试与 PR 准备（等待网络）

- 用户要求本地测试后到小车验证，通过后经 WSL 推送 PR。已从最新 origin/main 创建 `codex/asr-runtime-switch`，仅包含 ASR 功能改动，不夹带此前拍照门面部署记录；尚未推送或创建 PR。
- 核对专用 Humble 验证副本与当前识别/路由源码，补同步进程测试的 Linux 平台跳过条件后重跑：1614 项相关单测及 6 项 ROS 开关回归全部通过。日志为 `artifacts/asr-switch-20261014/retest-before-car.log`；验证挂载已清理。
- Windows 和 WSL 均无法连接文档中的 `192.168.31.145:22`（超时/No route to host），历史 Wi-Fi/网线地址也不可达，电脑物理有线网卡显示未连接。已询问当前网络或新 IP；没有连接小车、上传、停止服务或进行板端测试，实机结果仍待验证，因此尚不满足用户设定的 PR 推送条件。

## 2026-10-14：ROS 控制 ASR 启停并释放模型内存

- 按用户要求修改项目，新增 `/voice/set_asr_enabled`（std_srvs/SetBool）及 `/voice/asr_enabled`、`/voice/asr_status`。本轮仅本地实现与验证，未上传或重启小车，未修改此前已运行的拍照/播报服务或车辆配置。
- 轻量 `asr_manager` 保留开关及原监听/取消服务，独立 worker 加载 ASR/VAD；关闭先禁止转发、使旧代次失效，再确认工作进程退出，回收原生模型会话/缓冲。原生计算不响应时有界终止，只在确认退出后返回成功；重新开启等待真实加载握手，失败/超时清理，不自动重启崩溃模型。Linux parent-death signal 防止控制进程异常退出后遗留模型。
- 结果/状态及内部监听服务使用每次启动唯一且合法的 ROS 名称，外部 `/voice/start_listening` 和 `/voice/cancel_listening` 由 manager 稳定转发；避免重载时命中旧 DDS 服务实例。默认仍开启，`VOICE_ASR_ENABLED`/launch `asr_enabled` 可指定初值；参数只读、运行中用服务。保留 Qwen3 CPU 两线程、讯飞显式回退与原识别实现；CPU 布局识别 manager/worker，重载继承亲和性。
- router 关闭普通会话、撤销尚在等待的语音授权、拒绝关闭期间唤醒与迟到结果；恢复需重新唤醒，manager 心跳丢失也关闭普通会话。保留 TTS、共享录音、独立 KWS 的原配置，不取消任务播报、不增加速度出口或恢复运动。同步 README、接口手册、入口说明、长期约定及流程回归入口。
- 本机专用 Humble x86_64 根文件系统内，独立工作区原生构建四个语音/模式依赖包通过；与改动相关的 **1614 项单测通过**，新增 **6 项真实 ROS 开关回归通过**（工作进程为有真实内存的替身、播报为模拟），覆盖重复开关、关闭释放、重载/旧代次、加载中关闭、失败/超时、进程崩溃及播报持续。进程单测包含真实强制退出和父进程异常后的内存释放，属于 1614 项之内。
- 使用既有真实 Qwen3-ASR/Silero 权重在同一隔离环境完成两轮加载/关闭：worker RSS 分别 1,274,740 / 1,287,252 KiB，加载约 4.61 / 3.64 秒，关闭约 0.52 / 0.48 秒，关闭后 PID 消失、worker RSS 为零；第二轮合成数字音频回放识别到“停止。”。这是本机 x86_64/CPU 的进程占用，不代表系统空闲内存必定增加同样数量，也不是 Jetson 或真人识别验收。
- 验证环境边界：本机 Fast DDS 跨进程监听请求超时；真实模型/数字回放改用已安装的 Cyclone DDS 通过，仅作用于测试环境，未改变产品/小车默认 RMW。原有五项流程脚本在旧验证 underlay 缺 roscar_api 时未能运行，本轮没有将整套流程记为通过；针对性语音包与新增开关检查均通过。
- 中间修复与证据保留：唯一内部 topic 最初可能以 UUID 数字开头，现统一加字母前缀；修复状态检测与启停竞争。新增测试曾因方法分段错误在关闭后取得 PID 0，导致本轮验证进程被误结束，现归回正确场景并在发送信号前断言 PID>1；不涉及小车或生产控制。正常 SIGTERM 的 Humble wait-set 关闭异常也已妥善处理。最后源码测试没有诊断注入。
- 最小审查核对模型只在 worker、进程确认后返回、父进程死亡/加载取消/失败资源清理、代次和会话门禁、播报独立、只读启动参数、旧服务兼容、CPU 继承及文档边界。Python/XML/Bash 语法与 Git 空白检查通过；源模型只读绑定，结束清理本轮挂载。证据在 `artifacts/asr-switch-20261014/`，不 push GitHub。

## 2026-10-13：完善 ROS 接口调用手册

- 按当前消息定义、启动参数与服务实现补齐 `docs/ROS接口使用文档.md`：FallAlarm 全字段/阶段/有效性与断流处理、PersonState 枚举及关节单位、CLI/Python 跌倒订阅、相机/身份/性能话题，以及 TaskHold 申请/续期/释放和急停输入。纠正进程内配准与 ReID 不能同开的过时说明，明确 CUDA/辅助模块选项属于感知入口，公共 API 尚未透传；同步 README 文档索引。
- 最小审查核对消息字段、枚举、租约范围/token/释放语义、默认入口唯一性和实际 QoS；验证 Markdown 相对链接、Python 示例语法及文档空白。本次仅更新文档，不启动或重启硬件，不改主线程代码、Git 分支或部署状态；接口调用示例不作为实车/跌倒识别验收。

## 2026-10-13：PR #21 审查修复与合并前补验

- 核对 PR #21 全部审查意见，唯一意见为 `claim_owner` 忽略主人预留，允许 TRACKING/LOST 时直接换人。扩展真实 ROS 回归后，在原实现上复现 `TRACKING owner replaced by a premature claim`，确认问题成立；证据 `artifacts/pr21-review-20261013-before.log`。
- 在现有 `serialized` 锁内先检查主人为 UNCLAIMED，才允许认领；指定其他 ID、同 ID 重复认领、空参数中央认领及兼容 `lock_target` 都遵守同一门禁。拒绝不改主人绑定、丢失时间、选择代次或播报次数；主动换人须先 release，丢失满十秒后仍开放认领。同步流重置/SOT 冲突后的提示及两份接口文档，未新增文档入口或长期规则。
- 扩展 `test_owner_announcements_runtime.py` 覆盖 TRACKING/LOST 各四种拒绝请求、无副作用、主动释放后通过新/旧接口换人、两个实际完整十秒窗口后的自动/显式重认领；B 流重置、SOT 冲突回归验证旧主人仍被预留，并在显式 release 后继续原用例。
- 首次全套在既有 guard 回归中断言失败，诊断重跑记录 `request_timestamp` 锁存；该合成测试改用项目已有 MonotonicRosClock/use_sim_time 驱动 probe 和 guard，并新增显式回拨 0.5 秒导致时间戳故障、恢复时钟后仍不自动授权的检查。生产时间验证未改，原请求/健康超时检查保留。另一次并发测试收尾等待超时，增加诊断的单独复验及最终全套通过，未据此反推该次失败的具体原因；中间日志和探针均保留。
- 最终验证：ARM64 Humble 主动 **19 包 colcon 构建**及 tracker 增量构建通过；纯 Python CI **1960 passed / 2 skipped**，录像工具 22 项与 B 入口 1 项通过；`scripts/test_flow_regressions.sh` **18 次合成 ROS 脚本调用全部通过**，包含上述新用例、舌苔 17 场景和 SayText 8 项，入口前置方法回归 8 项、舌苔逻辑 34 项也通过。结构检查（19 包/354 Python 文件）、Python 语法、`git diff --check` 通过；最小审查覆盖原子门禁、拒绝无副作用、显式释放/超时、旧接口兼容及文档一致性。
- 验证证据位于 `artifacts/pr21-review-20261013-*.log`，最终全套为 `full-ros`、纯单测为 `unit`；本轮只做合成 ROS 与软件验证，未连接或部署 Jetson、未启动实物硬件。创建前检查本机约 12 GiB 可用，复用已有 Humble 镜像并仅在临时容器补 Pillow；结束已删除本轮容器与约 50 MB 可重建构建输出，无新增镜像/卷，保留源码和全部验证证据。

## 2026-10-13：修复五项流程问题、主人十秒重认领与阶段语音、公共 ROS API

- 基于已同步的 `main@64a48f7`，在本地 `codex/fix-flow-owner-api` 实施；保留此前同步/审查记录。用户确认播报范围为认领、开始跟随、丢失、找回、十秒后重认领及舌苔各阶段，状态心跳不重复播报。未连接、同步或部署到 Jetson，未触发真实运动。
- 五项修复及对应回归：① guard 已处于目标 FAULT 时，急停健康 false/心跳超时及随后出现的非目标故障升级锁存，输入恢复仍不自动授权（`test_motion_guard_grace_runtime.py`）；② 讯飞识别必须收到最终包，超时临时文本、达到录音上限的截断文本和已取消结果不发布（`test_voice_flow_regressions.py`）；③ build/B/C 及主动辅助脚本统一根 `install/`，保留 PERCEPTION_INSTALL 覆盖，执行真实 B 脚本验证不会加载旧 overlay（`test_entry_paths.py`）；④ ground/unified 无条件遵守主目标 LOST/来源/非模拟/新鲜度门禁，光学深度无效不妨碍独立有效地面定位（`test_selection_gate_runtime.py`）；⑤ 舌苔等待 SpeakText 接受超时后，即使会话/拍摄代次未变也取消晚到的自身 goal（`test_voice_flow_regressions.py`）。
- 主人生命周期：新增 `OwnerState`、`ClaimOwner` 与默认 10 秒的单调时钟等待；精确认领支持当前 epoch:track_id，兼容中央 lock/release。到期清除主人身份/找回证据，切换选择代次，禁止旧异步 SOT 结果影响重新认领的同 ID；此前启用的单人自动认领重新等待三帧，多人仍需显式选择。主动 release 仍抑制自动认领。真实 ROS 合成测试实际等待完整十秒，覆盖期限内返回、到期、新主人自动认领和主动释放，另测旧代次联动结果丢弃。该窗口未扩大 motion_guard 的 0.6 秒跟随宽限，也不授予运动权限。
- 阶段播报：新增独立观察器，经 `/voice/say` 复用唯一 TTS，发布 `/system/phase`；简短提示按阶段去重。语音启动慢时保留仍有心跳的当前阶段，合并未发送旧阶段，心跳断开超过四秒丢弃；请求响应也有有界等待。舌苔通过 `/voice/speak` 逐阶段完成确认，拍摄播报完成后才取新帧；最后提示用 READY_PROMPT，完成后才进入 READY，失败记录 detail 并保持可操作。没有接入跌倒告警或 LLM 运动。
- 公共 API：增加语音/播报/舌苔/云台可选启动及 C 的 ReID/SOT/配准/主人参数；默认仍只启一个 IDLE、运动关闭的 guard。拒绝重复 TTS 组合，导航保留独立互斥入口。新增 `roscar_api interfaces` 运行图枚举、`target claim --id`、`mode` 命令；旧 `scripts/mode_command.py` 调用同一实现。C/B 舌苔 camera_profile 正确分开。重写 `docs/ROS接口使用文档.md`，补全服务字段、epoch 授权、全部模块 topic/action、调用例子、时效与错误语义；同步文字播报/消息契约、README 索引、构建说明和 AGENTS 长期入口规则。
- 验证：复用已有 ARM64 Humble 镜像，实际 **19 包 colcon 构建通过**，API 增量构建通过；本机纯 Python CI **1960 passed / 2 skipped**，另有录像工具 22 项、B 入口 1 项及 C 入口 6 项通过；舌苔逻辑 34 项、可控语音/ASR/阶段投递 8 项通过。新增可重复入口 `scripts/test_flow_regressions.sh` 的 **18 次合成 ROS 脚本调用通过**，其中舌苔 17 个完整场景（12 次假云端上传、9 条结果）及 SayText 8 项均通过；最后新增/调整的 API CLI、SOT 代次、自动重认领、播报启动慢场景又分别通过针对性验证。结构检查、改动脚本 ShellCheck warning/error 级、`git diff --check` 通过；已最小审查故障锁存、身份清理/并发、唯一 guard/TTS、播报顺序及文档与类型一致性。
- 验证中间失败保留：新增 READY 播报暴露原测试可在提示尚未完成时发起下一操作，已通过 READY_PROMPT 修正生产时序并完整重跑；API CLI 探针原先用阻塞 subprocess.run 导致观察节点未 spin，已改为 Popen 并持续 spin，运输断言通过。舌苔测试正式采用已有 MonotonicRosClock/use_sim_time，消除本机 VM 时间回拨对合成输入的扰动，生产新鲜度、未来/过期输入保护保持不变。编译有既有 CMake 提示及 VM 文件时间略超前警告，最终返回成功；TTS 故意失败日志属于回归注入。
- 日志保留于 `artifacts/flow-fix-20261013-*.log`，关键为 `build`、`api-build`、`unit`、`full-ros`、`final-focused`、`final-api-owner`；未将注入的语音回执、假云端模型、PTY 云台或 RGB-D 合成输入描述为实机验证。沿用已检查的磁盘空间与现有镜像，仅临时容器补 Pillow（Dockerfile 也补依赖），无新数据卷或新镜像；结束时删除本轮容器及约 50 MB 构建/日志输出，保留源码与验证证据，不动其他服务容器。
- 提交前复核：按用户要求准备推送 `codex/fix-flow-owner-api` 并向 `main` 创建 PR；再次 fetch 确认远端基线仍为 `64a48f7`，逐项核对构建/单测/ROS 日志与发布说明，差异空白检查通过。提交仅含源码、回归测试和文档，验证日志保留在本地忽略目录，不含模型、音视频或凭据。

## 2026-10-13：同步远端 main 并审查现有流程

- 同步前工作区干净，当前分支为 `claude/c-onboard-follow@57a6fb7`。成功 fetch 后确认该分支已合入远端，切换本地 `main` 并快进到 `origin/main@64a48f7`（含 PR #19/#20）；没有合并冲突。本轮检查启动、C 感知/定位、跟随授权、语音/舌苔/播报；只记录问题，未修改业务实现、提交或推送，未连接/部署/操作小车。
- **P1，运动故障锁存遗漏**：`motion_guard/node.py:160,376` 仅在已授权时写入新故障。若先因目标丢失进入 `FAULT(target_invalid)`，等待期间再收到急停健康 false，authority 原因不会升级；健康与目标恢复后 `target_auto_recover` 会自动重新授权。真实 ROS 节点合成复现中，未经操作员复位恢复 `ARMED_FOLLOW`，最终输出 `0.1 m/s`，应保持 FAULT/零速的断言失败。`5dd75b1` 的既有回归覆盖的是目标先恢复、再健康失效，未覆盖此顺序。证据：`artifacts/sync-flow-review-20261013-health-fault-repro.py/.log`。应在再次开启实车跟随前修复，非目标故障必须覆盖可自动恢复的目标故障。
- **P1，讯飞回退发布未完成识别**：`xfyun_speech/asr_node.py:318–334` 在等待 final 超时后先发布非空 partial，仅空文本才报超时。直接调用真实 `_listen_once`，受控输入只给 `status=1` 的“前进”、从未给 final，仍发布该文本；显式 `ASR_BACKEND=xfyun` 且已授权时可能被控制规则执行。应先确认 final，再发布识别结果。此证据为方法级接口桩，未访问云端或真实音频。
- **P2，默认 B 入口构建目录不一致**：README 与 `start_project.sh` 要求根目录 `install/`，但只有 C 设置 `PERCEPTION_INSTALL`；B 子入口 `run_b_radar_foxglove.sh:13` 默认加载 `ros2_ws/install/`。在只存在根目录安装入口的隔离目录执行真实脚本，因另一目录缺文件以 1 退出；有旧安装时还可能加载旧代码。`build_ros.sh` 仍使用 `ros2_ws/install/`，建议统一构建与启动默认路径。证据：`artifacts/sync-flow-review-20261013-b-entry-repro.log`。
- **P2，SOT 暂停未传递到下游目标定位**：`ground_node.py:284–286` 仅在 `reid_lock_enabled` 时门控主目标 TRACKING 状态；开启 SOT/主人找回且未开启 ReID lock、安装和地面已确认时，主目标因身份冲突发布 LOST，地面与统一定位仍可发布同一 ID 的 TRACKING/有效位置。真实 ROS 类回调合成复现两个定位器均成立，开启现有身份门控的对照能够阻断。应传递选人暂停状态，同时保留独立地面测距能力，不能简单要求主 RGB-D 位置有效。证据：`artifacts/sync-flow-review-20261013-localizer-repro.py/.log`；默认关闭相关可选能力/几何确认时不会触发该场景。
- **P2，舌苔播报接受超时后遗留迟到 goal**：`tongue_mode/node.py:299–307` 的迟到取消只检查会话/取消标记/代次变化，不包含本次接受等待超时；检测失败后仍处同会话/代次时，原提示被迟到接受而没有取消，可能与失败提示交错。直接调用真实 `speak/wait_future` 的接口桩复现 `acceptance_wait_timed_out=true` 且 `cancel_called=false`。上述两项语音方法级证据：`artifacts/sync-flow-review-20261013-voice-repro.py/.log`；不等同于完整 ROS action/收音验收。
- 常规验证：复用现有 `.venv`，纯 Python pytest **1950 通过、2 跳过**，录像工具 **22 项通过**；同步工具 5 项、C 入口 6 项、结构检查（19 包/342 Python 文件）通过；相关 Bash ShellCheck warning/error 级通过，info 级仍有外部 source/间接 trap/有意延迟展开提示。复用 `roscar-humble-test` ARM64 镜像，主动 **19 包 colcon 构建通过**；按 `test_c_container.sh` 执行完整 C 套件（含 20 次运行时脚本调用与相关单测）通过，包含进程内配准与既有急停恢复回归。额外 SayText 8 项及 TaskHold/epoch 合成 ROS 测试通过。日志：`artifacts/sync-flow-review-20261013-{unit,build,c-runtime,voice-runtime}.log`。
- 舌苔完整测试原系统时钟两次分别在重新拍摄/取消后重进阶段超时；增加诊断的第三次在长请求中捕获“底盘速度反馈时间戳失效”并主动退出，不能把原脚本记为稳定通过。随后仅在证据脚本使用 `use_sim_time=true`、项目 `MonotonicRosClock` 与共享测试时钟，保留生产新鲜度检查，**17 个合成流程场景通过**（12 次模拟上传、9 条结果），支持存在环境时间扰动的判断，但不追溯认定前两次失败的具体原因。原始失败、诊断及单调时钟证据均保留在 `artifacts/sync-flow-review-20261013-tongue-*`；本轮没有更改正式时间倒退保护或测试源码。
- 资源与边界：创建前检查本机约 12 GiB 可用空间；复用现有镜像，在本轮临时容器内补装 Pillow，无新镜像/数据卷。验证后删除本轮容器及其构建/依赖缓存，保留源码与复现/验证日志。此次不构成 Jetson 帧率、Gemini 物理配准/量距、真人语音/跌倒/舌苔或实车制动验收；未新增文档入口或长期规则，README/AGENTS 无需更新。

## 2026-10-13：无车准备——帧率选项、测速探针、同步路由检查

- 本地 main 快进到 `3b40939`（PR #19 合并）。在本机 Linux ARM64 / ROS 2 Humble 容器补跑急停修复回归 `test_motion_guard_grace_runtime.py` 并通过（此前仅云端 x86 容器）。板端 `ROSCAR-c` 仍为 `57a6fb7`，不含该修复；小车关机，未同步或部署。
- 新增默认关闭的 `GEMINI_INPROCESS_REGISTRATION=true`：Pose/B tracker 用 `registration_calibration_file`/`registration_expected_serial` 直接订阅原生 RGB-D，在推理工作线程里配准，并在 `camera_info_topic` 发布校正 CameraInfo，相机脚本不再起 `gemini_registration`。与 ReID 互斥（launch 和 start_project 均拒绝）。`load_registration`/`rectified_camera_info`/`validate_raw_pair` 抽到 registration.py，独立节点共用前两者，行为不变。对齐移入同一工作线程会失去跨进程流水并行，是否更快待板上实测，不设默认。
- 新增只读 `scripts/measure_c_rates.py`：驱动彩色/深度及校正 CameraInfo 速率、Pose RuntimeMetrics、目标测量龄、按 argv 名匹配的进程 CPU，输出 JSON，不解码图像、不发布。
- `sync_to_jetson.py` 在 rsync 前检查局域网目标是否被代理 TUN 接管（`utun`/`tun` 接口或 198.18.0.0/15 假 IP 网关/解析），是则直接提示，`--allow-tunnel` 可跳过；rsync 失败改为一行说明，不再抛 Python 堆栈。起因：本机路由经 `utun6`（网关 198.18.0.1），SSH 握手被代理关闭，预览误以为端口可达。
- 更新 C 交接文档（PR 已合并、板端缺修复、4.2 新选项与探针）和 AGENTS 两条长期说明。
- 验证：本机 `.venv` 补装 CI 版本的 pytest 9.1.1 / websocket-client 1.9.2 后，纯 Python CI 全部通过（numpy 1.26.4、OpenCV 4.10 与 CI 固定版本不同）；`tests/test_sync.py` 5 项、`tests/test_c_entrypoints.py` 6 项通过。容器（colima 只挂主目录，源码以 tar 送入）19 包构建，`scripts/test_c_container.sh` 全套含新增 `test_inprocess_registration_runtime.py` 通过：合成 Gemini 帧下进程内配准与独立节点的目标位置（1e-6 m）、推理用校正图像、CameraInfo 一致，错误原生 frame 不推理且 NOT_READY，序列号不符拒绝启动；探针以假 CameraInfo 发布者冒烟。日志 `artifacts/offline-prep-20261013-*.log`。均为合成输入，不是 Jetson 帧率或实机验证。

## 2026-10-12：修复 FOLLOW 自动恢复误解除急停通道故障（PR #19 评审）

- Copilot 评审指出并经核实：`motion_guard` 自动恢复按历史 `last_fault` 判断；目标故障恢复后 `last_fault` 仍为 `target_invalid`，之后 `/voice/emergency_healthy=false` 异步置 FAULT 不改写它，心跳恢复即被自动重新授权，违反急停健康失效锁存约定。改为按 authority 当前故障原因判断，急停心跳失效同时写入 `last_fault`。
- `tests/test_motion_guard_grace_runtime.py` 新增场景：目标故障自动恢复后急停心跳失效，心跳恢复仍保持 FAULT、速度为零。云端容器 ROS 2 Humble（x86_64）构建 motion_guard 后合成测试通过；换回原 node.py 同一测试失败。仅合成运行时测试，非 Jetson 或实车验证。
- 按同一评审修正 `FallAlarm.geometry_confirmed` 在消息注释与 `docs/interfaces.md` 中的描述：仅表示三维/高度几何的重力与地面确认，不是 stage 上限；二维路径在 `pose_upright_confirmed=true` 时仍可确认。

## 2026-10-12：合并远端 Gemini/C 更新，保留本地语音实现

- 从 `origin/main` 拉取至 `563ed5e`；本地主线基线 `513b240` 先保存为 `backup/local-main-before-remote-20261012`，在 `codex/merge-remote-camera-voice` 进行有双亲历史的合并。原 `ROS-CAR` 工作树的既有未提交文件未改动，本轮不 push、不 SSH、不部署或重启小车。
- 合入远端 Gemini 固定版本驱动/设备标定、C 骨架/跌倒、深度融合、地面/统一定位、三维姿态、ReID、云台桥接、录制/离线评估工具、CI 及文档归档；这些感知/云台源码与远端一致。主动包集合取两边并集，共 19 包。
- 用户明确要求“语音逻辑直接用现在的，不要用远端的”。offline_voice / voice_command_router / xfyun_speech / deepseek_ros2 及 run_voice_assistant.sh 与合并前本地版本逐项比较无差异；远端连续收音实现、自动授权及旧会话测试不合入。唤醒、8 秒续聊、共享录音、常开 KWS、显式 epoch 授权、持久急停及原 TTS/SayText 行为均保持。
- 连接新相机：C 总入口把原始 RGB 话题和 `gemini_rgb_tongue_v1` 元数据传入舌苔 launch；新增参数为空时尊重原 YAML 配置。专项试运行默认 Gemini，要求明确序列号及标定，原 UVC 路径仅显式 astra 兼容；用户服务增加可选本机环境文件。运动仍关闭，不增加跌倒到语音/运动触发。
- 更新 README、语音说明书、入口/回退文档及《远端C与语音合并说明20261012》；远端旧自动授权部署记录归档，保留两边历史 WORKLOG。README 的整套构建命令明确使用仓库根目录 `install/`，与 C 启动脚本一致。
- 本机验证：纯 Python CI 1,874 项通过、2 项跳过，录像工具 22 项通过；Ubuntu 22.04 x86_64 / ROS 2 Humble 主动 19 包构建通过。ROS 环境下语音相关单测 1,604 项通过；17 个舌苔合成场景在独立 RGB 话题和 Gemini 元数据下通过，含 12 次模拟上传；相机 launch 的默认、YAML 自定义、显式覆盖三种参数读取通过。
- 真实 ROS 合成回归通过：TaskHold/epoch、8 项 SayText service/action、API 控制与故障门禁、Gemini 配准拒绝条件、C pose/ground/ReID/unified/pose3d/floor、C API 默认 IDLE/零速、控制入口退出归零，以及云台 PTY/CRC/MCU 时间/TF/断线撤销。云台初次缺 devpts，补齐隔离环境；跨进程 Fast DDS 通信异常，控制入口和云台改用本机已安装 Cyclone DDS 后通过，未更改项目 RMW 或车端配置。
- 最小审查覆盖冲突标记、语音目录零差异、远端 C/云台源码零差异、新相机原始图与配准图隔离、守护/停车保持唯一性、默认关闭与退出不恢复运动、文档链接及历史证据边界。结构、全部 Bash 语法、5 项 C 入口及 3 项同步工具测试通过；合并相对远端的空白检查通过，远端第三方 OSNet 既有尾随空白保持原样；日志位于忽略目录 `artifacts/merge-remote-20261012/`。
- 本轮没有 Gemini 硬件、真人语音/舌图、真实制动或云台硬件验收；旧实机记录只覆盖原部署副本，不作为此次合并的实机通过证据。

## 2026-10-12：补齐实机试运行记录并整合至本地主线

- 修复当前相机 RGB 入口：专项试运行显式采用厂商 `astra_pro.launch.xml` 与 UVC USB `2bc5:0511`，关闭未使用的深度；通用相机脚本保留原默认入口。只读探针补充 ASR/TTS 状态、阶段事件和不健康心跳计数，不发布指令或保存音视频。
- 已禁用旧 `roscar-robot.service` 的开机启动，保留旧目录及备份。新版只手动试运行，唯一 guard、运动关闭、IDLE/DISARMED；此次不恢复人体跟随、YOLO 或 Foxglove。
- 真实硬件唤醒、共享录音、RGB、静止里程计、KWS 健康及单一零速度出口已采样；SpeakText 合成/ALSA 完成且用户确认可听。用户后来确认此前真人“查询状态”能够正常播报，不据此推断识别准确率。
- 注入唤醒事件及舌苔文本，使用真实 robot 回传、TTS、RGB 与云端完成提示→等待 2 秒→新图→上传→返回 retake→播报→READY→退出。云端未进行分类；退出释放保持、仍未授权，全程速度输出为零。该项不作为真人舌苔触发或八标签分类成功验收。
- 同步使用说明书、整合说明、实机记录及当前入口约定，区分实际口头唤醒词与内部事件。用户告知小车由他人使用后结束设备测试，按要求把当前分支（含语音规则、舌苔整合和文字播报接口）作为本地 `main` 的合并输入；不 push。
- 合并前最小审查覆盖默认相机兼容、显式 UVC 参数、探针订阅类型、播报与拍照先后、退出不恢复运动、文档证据边界及链接。合并不改变已构建业务实现；仅对新增脚本与文档执行语法、编译和 Git 差异检查，不重复占用小车。

## 2026-10-12：新增 ROS 2 文字播报公共服务

- 按用户要求从 `dd7a284` 新建 `codex/voice-speak-api`。新增 `roscar_interfaces/srv/SayText` 和 `/voice/say` 服务，正文直接转给已有 `/voice/speak` action；无需唤醒、不经过 ASR/意图/运动解析，复用唯一 TTS 队列。返回完成、失败、取消、繁忙等状态，限制 300 字符，默认等待 120 秒；超时包括迟到接受时只请求取消自身 goal。
- 增加独立 `speech_api.launch.py`，默认只启动桥接节点，已有 TTS 必须开启 action。仅在没有 TTS 时可显式 `with_tts:=true`。专项试运行加入桥接节点；同步 ROS 接口文档、说明书入口和独立文字播报说明。
- Jetson 原生 ARM64/Humble 15 个依赖/API 包编译成功（约 75 秒）；隔离域 186 的 8 项真实 ROS service/action 测试通过，使用模拟播放验证成功、原文与唯一编号、非法输入、繁忙、服务缺失、拒绝、播放失败、超时及迟到接受取消。退出时出现模拟 action 客户端已离开的结果发送提示，不影响测试断言。
- 在真实运行域 182 调用 `/voice/say` 播放“你好，文字播报接口已经准备好了。”返回 `success=true/status=completed`，用户确认听到且声音正常。采样 99 条 KWS 健康消息均为 true、199 条最终速度均为零；只有一个 TTS 和一个 `/cmd_vel` 发布者，保持 IDLE/DISARMED、运动关闭。
- 最小审查覆盖 action 结果与播放完成语义、排队上限、超时/迟到取消范围、独立入口不重复启动 TTS、ROS 依赖与类型生成；Python 编译、Bash 语法及 Git 空白检查通过。接口实机播放通过不代表真人 ASR、紧急词召回率、舌图分类或车辆运动验收。

## 2026-10-12：Jetson 语音舌苔隔离试运行

- 源码 `066c2ad` 上传至 `/home/wheeltec/ROSCAR-voice-tongue-20261012-066c2ad`，源码及新增 KWS 模型压缩包 SHA-256 校验一致；沿用板端 Qwen3/Melo 模型和独立 sherpa-onnx 环境。原生 ARM64 Humble 12 包编译成功，接口生成有既存 CMake 未使用变量警告。
- `/control/stop` 返回成功后，停止旧 `roscar-robot.service`，保存旧服务元数据及入口备份；旧服务退出状态显示 failed，但旧子进程已退出。新增手动用户服务与隔离试运行脚本：唯一 guard、运动关闭、禁止自动授权、真实底盘里程计、原始 RGB、共享录音及舌苔模式。未设置新版开机启动；后续已禁用旧服务开机启动，具体见本日补验记录。
- 新用户服务已启动；串口、相机、Qwen3 ASR 与 MeloTTS 加载日志正常。云端健康及冻结模型版本检查通过，尚未完成真人语音或舌图推理验收。读数脚本只订阅状态，不发送指令或保存音视频。
- 用户随后要求新开文字播报接口分支；继续在新分支实施与验证，保留本次部署状态，不据启动日志宣称声学准确率或物理运动验证通过。

## 2026-10-04：同步语音控制说明书的舌苔操作

- 在 `codex/voice-tongue-integration` 更新 `docs/语音控制使用说明书.md` 的适用版本与首次使用顺序，增加舌苔口令速查、拍摄/判断/播报步骤、重拍与重播缓存规则、失败处理和完整对话示例。
- 同步重复唤醒、普通 8 秒会话、检测保持停车、退出检测/退出语音/停车/急停的区别；保留驾驶授权和急停漏检说明。明确模块默认关闭、不需要驾驶授权、退出不恢复运动、图片提交及结果的实际含义。
- 最小审查通过：文档中的 21 条舌苔/会话口令与当前解析器、词表一致，4 条不支持示例拒绝；2 个文档链接、章节编号、表格和示例代码块核对通过，Git 空白检查通过。本轮仅文档更新，未重跑既有 ROS/声学测试，未连接或部署小车。

## 2026-10-04：将舌苔分支整合进当前语音优化链路

- 从 `0c39068` 在独立 Git worktree 新建 `codex/voice-tongue-integration`（`E:\works\newcar\ROS-CAR-voice-tongue`）；原小车工作区的分支/未提交修改及舌苔源分支保持原样。舌苔模块来源提交为 `1b422ebd2e811f0f29e9c58dad9dc3910505a689`，通过本地 bundle 获取并移植，不 push 或合并 main。
- 移植 execution_mode_interfaces / execution_mode_manager / tongue_mode、停车租约和 SpeakText 确认；手动适配与新版 Motion Authority、取消代次、共享录音、常开 KWS、语义 MotionRequest 和唤醒刷新行为冲突的代码。进入先等待 STOP 成功，模式内禁止授权；急停/故障/健康失效取消模式，释放租约不清除锁存、不恢复运动。
- 普通 8 秒会话超时只暂停聆听，长检测继续；READY 为语音交互开放一次有界续聊。检测中重复唤醒不取消任务提示，明确退出语音/停车/急停清理模式。TTS 两类任务共享一个队列，修复接受后尚未排队时的取消及 aplay 启动竞态；补强图像捕获窗口和里程计源时间。
- 整机监督脚本增加显式 `WITH_TONGUE_MODE`、robot/bench 条件校验、复用唯一语音/guard 的派发；更新当前整合说明、使用说明、README 和长期约定，来源分支旧测试记录明确标作历史。
- 本机专用根文件系统 `/home/ubuntu/.cache/roscar-voice-tongue-validation-rootfs` 构建 12 包；1655 项相关单测、17 场景舌苔模拟闭环、真实租约/原语音授权/控制 API 回归通过。真实 Qwen/Silero 共享音频回放通过；CPU KWS 正例在模拟有确认的提示播报中触发 ESTOP 并阻止拍照/上传。RGB/TTS/odom/云端分类为模拟，不是硬件或分类准确率验收；原 KWS 漏检限制保留。
- 补测再次唤醒、旧模式反馈、退出后迟到停车确认的异步边界；调度器使用和当前语音一致的反馈词替换，避免主动播报四个急停触发词。结构检查为 17 包/245 个 Python 文件，5 个脚本语法及 6 种无效启动配置检查通过。
- 本轮未 SSH、部署或访问真实云端，没有打开声卡、相机和底盘。最小审查覆盖接口、授权和模式竞态、取消后的迟到结果、提示完成与新帧顺序、词表上下文、启动互斥、语法和 Git 空白。

## 2026-10-04：编写语音控制使用说明书

- 新增 `docs/语音控制使用说明书.md`，以操作者的口令和操作顺序说明唤醒、手动/跟随授权、短时行驶、普通停车、锁存急停、复位和会话结束，并在 README 加入入口。
- 按当前解析器、适配器、路由和配置核对口令；明确“8 秒会话”不结束跟随，“停车”撤销许可，复位不恢复旧动作，“一下”触发默认未标定的微动，视觉目标不按说话者自动选择。查询电量仅有电压数据时播报伏特值。
- 保留未部署/运动关闭状态与实际 KWS 漏检限制，未提供未验收的一键运动启动命令；本轮只更新文档，不连接、部署或启动小车。最小审查通过：36 条可用口令的纯 Python 核对、速度/时长及未标定拒绝、未支持示例、文档链接和 Git 空白检查；不作为语音或实车测试。

## 2026-10-04：补验 ROS 运动数值槽位精度

- 新 MotionRequest 的速度/时长使用 float64，与规则解析和 geometry_msgs 的 double 精度一致；避免 float32 的 0.2 被扩展成 0.20000000298 后误判越界或曲率不足。软件限速不放宽。
- 真实 ROS 回归补入“前进速度0.2两秒”和“左转速度0.2两秒”，重建接口后通过，继续原有微动、急停和授权撤销场景也通过。
- 补验暴露了测试回放按循环计时可能漏发/重复 PCM 块的问题；改为 WAV 每块明确发送一次，保留实时节奏和真实 KWS 推理，不改生产识别参数。
- 完整 PCM 核对及 KWS 前置静音扫描发现同一合成“停止”存在流偏移相关漏检（96～111 个 40ms 静音块中，101/102/103 未检出，其他 13 个检出）。ROS 联动测试显式从新流开始回放已知正例，只证明播报中事件可送达和锁存，不证明任意流偏移或真人召回；生产权重/阈值不调，本发现作为部署前限制保留。
- 实际扫描及输入/权重 SHA-256 保存为 `docs/voice_lab_results/2026-10-04-kws-offset-probe.json`；最终 ROS 联动测试退出码 0。


## 2026-10-04：补齐无车音频实验和现场采集工具

- 新增官方固定版本模型准备/安全解包/文件哈希、MeloTTS 合成 WAV、音频 benchmark、只读 XFM 调查及带参考播放的录音/JSONL 标注工具。模型和完整音频留在本机缓存/忽略目录，Git 保存机器可读摘要与来源。
- 本机实际下载并运行 sherpa-onnx 1.13.8、现有 Qwen3-ASR/MeloTTS 及新增 Silero/KWS 权重：10 条明确标为合成的数字音频，热词开关 × 六端点，共 120 次配置样本；另扫描静音、合成噪声和 4 条已有厂商播报。该实验不是真人/车内 benchmark。
- 600ms 条件，合成样本 CER：无热词 0.3333、热词 0.8056；两者方向级意图结果均 4/10（包含安全拒绝的负样本）。热词污染短句正文，保持默认关闭；KWS 合成停止/停下检出，急停/别动未检出，真实四词召回留作部署前验收。
- CER/关键字/方向意图/危险误意图、标注截断/端点及 KWS 延迟 P50/P95 都有统计入口；没有真值或车端测量的数据为 null，不将数字回放坐标描述为机械停车延迟。源码发现 awake_angle/set_beam，只作为接口证据，原生通道/DSP/NS/AEC/DOA 实际能力未确认。
- 文档逐项记录无车验收、软件风险、接口迁移和实车待办；里程计距离控制、真实噪声/双讲/STOP P95、制动和模型替换继续按原文后续顺序验收。本轮没有将合成低准确率用作换 ASR 的理由。


## 2026-10-04：按 Orin Nano 语音优化文档完成无车软件改造

- 保持 `codex/fixed-voice-rules` 与现行 Qwen3-ASR 0.6B INT8 / CPU2、固定规则及 MeloTTS；本轮未 SSH、部署或启动小车。用户的优化文档作为本轮需求来源保留；已有 `docs/离线语音部署与回退.md` 的本地改动继续保留，不纳入提交。
- 移除自动授权：启动 IDLE/DISARMED、运动和几何确认默认 false；单一 Motion Authority，ARMED_MANUAL/ARMED_FOLLOW/ESTOP/FAULT，ESTOP 原子持久化及显式复位。模式服务返回 epoch，新增 AuthorizeMotion，零请求握手并绑定票据；重启使用新编号，停止/故障/会话取消撤销旧请求。跟随也遵守全局状态。
- 引入 AudioFrame 单一录音所有者与独立 CPU1 KWS，四个紧急词、常开 TTS 期间通道、健康心跳及丢帧/断流失效处理。默认 Silero CPU1 / 600ms endpoint / 400ms pre-roll，RMS 只能显式回退；ASR/TTS 取消服务丢弃旧生成结果，播报可以取消播放。
- 固定语义解析改为 MotionRequest，能力检查和阿克曼适配负责 Twist；原地转向被拒绝，转向曲线和 MICRO 候选参数默认未标定。8s follow-up、重复唤醒刷新、显式退出，保留推理/播报暂缓的有界上限。主脚本不再启动旧 online LLM 控制路径。
- 本机 Jammy x86_64 / Humble 编译 9 个语音/控制相关包及 4 个 API/感知依赖；隔离副本另构建 3 个串口包。1618 项包测试通过。真实权重的 Qwen/Silero 共享 PCM 与取消测试通过，真实 KWS 在模拟 TTS 状态下锁存急停、心跳失效 FAULT、恢复未授权、跟随统一授权通过。
- 本机跨进程回归使用 CycloneDDS：守门/真实 C++ 驱动 PTY、坐标系/SIGTERM 入口测试通过。chroot 默认 Fast DDS 出现单向发现/无数据，未记为通过；旧 API 底盘 CLI 子场景通过，但雷达观察子场景无数据，完整额外 API 脚本未通过。没有将这些结果描述成 ARM64 或实车验收。
- 最小审查覆盖迟到/跨重启授权、状态锁存、失效零输出、运动能力/数字边界、音频队列与取消、唯一本地启动路径；Python/Bash 语法和 Git 空白检查通过。实施说明逐项列出问题、目标、文件/节点、实现、接口、风险、测试和验收条件，入口文档同步更新。


## 2026-10-04：停止 Jev 试验，优化固定语音规则（仅本机）

- 按用户要求退出 `codex/jev-decision-lab`，从主线 `59847c0` 新建 `codex/fixed-voice-rules`；模型试验代码未合并，原分支保留历史。已有 `docs/离线语音部署与回退.md` 本地改动保留且不纳入本次提交。
- 固定解析器扩大四方向口语、手动/跟随模式、停止和状态查询覆盖，支持多个白名单前缀、全角数字、中文小数、半秒/秒钟和速度/时间的两种顺序。明确区分直行与转向单位，数字语法严格解析；限速、默认参数、授权与控制节点不变。
- 继续整句匹配，保留问号/引号，拒绝否定、能力询问、转述、条件、多动作、重复或越界参数；只保留明确“不要动”等停止语义和同方向整句重复，不增加谐音模糊运动匹配。
- 将前期 240 条人工文本回归集移入路由包测试夹具，新增无 ROS 的 `scripts/benchmark_voice_rules.py`，记录基线提交、输入/解析器 SHA-256 及失败明细。旧 dev/test 元数据已公开，不声明盲测或真人语音准确率。
- 文本对照：支持指令 48/96 → 96/96，停止 6/12 → 12/12，非执行输入误动作 0/144 → 0/144；全标签 177/240 → 231/240，剩余 9 条都是未支持功能被拒绝。1546 项纯逻辑回归通过，1 个 ROS 测试因缺少 rclpy 跳过。
- 最小审查覆盖完整匹配、单位/边界、配置默认值与错误动作拦截；新增说明 `docs/固定语音规则与离线验收.md`，修正交接文档顶部过期 ASR 信息。本轮未连接小车，未做 ROS 编译、部署、实际收音或运动验收。

## 2026-09-14：生成香港 VPS 独立 Clash 配置

- SSH 检查确认 `8.217.15.181` 为 Ubuntu 22.04.5，现有 Xray 与 sing-box 服务正常运行，端口和 UFW 规则已存在；未重启、覆盖或修改原有业务。
- 从服务器现有模板生成 `deploy/clash-hk-vps.yaml`，将节点地址统一固定为 `8.217.15.181`，保留 5 个 VMess 出口和 2 个 Hysteria2 节点，不包含其他 VPS 或订阅地址。
- 最小审查：确认 YAML 中包含 7 个目标 IP、无旧域名 `luxurira.cc`，并核对端口与服务器监听状态。配置含敏感凭据，仅存于项目部署文件，未写入 SSH 配置。

## 2026-09-13：厂商 Humble 源码初查

### 范围与结果

检查 `JP6.2_wheeltec_ros2_src_20260903/` 的包清单、相机启动链、检测与跟随程序、底盘接口和关键二进制架构。未修改厂商代码，未运行机器人节点。

- 114 个 package.xml 均可解析，未发现重复包名。此检查不能证明依赖齐全或编译成功。
- `ros2_astra_camera-master/astra_camera` 包含 OpenNI 驱动与 ARM64 动态库；`file` 确认 `openni2_redist/arm64/libOpenNI2_astra.so` 为 Linux AArch64 ELF。
- 同时附带 `OrbbecSDK_ROS2-main`；当前 `turn_on_wheeltec_robot/launch/wheeltec_camera.launch.py:29` 实际选择的是 `astra_camera`。需根据设备型号选择驱动，不同时打开同一相机。
- `turn_on_wheeltec_robot/config/wheeltec_param.yaml:17` 默认车型为 `mini_mec`，第 50 行相机为 `astra_pro`，不能据此认定实物配置。
- `astra_pro.launch.xml:5` 默认不启用深度配准，第 48 行不启用颜色/深度同步。人体 RGB 检测框测距前须验证配准与时间对应，不能直接假定同像素即同位置。
- 相机总启动文件已有 RGB JPEG 与深度 compressedDepth 重发布；深度压缩流被映射到 `/camera/depth/image_raw/compressed`，接入显示端时应确认编码支持，不能按普通 JPEG 处理。
- 相机启动文件传入 `enable_d2c_viewer=True`，但本份相机 C++ 实现未搜索到对应参数使用，不能据此断言它会弹窗。
- `turn_on_wheeltec_robot/src/wheeltec_robot.cpp:761` 起发布 `odom`、`imu/data_raw`、`PowerVoltage`，第 790 行订阅 `/cmd_vel` 的 Twist，经厂商串口帧发送到底盘。电压不是电量百分比，里程计速度不是独立左右轮速。
- 静态搜索未发现 Foxglove 桥接或布局配置；桥接可以后续安装，车端已有基础话题可复用。

### 跟随相关模块

- `simple_follower_ros2/simple_follower_ros2/visualTracker.py` 是 HSV 颜色目标跟踪加深度测距，不是人体识别。
- `wheeltec_bodyreader/bodyreader` 是 Astra SDK 骨架检测、姿态锁定与跟随链；包含 ARM64 的 `libastra.so` 和 `libOrbbecBodyTracking.so`。
- `wheeltec_bodyreader/bodyreader/src/main.cpp:254` 的授权字符串仍为占位符，SDK 授权状态及运行兼容性待核实，不能断言现成示例一定可用或一定不可用。
- `wheeltec_bodyreader/bodyreader/src/follower.cpp:12` 跟随距离固定为 2000 mm，速度限制为 ±0.5 m/s，参数只在启动时读取。不能声称 Foxglove 参数修改会即时应用。
- 跟随节点仅在目标消息回调中控制，没有数据超时定时停车；切换睡眠模式也未立即发零速度。`bodydata_process.cpp:222` 有未锁定时发零速度的处理，但这不能覆盖上游断流；下位机超时停车能力尚未确认。
- `ultralytics_ros2/ultralytics_ros2/detection_node.py` 是 YOLO predict 检测，发布 `detected_image` 和 `detections`，未集成目标跟踪、深度或速度控制。标注图发布时未复制输入 header，后续需补时间戳与 frame_id。
- `ultralytics_ros2/launch/yolo.launch.py:11` 默认使用绝对路径的交通标志权重，输入为 `/image_raw`，与 Astra 的 `/camera/color/image_raw` 不同。附带 `model/yolo11n.pt` 等权重，但尚未加载验证；setup.py 未安装 model 目录。

### 建议下一步

初查时建议同时考虑感知与底盘。用户随后明确先不考虑下位机，当前顺序更新为：确认 Jetson 系统与相机 USB 标识，建立 ROS/CUDA 环境，验证相机、人体检测、目标跟踪与深度测距，再通过 Foxglove 展示。底盘通信、控制仲裁及车辆停车验证留待后续阶段。

### 最小审查

已回读关键源码，核对 114 个包清单和 3 个关键动态库架构；区分了源码事实、建议和实机未知项。当前仅在 Mac 做静态检查，未做 Jetson 编译、性能测试或硬件动作测试。

## 2026-09-13：整理人体感知方案文档

- 根据用户要求新建 `人体跟随感知方案.md`，整理硬件与版本基线、Astra SDK 骨架流程、结构光深度测距、YOLO11 模型选择、目标跟踪、Foxglove/SSH 配置和分阶段验收。
- 记录源码中双手叉腰锁定人体 ID、使用质心定位的逻辑；区分二维 Pose 关键点与三维位置。
- 明确现有实现与建议设计的边界，未承诺实测帧率，未把模型附带权重或 ARM64 库视为已运行验证。
- 同步更新 AGENTS.md，将当前范围收敛到感知和可视化，暂不涉及下位机。
- 最小审查：检查文档本地路径、Markdown 代码围栏、行尾空白及三份文档的范围一致性。本次仅更新文档，未修改厂商源码或执行部署命令。

## 2026-09-14：核对骨架跟随与卡尔曼滤波

- 回读 main、bodydata_process、follower、display 和整车 EKF 启动文件，确认人体 ID 锁定、平均 RGB 恢复、质心定位与简化 PD 的链路。
- 可见人体应用层无显式卡尔曼实现，Astra SDK 内部算法无法从现有源码确定；整车 robot_localization EKF 是独立的自身状态估计。
- 核对 Ultralytics 官方 ByteTrack 实现，其内置卡尔曼用于检测框状态，并不自动融合深度。将该区别与可选空间位置滤波设计补充到方案第 10 节。
- 同步更新 AGENTS.md；最小审查核对源码依据、文档格式和相机自运动/测量有效性的说明。未改动厂商代码、未执行动态测试或硬件操作。

## 2026-09-14：绘制两条技术路线 SVG

- 新建 `docs/diagrams/方案A_Astra骨架跟随.svg`：展示 SDK、骨架输出、姿势锁定、质心、颜色恢复及待补全的感知/可视化功能。
- 新建 `docs/diagrams/方案B_YOLO深度跟随.svg`：展示现有相机与检测基础，以及待接通的人体配置、ByteTrack、深度区域提取、空间位置和 Foxglove。
- 图中注明所有已有实现尚未实机验证、SDK 内部卡尔曼未知、ByteTrack 卡尔曼不自动融合深度；下位机留到后续阶段。
- 更新主文档链接及 AGENTS.md。完成 SVG XML/链接检查与渲染排版审查，本次未修改厂商代码。

## 2026-09-14：导出两方案合并 PNG

- 将两张 SVG 以 2 倍宽度渲染，再按原比例、顶部对齐并排合成 `docs/diagrams/人体跟随两方案对比.png`，尺寸 5780×3800。
- 使用 rsvg-convert 和 Pillow 完成格式转换与拼接，保留两张图的全部内容；源 SVG 未修改。
- 同步更新主文档和 AGENTS.md。最小审查：验证 PNG 可解码、尺寸及链接，查看整体预览确认文字正常、无裁切。

## 2026-09-14：建立初始开发框架

- 保留原厂 2.4 GB 源码及淘宝资料原路径，增加 .gitignore 将原包、模型、录像、构建目录和本地部署配置排除普通 Git；未删除或改动原包。
- 新建 ros2_ws/src 四个包：person_interfaces 公共观测消息；astra_body_adapter 和 yolo_person_tracker 的 NOT_READY 入口；perception_bringup 单路线启动和独立 synthetic demo。
- 消息明确 source、is_simulated、状态、位置有效性、坐标、观测时间与数据年龄；无效距离为 NaN，框架不发布 cmd_vel。
- 新建 README、架构/接口/开发计划/原厂索引、Foxglove 面板计划、Mac/Jetson 同步说明。Foxglove 客户端布局尚未导入验证，真实相机与算法仍未接入。
- 新建构建、结构检查、同步预览、模型校验复制及容器测试脚本。复制附带 yolo11n.pt 到被 Git 忽略的 models/weights，校验 SHA-256，未加载执行权重。
- 环境补齐：Docker Hub 与镜像源直连超时，使用临时 crane 工具经主机现有代理获取官方 Linux ARM64 Humble 镜像，再导入 Docker；未修改用户代理配置。基础镜像 ID：sha256:d81954770c20b5b114ec07a92e9922146e91a6373f91876bd09e3cd118b0c39c。
- 验证：四个包 colcon build 成功；A/B 各收到 2 条 NOT_READY 消息；demo 收到 90 条并覆盖 TRACKING/LOST，验证模拟标记、坐标、有效性与时间；非法 route 被拒绝；未发现 cmd_vel 话题。测试日志位于本地 artifacts/humble-test.log。
- 同步脚本 3 项单元检查通过：默认 dry-run、显式 apply、危险目录拒绝。Python/XML/JSON 结构、Shell 语法、文档本地链接及模型 Git 忽略检查通过。
- 本次未创建远端、提交或推送，不向 Jetson 部署。尚待实际设备环境、相机、SDK 授权与 GPU 验证。

## 2026-09-14：迁入下位机串口代码，暂不启动

- 用户要求先放入相关代码，不启动。原样复制 turn_on_wheeltec_robot、wheeltec_robot_msg、depend/serial_ros2 到 ros2_ws/src/chassis_vendor/，保留原许可声明，排除嵌套 Git 和缓存。
- 42 个文件与原包逐一比对，SOURCE_MANIFEST.json 保存来源和 SHA-256；新增串口协议、依赖和后续启用说明。原厂目录未修改。
- COLCON_IGNORE 默认跳过三个包；未改感知启动、未访问串口、未同步 Jetson。该目录随现有源码同步白名单复制。
- 更新 README.md、AGENTS.md、厂商索引和方案文档。
- 最小审查：42 文件哈希及原包一致性通过，无嵌套 .git，副本未被 Git 忽略；结构检查通过。真实 ARM64 Humble 容器运行 colcon list，确认只发现原四个感知包。迁入串口代码未编译、未运行或实机验证。

## 2026-09-14：整理人体跟随课程设计报告

- 按用户要求新增 docs/archive/室内人体跟随小车课程设计.md，约 4000 字，涵盖双路线感知、身份锁定、配准测距、坐标变换、空间与时间滤波、卡尔曼、控制、串口、远程展示和实验设计。
- 明确已有源码、容器验证框架和待实现功能，不编造实测结果；说明移动相机自运动、数据时效与检测框卡尔曼不等于空间滤波。
- 更新 AGENTS.md 作为报告索引。本次仅新增文档和追加协作记录，未修改或运行感知、串口及车辆控制代码。
- 最小审查：核对相机与车体坐标、控制符号、滤波公式及状态描述，检查 Markdown 代码围栏、本地链接和相对引用；均通过。

## 2026-09-14：按示例改为智能车大作业选题框架

- 用户提供《大作业选.pdf》，澄清只需要智能车方向选题框架。阅读机器人部分第 22—24 页，并查看第 22 页渲染确认组织形式。
- 新增 docs/archive/智能车方向大作业选题.md，提供人体跟随、身份保持、深度滤波、手势交互、配送导航、动态避让、视觉停靠和远程调试 8 题。每题包括场景、技术栈、任务、指标、建议评分及专属交付，统一列出基础交付物。
- 保留先前长报告，追加 AGENTS.md 索引；未修改源码、环境或运行配置。
- 最小审查：8 题结构完整，每题建议评分合计 100 分；检查文档格式，明确建议要求与已实现状态，未将参考 PDF 中的任务当作执行指令。

## 2026-09-14：记录小车双网络 SSH 连接

- 用户确认 Wi-Fi 地址为 `wheeltec@192.168.1.240`，网线地址为 `wheeltec@192.168.100.2`，端口均为 22。
- 在本机 `/Users/shimmer/.ssh/config` 增加 `roscar-wifi` 和 `roscar-ethernet`，保留已有配置，配置及备份权限设为 600。原配置备份为 `/Users/shimmer/.ssh/config.bak-20260914-133903`。
- 密码未写入配置、项目文件或命令；用户命令末尾的密码不是 SSH 命令参数。
- 最小审查：`ssh -G` 核对两别名的用户、地址及端口通过；两个地址的 TCP 22 均返回 OpenSSH 服务标识。未进行密码登录、远端部署或车辆操作。
- Codex 界面工具拒绝访问应用，理由为安全限制；应用内新增连接条目尚未完成，未通过修改应用内部存储绕过限制。同步更新 AGENTS.md 中的 SSH 状态。

## 2026-09-14：安装并配置小车 Codex CLI 与 Clash Verge Rev

- 通过 SSH 确认小车为 Ubuntu 22.04.5 LTS / aarch64，已有 GNOME 桌面。网线连接中途不可达，改用 Wi-Fi 完成安装与验证。
- 从 OpenAI 官方 GitHub release 安装 Codex CLI 0.154.0 ARM64 musl 完整包，包含配套运行资源；安装路径为小车 `/home/wheeltec/.local/share/codex/0.154.0`。包 SHA-256：`97d93e11df72d3c26772db019e6ea8bb72c246500d46b98c760839f3240355e6`，下载校验通过。
- 安装 Clash Verge Rev 2.5.2 官方 arm64 DEB，SHA-256：`598a5a852d7bf9dc40a976780ef2afc9a4e5bfe7b99533e5f956f9e2f9def72f`，下载校验通过。APT 补齐 WebKitGTK 4.1、JavaScriptCore、libsoup 依赖和 ripgrep；保留原 Node.js 环境。
- 导入用户订阅（102 节点、6 组），配置规则模式、本机 7897 端口、关闭 TUN/局域网代理访问、GNOME 系统代理及桌面登录自启动。比较节点后保存“新加坡-IEPL 01”，重启 Clash 后确认恢复该选择。
- Codex 启动器 `/home/wheeltec/.local/bin/codex` 设置本机代理及内网 NO_PROXY；备份并更新 `.bashrc` 的 PATH，新 SSH 会话可直接调用。订阅与登录凭据未写入项目文件，临时订阅副本已删除，实际配置保存在小车私有目录。
- 用户完成账号授权后，`codex login status` 返回 `Logged in using ChatGPT`。最小实际请求采用 read-only 沙箱、不调用工具，默认模型返回 `OK`，进程退出码 0。
- 最小审查：核对版本、Clash 运行状态、重启后的选中节点、自启动文件、loopback TCP/UDP 7897、关闭 TUN、配置权限；OpenAI 登录服务 HTTP 200，未带密钥的 API 探测 HTTP 401。更新 AGENTS.md 和 deploy/README.md，检查文档格式与敏感信息边界。
- 未重启小车，未部署项目 ROS 源码、运行相机算法或操作车辆；桌面自启动配置不等于无桌面登录的开机服务。

## 2026-09-14：SSH 环境核查

- Wi-Fi SSH 成功，核对系统、JetPack/CUDA/TensorRT/cuDNN、ROS、资源与 USB，结果见 docs/archive/小车环境检查.md。
- 实际执行 PyTorch GPU 张量运算、torchvision CUDA NMS，均通过。未加载模型、未启动硬件节点。
- 记录 ultralytics / Foxglove 缺口和 libnvjpeg.so.12 图像扩展警告；相机 USB 标识为 ASTRA S，不能沿用未确认的 Astra Pro 配置。
- 更新 AGENTS.md。最小审查：报告逐项核对 SSH 输出，区分包可发现、GPU 算子运行和未验证的相机/整套算法；未记录凭据。

## 2026-09-14：首次部署到 Jetson

- 用户授权部署必要代码。预览后同步到新目录 /home/wheeltec/ROSCAR，未删除远端文件或改动厂商工作区。源码、文档、测试及串口暂存副本已部署；未传模型权重和原厂大包。
- 同步脚本将 deploy 改为明确文件白名单，避免复制代理节点 YAML。
- Jetson 原生 Humble colcon 编译四包成功（16.5s）。在 ROS_DOMAIN_ID=182、ROS_LOCALHOST_ONLY=1 下运行 A/B 占位和 demo 测试：astra/yolo 各 2 条，demo 88 条，非法 route 拒绝，全部通过，测试进程退出。未启动相机、串口、车辆运动或设置自启动。
- 最小审查：本地结构检查及 3 个同步单测通过；串口 COLCON_IGNORE 保留。更新部署说明和 AGENTS.md。真实人体感知未实现，此次通过的是框架运行检查。

## 2026-09-14：方案A分段联调与错误日志

- 3个Sol子代理分别核查相机、SDK、实现独立适配器。深度实机收到345帧640×480/16UC1和344条内参。SDK main报0x50000a19授权无效，用户待找厂商确认。错误摘录已保存，未包含授权密钥。
- 新增bodyreader_msg、bodylist_adapter与测试，Jetson五包编译24秒成功；5个逻辑单测、合成ROS状态测试和原A/B/demo回归通过。第一次合成ROS测试发现固定6人体数组赋值错误，修正测试后通过。
- Foxglove依赖经Mac镜像下载再传Jetson，SHA256核对apt元数据成功；用户目录解包运行，无系统sudo改动。本地代理7897未监听。桥接首次旧协议探针400，核对库内协议后foxglove.sdk.v1返回101，通过握手，未验收客户端布局。
- 所有本轮硬件/适配/桥接测试已退出，未启动底盘或新增自启动。更新AGENTS、方案、部署和联调文档；最小审查为结构检查、shell语法、逻辑测试与实机合成ROS回归；真实骨架仍受授权阻塞。

## 2026-09-14：方案 A 人体实测复测

- 用户在相机前重测，单独运行 bodyreader/main 40 秒：1004 条 Bodylist 中 707 条检测到 1 人，ID 93；有效质心 707 条、有效关节 706 条，最大 19 关节，叉腰判定 1 帧。深度质心 Z 约 0.99–1.18 m。
- SDK 仍输出 Invalid Orbbec Body Tracking license（本轮 0x50000719），但真实人体骨架、ID 与质心已输出；将其从“当前功能硬阻塞”修正为待厂商说明的异常/授权提示。未对长期授权或部署合规性作推断。
- 测试停止后无 bodyreader 进程；未启动下位机、bodydata_process、follower 或任何车辆控制。

## 2026-09-14：方案 A Foxglove 可视化链路

- 新增标准 Marker 输出：bodylist_adapter 对有效锁定目标发布 `/perception/target_marker`（绿色球），无有效目标发布 DELETE；Foxglove 可用 Raw Messages、Plot 和 3D 面板，不需要自定义插件。
- 新增手动启动脚本 `run_astra_foxglove.sh`，只启动 bodyreader/main、bodylist_adapter、Bridge；各子进程使用独立进程组，脚本收到结束信号时清理整组。默认只开骨架流，避免当前已观察到的 RGB+骨架同时启用时 Bodylist 不出数据的问题。未设置自启动。
- 本机8765被无关服务占用，因此新增 `open_foxglove_tunnel.sh`，使用 Mac 127.0.0.1:8766 → Jetson 127.0.0.1:8765。端到端 `foxglove.sdk.v1` WebSocket握手返回101。
- Jetson重新编译5个包（7.87秒）。合成ROS测试验证目标 Marker ADD/DELETE、状态与无 cmd_vel；真实运行链路8秒收到242条 Bodylist和238条 TargetState，当前无人时为 SEARCHING。初次进程清理只终止了 ros2 包装器，留下4个厂商SDK子进程；已精确停止这些本轮残留，启动脚本改为 setsid 进程组，后续清理覆盖子进程。
- 最小审查：Python结构检查、三个脚本bash语法、Jetson编译、合成ROS适配测试、真实Bodylist→TargetState计数与Mac隧道握手通过。Foxglove桌面客户端面板及真人 TRACKING/3D Marker待用户站入画面并叉腰后验收。

- 后续在线复核：5 秒收到153条 Bodylist、119条 TargetState；30 秒可视化状态监测在无人画面时收到 SEARCHING 894 条、Marker DELETE 890 条，符合未锁定语义。Mac 8766 隧道握手成功；Foxglove Desktop 的自动深链接未产生 Bridge 客户端连接记录，需在应用中手动选择 Foxglove WebSocket 并填写 `ws://localhost:8766` 后完成面板验收。

## 用户在场骨架测试（2026-09-14 17:17）

用户确认已就位后，从SDK lib工作目录单独运行main，关闭RGB，隔离ROS域182。40秒测试窗口收到1005条Bodylist，positive_frames=0、max_count=0、IDs为空、有效质心和叉腰均0。启动仍报0x50000739 Invalid Orbbec Body Tracking license（与上一轮错误码不同，文字相同）。当前未识别到人体；不能单凭结果把原因确定为授权，仍需核对深度视野、SDK配置与厂商指定程序。退出阶段另有ROS publisher析构错误，应与识别失败分开看。测试已停止，底盘未启动。

## 2026-09-14：继续打通 Foxglove

- 复核 Jetson bridge 监听 127.0.0.1:8765 并广播 target_state、target_marker、bodylist；Mac 8766 隧道可达。
- Foxglove 当前界面显示“没有数据源”，bridge 日志显示客户端曾连接后被重置；README 已补充重新连接与两端检查命令。
- 尚未完成真人 TRACKING/3D Marker 最终画面验收。

## 2026-09-14：补齐 SSH ROS 小车数据源

- 新增 `foxglove/ssh-ros-datasource.json`，明确 Foxglove WebSocket、`roscar-wifi` SSH、远端 8765、本地 8766、ROS 域 182 和布局文件。
- 新增 `scripts/connect_foxglove_roscar.sh`，可重复建立或复用 SSH 隧道并输出 Foxglove 连接地址。
- 验证 JSON、Shell 语法及现有 8766 隧道复用成功。配置已写入本地仓库，未发布到外部服务或远端 Git。

## 2026-09-14：迁入示范语音模块，暂不启用

- 用户要求迁入项目示范中的语音代码。原样复制 `wheeltec_mic`（含 `wheeltec_mic_msg` 与 `wheeltec_mic_ros2`）、`wheeltec_mic_aiui`、`tts_make_ros2` 到 `ros2_ws/src/`。
- 保留语音识别、唤醒、命令识别、AIUI、TTS、讯飞 ASR/TTS 资源、原生库和反馈 WAV；排除 `.git`、Python 缓存以及构建产物。迁入规模约 420 MB。
- 三个顶层包新增 `COLCON_IGNORE`，因此默认结构检查和 `colcon build --base-paths src` 仍只覆盖主动感知包；未接入 `perception_bringup`，不启动 `/dev/wheeltec_mic`、ALSA 声卡、`cmd_vel` 或车辆控制。
- 依赖与风险：需要实际 M2/M07/NEW_M2 麦克风、串口别名、声卡名称、ALSA/采样率库、厂商动态库和讯飞/AIUI 配置；当前仅完成文件迁入，未编译、未连接硬件、未做语音识别或 TTS 实测。
- 最小审查：迁入目录无嵌套 `.git` 或 Python 缓存；`scripts/check_project.py` 已调整为跳过带 `COLCON_IGNORE` 的包；待运行结构检查确认其余项目完整性。

## 2026-09-14：尝试接入 RGB 与检测框可视化

- 启动脚本改为 `RGB_STREAM` 可配置，默认 true；Jetson 已部署并重启验证。
- `bodyreader` 当前声明 `/image_raw` 为 `sensor_msgs/msg/Image`，但实测无图像帧；同时 RGB 开启后 `/bodylist` 也未发布，符合此前 RGB+骨架冲突现象。不能把空话题描述为摄像头图像已打通。
- `bodylist_adapter` 新增 `/perception/detection_box` 3D CUBE Marker，代表目标人体的近似三维体积；明确不是经过标定的二维图像检测框。
- Foxglove 布局增加 `/image_raw` Image 面板，并把无效的 `3D Panel` 修正为 `3D`，同时显示目标球和检测体积框。
- Jetson 适配器编译成功；当前剩余阻塞是厂商 bodyreader 的 RGB/骨架并发输出，需要继续核对相机驱动或厂商参数。

## 2026-09-14：增加独立 Astra 相机入口

- 按“本地修改后再同步远程”执行：本地新增 `scripts/run_astra_camera.sh`，同步前完成 Shell/JSON 检查，再部署到 Jetson。
- Jetson 已确认存在 `astra_camera astra_camera_node`，能识别 ASTRA S（USB 2bc5:0402，序列号 17121710036）。短时测试显示驱动默认 depth/IR/color 均未启用，且与 bodyreader 并行会发生 Resource busy；尚未把该节点并入主启动脚本。
- 当前图像链路仍未完成：需要继续确定厂商驱动的正确启流参数或使用其 launch/config；不能把空 `/image_raw` 话题当作图像已发布。

## 2026-09-14：掩码与检测框可视化桥接

- 本地新增 bodylist_adapter 的 `/perception/body_mask_image`，将 SDK `/body/mask` 的 640x480 int32 掩码转换为 `sensor_msgs/Image` mono8；检测体积框继续发布 `/perception/detection_box`。
- Foxglove 布局图像面板改为 `/perception/body_mask_image`，不再依赖空的 `/image_raw`。
- 本地 Python/JSON 检查通过，按约定同步到 Jetson，`astra_body_adapter` 原生 Humble 编译通过。
- 已启动远程骨架链路；本轮 `ros2 topic list` 查询受到远端 ROS CLI daemon `!rclpy.ok()` 异常影响，需下一轮清理 daemon 后补做掩码频率验证。未修改厂商 SDK。

## 2026-09-14 20:12：修复 Foxglove 断连及掩码零输出

- 断连证据：Mac 8766 没有监听，小车 bridge 仍监听 127.0.0.1:8765。运行 scripts/connect_foxglove_roscar.sh 重建隧道，Foxglove 自动恢复，问题提示清空，目标消息刷新。
- 补齐客户端空白 Raw Messages 面板为 /bodylist；随后界面图像主题已选择 /perception/body_mask_image，但仍等待帧。直接 rclpy 采样避开 CLI daemon：5 秒原始 mask 154 条、Bodylist 153 条、TargetState 148 条，图像 0 条。
- 根因：Maskdata.msg 固定 int32[76800]，厂商 output_body_mask 对 640×480 SDK 掩码横纵各抽样 2 倍，实际为 320×240。适配器旧长度检查为 640×480，静默丢弃每帧。修正长度、width、height、step 为实际尺寸，未修改厂商代码。
- 本地语法检查后同步该 Python 文件；Jetson 原生 Humble 编译 astra_body_adapter 成功（3.59 秒）。重启原感知链路时 SDK PID 5947 未响应 TERM，核对后 KILL 清理，以 RGB_STREAM=false 重新手动启动。未启动底盘或设置自启动。
- 最小审查：核对消息定义与厂商采样循环；修复后 6 秒收到原始 mask 178、图像 164、Bodylist 178、TargetState 166 条。断言图像为 320×240/mono8、step 320、76800 字节通过。Foxglove 实际画面无连接错误/等待图像提示，显示黑色掩码，两个原始消息面板持续刷新。当前人数 0、前景像素 0、SEARCHING；尚未验收真人轮廓与锁定。

## 2026-09-14 20:16：改用小车 Wi-Fi 地址直连 Foxglove

- 按用户要求取消 localhost 作为主连接方式。`run_foxglove.sh` 默认监听 `0.0.0.0:8765`，数据源更新为 `ws://192.168.1.240:8765`；`connect_foxglove_roscar.sh` 改为检查 Wi-Fi 直连，不再自动建立隧道。原隧道脚本保留为异网备用。
- 本地 Shell、JSON、diff 检查通过后同步小车并重启感知链路，未启底盘。Jetson `ss` 实测监听 `0.0.0.0:8765`；Mac 到 `192.168.1.240:8765` 的 TCP 连接成功，`foxglove.sdk.v1` 握手返回 HTTP 101，Bridge 日志登记客户端来源 `192.168.1.238`。
- 直连仅适用于 Mac 与小车位于当前同一 Wi-Fi，且 8765 可被该局域网内设备访问。未设置自启动或公网转发。

## 2026-09-14：方案 A 真人锁定验收未通过

- 用户发出“开始”后采样 20 秒：Bodylist 521 帧且全部检测到人体；人体掩码 528 帧且全部有前景，说明相机、SDK 人体分割、适配器和 ROS 链路在线。
- 窗口内观测到人体 ID 135、237，但叉腰判定没有触发；适配器继续保留旧锁定 ID 96。554 条 TargetState 全为 LOST，`position_valid` 始终 false，距离/偏角无有效值，目标球与检测体积框均无 ADD。
- 随后的 6 秒关节诊断窗口已无人，因此没有取得失败条件的关节样本。本次不能判定具体是哪一项姿势阈值未满足。下一轮需人在画面中保持双手叉腰，同时实时统计六项厂商姿势条件。
- 最小审查：计数、状态转换和 Marker 语义互相一致；未修改算法、未启底盘。本次结果证明检测与掩码链路正常，不代表目标锁定验收通过。单人窗口出现两个 SDK ID 也需在后续稳定性测试中复核。

## 2026-09-14：方案 A 真人锁定复测通过

- 用户再次保持叉腰后采样 15 秒。SDK 人体 ID 41 共 404 帧，其中 33 帧同时满足厂商六项叉腰阈值；约第 1.93 秒适配器从旧目标切换并进入 TRACKING。
- 采到 363 条 TRACKING，全部 `position_valid=true`；水平距离范围约 0.865–1.264 m，偏角范围约 -0.140–0.007 rad。`/perception/target_marker` 和 `/perception/detection_box` 各收到 363 条 ADD，统一状态、数值和可视化 Marker 一致。
- Foxglove 客户端现场可见 `status=2`、`target_id=41`、`position_valid=true`、人体掩码、距离/偏角曲线和 3D 面板。客户端当前标签仍是可用的旧 localhost 隧道地址；小车 Wi-Fi 直连已另行完成 TCP 与 WebSocket 101 验证，用户表示自行把 Foxglove 地址改为 `ws://192.168.1.240:8765`。
- 最小审查：检查状态转换时间、有效位置计数、数值范围、两个 Marker ADD 计数及 Foxglove 实际消息，互相吻合。未启动底盘、控制节点或自启动。下一阶段可将已验证的适配器接入正式 `route:=astra`，同时保留后续 ID 稳定性、多人与遮挡测试。

## 2026-09-14：正式接入 route:=astra

- `perception_bringup/perception.launch.py` 的 astra route 从 NOT_READY 占位入口切换为实测 `bodylist_adapter`。默认 route 仍为 yolo，且 yolo 继续明确报告 NOT_READY；demo 仍需显式选择并标记模拟数据。
- `scripts/run_astra_foxglove.sh` 改为通过正式 `ros2 launch perception_bringup ... route:=astra` 启动适配器。厂商 bodyreader 和 Bridge 仍由脚本单独管理，不包含 bodydata_process、follower、底盘或 `/cmd_vel`。
- 补齐 astra_body_adapter 的 sensor_msgs 运行依赖及包说明。合成适配测试改为从正式 route 启动；路由回归现在要求 astra 无输入时为 STALE、yolo 为 NOT_READY。测试停止改为只向 launch 父进程发 SIGINT，避免父子同时收到信号造成清理 traceback。
- 启动脚本清理逻辑增加 TERM 后最多 3 秒等待和进程组 KILL 兜底。原因是厂商 bodyreader 实测可能不响应 TERM；该兜底仅作用于本脚本创建并记录的三个独立进程组。
- 本地检查：项目结构、5 个纯逻辑单测、Shell/JSON、SVG 解析和 diff whitespace 全部通过。方案主文档、README、接口、架构、路线图、包说明和课程设计阶段描述已更新；方案 A SVG 状态同步，并重新导出 5780×3800 两方案对比 PNG，视觉审查无裁切或重叠。
- Jetson 原生 Humble 编译 astra_body_adapter、perception_bringup 成功（两包 6.79 秒）。隔离域合成正式 A route 状态机/单位/Marker/无 cmd_vel 测试通过；A/B/demo 路由回归与非法 route 拒绝通过，第二轮退出干净。
- 当前在线链路已用正式 route 重启：进程命令包含 `route:=astra with_foxglove:=false`，Bridge 监听 0.0.0.0:8765。无人画面 6 秒收到 108 条 Bodylist、147 条 SEARCHING，`/cmd_vel` 不存在，证明正式入口正在消费真实上游而不是 demo。此前真人 TRACKING 验收无需重复冒充本轮结果；重启后目标锁定状态已清空，下一次需重新叉腰。

## 2026-09-14：放宽叉腰锁定判定

- 用户要求叉腰更容易触发。默认三项空间阈值从厂商等价的 50/100/50 mm 改为 20/160/20 mm：手高于脊柱基点最小值、手肩最大横向差、肩高手最小值。
- 增加逐人体短窗口投票：最近 10 帧中满足 3 帧才锁定或切换，替代单帧触发。人体 ID 离开当前 Bodylist 时清除其未完成历史，避免带着旧票数重新出现。空间阈值、窗口和票数均通过正式 astra launch 参数暴露，并验证非负阈值及 `1 <= min_votes <= window_frames`。
- 新增宽松姿势通过、原严格姿势不通过、孤立单帧不锁定测试；原锁定、切换、丢失、单位和无效质心测试适配投票逻辑。本地 7 个逻辑测试、结构检查、Python 编译和 diff 检查通过。
- 代码同步 Jetson 后，astra_body_adapter 与 perception_bringup 原生 Humble 编译成功（两包 5.61 秒）。Jetson 7 个逻辑测试和正式 route 合成测试通过；运行日志显示 `akimbo requires 3/10 matching frames`，状态机、Marker、单位、未知时间戳和无 `/cmd_vel` 均通过。
- 准备重启在线链路时，小车 Wi-Fi `192.168.1.240` 突然无响应，网线 `192.168.100.2` 也超时；SSH、ICMP 和 8765 均不可达。新代码已安装到 Jetson，但本轮尚未确认在线常驻进程重启并加载新参数，不能把合成测试描述为真人宽松手势验收。
- 用户确认小车没电，后续停止网络重试，改做本机离线验证。扩充 `scripts/test_container.sh`，让 Linux ARM64 ROS 2 Humble 容器在五包编译后依次运行 7 个姿势逻辑测试、正式 A route 合成状态机测试、A/B/demo 路由回归和非法 route 拒绝。五包 8.68 秒编译成功，全部测试通过，进程退出干净；完整日志保存于 `artifacts/humble-test.log`。这证明 ARM64 Humble 软件构建与合成消息行为，不替代小车上电后的真人宽松手势验证。

## 2026-09-14：打包物理串口资料

- 新增 `docs/物理串口协议说明.md`，逐字节整理速度、回充、安全、灯带、机械臂发送帧，以及基础状态、超声波、回充接收帧，并列出对应 ROS 话题、换算单位和人体跟随接口边界。
- 生成 `artifacts/ROSCAR-物理串口资料-20260914.zip`，包含说明、完整 `chassis_vendor` 迁入源码与 SHA-256 清单，不包含密码、代理配置或运行日志。
- 静态审查确认当前感知启动脚本没有打开 `/dev/wheeltec_controller` 或发布 `/cmd_vel`。另发现厂商安全新协议路径的帧尾赋值被同行注释吞掉，机械臂回调初始化 10 字节但按 11 字节发送；仅记录问题，未擅自修改原样迁入代码。
- 本轮只做资料整理、压缩包完整性和哈希验证；底盘包仍受 `COLCON_IGNORE` 隔离，未编译、未连接小车、未发送串口数据。

## 2026-09-14：核对 R550 C30D 2.0 STM32 固件

- 只读解包检查用户提供的 `R550_C30D(2.0)_Mini小车STM32源码_GMR编码器_2026.08.21.zip`；SHA-256 为 `e7b578c913104e3622bb8f16e4391d65b3fdfa10007b4f03fc98649b407f1910`。
- 工程目标为 STM32F407ZG，使用 FreeRTOS；包含四路正交编码器接口、GMR 对应参数、R550/V550 麦轮及四驱车型参数。固件按电位器 ADC 选择车型，并在 OLED 显示 Mec、4WD、MecV 或 4WDV。
- 与 ROS 2 `turn_on_wheeltec_robot` 对照确认基础链路匹配：115200；上位机发送 11 字节 `0x7B ... BCC 0x7D`；STM32 回传 24 字节速度、IMU、电压帧；多字节数高位在前；BCC 为逐字节异或。
- 因此该包是 R550 + C30D 2.0 + GMR 编码器组合的对应下位机固件候选。尚未读取实物板卡、OLED 车型或串口回传，不能把静态匹配描述为已烧录或实车确认。
- 扩展差异：该 STM32 包未检出 ROS 驱动中安全设置 `0xB0/0xB1` 和机械臂 `0xAA/0xBB` 的解析路径；后续只先采用已对上的基础速度/状态协议。

## 2026-09-14：讯飞 WebAPI + DeepSeek 语音链路

- 放弃依赖缺失 AIUI 配置和厂商闭源库的主链，新增独立 `xfyun_speech`、`deepseek_ros2`、`voice_command_router` 三包。链路为讯飞流式 IAT → `/voice/asr_text` → DeepSeek Chat Completions → `/voice/assistant_text`，另保留默认不启动的 TTS 和硬件适配入口。
- DeepSeek 只声明 `buzz(duration_ms)` 一个工具，工具 JSON 还需路由节点做名称、字段、请求 ID 和 100--2000 ms 范围校验；不发布 `cmd_vel`。用户确认蜂鸣器由下位机控制，故硬件实现降级为后续任务，本轮不猜 GPIO 或串口协议。
- SSH 复核 Orin 上 `python3-websocket` 1.9.0、`arecord`/`aplay` 可用。XFM-DP-V0.0.18 声卡以 16 kHz、S16_LE、单声道录制 3 秒成功，48000 帧，RMS 993、峰值 8055；默认采集设备更新为 `plughw:CARD=XFMDPV0018,DEV=0`。板子直连 DeepSeek 与讯飞端点的 TLS 均成功，未带凭据返回预期 HTTP 401。
- 三包部署至 `/home/wheeltec/ROSCAR/ros2_ws/src`，Orin 原生 Humble `colcon build --packages-select deepseek_ros2 voice_command_router xfyun_speech --symlink-install` 成功。启动后可见 `/xfyun_asr`、`/voice_command_router`、`/deepseek_chat`；默认无 TTS、无蜂鸣器节点。注入测试文本后在缺少密钥时明确报错，未生成硬件命令；修复重复 shutdown 后三个节点均干净退出。
- 新增 `scripts/run_voice_assistant.sh`，从板子私有 `~/.config/roscar/voice.env` 读取四项凭据，缺项时只报告变量名、不打印内容。模板与凭据文件权限为 0600；修复 ROS Humble `setup.bash` 与 nounset 不兼容后可正常启动。
- 首次静音测试暴露误触发：环境底噪 150 个 40 ms 帧的 RMS 中位数 1041、P95 1522、峰值 2441，旧阈值 500 会把底噪当语音。阈值提高到 2800，要求连续 160 ms 超阈值；本地 VAD 未确认语音时，即使讯飞返回“批评”等噪声文本也丢弃，不发布 `/voice/asr_text`，因而不会调用 DeepSeek。
- 真实 API 验证通过：文本注入得到 DeepSeek 精确回答“DeepSeek联调成功”；随后用户真人说话，讯飞发布“问一下你自己请介绍一下，你自己先介绍一下你自己。”，DeepSeek 返回语义正确的中文自我介绍。ASR 文本存在少量重复，后续可继续做阵列参数与标点优化，但端到端链路已成立。
- 最小审查：13 个协议、客户端和命令校验单测通过；8 包/58 个 Python 文件结构检查通过；启动节点、话题/服务、静音抑制、真人 IAT、DeepSeek 回答和干净退出已在 Orin 验证。TTS、蜂鸣器、下位机和车辆运动均未启动。

### 嘈杂环境唤醒与回答文件

- 用户说明麦克风藏在车内且环境嘈杂，不采用灯光提示。单独启动厂商 `wheeltec_mic` 串口节点后，“小微小微”硬件唤醒成功并给出方向 73°/87°；唤醒后停约 1 秒再提问可完成 IAT 与 DeepSeek 问答。
- 厂商源码会在较宽泛的 AIUI 事件分支提前发布 `/awake_flag`，因此 ASR 改为默认禁用该原始订阅，只接受精确 `/voice_words = 小车唤醒` 作为可信硬件唤醒。可信唤醒后接受讯飞的低音量文本；手动 `/voice/start_listening` 仍受连续 160 ms 本地 VAD 约束，兼顾嘈杂环境与远程静音测试。
- `run_voice_assistant.sh` 现自动叠加厂商工作区，并只启动 `wheeltec_mic_ros2/wheeltec_mic` 串口唤醒可执行程序；没有启动 `voice_control`、离线命令、反馈 WAV、灯光、蜂鸣器或车辆运动。
- DeepSeek 节点新增追加式 UTF-8 JSONL 输出 `/home/wheeltec/ROSCAR/logs/deepseek_responses.jsonl`，每行仅含 UTC `timestamp` 和 `answer`。实机文本注入得到 `{"answer":"文件输出成功"}` 并成功落盘；ROS `/voice/assistant_text` 保持不变。相关单测总数增至 14 个并全部通过，结构检查为 8 包/60 个 Python 文件。
## 2026-09-15：方案 A 一键启动入口

- 新增 Jetson 端 `scripts/route_a.sh`，默认 `start`，支持 `stop`、`restart`、`status`、`logs`；后台管理 `run_astra_foxglove.sh`，记录监督 PID 和日志，重复执行 start 不会重复拉起已记录实例。
- 新增 Mac 端 `scripts/route_a_remote.sh`，默认通过 SSH 别名 `roscar-wifi` 调用 Jetson 入口；新增可双击的根目录 `启动方案A.command`，启动成功后打开 Foxglove 并显示 `ws://192.168.1.240:8765`。
- `run_astra_foxglove.sh` 默认改为 `RGB_STREAM=false`，与 ASTRA S 上已验证的骨架流配置一致；就绪信息补齐目标框和人体掩码话题。
- 所有入口只启动 bodyreader、正式 astra route 和 Foxglove Bridge，不启动底盘、跟随控制器或 `/cmd_vel`。
- 小车仍处于离线状态。本轮完成 Bash 语法、ShellCheck、非法命令拒绝、模拟启动/重复启动/状态/日志/停止、POSIX 远端命令模拟和项目结构检查；尚未在 Jetson 或真实相机上运行新入口。

## 2026-09-15：方案 A 开机自启

- 新增 `deploy/systemd/roscar-route-a.service`，以 `wheeltec` 用户从 `/home/wheeltec/ROSCAR` 前台运行现有方案 A 组合入口；等待网络上线，骨架、适配器或 Bridge 任一进程异常退出时清理整组，5 秒后重启，systemd 按控制组停止全部子进程。
- 新增 `scripts/install_route_a_autostart.sh`，提供 `install`、`remove`、`status`、`logs`；安装时先停止已有手动实例，避免两套进程争抢相机，再执行 daemon-reload 和 enable --now。
- `route_a.sh` 会识别正在运行的 `roscar-route-a.service`，避免双击或远程 start 重复拉起另一套进程；服务日志改从 journal 读取。
- 服务保持 `ROS_DOMAIN_ID=182`、`RGB_STREAM=false`，不启动底盘或 `/cmd_vel`。安装前已完成离线语法、ShellCheck、systemd 单元结构和模拟安装检查。
- 用户随后要求直接执行。小车 `192.168.1.240:22` 恢复可达；首次同步发现白名单未包含 `deploy/systemd/`，补充后再次同步成功，并将服务安装到 `/etc/systemd/system/roscar-route-a.service`。
- 在线验收：`UnitFileState=enabled`、`ActiveState=active`、`SubState=running`、`NRestarts=0`；bodyreader、正式 astra adapter、foxglove_bridge 均在服务 cgroup 内，8765 在 Jetson 监听且 Mac TCP 检查成功。
- ROS 域 182 中发现 `/bodylist` 和五个预期感知话题；抽样 `TargetState` 为 `source=astra`、`is_simulated=false`、SEARCHING（等待叉腰），并确认 `/cmd_vel` 不存在。没有为了验收重启或断电小车，开机自动拉起仅由 systemd enabled 状态确认，待自然重启时再观察一次。

## 2026-09-15：接入低速 Astra 人体跟随

- 用户明确暂不增加避障，先实现朝被锁定人体运动。复用厂商 `wheeltec_robot_node` 的 `/cmd_vel` -> 11 字节 UART3 链路，不修改 STM32 固件或复制串口协议。
- `astra_body_adapter` 新增 `person_follower`：订阅 `/perception/target_state`，以20 Hz发布 `/cmd_vel`。默认 `enabled=false`；只在 TRACKING、`position_valid=true`、距离/偏角有限且消息年龄不超过 0.5 秒时运动。
- 控制默认保持 2.0 m，距离死区 0.15 m，偏角死区 0.08 rad；最高前进 0.15 m/s，最高转向 0.5 rad/s，偏角超过 0.6 rad 时原地转向，人过近时停车而不倒车。目标无效、丢失、超时、非有限或非正距离均持续发零速度。
- 按 TDD 先观察缺少实现、参数校验和非正距离测试失败，再实现最小修正。Jetson 上 `astra_body_adapter` 构建成功，原7项锁定测试加新14项控制测试，共21项全部通过。
- 在 Jetson 以临时用户服务启动底盘与跟随节点；验证 `/cmd_vel` 为1个发布者到1个订阅者、禁用/SEARCHING 时输出全零。用户确认安全后发10 Hz、1秒、0.15 m/s 直行指令10次，随后发零速度并恢复跟随服务；远程仅能确认指令链，未观测实际位移。
- 当前跟随参数为 `enabled=true`，感知为 SEARCHING，等待叉腰锁定，`/cmd_vel` 实测为零。两个用户服务均非开机持久化；本功能不含避障，且未完成真人跟随验收。
- 最小审查：确认光学 X 向右与 ROS 正角速度方向相反；限速、只前进、大偏角原地转向、动态启用、断流停车和非正距离停车均有直接测试或运行证据。
## 2026-09-15：Foxglove 掩码面板修复

- 用户报告掩码无消息。在线检查确认 systemd 仍为 active、`NRestarts=0`；`/bodylist` 约 29.6 Hz，`/perception/body_mask_image` 约 27.1 Hz，发布链路本身正常。
- Foxglove 已连接 `ws://192.168.1.240:8765`，TargetState 持续更新，但 Image 面板“主题”为空且掩码发布者订阅数为 0。将主题设为 `/perception/body_mask_image` 后等待提示消失、图像开始显示，foxglove_bridge 订阅数变为 1。
- 当前读取 `Bodylist.count=0`，因此掩码为黑色，含义是没有人体前景而非没有消息。
- 当前 Foxglove 工作配置显示图像主题存于 `imageMode.imageTopic`；仓库 `foxglove/astra-layout.json` 已补该字段并保留旧 `topic` 字段，避免新电脑再次导入后主题为空。

## 2026-09-15：叉腰识别在线诊断与控制节点清理

- 运行参数实查：`akimbo_hand_above_base_min_mm=20.0`、`akimbo_hand_shoulder_max_dx_mm=160.0`、`akimbo_shoulder_above_hand_min_mm=20.0`、窗口 10 帧、最少 3 票；叉腰识别已开启且使用放宽值。
- 当场 `/bodylist` 抽样 `count=0`，TargetState 为 SEARCHING。SDK 当前没有输出人体及关节，因此未进入叉腰几何条件判断；现有日志不记录每帧 count/关节条件，不能从日志还原用户“刚才”的具体手位差值。
- 安全复核发现两个不属于方案 A systemd cgroup 的独立手动进程：厂商 `base_serial.launch.py`/`wheeltec_robot_node` 与 `person_follower(enabled=true)`；当时 `/cmd_vel` 有 1 个发布者和 1 个订阅者，存在锁定后驱动车辆的可能。
- 已向两个启动父进程发送 TERM。刷新 ROS 发现后只剩 `/main`、`/perception/astra_bodylist_adapter`、`/foxglove_bridge`，`/cmd_vel` 返回 Unknown topic，方案 A systemd 服务仍为 active。未改动底盘固件或自启服务。

## 2026-09-15：恢复原始叉腰条件并复查骨架

- 按用户要求将默认叉腰条件从放宽值恢复为厂商等价值：手高于脊柱基点 50 mm、手肩横差小于 100 mm、肩高于手 50 mm；投票窗口恢复为 1 帧 1 票，即单帧满足立即锁定。
- 同步更新 `AkimboConfig`、ROS 节点参数默认值、正式 astra launch、两包 README、主方案文档和逻辑测试。保留通用投票实现，后续仍可通过 launch 参数调整。
- 本机 7 个叉腰/状态机 unittest 通过，Python 语法和项目结构检查通过。Jetson 原生 Humble `astra_body_adapter`、`perception_bringup` 两包编译成功；`colcon test` 未注册测试、实际为 0 项，因此另行直接运行 unittest，共 21 项通过，其中叉腰状态机 7 项。
- 重启 `roscar-route-a.service` 后实查参数为 50.0、100.0、50.0、1、1；服务 active、`NRestarts=0`，仅保留 A 方案三节点，`/cmd_vel` 不存在。
- 骨架问题未随阈值回退改变：15 秒收到 388 帧 Bodylist，positive=0、max_count=0。USB 正常枚举 `2bc5:0402 ASTRA S`，仅 bodyreader 相关进程占用相机；SDK 启动记录 `0x500007c9 Invalid Orbbec Body Tracking license`。历史实测中同类授权提示未阻止骨架输出，因此目前记录为关联异常，不能在没有进一步复测的情况下认定为唯一根因。
- 用户现场再次执行叉腰，使用临时只读订阅器连续监视两轮各 60 秒。第一轮 `frames=1785、body_positive=365、max_count=1`，观察到 ID 161、3；此前目标 ID 210 已锁定但人体消失后为 LOST。第二轮 `frames=1757、body_positive=641、max_count=1`，观察到 ID 171，仍未重新 TRACKING。
- 有人体的帧中，双手高于脊柱基点多数满足；手肩横差多次超过原始 100 mm，尤其初始右侧约 148～278 mm；更主要的是 `shoulder.y-hand.y` 经常为负值，SDK 将一只或两只手估计在肩膀上方，未满足肩高手 50 mm。后段横差改善到约 16～86 mm，但右侧肩高手仍约 -36～-110 mm。
- 现场结论：叉腰逻辑开启且参数生效，未锁定由人体仅在约 20%～36% 帧出现、ID 从 210 跳到 161/3/171，以及关节高度条件不满足共同造成。临时监视器不发布任何 ROS 话题或控制命令，测试结束后清理。

## 2026-09-15：方案 B 本地实现（codex/route-b）

- 用户要求开始 B 后澄清先在本机补齐方案与代码。本轮新增真实 YOLO11n/ByteTrack 后端、配准 RGB-D 输入校验、中央目标显式锁定/释放、epoch 隔离、躯干稳健测距，以及 TargetState、检测框图像、目标球输出。
- 默认模型为空且配准开关关闭时继续 NOT_READY；只有显式配置本地权重和已验证输入才推理。单任务异步推理避免图像堆积，完成后检查 RGB 与深度采集年龄；失效位置 NaN、Marker DELETE，不保留旧的有效位置。
- 新增 docs/方案B实现与验收.md，维护主方案、README、接口和路线图；图示保留旧方案快照并指明最新实现文档。没有新增任意 ID 服务占位、姿势识别、ReID、位置滤波、相机自启或车辆控制。
- 用户收窄为本机前只读确认小车 CUDA 可用、A active、ASTRA S 存在且无 /dev/video*。远端创建了隔离 .venv-yolo，但应用依赖下载超时退出；A 未停止、未切换服务。此后只操作本机。
- 最小审查覆盖配准显式确认、P 内参/尺寸/frame/时间验证、16UC1 毫米和 32FC1 米换算、异常深度拒绝、断流/失败后的 ID 复用隔离，以及无 cmd_vel 输出。
- 本机 7 项 B 逻辑测试通过。Linux ARM64 ROS 2 Humble 容器的 8 个主动包编译完成（8.58 秒）；7 项 A 逻辑、7 项 B 逻辑、B 合成 RGB-D/服务/状态/Marker 测试、A 合成适配器、14 项语音逻辑、A/B/demo 与非法 route 回归全部通过。A 使用当前恢复后的 50/100/50 mm、1 帧 1 票，未覆盖同期 A 改动。
- 本机 Python 3.12.13 独立环境的 36 个依赖通过兼容性检查；使用 torch 2.6.0、torchvision 0.21.0、Ultralytics 8.3.203 和 OpenCV 4.10.0.84。厂商 yolo11n.pt 的 SHA-256 校验通过，真实 CPU 模型连续两帧空白图推理、ByteTrack 调用和 reset 成功；这不是人体识别率、相机或 Jetson GPU 验收。日志为 artifacts/route-b-humble-test.log 与 artifacts/route-b-model-smoke.log。
- 本轮必要环境已补齐：启动本机 Colima 并构建含 cv_bridge/message_filters/OpenCV 的 Humble 测试镜像；新增可选 yolo_python 解释器参数，避免虚拟环境依赖被 ROS console-script 的系统 shebang 绕过。未将本机 Python 3.12 环境用于 ROS Humble Python 3.10。

## 2026-09-16：同步远端合并结果

- 拉取 origin，将当前 `codex/route-b` 从 `65a68bc` 快进至 `cb0b87a`（`feat: add safe Astra person follower (#2)`），本地 `main` 同步至同一提交。
- 同步前使用 `pre-sync-remote-main-2026-09-16` stash 备份全部已跟踪和未跟踪改动，恢复后保留该备份；工作区仍为未提交状态，未推送。
- 合并 AGENTS.md、WORKLOG.md 与 astra_body_adapter/README.md 三处文档冲突，保留远端控制功能与本地诊断/B 方案记录；README 叉腰默认采用本地已恢复的 50/100/50 mm、1 帧 1 票。
- 最小审查：非冲突本地文件逐字节对比 stash 一致，未跟踪文件完整恢复，无未解决冲突；HEAD、main 与 origin/main 相同。A 锁定及跟随控制 21 项 unittest 通过，git diff --check 通过；本轮未执行 ROS 编译或硬件验收，未操作 Jetson 服务。

## 2026-09-16：分支 a，红色物体跟随与串口闭环（仅本机）

- 用户确认新 A 要实现实际跟随完整链路，自动选择最大红块，但本轮只完成本机。已从干净提交 `909123d` 创建 `a`；包含此前合并 `cb0b87a` 的控制器与已提交 B 实现，未改 B 算法。
- 新增 red_object_tracker：H=0–10/170–179、S≥100、V≥70，形态学去噪、最小面积 0.1%；三帧确认后锁定，位置/重叠关联保持同一红块，单帧丢失立即失效，一秒后重新搜索并生成新 ID。阈值可通过 ROS launch 调整。
- 红块掩码内统计配准深度；验证相同光学 frame、尺寸、CameraInfo.P、时间及深度编码，拒绝空洞/混合深度。发布 `source=red_object` 的 TargetState、标注图、mono8 掩码和目标 Marker。缺少配准确认与输入时 NOT_READY；不启动人体 SDK、不使用模型、不以红块大小猜距离。
- 新增 `route_a.launch.py` 与 `run_red_foxglove.sh`；管理脚本和仓库 systemd 模板切到红色路线。原 astra route 与骨架组合脚本保留，两种组合入口共享运行锁。串口、运动、配准确认默认 false；底盘启用要求显式串口和车型，不能从厂商默认推断实车车型。任一 launch 子进程退出会关闭整组。
- 控制器保留 2 m、0.15 m/s、0.5 rad/s 和不倒车策略；新增 source、非模拟、发布时间/观测时间/测量年龄检查，拒绝重发旧观测，多个目标发布者时发零。原 Astra 仅在明确选择该来源时保留无传感器时间戳的兼容方式。
- 可选 `build_chassis.sh` 复制三个串口包到忽略的独立构建目录，原 COLCON_IGNORE 保留。修改迁入驱动头文件和 wheeltec_robot.cpp，厂商原始目录未改，SOURCE_MANIFEST.json 保留原始哈希作为来源快照。
- 驱动基本 11 字节发送限幅、非有限输入发零，20 Hz 检查命令与 24 字节回传，任一超过 0.5 秒或 cmd_vel 发布者数量不是一个时清除缓存并发零。串口设备路径加进程锁；读取超时从两秒改为 20 ms，检查实际返回字节数，滑动定长/帧尾/BCC 解析支持坏帧重新同步。I/O 异常退出且不重放旧速度，退出只发基本停车帧，不注册机械臂/回充/灯光/安全扩展命令。
- 新增 Foxglove `red-layout.json`，展示标注图、掩码、目标状态与位置、速度命令、里程计和电压；3D 坐标系需选实际相机光学 frame。本轮仅验证 JSON 结构，没有连接 Foxglove 客户端或相机。
- 最终容器验证：Linux ARM64 ROS 2 Humble，9 个主动包编译 7.38 秒；3 个串口包独立构建 12.5 秒。7 个红色逻辑、25 个 A 锁定/控制/新鲜度、7 个 B 逻辑及 14 个语音测试全部通过（合计 53 项）。保留原厂 serial 的 signedness/unused 编译警告，未将警告写成失败或零警告。
- 真实 C++ wheeltec_robot_node 使用伪终端：验证正负速度、限幅、BCC、24 字节里程计/IMU/电压、坏帧/分片恢复、指令与回传超时停车、多个速度发布者停车、重复打开拒绝；合成 RGB-D 经真实红色节点→跟随器→驱动产生串口帧，并验证深度单位、失效/丢失/重锁、过期/错 frame/不同步以及重发旧观测停车。
- 新 A launch 默认无 bodylist/cmd_vel/odom、非法运动使能拒绝、串口打开失败后整组退出均通过。原 A 合成适配器、B 合成推理、A/B/red/demo/非法 route 回归通过。完整日志为 `artifacts/route-a-red-test-final.log`；同步边界 3 项测试、Python/JSON 项目结构、Bash 语法、ShellCheck（仅排除外部 ROS source 无法读取的 SC1091）、git diff --check 通过。
- 最小审查：默认无控制节点；真实来源与模拟输入测试边界明确；旧观测不能因状态重发恢复运动；原始厂商清单与本地补丁区分；文档同步说明历史底盘链路已运行、随后曾停止控制，以及本轮未核对在线部署。未 SSH、未同步 Jetson、未安装服务、未做实车运动；相机彩色流/配准、车型和真实收发、STM32 断线保护及现场跟随仍待后续验收。

## 2026-09-16：红色检测原始/画框视频与 Foxglove

- 解释运动默认关闭来自已确认方案：with_chassis=false 不启动驱动和控制器；显式开底盘后 motion_enabled 仍默认 false。用户本轮没有要求修改运动默认值，因此保留。
- 新增 `/perception/color_image` 原样转发彩色帧；RGB 回调独立输出 `/perception/detections_image` 和 red_mask_image，不依赖深度/CameraInfo/配准。黄色框为检测候选，同帧配准跟踪及深度有效时可显示绿色目标框；视频可见不等于位置有效或运动使能。
- Foxglove red-layout 顶部并排原始视频和检测框视频，下方保留掩码、目标与底盘面板；同步更新接口、Foxglove README 和方案文档。
- 新增 RGB-only ROS 检查，验证原始像素不变、原图/框图 header 匹配、黄色检测框实际存在，无深度时 NOT_READY 且无 cmd_vel。最小审查包含布局面板引用、Python 项目结构与 diff 检查；ARM64 Humble 构建、原有逻辑及真实驱动伪串口/红色闭环回归日志为 artifacts/route-a-video-test.log。本轮未部署小车，未在在线 Foxglove 中导入布局，真实视频仍需相机彩色话题。

## 2026-09-16：更新红色方案 A 一键启动脚本

- Mac 双击入口显示红色目标路线、上下位机开关边界；成功后打开 Foxglove，给出 red-layout 的本地绝对路径及原始/画框视频话题，提示彩色相机输入仍需发布。
- remote 入口检查新版 runner 和 manager；manager 检查已运行 systemd 的 ExecStart，旧骨架服务不能被误报为新红色路线。runner 明确区分进程启动与视频输入就绪，输出串口/运动/配准配置。
- 最小审查及验证：四个脚本 Bash 语法、ShellCheck（排除外部 ROS source SC1091）、git diff --check 通过；临时假 SSH/systemctl 验证旧部署拒绝、新入口转发及两路话题显示。测试未调用真实 SSH，未部署或启动车辆，未实现下位机实体开关协议。

## 2026-09-16：项目总启动入口

- 新增 scripts/start_project.sh，Jetson 本机一条命令统一启动相机、红色检测/Foxglove、语音助手；语音可通过 WITH_VOICE=false 禁用。复用现有模块，不启动 B 或旧骨架避免重复目标发布者。
- 显式底盘/运动参数、环境/包/凭据文件检查、进程锁、旧 A 服务冲突提示、独立日志、Ctrl-C/子模块退出整组清理。默认不启动车辆；下位机实体开关尚未接入。
- 相机入口改为厂商 astra.launch.xml，固定 camera namespace 和彩色/深度开启，避免裸节点默认话题与新 A 输入不一致；注册开关仅由 DEPTH_REGISTERED 显式传入。测距仍要求实测校正/配准输入，原始相机流首先用于视频检测。
- 最小审查及本机验证：Bash 语法、ShellCheck（排除外部 source SC1091）、help、非法 bool/缺串口车型/不完整运动使能拒绝、diff 检查通过。未在 Mac 安装 Jetson 硬件环境，未 SSH 或部署；相机及整组实机启动尚待验收，不将脚本检查视为硬件运行通过。

## 2026-09-16：低频性能统计与 Foxglove 曲线

- 用户授权补齐系统效率指标，并询问统计对效率的影响。新增 person_interfaces/RuntimeMetrics 及共享 Performance 汇总器，红色/控制节点按一秒实际单调时间窗口发布，不逐帧发送性能消息或刷日志；每类样本上限4096。
- 红色记录实际输入与成功画框输出 FPS、彩色回调耗时、RGB-D 回调耗时、画框输出时观测年龄；控制端记录有效使能周期从采集到速度 publish 的延迟。每项平均/P95，未知/未来时间不采样、无样本 NaN。控制延迟不代表电机响应，回调耗时也不等于纯 HSV 计算时间。
- performance_enabled 默认 true，ROS launch 和 PERFORMANCE_ENABLED 环境变量可显式关闭（重启生效）；关闭时不创建性能定时器/发布者。Foxglove red-layout 增加 FPS、检测耗时、观测与控制延迟三组曲线，同步更新接口与主方案。指标功能不采集 CPU/GPU/内存，资源占用仍需 tegrastats。
- 测试最初发现整数测试样本触发 ROS float64 字段断言，汇总器现统一浮点转换。最终 Linux ARM64 Humble 主动及串口包编译通过；新增指标窗口/均值/P95/非法样本/禁用检查、RGB-only 实际性能输出、有效控制延迟样本均通过，原有红色闭环、A/B/demo/非法 route、语音回归通过。日志 artifacts/performance-test.log。
- 最小审查：计数无同步控制副作用，耗时使用单调计时，延迟限定同一 ROS 时间基准，输入 FPS 不声称为硬件原始 FPS；现有 RGB 与 RGB-D 两条检测路径分别计时，不隐藏重复计算。JSON 面板引用、结构、ShellCheck、diff 检查通过。原未提交空串口参数修复保留，未部署任何代码、未实测 Jetson 性能差异；只给出预期开销较小的判断，没有编造百分比。

## 2026-09-16：在线三维坐标只读检查

- 用户明确授权上车核对，SSH roscar-wifi 成功。实际运行目录 /home/wheeltec/ROSCAR-red，相机硬件2bc5:0402 Astra，厂商相机已开彩色/深度及depth_registration；新A启用配准确认、底盘参数car_mode=mini_akm。这只是读取当前配置，不代表本轮核验实物车型。
- 第一条目标状态为TRACKING但detail=Red target; depth rejected、position_valid=false、XYZ NaN。12秒只读订阅240条状态：182条深度拒绝、31条Registered mask depth有效、21条LOST、6条SEARCHING；随后6秒122条均无有效位置。
- 读取RGB/深度/CameraInfo：640×480、rgb8/16UC1、frame均camera_color_optical_frame；彩色P的fx/fy约570.342，cx319.5、cy239.5。深度P与彩色P相同，但深度K包含NaN。仅相同frame/P不能证明真实像素对齐或测距准确。
- 247次最新图像配对诊断（诊断采样并非message_filters精确同步）：最大红块约x304–364/y247–268，面积约800像素，多数目标区域深度100%为零，全图有效深度约23–24%。偶然有效样本掩码有效率72.7%、中位深度1.107m、计算XYZ约(0.0243,0.0437,1.107)m；该值不是物理精度验收，可能仍受对齐/背景影响。
- 当前person_follower动态enabled=true（启动命令曾为false），240条cmd_vel里5条非零；已明确告知用户深度恢复可能驱动车辆。本轮仅新建临时只读订阅器，结束即退出，未改参数、未发指令、未重启或部署。
- 结论：当前不能稳定发布可确认准确的坐标，主要直接证据是目标ROI缺失深度；下一步需在运动禁用的受控条件下，结合目标材质/距离/现场真值、深度图和标定配准检查。最小审查区分有效坐标、稳定性和绝对精度，未把推测的硬件原因当定论。

## 2026-09-16：红纸板稳定坐标复测

- 用户已放红纸板并要求下一步修复；先关闭当前在线 person_follower enabled（参数设置成功），没有启用或重启任何运动节点。
- 初始坐标有效，随后15秒302条TargetState全部TRACKING、Registered mask depth、position_valid=true，目标ID均red:17；300条Marker ADD，坐标系camera_color_optical_frame。301条cmd_vel全部零。
- 中位XYZ为(0.05039,-0.04548,1.40200)m；X范围0.04548–0.05531m、Y范围-0.04793至-0.04302m，Z该窗口均为1.40200m。观测年龄中位40.7ms、范围24.6–115.8ms。这是观测统计，不是物理精度验证。
- 结论：更换目标后有效深度和坐标已稳定恢复，没有证据需要放宽测距过滤或修改算法。本轮未修改远端源码；已请求镜头到纸板实测距离以判断绝对误差。若Foxglove仍无3D，先检查target_marker与实际光学坐标系。
- 最小审查确认状态/Marker/零速度三者相符。运动保持禁用，待现场验证后再决定是否恢复。

## 2026-09-16：按用户要求恢复跟随使能

- 用户要求打开追踪，按上下文恢复跟随运动。先只读确认 enabled=false、目标red:22 TRACKING/position_valid=true、距离1.402m、偏角0.0184rad、cmd_vel全零。
- 在线设置 /person_follower enabled=true 成功并读回True；随后一条cmd_vel仍全零，符合2m保持距离与当前居中目标。未改控制参数或部署代码；未据此声称实际位移或完整跟随验收。
- 最小审查：变更仅运行期enabled，目标状态与速度行为一致。当前跟随已使能，后续目标远离或偏转可能产生运动。

## 2026-09-16：超过1米跟随

- 按用户要求将默认 target_distance_m 从2.0改为1.0、distance_deadband_m 从0.15改为0；保持限速、偏角死区、目标失效停车和不倒车逻辑。该共享默认也适用于未显式覆盖参数的骨架跟随器。
- 先在线关闭 enabled；远端仅定点修改 follow_control.py（保留 before-1m 备份），Humble原生构建 astra_body_adapter 成功（总体4.08秒）。停止旧项目进程后，以原相机/串口配置且 MOTION_ENABLED=false 重启；新 tmux 会话 roscar-red-1m，语音关闭。
- 读回 target_distance_m=1.0、distance_deadband_m=0.0、enabled=false 后按既有授权设为true并读回。有效红色目标抽样 XYZ=(0.03244,-0.01140,1.0)m、水平距离1.000526m、偏角0.03243rad，速度抽样前进0.000351m/s、转向0。没有据此认定实车位移；测距偏差未校正。
- 新增默认阈值边界测试（0.8/1.0m不前进、1.01m前进、1.4m限速）；原2m参数测试显式保留配置，串口闭环停止样例改为0.8m，保持32FC1单位测试。同步更新红色方案文档。
- 验证完成：本机 Linux ARM64 Humble 9个主动包（13.5秒）与3个可选底盘包（18.1秒）构建成功；默认1米边界、A控制/锁定/新鲜度、真实C++驱动PTY与合成红色RGB-D闭环、A/B/red/demo及非法路由、视频/性能与14项语音逻辑回归全部通过。日志 artifacts/follow-1m-test.log。最小审查和 git diff --check 通过；未修改开机服务或将运动使能设为启动默认。

## 2026-09-16：跟随阈值进一步调整为30厘米

- 用户要求将1m改为30cm。修改共享FollowConfig默认target_distance_m=0.3，距离死区0，保留限速、不倒车及目标失效停车；更新方案文档。
- 先在线禁用运动，定点修改远端源码并备份至/tmp/follow_control.before-30cm.py。Jetson astra_body_adapter原生构建成功（总体3.75秒），停止旧栈后以运动关闭启动tmux roscar-red-30cm；相机、串口和语音开关沿用上一轮。读回0.3/0.0/false后恢复enabled=true并确认，cmd_vel抽样为前进0.15m/s、转向0，不代表已验证实际位移或30cm停止精度。相机测距偏差仍未校正。
- 新默认边界测试覆盖0.25/0.30m不前进、0.31m前进、0.70m限速；串口闭环32FC1停止样例调整为0.25m。本机26项适配器/控制测试通过。
- 本机Linux ARM64 Humble完整回归通过：9个主动包与3个底盘包编译、真实驱动PTY和红色RGB-D闭环、A/B/red/demo/非法路由、视频/性能及语音测试，日志artifacts/follow-30cm-test.log。最小审查和git diff --check通过。

- 2026-09-16：按用户要求将厂商目录中的雷达/激光雷达相关包复制到 `ros2_ws/src/radar_vendor/`，包含 `wheeltec_radar`、LS/LD LiDAR、RPLIDAR、pointcloud_to_laserscan 和双雷达融合；新增来源哈希清单与说明。默认保留 `COLCON_IGNORE`，未接入当前启动路线、未编译或实机验证。

## 2026-09-16：雷达源码迁入完整性复核

- 用户再次要求将雷达源码移入工作目录。检查确认 `ros2_ws/src/radar_vendor/` 已包含 wheeltec_radar、lslidar_ros2、ldlidar_ros2、rplidar_ros、pointcloud_to_laserscan-humble 和 double_lidar_fusion 六组目录，共7个ROS包，无需重复复制。
- 对照厂商 wheeltec_radar 与 wheeltec_lidar_ros2，排除Git/Python缓存和.DS_Store后，238个文件全部存在且逐字节一致；SOURCE_MANIFEST.json的239项（含本地README）SHA-256均匹配。
- 最小审查确认COLCON_IGNORE存在，默认构建继续跳过雷达目录；未修改启动入口，未连接小车、编译或进行硬件验证。git diff --check通过。

## 2026-09-20 N10P 雷达接入 ROS

- 用户确认 N10P，本次聚焦已迁入雷神 N10Plus 驱动，串口配置依据厂商源码 460800/10 Hz；其他雷达包继续暂存。
- 新增独立 radar_src/build/install/log 覆盖工作区构建，不取消源目录 COLCON_IGNORE；补齐 PCL、pcap、yaml-cpp、Boost 等 ARM64 Humble 测试环境依赖。
- 新增 radar.launch.py、run_radar.sh 和现有 perception.launch.py 的 with_radar（默认 false），提供 LaserScan、点云和只读 JSON 健康状态。默认不发布安装占位 TF、不改感知目标、不启动底盘或避障。
- 检查发现厂商扫描对 Y 取反而点云未取反；修复为同 frame 一致，并用左右不对称的合成串口回归覆盖。原始迁入哈希保留，本地补丁单独记录。
- 9 主动包及 lslidar_msgs/lslidar_driver 构建通过，真实驱动 PTY 解码 108 字节合成协议通过，1m 左侧/2m 其余、扫描和点云 frame 检查通过。健康节点 ROS 收发、过期/空回波/错误几何和未标定 TF 拒绝，以及 A/B/red/demo/非法路由回归通过，日志 artifacts/radar-test.log。不是实物测距/安装标定验收。
- 新增 N10P 接入说明、Foxglove 雷达布局和接口文档，更新同步白名单。最小审查：构建隔离、默认启动行为、扫描坐标方向、无 cmd_vel、ShellCheck、结构检查和 git diff --check；客户端布局未实测。
- 本轮无 SSH、远端部署或硬件访问；实际串口别名、扫描方向、帧率、TF 和拔线 STALE 需现场验收。

## 2026-09-20 跟随控制保护与故障回归

- 新增 motion_guard 主动包及配置、启动、说明；请求 TwistStamped 与最终 Twist 分离。已有红色组合启动接入 guard，单独跟随节点不能再直接向底盘发速度。纯感知默认行为保留。
- 实现 PERCEPTION_ONLY/STANDBY/ARMED/FAULT，arm/stop/disarm 服务，故障锁存和重启未授权。检查唯一发布者、源/帧/有效性、发布/观测/接收时效、速度分量及限幅、时刻 TF 和扫描覆盖；配置占位必须显式确认后方能授权。
- 采用保守全方向车体圆形停车包络，考虑速度上限、反应期、制动、几何和采样余量；反应参数至少覆盖扫描最大年龄+底盘0.5秒命令超时+保护0.05秒周期。不实现绕障，不代替 STM32 失联停车。
- 新增录包/隔离回放脚本，真实 rosbag 测试验证最终速度只发 /replay/cmd_vel，非白名单话题不回放。
- 10 个主动包、3 个底盘包在本机 Linux ARM64 Humble 编译通过；新增 6 项纯逻辑及服务/TF/故障/重启测试通过，并连接真实 C++ 底盘驱动的 PTY 检查运动和停车帧。记录 artifacts/motion-guard-test.log。
- 测试修正：TF Buffer.clear 保留静态 TF，改以空缓冲区注入 TF 丢失；串口检查改为最新帧已零，避免以故障前的固定三帧历史误判停车失败。新增测试与旧感知/串口回归分开验证，未把测试专用桥用于生产。
- 最小审查覆盖默认未授权、配置只读、源时间兼容、停止/故障恢复、发布者唯一性、无绕过启动、回放隔离；结构检查、ShellCheck/Bash 语法和 git diff --check 通过。本轮无远端或硬件操作。
- 最终完整容器回归通过：新增保护/录包回放专项之外，原性能、RGB 视频、Route A 启动、真实驱动串口协议、红色合成闭环、A/B 逻辑及合成状态、14 项语音逻辑、A/B/red/demo/非法路由均通过；容器脚本退出码 0。

## 2026-09-20 SLAM、Nav2、自动绕障与 Foxglove

- 新增 navigation_bringup：mapping/localization/external 模式、SLAM Toolbox、AMCL、NavFn 全局规划和 DWB 局部控制；自定义无倒车恢复行为树，Nav2 原始速度经授权状态与时效检查进入 motion_guard，不直发底盘。
- 新增观测时刻相机/车体 TF 到地图的留距目标、目标更新先取消再发送、目标丢失/ID变化/里程计过期故障锁存；接近目标 HOLD 后允许目标重新远离时继续导航。默认标定确认与运动关闭；无 SSH 或硬件操作，原感知入口保持不变。
- 新增 odom TF 桥（忽略厂商 position.z 航向），安装 TF 仅在显式确认后发布；保存地图脚本拒绝覆盖文件。Foxglove 布局和地图/路径/代价地图/导航状态录包已补充，回放新增 Nav2 原始速度隔离。
- 环境安装时 Colima VM 退出导致镜像导出失败；清理失效 hostagent 并重启同一测试 VM 后，ARM64 Humble Nav2 1.1.20 与 SLAM Toolbox 2.6.10 安装成功。未删除其他项目资源。
- 运行审查修复 ROS Node.handle 名称冲突、Nav2 through-poses 默认恢复服务依赖，以及 SIGINT 先关闭 ROS 上下文导致停车消息发布失败的问题；最后一项通过禁用 rclpy 自动信号关闭、在 finally 中先清理后 shutdown 处理。
- 最终导航专项退出码 0：11 个主动包编译、3 项几何测试；真实 SLAM Toolbox 生成占用/空闲地图；真实 NavFn 生成 197 点绕障路径；BT/DWB 输出仅进入隔离 raw 话题、默认最终速度为零；真实 map_server/AMCL 激活并输出定位。ROS 桥接测试覆盖观测时刻 TF、平面 odom、留距、HOLD 后重新走远、目标丢失取消、ID变化、速度断流与里程计过期。日志 artifacts/navigation-test.log / navigation-run.log。
- 完整原功能回归退出码 0：11 主动包与3底盘包编译，保护+真实 C++ 驱动 PTY、含 Nav2 原始速度的真实 rosbag 隔离回放、视频/性能/原A启动/红色串口闭环、A/B合成和语音及各路由回归通过，日志 artifacts/navigation-regression.log。
- 最小审查通过：配置只读与默认未授权、目标序列化取消、车体/目标 frame 一致性、保护圆盘与 costmap 半径一致性、无自动恢复运动、启动无底盘串口、回放隔离；结构检查、YAML/XML/JSON 解析、ShellCheck 与 git diff --check 通过。未做实物雷达/相机/里程计标定、真实客户端展示或实车导航验收。

## 2026-09-20 当天新增代码审查与修复

- 覆盖 N10P、停车保护、Nav2/SLAM 桥、直接跟随整合、构建/同步/录包及 Foxglove 配置，具体问题、影响和修复见 docs/archive/代码审查20260920.md。
- 核心修复：雷达近盲区覆盖；SIGTERM 发零并清理、重复停止信号不打断清理；跟随请求 base_frame 与红色 target_frame 显式传递；performance_enabled 保持透传；TF 最多等待0.15秒且期间零速度、持续缺失锁存；导航 JSON 严格类型检查；雷达健康 steady timer 与只读配置。
- 配套：补 astra_body_adapter 的 rcl_interfaces 依赖、导航测试基础镜像构建、导航 Dockerfile 同步白名单，缩小雷达暂存 COLCON_IGNORE 删除范围。新增独立进程 SIGTERM/组合启动与 frame/指标测试、盲区和畸形状态单测、TF 短延迟/持续缺失与暂停时钟测试。
- 初轮运行发现 ros2 launch 再次转发 SIGINT 会打断 guard.destroy_node；已补重复信号处理，并将组合退出日志中的 Traceback 纳入失败判定，随后执行最终回归。
- 最终导航专项通过（退出码0）：11包构建、4项单测、真实SLAM/NavFn/BT/DWB/map_server/AMCL，以及TF短延迟零速等待/持续缺失锁存、目标停走/丢失/ID变化和过期输入测试。日志 artifacts/review-navigation-final.log。
- 最终原功能回归通过（退出码0）：11主动包+3底盘包构建，7项保护逻辑、独立进程SIGTERM最终零速/自定义frame/组合指标开关、真实驱动PTY停车与协议、rosbag隔离回放、A/B/red/demo/非法路由及视频/性能/语音等回归；最终组合退出日志无Traceback。日志 artifacts/review-regression-final.log。
- 雷达最终专项通过（退出码0）：11主动包及 lslidar_msgs/lslidar_driver 构建，雷达健康状态/暂停ROS时钟仍持续发布、安装确认、真实N10Plus驱动伪串口解码和扫描/点云方向，以及各路线回归通过。日志 artifacts/review-radar.log；PCL输出可选pcap功能警告，N10P UART链路测试通过，未验证pcap回放。
- 最小复审：结构检查（11包/165个Python文件）、YAML/XML/Foxglove JSON解析、ShellCheck、同步3项单测与 git diff --check 通过。AGENTS.md、WORKLOG.md、导航/保护说明与独立审查清单已更新。所有结果均为本机软件测试；未部署、未启真实底盘。

## 2026-09-20：方案 B 本机 RGB-D 输入预检

- 用户确认继续仅本机完善；未 SSH 小车、未部署或切换 A 服务，未启动车辆控制。
- 新增 `scripts/check_rgbd_input.py`，通过 ROS 只读订阅统计 RGB/深度/CameraInfo 数量和窗口频率、缺流/陈旧状态、同步对时间差与原始消息年龄、最近两路时间戳差、最新标定及全幅深度有效比例；可写 JSON，不保存图像，不加载 YOLO。缺消息时正常返回诊断和退出码 1。
- 抽出 `input_contract.py` 供正式 B 节点与预检共同使用；保留 frame/尺寸/编码/时间等校验，增加非有限 P、非零 skew、非标准投影最后一行、空尺寸拒绝。B 的深度测量、选人逻辑与新鲜度兜底保持原有行为。
- 预检通过要求最近合格同步对仍新鲜，但不等于证明相机配准/校正正确；`registration_verified=false`。全幅有效深度比例只是诊断指标，不能代替躯干测距验收。当前域 `/cmd_vel` 发现结果也不是整车控制状态证明。
- 厂商原包只读审查：默认 raw 话题及配准/同步关闭；配准设置失败后可能继续使用 aligned frame；OpenNI 回调用 `node_->now()` 打时间戳。未改厂商代码，相关实机核验要点同步到 B 文档、主方案和路线图。
- 恢复 Colima Docker 运行环境并补齐 Humble 镜像所需依赖。首轮 8 包编译和逻辑/合成预检通过，但 CLI 测试因容器未挂载 scripts 失败；已补挂载并完整重跑。
- 最终验证：Linux ARM64 ROS 2 Humble 8 包编译成功（7.26 秒）；21 项 A 逻辑、11 项 B 逻辑、14 项语音逻辑通过；B 合成 RGB-D 覆盖正常输入、错 frame、旧时间戳、断流、80 ms 无法配对、缺流 CLI JSON、锁定/丢失/epoch、Marker；A 合成和 A/B/demo/非法 route 回归全部通过。日志 `artifacts/route-b-input-test.log`。
- 最小审查覆盖共享校验与正式节点行为、只读订阅/无控制发布、数据保存范围、诊断内存有界、配准结果不夸大；项目结构检查和 git diff --check 通过。本轮不涉及真实相机、真人识别或 Jetson GPU 验证。

## 2026-09-20：YOLO26s 官方预训练权重与免 NMS 接入

- 用户选 s 版，要求寻找官方已训练权重并使用加速模式；延续仅本机范围，未 SSH 或部署小车，未切换 A 服务。
- 核对官方 YOLO26 模型页、TensorRT 文档、Ultralytics assets v8.4.0 发布与 GitHub release API。下载 `yolo26s.pt`（COCO 预训练检测，含 person），20,422,725 字节，SHA-256 `646f8bc3fe0a656803d95c294f7852321748cb29d13466a1af8862e2db384a1b` 与官方 asset digest 一致。模型留本地忽略目录，来源、哈希及 AGPL-3.0/Enterprise 许可记录在 manifest。
- `prepare_model.py` 默认准备 YOLO26s，下载到临时文件并校验后落盘；已有不同文件不覆盖。旧 YOLO11n 仍支持厂商目录复制。ROS 初始化不自动下载权重。
- 本机升级 Ultralytics 到 8.4.156；首次解析发现旧 thop 2.0.17 不满足新版要求，已同步升级至 2.1.6。保留本机 torch 2.6.0/torchvision 0.21.0/numpy 1.26.4/OpenCV 4.10.0.84，43 项已安装依赖兼容性检查通过。未触碰 Jetson CUDA 环境。
- B 增加默认 true 的 nms_free 参数，调用 nms=False 明确启用 YOLO26 端到端头；若实际模型无端到端输出则失败，避免静默退回。rect=False 固定方形输入，便于匹配未来 640×640 静态 TensorRT 引擎。ByteTrack、目标锁定、深度算法、配准开关及超时保护保持；旧 YOLO11n 需 nms_free=false。
- 新增 `export_yolo26_engine.py`：默认打印计划；--execute 要求目标 Jetson Linux/aarch64/L4T、CUDA torch 和 TensorRT 10.x。固定 640、batch=1、quantize=16、nms=False、静态尺寸、2 GiB workspace、opset 17、不做额外图简化；关闭库自动安装，不替换系统 CUDA/TensorRT。构建后空图加载检查并记录 GPU/L4T/版本/哈希。FP16 为构建精度，输入和个别层可能保留 FP32，不能根据输入 dtype 判定整个 engine 是否 FP16。
- Mac 真实模型测试通过：空图无检测，官方随包 bus.jpg 重复四帧均检测 4 个 person、保持 ID 1–4；reset 通过、实际 backend.end2end=true。保留的 YOLO11n 在新版库下相同测试通过（end2end=false）。这是静态示例重复输入，不是现场真人、移动、多人交叉或遮挡跟踪验收；日志内 CPU 计时不当作 Jetson 性能。
- Linux ARM64 Humble：8 包编译成功（8.56 秒），21 项 A、13 项 B、14 项语音逻辑通过，A/B 合成、RGB-D 预检 CLI、A/B/demo/非法 route 回归全部通过。日志 `artifacts/yolo26-ros-regression.log`、`artifacts/yolo26s-model-smoke.log`、`artifacts/yolo11-baseline-regression.log`。
- 导出计划参数检查及 Mac 执行拒绝保护通过；未生成 TensorRT engine。缺少的是目标 NVIDIA 硬件且本轮限制仅本机，不能把本机验证表述为 Jetson FP16 加速成功。
- 同步更新 README、主方案、B 文档、路线图和权重说明。最小审查覆盖真实模式参数、旧模型兼容、engine/CPU 错配拒绝、下载哈希、无自动依赖替换及无新增车辆控制；结构检查与 git diff --check 通过。

## 2026-09-20：B 受控并发、三维 tf2 与未标定兼容

- 用户要求把 B 多线程/TF 代码补齐，未填外参用单位变换占位；随后强调没标定完不能影响原有效果。按此约束将 TF 做成独立派生进程，不修改原目标话题的坐标契约。
- 跟踪器新增两线程 MultiThreadedExecutor，输入与状态回调各自互斥组，共享 Selection/future/snapshot 状态由 RLock 保护。图像转换、YOLO、ByteTrack、躯干测距放到单个 ThreadPoolExecutor 工作线程；backend 初始化/reset/infer 顺序执行，忙时丢新输入，不积累推理队列。ROS 定时器/释放服务不等待推理结果。
- 新增 yolo_person_tracker/target_tf.py，正式 B launch 自动启动独立 target_transform；输入 /perception/target_state，输出 /perception/target_state_base 与 /perception/target_marker_base。原光学目标、检测图、Marker 和锁定/释放服务保持。tf2 查询使用 observation_stamp，零/未来/过期时间、非有限点、错误源 frame、缺 TF/外推失败或未确认标定均不产生有效 base 位置。节点不发速度。
- 配置 perception_bringup/config/camera_mount.yaml：translation=[0,0,0]、quaternion=[0,0,0,1] 为待填安装参数，extrinsics_calibrated=false；publish_mount_tf=false，默认不向真实 TF 树广播单位外参，避免影响现有坐标。camera_link 到 optical 的真实轴转换继续由驱动/URDF 提供。已有发布者时不要重复广播安装边。
- base 输出 XYZ 为前/左/上，距离 hypot(X,Y)、偏角 atan2(Y,X) 左正；原 optical 输出及右正偏角不变。消息布局未改，仅补注释及文档；旧光学 follower 不可直接 remap 为新 base 输入。有效 base Marker 使用观测时间戳，避免在其他动态固定坐标系显示时拿发布时间作观测时间。
- 补齐 Humble 容器 tf2_ros_py/tf2_geometry_msgs 运行依赖和包声明。最终 Linux ARM64 Humble 8 包编译完成（7.28 秒），21 项 A + 13 项 B + 14 项语音逻辑通过。
- 新 TF 专项运行测试通过：未标定/缺 TF 拒绝、光学轴旋转和安装平移、额外安装 yaw、XYZ/偏角符号、错误 frame/NaN/陈旧/未来消息、源断流、观测时刻动态 TF 外推失败无 latest 回退。
- 新并发运行测试用阻塞检测后端验证释放服务和状态定时器仍响应，重复输入不并发更新跟踪器，超时后完成的推理结果不能变为有效位置。原 B 合成测试新增未标定派生节点，并断言原 TRACKING、2m 测距、检测图和 Marker ADD 正常，同时 base 无效且未创建安装 TF 广播器。A/B 合成、RGB-D 预检、A/B/demo/非法路由完整回归通过。
- 最终日志 artifacts/route-b-tf-concurrency-final.log。最小审查覆盖共享状态锁、worker 顺序、TF 时间及方向、默认不发布占位 TF、接口隔离、无控制输出；结构检查和 git diff --check 通过。仅本机代码和合成验证，未访问/部署小车；不能宣称物理标定完成或实机性能完全不变。

## 2026-09-20 本机代码审查

- 审查主动包、脚本与厂商控制接入边界，报告 `docs/archive/代码审查20260920.md`，记录 2 项 P1、3 项 P2 及 2 项既有厂商协议问题；未声称逐行审计全部厂商/第三方实现。
- 在隔离 ROS 容器用拦截发布方法复现模拟/旧目标仍生成非零速度，用假 GPIO 复现 disabled 后仍输出；未发送硬件指令。
- 标准容器回归与静态检查日志保存在 artifacts；初次单独复现容器漏挂 scripts 导致 probe 启动失败，随后通过标准脚本补齐挂载重跑，不计为项目缺陷。
- 本轮仅新增审查文档和上下文记录，业务代码保持不变；没有 SSH、远端部署或实机验证。最小审查核对报告路径、代码行号与复现证据，并执行 git diff --check。

## 2026-09-20 修复代码审查全部发现

- 修复 2 项 P1、3 项 P2 与 2 项历史串口问题，具体行为与边界见 `docs/archive/代码审查20260920.md` 修复结果。
- 控制边界增加模拟/来源/发布及观测时效检查，A 零观测时间戳继续兼容；新增节点级测试拦截速度输出，未连接硬件。
- GPIO 用定时器管理脉冲，禁用和销毁收尾；A 手动生命周期加 flock，识别 systemd 过渡状态，已安装服务不再退回手动运行。
- 厂商机械臂拒绝长度/非有限/范围异常；机械臂正常和析构路径发送 10 字节，安全扩展补帧尾。保留来源哈希并记录本地补丁；同步修正串口协议说明。
- 主动工作区 8 包编译、48 项既有逻辑与新增控制/GPIO/生命周期、TF/并发/A/B/路由回归通过，日志 artifacts/review-fixes-regression.log。
- 新增 deploy/chassis-test.Dockerfile 与 scripts/test_chassis_container.sh，补齐 turtlesim/nav2_msgs/ackermann_msgs，在临时副本中编译 serial、wheeltec_robot_msg、turn_on_wheeltec_robot 三包通过（保留源 COLCON_IGNORE）；厂商仍有既有警告。真实回调+析构路径的串口替身检查通过 ASan/UBSan，日志 artifacts/vendor-frames-regression.log。
- 测试编写中修正了测试消息共用时间戳对象、补齐串口替身 close/log 接口；修正后回归通过。最小审查核对新鲜度兼容、锁描述符关闭、串口源哈希与新帧长；ShellCheck、Bash 语法、结构检查及 git diff --check 通过。
- 全程本机，无 SSH、远端部署或车辆启动；修复不代表扩展协议固件支持或实机跟随验收。

## 2026-09-21 radar 与 route-b 合并至 main

- 按用户要求将 codex/radar 和 codex/route-b 合并至最新 origin/main（32afd91）。先将 radar 工作区已有雷达、运动保护、导航及审查修复完整提交为 a3140dc，再分别保留分支历史合并；未删除原分支或历史 stash。
- 冲突合并保留两边文档和测试，测试环境依赖与同步白名单取并集。保留 motion_guard 唯一正式速度出口、红色目标来源、性能统计、串口超时/进程锁及退出仅基本停车帧；同时保留 B 的 YOLO26、输入预检、并发、TF 派生输出、GPIO 与生命周期修复。
- 修正自动合并产生的来源检查重复（B 原检查会拒绝 red_object）、重复 Docker 挂载及 red route 多余 nms_free 参数。适配 B 安全测试的显式来源/发布者契约、systemd 测试的红色入口核验，以及串口回调测试的基本停车退出策略；更新合并后驱动补丁哈希。
- AGENTS.md 项目规则按用户明确约定统一为每次更新 WORKLOG、仅长期规则/入口变化更新 AGENTS，保留两分支已有上下文。
- 验证：结构检查 11 包/176 Python 文件、同步 3 项测试、JSON/XML/Bash 解析、ShellCheck（忽略外部 source 路径 SC1091）、git diff --check 和真实串口回调 ASan/UBSan 已通过。合并后完整 ARM64 Humble 回归退出码0：11主动包（9.14秒）与3底盘包（14.5秒）编译通过；控制保护/故障锁存、SIGTERM最终零速、真实驱动PTY、红色合成闭环、真实rosbag隔离回放、B输入预检/TF/并发、GPIO/生命周期、A/B/red/demo/非法route及14项语音测试全部通过。日志 artifacts/merge-main-regression.log。导航4项逻辑测试通过；本轮未重复运行真实SLAM/Nav2栈和N10P驱动专项，沿用2026-09-20已记录的专项证据，不作为本次新增验收。
- 本轮不访问小车、不部署或启动真实设备。测试镜像此前已清空，复用现有 Colima，下载前磁盘可用约38 GiB；测试容器自动删除，随后清理本轮新建测试镜像与其基础镜像，验证日志保留。

## 2026-09-23：实施对外 ROS 2 接口计划（仅本机）

- 依据用户指定 `PLAN (3).md` 实施；不访问 SSH、不部署或启动车辆。
- 新增 `roscar_interfaces/SetControlMode` 和 `roscar_api`。统一入口默认 IDLE、运动关闭、不启动硬件；可显式组合现有感知/跟随/雷达/底盘，只有一套 guard。四个安装后的 Python 示例涵盖底盘、检测、锁定/释放和雷达。
- motion_guard 增加 EXTERNAL/FOLLOW 来源选择，保留旧 FOLLOW 默认值；切换模式立即停车、清缓存、解除授权，拒绝切换前的排队旧请求。EXTERNAL 不要求视觉，但保留雷达/TF/尺寸/停车模型/新鲜度/重复发布者保护，只接受 base_link 的前进和 yaw。状态 JSON 增加 command_mode；故障不自动续动。
- YOLO/red 沿用同步 RGB-D 增加 Detection2DArray。YOLO 单次 predict 后由 ByteTrack 原检测索引映射身份，保留未跟踪框，未跟踪框不能锁定；原始图像坐标和 header 不随显示缩放。红色全部候选输出，score=NaN，不虚构概率或身份。空检测发布空数组，异常/断流不伪装空检测，原 TargetState 结构不变，未新增 RGB-only 流水线。
- 新增中文 `docs/ROS接口使用文档.md`；同步 README、接口索引、构建/同步说明、结构检查与测试入口，AGENTS 仅补长期 API 入口。
- 已完成：Linux ARM64 Humble 13 包编译（9.70s）；服务/模式互斥/非法速度/时效/TF/障碍/故障锁存专项、四个已安装示例与默认 launch、真实 C++ 底盘伪串口 EXTERNAL 运动及停车帧；YOLO/red 同步 RGB-D 多框、未跟踪、空检测、ID epoch、缩放坐标与原三维回归；Mac CPU 真实 YOLO26s 权重空图及 bus.jpg 连续帧推理成功。
- 旧 A/B/red/demo/非法路由、TF、并发、控制退出、性能、语音、真实驱动 PTY、隔离 rosbag 回放回归通过。回放首次批量执行错用域号，改按脚本约定 ROS_DOMAIN_ID=174 后通过；示例测试首次仅向 ros2 run 父进程发信号，修正测试为进程组信号后退出检查通过。均非实车验收。
- 导航最终通过：真实 SLAM Toolbox 地图、NavFn 绕障路径、BT/DWB 速度、map_server/AMCL，以及观测时刻 TF、目标切换/丢失和故障不自动续动。雷达 2 包编译 44.9s，健康/时效/标定拒绝及真实 N10Plus 驱动伪串口的扫描/点云方向和距离一致性通过。都只使用合成输入，不计为硬件验收。
- 最小审查完成：模式切换无旧请求复用、EXTERNAL 不绕过雷达、未跟踪框不能锁定、消息坐标不随显示缩放、失败不伪报空检测、默认入口无硬件/授权、包依赖和同步白名单完整。13 包结构检查、3 项模拟同步单测、ShellCheck、git diff --check 通过；同步单测拦截 subprocess，没有实际访问远端。
- 验证证据：`artifacts/api-build.log`、`api-runtime.log`（包含初次单测 mock 修正前记录）、`api-examples-pty.log`、`api-final-vision.log`、`api-regression.log`（包含初次回放域号问题）、`api-regression-runtime.log`、`api-navigation.log`、`api-radar.log`、`api-model-smoke.log`。ROS 基础镜像 digest `sha256:1813d3c85d7f96ff7d3012d865204583255740182db5d0065f8f8cd029a83138`，完整镜像身份见 `api-test-environment.log`。
- 本轮创建的容器、镜像和构建缓存已清理，Docker 显示 images/containers/volumes/build cache 全部为 0；保留既有 Colima 环境，回收其已释放块。源码、已有权重与验证日志保留。清理记录 `artifacts/api-cleanup.log`。
## 2026-09-16：底盘串口与短距运动冒烟入口

- 新增 `scripts/chassis_motion_smoke_test.sh`，只启动加固后的 `wheeltec_robot_node`，不启动 `person_follower`。运行前拒绝已有底盘节点或 `/cmd_vel` 发布者，避免双开串口或两个速度源触发驱动安全停车。
- 脚本要求显式 `--car-mode` 且必须匹配 `robot_model.yaml`；默认 `--check` 只等待 `/PowerVoltage` 有效回传。只有显式 `--move` 才创建唯一发布者，以默认 0.05 m/s 前进 0.5 秒，随后连续 0.75 秒发零并关闭驱动；速度硬限制 0.08 m/s、时长硬限制 1 秒。
- 当前板上已只读确认 `/dev/wheeltec_controller` 解析为 `/dev/ttyCH343USB0`。独立部署最初缺少 `chassis_vendor`，首次构建在复制前立即退出；补同步三套源码后，Jetson 原生 Humble 的 `serial`、`wheeltec_robot_msg`、`turn_on_wheeltec_robot` 全部构建成功，驱动可执行文件已安装。原厂 serial 仍有既存 signedness/unused 编译警告。
- Jetson 上 Bash 语法、帮助、缺车型及非法车型拒绝检查通过；原在线 ROS 域 182 中没有 `/cmd_vel`，也没有已运行的 `wheeltec_robot` 节点。板上未安装 ShellCheck，因此未宣称通过该项。
- 用户照片确认 OLED 为 `Akm`，底盘可见转向舵机，选择仓库键 `mini_akm`。照片同时显示约 11.37 V；ROS 驱动隔离测试收到 `/PowerVoltage=11.337`。直接只读串口还采到连续 24 字节 `0x7B...BCC...0x7D` 帧，抽查 BCC 正确。
- 冒烟脚本修正 ROS 2 `topic echo --once` 参数位置，默认改用本机隔离域 183，并在 ROS 图检查之外增加 `fuser` 串口占用拒绝；运动发布者先持续 1 秒发送零速度，等待 DDS 双向发现后才允许非零命令。
- 首次两轮 0.05 m/s、0.5 秒测试分别在加入零速握手前后执行，里程计都基本为零，未形成有效运动。没有直接提高到驱动 0.15 m/s 上限；第三轮使用冒烟脚本硬上限 0.08 m/s、1 秒，`/odom.twist.twist.linear.x` 出现连续正值，峰值约 0.088 m/s，随后逐级下降并最终回到 0.0。
- 第三轮证明 ROS 指令、串口、下位机和编码器反馈链路产生了运动响应，但远程没有视觉观察车身是否在地面实际位移。测试结束后 `wheeltec_robot_node` 和测试发布器均退出，`fuser` 确认串口无人占用；`roscar-red` tmux 感知会话仍运行。后续需由用户现场确认实际位移和前进方向。
- 版本收尾检查发现 Windows 工作区会将 Shell 脚本检出为 CRLF，直接 SCP 后 Jetson Bash 报 `\r` 语法错误；新增 `.gitattributes` 固定 `*.sh` 和 `*.command` 为 LF，并在提交前用暂存区内容重建、同步及复测相关脚本。该问题只影响后续从 Windows 再部署的文件，既有在线进程未因检查而中断。

## 2026-09-16：分支 a 红色跟随真机部署

- 用户要求将分支 `a` 的跟随功能部署到小车测试。Jetson 的旧 `/home/wheeltec/ROSCAR` 骨架服务自动启动并占用相机；按用户授权停止 `roscar-route-a.service`。旧服务仍为 enabled，停止后因旧脚本响应 TERM 的退出码显示 failed，但其进程已退出、相机已释放。
- 核对 `/home/wheeltec/ROSCAR-red` 中总入口、相机、红色感知与底盘冒烟脚本和本地哈希一致，Bash 语法通过；所需红色跟踪、person_follower、底盘驱动和 Foxglove 可执行文件均存在。先以 `WITH_CHASSIS=false`、`MOTION_ENABLED=false` 运行相机预检，再以 `WITH_CHASSIS=true`、`SERIAL_PORT=/dev/wheeltec_controller`、`CAR_MODE=mini_akm`、`MOTION_ENABLED=false` 重新启动全链路。
- Astra 启用 depth_registration 后，彩色和深度均为 640×480，彩色、深度与 CameraInfo 使用 `camera_color_optical_frame`；真实 `/perception/target_state` 来源为 `red_object`、`is_simulated=false`，观测年龄约 0.03 s。当前无红色目标，状态为 SEARCHING/Confirming largest red component。
- 底盘串口成功打开，`/PowerVoltage` 实测约 12.03 V；`/cmd_vel` 恰有 person_follower 一个发布者和 wheeltec_robot 一个订阅者，禁用时消息全零。动态设置 `/person_follower.enabled=true` 成功，随后再次确认无目标时速度仍全零。
- 当前 `tmux` 会话 `roscar-red` 保持运行，Foxglove Bridge 为 `ws://192.168.1.240:8765`。本轮证明真实相机、注册 RGB-D、红色状态、控制节点和底盘串口已组成在线链路；尚未由用户现场确认红色物体引导下的实际位移、方向和转向效果，不将其写为完整实车跟随验收。系统无避障，测试需清空场地并随时断电或将 enabled 设回 false。
- 最小审查：检查五个 ROS 节点、唯一目标发布者、唯一速度发布/订阅对、真实来源标记、电压回传、跟随参数和零速度；未修改 B 或语音代码，未把本机未跟踪的根目录 `red-layout.json` 纳入版本。

## 2026-09-16：恢复语音助手与 TTS 播报

- 用户明确要求暂停跟随工作，只处理语音模块。检查发现当前项目以 `WITH_VOICE=false` 启动，因此只有相机、感知、底盘和 Foxglove 节点；语音私有配置仍存在且权限为 0600。
- 在现有 tmux 会话中独立启动语音，不重启其他模块；在线节点包括 `wheeltec_mic_wake`、`xfyun_asr`、`voice_command_router`、`deepseek_chat`、`xfyun_tts`。麦克风串口成功打开，蜂鸣器保持禁用。
- 初次注入 TTS 时状态虽为 `SPEAKING→IDLE`，用户未听到声音。检查发现默认 `playback_device=default` 被 PulseAudio 指向板载声卡；板上唯一 USB 播放端为 `plughw:CARD=Device,DEV=0`，与旧部署成功配置一致。USB PCM 已 100% 且未静音；用户确认 12 秒测试音和修复 DNS 后的讯飞中文 TTS 均可听。
- 当前 Wi-Fi 从路由器取得的 DNS 一度无响应，公网 IP 可达但讯飞/DeepSeek 域名解析卡住。临时将当前接口 DNS 切到 223.5.5.5 和 119.29.29.29 后，两域名约 50 ms 解析，讯飞 TTS 恢复；这是运行时设置，Wi-Fi 重连后可能丢失。
- 硬件唤醒已多次输出角度，但 ASR 报 `write operation timed out`。根因是 `_receive_one()` 为非阻塞轮询设置 1 ms WebSocket 超时后没有恢复，下一帧 `send()` 继承 1 ms；现保存并恢复原超时，避免网络轻微抖动造成发送失败。
- 修复同步到 `/home/wheeltec/ROSCAR-red` 后，xfyun_speech 原生 Humble 构建成功，协议和 WebSocket 超时恢复共 5 项测试通过。为避免与他人正在调整的跟随会话耦合，语音改为独立 `roscar-voice` tmux 会话；未重启或修改跟随进程。
- 真人连续完成两轮完整链路：“你是人类吗？”与“你好吗？”均收到硬件唤醒、LISTENING、ASR_TEXT、DeepSeek ANSWER、TTS `SPEAKING→IDLE`，用户现场听到播报，日志未再出现发送超时。中间两次只唤醒未发出超过阈值的语音被安全丢弃。
- `scripts/run_voice_assistant.sh` 从硬编码 `enable_tts:=false` 改为默认开启，可用 `VOICE_TTS_ENABLED=false` 恢复纯文本模式；配置固定已验证 USB 播放设备。同步更新 README。未修改跟随代码或参数。

## 2026-09-23：当前 main 上车部署与相机内参来源

- 本地 `main` 为 `376f5b8f86459c16a9d29c63d04c468826fa3978`。用同步白名单将当前源码和配置部署到 Jetson 独立目录 `/home/wheeltec/ROSCAR-current`；本地未跟踪的 `camera_info/` 不在部署内容内。复用板上兼容的 `.venv-yolo`，将已有官方 `yolo26s.pt` 复制到新目录，SHA-256 为 `646f8bc3fe0a656803d95c294f7852321748cb29d13466a1af8862e2db384a1b`。未替换现有 `/home/wheeltec/ROSCAR-red` 运行栈或修改自启动。
- 部署前发现旧栈 `person_follower` 与底盘均在运行，在线设置 `/person_follower.enabled=false` 并读回确认。结束时再次读回为 false；新 API 仅在隔离 ROS 域 191 以默认 IDLE 运行 6 秒后正常退出，未启用新底盘节点或跟随。
- Jetson 原生 ROS 2 Humble 构建：13 个主动包、独立底盘 3 包、独立雷达 2 包全部成功。结构检查覆盖 13 个主动包与 187 个 Python 文件；YOLO26s 在 Jetson GPU 设备 0 对空白帧完成推理，返回 0 个检测。该检查仅证明模型和推理依赖可用，不是实景识别或 TensorRT 验收。
- 现有相机节点 `/camera/camera` 的 `color_info_url` 与 `ir_info_url` 均为空；`/camera/get_camera_params` 服务返回左右内参、畸变和外参全部为 NaN。在线 `/camera/color/camera_info` 为 640×480、`fx=fy=570.3422047415297`、`cx=319.5`、`cy=239.5`、D 全零、R 单位阵、P 与 K 同焦距主点。数值与厂商 ROS 2 Astra 驱动 `getDefaultCameraInfo()` 的视场角焦距及默认中心点公式吻合；当前使用的是驱动默认估算内参，不是已确认的设备标定，也未加载本地 `camera_info/` YAML。
- 只读 RGB-D 输入探针改用实际 `/camera/color/image_raw` 和 `/camera/depth/image_raw`：8.23 秒收到彩色 76 帧、深度 74 帧、66 对同步帧，均为 640×480、同一 optical frame；66 对的 0.2–8 m 深度有效比例全部为 0，报告 `metadata_pass=false`。另取一帧 16UC1 深度图，307200 个像素全部为 0。这表明当前深度测距不可验收；同 frame/时间接近也不能证明物理配准。探针默认的 `/camera/color/image_rect`、`/camera/aligned_depth_to_color/image_raw` 在线无流，不应把默认话题当作本机已验证输入。
- 最小审查：核对部署版本、权重哈希、各构建摘要、GPU 空帧、API 启退日志、相机参数服务与 CameraInfo、RGB-D 探针报告及旧跟随开关；`git diff --check` 通过。后续需对当前 ASTRA S 做对应分辨率的实际标定和 RGB-D 对齐/已知距离验证，并排查全零深度。

## 2026-09-23：调整相机摆放后的深度复测

- 用户提示先前全零深度可能与相机摆放有关，故未重启相机或关闭配准。保持原在线配置 `depth_registration=true`，只读采样 20 帧：每帧约 119303–120043 个非零像素，0.2–8 m 有效像素约 119292–120032 个；样本最小有效深度约 0.592 m。先前全零现象已消失，不能据之前快照认定设备或配准故障。
- 再用当前实际话题做 10 秒 RGB-D 输入预检：彩色 193 帧、深度 194 帧、同步并接受 184 对；均无缺流、陈旧流或拒绝原因，深度有效比例均值 36.83%（范围 36.05%–38.23%），`metadata_pass=true`。报告在 Jetson `/home/wheeltec/ROSCAR-current-rgbd-resample.json`。这只证明当前可接收有效深度和基础时间/格式条件，`registration_verified` 仍为 false，物理配准与绝对距离还需另验。相机未重启，旧跟随开关此前已设为 false。

## 2026-09-23：临时相机内参与深度 CameraInfo 修复

- 将用户提供的 Astra YAML 数值复制到已跟踪的 `astra_s_provisional_color.yaml`、`astra_s_provisional_depth.yaml`，通过 `run_astra_camera.sh` 的 color/ir info URL 加载；未把本地原始 `camera_info/` 文件纳入同步。
- 厂商驱动 `getDepthCameraInfo()` 在工厂参数无效时错误地用 NaN 覆盖 YAML 的 K，保存源码备份后用 `deploy/patches/astra_depth_camera_info.patch` 修正条件并在 Jetson 原生重建 `astra_camera`（35.9 秒）。在线重启后，彩色和深度 `/camera_info` 的 K/P/D 均与用户 YAML 一致；深度单帧 307200 像素中有 85012 个 0.2–8 m 有效像素。
- 这些数值是用户提供的临时内参，尚未证明对应实物 ASTRA S、绝对测距精度或 RGB-D 像素配准。重启时旧 systemd 预设使跟随重新启用；已立即关闭并将旧远端 `start_robot.sh` 改为强制 `MOTION_ENABLED=false`，现场读回 false。该安全修改当时仅在旧部署目录，现行本地新入口也强制运动关闭。

## 2026-09-23：取消红色目标，切换当前方案为 B + 雷达 + 语音 + 底盘 + Foxglove

- 用户明确取消红色目标路线。撤回本轮对 `red-layout.json` 的未提交重构；改写 `start_project.sh` 为 Astra + YOLO26s/ByteTrack + N10P + Foxglove + 语音的统一入口，新建 `start_robot.sh` 加入底盘串口收发及 `run_chassis_io.sh`。拒绝 `MOTION_ENABLED=true`，不启动 person_follower 或 motion_guard 的运动模式。旧红色源文件及历史资料保留作为版本记录，不属于当前入口。
- 更新 `b-radar-layout.json`：原始/检测视频、目标状态与 XYZ/距离曲线、相机光学坐标下的目标球、`laser` 平面 N10P 扫描及健康状态、语音识别/回答、底盘里程计/速度和待 SLAM 启用的地图/路径。目标无效时 NaN 和 Marker 消失属于正常状态；目前没有实际三维重建或雷达到相机的已标定外参。
- 旧 `roscar-robot.service` 最后一次可达时仍运行红色 tracker、person_follower（enabled=false）、语音和底盘。尝试通过无密码 sudo 停服务被拒；随后停止了独立的临时雷达 user service。之后 SSH 握手超时/被关闭，尚未完成 B 部署或服务切换，不能声称在线已经运行 B。下一次连接恢复时应先改旧服务入口指向新 B、确认运动继续关闭，再重启并验收话题和 Foxglove。
- 本机最小审查：Bash 语法和 ShellCheck 检查总入口、底盘 I/O 及 B 子入口；布局 JSON 结构覆盖所有面板；待完成在线检查后补记录。临时相机内参仍须重新标定和深度/彩色配准实测。

### 网口完成 B 在线切换与三维坐标验收

- 用户指定改用网口 `wheeltec@192.168.100.2`，链路恢复。Jetson `/home/wheeltec/ROSCAR-current` 同步 B 入口与代码，原生 Humble 重建 `yolo_person_tracker` 成功（4.42 秒）。合成 ROS 专项检查确认：`depth_registered=false` 时仍能输出检测框视频，但目标锁定和三维坐标保持关闭。用户随后明确要求按当前临时内参与驱动配准正常发布坐标，因此在线 `start_robot.sh` 设置 `DEPTH_REGISTERED=true`，同时强制 `MOTION_ENABLED=false`。该开关表示接受当前近似配准用于感知，不代表物理精度验收。
- 旧 systemd 单元的用户可写入口已备份并改为转发 `/home/wheeltec/ROSCAR-current/scripts/start_robot.sh`。杀掉旧主进程触发该单元既有的失败重启机制；中间因新底盘脚本 `set -u` 早于 ROS setup、以及新目录缺 Foxglove 用户运行时，出现数次启动失败。修复脚本次序并链接到已有 `/home/wheeltec/ROSCAR/tools/foxglove-root` 后，单元为 active，当前运行进程为 YOLO tracker/target_transform、Astra、N10P、Foxglove、语音及底盘驱动；无 `red_object_tracker` 或 `person_follower` 进程。单元的 systemd Description 仍是旧红色文字，因为 `/etc/systemd/system/roscar-robot.service` 修改需管理员权限；实际 ExecStart 已转发 B。
- 在线 `/perception/target_state` 为 `source=yolo`、`is_simulated=false`；真实人体候选检测置信度示例 0.81。调用 `/perception/lock_target` 成功锁定 `1:1`，得到有效相机光学 XYZ 约 `(-0.126,-0.120,0.643)m`；该 ID 消失后状态正确变 LOST，需要重新锁定。再次锁定 `1:51` 后 6 秒内采集 75 条有效 TRACKING，XYZ 示例首尾约 `(-0.426,-0.330,1.584)` 与 `(-0.423,-0.330,1.584)m`。上述为发布稳定性样本，不是已知距离的准确度测量。
- 8 秒独立采样收到目标状态 136、检测图 37、雷达点云 52、雷达健康状态 34、里程计 130 条；雷达状态为 OK、约 10 Hz，串口成功打开。`/cmd_vel` 只有底盘驱动 1 个订阅者、0 个发布者；未启动车辆运动。语音节点与话题在线，但本轮未做真人问答复测。
- `foxglove/b-radar-layout.json` 已同步到 Jetson，并作为本轮交付文件；用户表示自行导入 Mac Foxglove，故未声称客户端已导入或面板已视觉验收。布局中的地图/路径面板为预留，当前未运行 SLAM/Nav2；N10P 点云是二维扫描平面。
- 本轮最终回归：Jetson 隔离 ROS 域 191 的未确认配准二维检测测试、域 192 的合成 B 锁定/测距/丢失/异常测试、域 193 的并发响应测试均通过。合成 B 测试初次直接在 Jetson 运行因硬编码 `/workspace/scripts` 容器路径报错，改为相对测试文件定位脚本后复跑通过；该错误不是 B 算法失败。Bash 语法、ShellCheck、Python 编译、布局 JSON 和 `git diff --check` 均通过。线上目标需由真人再次进入画面并在轨迹变化后重锁；本轮未做已知距离精度标定。
- 用户指定网口调试后，Foxglove 主连接地址改为 `ws://192.168.100.2:8765`（Wi-Fi 仍可备用）；Mac 到网口 8765 TCP 连接成功。布局不包含连接地址，用户自行在 Foxglove 导入和连接，客户端实际显示仍待用户确认。

## 2026-09-23：Foxglove“没有消息”与 B 坐标 NaN 复查

- 小车服务保持 active、NRestarts 不再增长，Bridge 监听 `0.0.0.0:8765`，网口和 Wi-Fi TCP 均可达。Bridge 日志显示 Foxglove 客户端订阅了原始彩色图、检测图和雷达，但对 Wi-Fi 客户端持续报 `outbox ... full`；5 秒 ROS 直读同时收到彩色 83、检测图 25、雷达点云 26、目标状态约 84 条。判断为客户端/桥接高带宽排队，非 ROS 话题整体断流。
- B 跟踪器新增两个 320×240、质量 70 的 JPEG CompressedImage 预览话题 `/perception/color_preview/compressed` 和 `/perception/detections_preview/compressed`；原有未压缩接口保留。Foxglove B 布局改订压缩预览，不再订 640×480 原始视频。Jetson 原生重建通过，隔离 ROS 的未配准二维检测、合成 B 运行和并发回归通过。在线 6 秒每个预览收到 36 帧，平均每帧约 11.8/12.6 KB；Foxglove 官方 Image 面板支持 ROS 2 `sensor_msgs/msg/CompressedImage`。用户仍需重新导入更新的布局；本轮未声称 Mac 客户端已显示成功。
- 当用户报告 `position_valid=false`、XYZ NaN 时，在线状态为 SEARCHING；一次手动锁定返回 `No fresh tracked candidates`。短窗 23 帧检测中 19 帧有人，但部分候选无 ByteTrack ID；一次深度帧全零。随后 5 秒复测深度每帧有约 5.6–6.7 万个非零像素，检测出现 ID `1:27`。再次调用锁定成功选中 `1:116`；5 秒中 64 条 TRACKING/坐标有效、37 条 LOST/无效，最近有效 XYZ 约 `(-0.052,-0.124,0.989)m`。相机预览中人体部分被前景物体遮挡、头部靠近画面边缘，轨迹不稳定；坐标无效是目标/深度当前观测条件，不是内参矩阵回到 NaN。运动继续关闭。

## 2026-09-23：单人自动锁定、唤醒应答与开机入口核对

- B 自动锁定设为整机入口默认开启：唯一已跟踪候选连续 3 帧后锁定；多人时等待手动选人；手动释放会抑制自动重锁。自动模式遇到 ByteTrack epoch 更新时先丢弃旧 ID 再重新取得当前单人。Foxglove 布局增加 ASR/TTS 状态面板，两个状态话题每秒重发当前状态。
- 当前运行期间自动取得 ID `1:1`，TargetState 为 TRACKING、位置有效；6 秒只读采样 98 条状态，98 条位置有效，期间唯一目标 ID 为 `1:6`，末值约 `(0.222,-0.165,0.717)m`。目标 ID 可随跟踪器重置而更新；坐标采用临时内参与驱动配准，样本未校验真实物理距离。
- 对照旧语音实现后确认当前版本原本未订阅唤醒词发布“我在”。DeepSeek 节点现对精确 `/voice_words=小车唤醒` 发布本地应答到 TTS，ASR 等待 1 秒并避开仍在播放时才开始识别。在线真实唤醒日志确认发布应答，用户确认听到“我在”；随后 ASR 返回文本并触发 DeepSeek/TTS 完整回答，但该次样本识别为“我操。”，识别准确率仍需短句复测。ASR/TTS 状态话题现持续显示 IDLE/LISTENING/SPEAKING 等状态。
- 原生 Jetson Humble 重建 `yolo_person_tracker`、`perception_bringup`、`xfyun_speech`、`deepseek_ros2` 成功；构建前后服务重启成功。整机含 Astra、B、N10P、Foxglove、语音和 `mini_akm` 底盘遥测，无跟随/运动节点，`/cmd_vel` 发布者数为 0。
- `roscar-robot.service` 已是 enabled，实际经 `/home/wheeltec/ROSCAR-red/scripts/start_robot.sh` 的兼容入口转发到 `/home/wheeltec/ROSCAR-current/scripts/start_robot.sh`；新入口强制 `MOTION_ENABLED=false`。冲突的旧 `roscar-route-a.service` 为 disabled/inactive。开机启动已配置并验证服务重启，不执行整车重启，因此尚未做断电后的冷启动实测。系统级 unit 文件仍有旧红色描述及 `MOTION_ENABLED=true` 环境字段，但入口脚本无条件覆盖为 false。
## 2026-09-28：ROS 外部接口在线核对

- 按用户要求检查此前编写的 ROS 外部调用接口。在线小车通过 `roscar-wifi`、ROS 域 182 读取到 Route B 的 YOLO、Astra、N10P、语音和 `mini_akm` 底盘遥测；`/cmd_vel` 发布者数为 0，底盘只有一个订阅者，未触发运动。
- 实际调用 `/perception/release_target` 成功；无人/无新鲜跟踪轨迹时调用 `/perception/lock_target` 按设计返回 `No fresh tracked candidates`，随后再次 release 成功。`/perception/target_state` 能发布真实 `source=yolo`、`is_simulated=false` 状态；当前无目标时为 SEARCHING、位置无效；`/perception/detections`、`/scan`、`/odom`、`/PowerVoltage` 均可单次读取，雷达约 10 Hz，电压约 11.95 V。
- 在线服务清单没有 `/control/set_mode`、`/control/arm`、`/control/stop`、`/control/disarm`，话题清单没有 `/chassis/cmd_vel`、`/control/state`；因此供外部程序使用的 `roscar_api` 控制接口尚未部署到当前 `/home/wheeltec/ROSCAR-current`，本轮不将其描述为在线通过，也未尝试发送速度。
- 本机直接运行 API Python 集成测试因 Mac 环境没有 `rclpy` 无法执行；在线只读调用和安全锁定/释放调用完成。最小审查为 `git diff --check`，待具备 ROS 2 Humble 容器或 Jetson 隔离测试环境后再运行 `tests/test_api_control.py` 与 `tests/test_api_examples.py`。
- 随后复用 Jetson 已安装的 Humble 工作区，在隔离域 194 运行 `tests/test_api_control.py` 与 `tests/test_api_red.py`，分别通过外部 EXTERNAL/FOLLOW 模式、速度校验、看门狗、障碍/TF/重复发布者故障和红色检测接口检查。`tests/test_api_examples.py` 的默认 2 秒启动等待在 Jetson 上未收到首条状态而失败；手动将 API launch 等待 5 秒后，`/control/state`、`/control/set_mode`、`/control/arm`、`/control/stop`、`/control/disarm` 及零速输出均实测通过，`motion_enabled=false` 时 arm 正确拒绝。
## 2026-09-28：真实外部控制保护测试与 N10P 自启动移除

- 在在线 ROS 域 182 启动临时 `motion_guard`，使用 `EXTERNAL` 模式、0.02–0.03 m/s、0.3–0.5 秒短脉冲测试 `/chassis/cmd_vel` 外部调用。保护层正确拒绝 arm，原因是 N10P 扫描含大量 `+inf` 无回波值且 `allow_infinite_clear=false`（`unknown_scan_return`）；未向底盘发送非零 `/cmd_vel`，测试进程和临时 TF 已清理。未为测试放宽雷达安全规则。
- 已将当前开机入口的 N10P 改为显式可选，`WITH_RADAR` 默认 `false`；保留 `scripts/run_radar.sh` 和手动 `with_radar:=true` 路径。同步到 Jetson 后通过杀掉旧入口触发服务重启，`roscar-robot.service` 保持 active，`roscar_n10p`/`radar_health` 节点及 `/scan`、`/radar/*` 话题均已从自启动在线图消失，`/cmd_vel` 仍无发布者。
- 用户要求恢复原 A 语音版本；已在 Jetson `/home/wheeltec/ROSCAR-current` 备份当前语音源码到 `backups/voice-before-a-20260928-114524`，复制 `/home/wheeltec/ROSCAR-red` 的 A 版本 `xfyun_speech`、`deepseek_ros2`、`voice_command_router`、启动脚本，原生构建 3 包成功，并重启在线服务。A 版本唤醒延时参数为 `wake_cycle_delay_s=2.0`，保留“我在”唤醒应答。
## 2026-09-28：移除 N10P 后的 ROS 接口复测

- 在线服务 `roscar-robot.service` 保持 active；节点为 Astra、YOLO、相机、Foxglove、A 版本语音和 `mini_akm` 底盘。确认 N10P 节点、`/scan`、`/radar/*` 均不在 ROS 图中。
- 复测 `/perception/target_state`（真实 `source=yolo`、当前 LOST、位置无效）、`/perception/detections`（空检测数组）、彩色/深度/CameraInfo 话题、目标 Marker/压缩预览、`/PowerVoltage`（11.565 V）和 `/odom`，均可读取；`/cmd_vel` 发布者仍为 0、底盘只有 1 个订阅者。
- 复测 `/perception/release_target` 成功；当前无新鲜跟踪候选时 `/perception/lock_target` 正确返回 `No fresh tracked candidates`。语音节点和 `/voice/start_listening` 服务存在。
- 当前在线入口没有 `/control/set_mode`、`/control/arm`、`/control/stop`、`/control/disarm` 或 `/chassis/cmd_vel`；外部控制 API 仍只在隔离域完成过，N10P 关闭后不能进行真实 arm，因为保护链路缺少扫描输入。没有绕过保护发车。
## 2026-09-28：N10P 关闭后的真实底盘 ROS 脉冲复测

- 用户现场观察并授权直接做真实控制链路测试。当前在线 `/cmd_vel` 预检为 0 个发布者、1 个 `wheeltec_robot` 订阅者；通过 ROS 域 182 发布端完成 DDS 发现后，先发零速，再发 `0.02 m/s × 0.30 s`，最后持续零速。收到 27 条 `/odom`，但速度和位置无变化。
- 第二次以 `0.05 m/s × 0.50 s` 重测，发布端确认订阅者数为 1，运动期间收到 11 条 `/odom`，`max_abs_vx=0`、`x_delta=0`，结束后 `/cmd_vel` 恢复 0 发布者、底盘仍为唯一订阅者。结论：ROS 发布/订阅发现链路正常，但本次未观察到下位机运动或里程计响应，不能称真实位移通过；未继续提高速度或延长时间。
- 由于 N10P 已关闭，正式 `motion_guard` 无 `/scan` 输入，不能进行带保护的 `arm` 测试；本次直接脉冲仅验证底盘 ROS 接口，后续应检查驱动命令帧、底盘固件使能/急停状态和串口回传，而不是绕过保护反复发车。
## 2026-09-28：按用户要求默认关闭雷达运动门禁

- `motion_guard` 新增只读参数 `radar_required`，并按用户要求将默认值改为 `false`；EXTERNAL/FOLLOW 均可在无 `/scan` 时完成 arm，仍保留显式 arm、请求时效、速度限制、唯一发布者和底盘命令超时。设置为 `true` 时恢复雷达数据、TF 和包络检查。
- `roscar_api` launch 增加同名参数，默认 false；README 与 ROS 接口文档已说明无雷达模式没有障碍保护，必须人工清空环境并准备急停。
- 已同步 Jetson `/home/wheeltec/ROSCAR-current`，原生重建 `motion_guard` 与 `roscar_api` 成功。在在线 ROS 域 182 启动临时 guard（无 N10P、无 `/scan`），正式调用 `/control/set_mode EXTERNAL` 和 `/control/arm`，arm 返回 `ready_without_radar`；`roscar_api chassis` 随后正常退出并调用 stop，未留下测试发布者。该次证明无雷达正式控制门禁已打开；实际里程计样本仍未形成可观测运动，不能称底盘位移验收通过。
## 2026-09-28：无雷达外部接口状态机复测

- 在在线 ROS 域 182、未启动 N10P 的情况下，正式启动临时 `motion_guard(radar_required=false)` 并运行外部接口验证。`IDLE → EXTERNAL` 成功，`/control/arm` 返回 `ready_without_radar`；外部 `/chassis/cmd_vel` 请求经 guard 转为 `/cmd_vel`，共收到 51 条输出，其中 8 条非零，最大 `linear.x=0.03 m/s`；调用 stop 后回到 STANDBY，测试发布者清理。
- 重新验证请求超时：arm 成功后停止发送约 0.5 秒，guard 进入 `FAULT`，`last_fault=request_timeout`，输出速度回零。无雷达模式的门禁和失联停车状态机均通过。
## 2026-09-28：现场观察方向控制脉冲

- 用户现场观察并明确要求执行直走、左转、右转。通过正式无雷达 `motion_guard` 外部接口顺序发送并在段间归零：直走 `0.03 m/s × 0.5 s`，左转 `+0.20 rad/s × 0.5 s`，右转 `-0.20 rad/s × 0.5 s`。
- 三段均完成 DDS 发现和请求发布：直走 guard 输出 11 条、最大 `linear.x=0.03`；左转输出 10 条、最大 `angular.z=0.20`；右转输出 10 条、最大 `angular.z=-0.20`。最后调用 stop、持续零速并清理临时 guard。
- `/odom` 仍未显示位置或速度变化，因此记录为 ROS 方向命令链路通过、实际车体位移/转向未由里程计证明；未继续提高速度或延长时长。
## 2026-09-28：底盘节点与串口复核

- 针对“是否没开底盘”的疑问，在线复核确认 `/wheeltec_robot` 正在运行，实际进程打开 `/dev/wheeltec_controller`（解析到 `/dev/ttyCH343USB1`），车型参数为 `mini_akm`，命令/反馈超时均为 0.5 s。
- `/PowerVoltage` 可读约 11.40 V，`/odom` 持续发布，驱动日志显示 `serial port opened`；因此底盘 ROS 节点和串口通信是开启的。当前临时控制节点已清理，`/cmd_vel` 目前回到 0 个发布者，这是正常待机状态。
## 2026-09-28：提高速度后的真实直行测试

- 用户现场观察并要求提高速度、延长时间。经 `/cmd_vel` 预检无其他发布者且底盘唯一订阅者存在后，通过正式无雷达 guard 发送 `0.08 m/s × 2.0 s` 直行，随后持续零速 1.5 秒并调用 stop。
- `arm=ready_without_radar`，guard 记录 40 条输出，最大 `linear.x=0.08 m/s`、角速度为 0。结束后临时 guard 清理，`/cmd_vel` 恢复 0 个发布者。
- 结束时 `/odom` 位置约 `x=0.0856 m, y=-0.0061 m`，速度已回到 0；这是本轮首次观察到与直行指令一致的非零里程计位移。实际车体方向和地面位移仍以用户现场观察为准。
## 2026-09-28：mini_akm 左右弧线真实动作完成

- 纯角速度 `linear.x=0` 的左/右转只验证了指令输出，`mini_akm` 不会原地旋转，里程计姿态无变化。随后改用实际转向车动作：左弧线 `linear.x=0.08 m/s, angular.z=+0.20 rad/s, 2 s`，右弧线 `linear.x=0.08 m/s, angular.z=-0.20 rad/s, 2 s`，两段之间持续零速。
- 正式无雷达 guard 两段均 arm/stop 成功，各收到 40 条 guard 输出。里程计：起点约 `(x=0.0854,y=-0.0061,yaw=-0.0273)`；左弧线后约 `(0.2001,0.0063,0.2018)`；右弧线后约 `(0.3563,0.0012,-0.2144)`，已观察到前进和左右转向姿态变化。
- 测试结束后临时 guard 清理，`/cmd_vel` 恢复 0 个发布者，底盘保留唯一订阅者。

## 2026-09-28：语音 ROS 控制与模式编排源码改造

- 新增 `roscar_interfaces/msg/VoiceCommand` 与 `VoiceCommandResult`，语音动作可通过类型化 ROS 消息进入统一路由；保留旧 `/voice/tool_call` 蜂鸣器 JSON 兼容入口。
- `voice_command_router` 改为本地中文规则优先、DeepSeek 未识别文本兜底的控制状态机，支持手动/跟随/待机切换、前进/倒车/左右转、停止、状态查询和蜂鸣器；手动请求仅发布 `/chassis/cmd_vel`，最终 `/cmd_vel` 仍由 `motion_guard` 独占。连续 2 秒没有新的运动命令会归零并撤销授权，启动不自动 arm。
- DeepSeek 工具扩展为 drive、set_control_mode、arm、stop、query_status、buzz，严格校验结构化参数并等待 `VoiceCommandResult`；语音配置和文档已同步更新。
- `motion_guard`/`SafetyConfig` 增加 `max_reverse_mps`，默认允许手动负线速度 `-0.15..0.15 m/s`；跟随和导航生产者仍可保持不倒车策略，纯安全测试增加负速度边界。
- 本机已完成 Python 编译、XML/YAML 解析、git diff --check 和本地解析/倒车边界检查；通过 Colima 启动的 ARM64 ROS 2 Humble 容器完成消息生成、主动包构建及既有控制/导航/底盘回归。第三次全量回归在既有 `test_api_examples.py` 的目标服务示例出现一次时序性断言失败，随后单独重跑该测试通过；语音专属 pytest 在容器中执行，未部署 Jetson 或执行实车语音控制。
- 新增 `docs/archive/语音控制交接文档.md`，记录接口、启动顺序、安全状态机、DeepSeek 工具约束、验证证据和现场验收边界，供后续部署与实车测试使用。
## 2026-09-28：自启动跟随门禁按用户要求关闭

- 自启动入口 `start_robot.sh` 现在启用 `WITH_FOLLOWER=true`、`MOTION_ENABLED=true`、`auto_arm=true`、`radar_required=false`，并仅在该入口传入 `geometry_confirmed=true`、`mount_calibrated=true`、`stopping_model_confirmed=true`；安全配置文件默认值仍不改。
- `follow.launch.py` 新增三个确认参数并传给 guard。Jetson 服务重启后 `motion_guard`、`person_follower`、YOLO 和底盘均在线；参数读回 geometry/mount/stopping/auto_arm 均为 true。当前无人/无有效目标时状态为 `STANDBY`、`target_invalid`、速度保持零，等待有效 YOLO 目标后自动 arm。
## 2026-09-28：自启动跟随现场诊断

- 用户站到相机前后，YOLO 确实检测到人（例如 ID `1:32`，置信度约 0.84），但 `/perception/target_state` 连续返回 `TRACKING / Tracked; torso depth rejected`，`position_valid=false`。10 秒采样 168 帧中仅 3 帧有有效三维位置，跟随请求保持零速。
- `motion_guard` 因 `target_invalid` 进入 FAULT；调用 `/control/stop` 后，目标深度仍无效，自动 arm 不能恢复。当前问题是注册深度的躯干 ROI 质量不足，不是跟随节点未启动或门禁参数未生效。
## 2026-09-28：自启动跟随目标重锁并自动 arm

- 用户现场开始跟随后，初始目标因 RGB-D 深度拒绝和 ByteTrack 流重置进入 `target_invalid`/`Selected track absent`；调用 `/perception/lock_target` 成功锁定 `1:116`。
- 重锁后目标状态为真实 `TRACKING`、`position_valid=true`、`detail=Tracked; registered torso depth`，示例坐标 `(0.198,0.020,0.934)m`、水平距离约 `0.954m`。`motion_guard` 自动进入 `ARMED`，`ready=true`、`reason=ready_without_radar`，跟随链路已具备运动条件。
## 2026-09-28：跟随运行中目标轨迹丢失

- 用户反馈开机跟随不动作。在线状态为 `motion_guard=FAULT`、`reason=target_invalid`；`person_follower` 仍 enabled，但 `/control/cmd_vel_request` 和 `/cmd_vel` 均为零。
- `/perception/target_state` 返回 `Selected track absent; explicit relock required after stream reset`，当前目标 ID 已变化到 `1:268`/`1:270`；调用 `/perception/lock_target` 时返回 `No fresh tracked candidates`。原因是 YOLO/深度轨迹在运行中重置，自动跟随不会在故障后自动换人续动，需目标稳定后重新锁定。
## 2026-09-28 完全移除 motion_guard 运行门禁

- 按用户要求，跟随启动链路改为 `person_follower → /cmd_vel → wheeltec_robot`，`follow.launch.py` 不再启动 `motion_guard`。
- `person_follower` 新增 `direct_cmd_vel` 参数；直接模式发布 `geometry_msgs/Twist`，仍保留真实目标、观测时效、唯一目标发布者检查、跟随速度上限和退出归零。
- Jetson `/home/wheeltec/ROSCAR-current` 已重建 `astra_body_adapter`、`motion_guard` 并重启自启动。在线核对无 `/motion_guard`，`/cmd_vel` 仅有 `person_follower` 一个发布者和底盘一个订阅者。
- 本轮本机 Python/Bash 语法检查、`git diff --check` 通过；Jetson 原生构建通过。已明确失去 motion_guard 的请求 watchdog、故障锁存、雷达/障碍检查和单出口保护。
## 2026-09-28 Foxglove 可视化恢复

- 在线检查确认 `foxglove_bridge` 正在 `0.0.0.0:8765` 监听，ROS `/perception/target_state`、检测框和压缩图像话题均有数据。
- Foxglove 原连接的发送队列因旧原始图像面板持续出现 `outbox full`，导致图像面板等待消息；重启 B/Foxglove 子模块、重新连接 `ws://192.168.1.240:8765` 后，压缩检测图像主题恢复订阅。
- 当前 Foxglove 仍会显示目标状态；目标是否有效由 YOLO 跟踪状态决定，与 Bridge 连接问题分开。
## 2026-09-28 Foxglove 队列问题复核

- 截图所示状态确认为客户端数据流卡住：ROS 话题与 Bridge 频道存在，客户端也成功订阅了 `/perception/color_preview/compressed`、`/perception/target_state` 和 Marker，但 Bridge 随后持续报告该客户端 `outbox full`。
- 重启 Foxglove 客户端和 Bridge 后可重新建立订阅，约 20 秒后队列再次填满；当前未将其误判为相机或 YOLO 节点停止。需要降低 Foxglove 图像流负载或进一步调整 Bridge/客户端队列策略。

## 2026-09-28 Foxglove 网络诊断补充

- 更正此前将 `outbox full` 直接归因于客户端或原始图像的判断：该日志仅证明发送积压，不能单独确定根因。
- 本轮 `ss -tin` 实测 Foxglove 连接 bytes_sent=916754、bytes_retrans=273672、Send-Q=92672，delivery_rate=13976bps、cwnd=1；ping 16–422ms，SSH 偶发连接超时。证据支持网络传输受阻，尚未确定具体无线干扰来源。
- Jetson 无线接口 wlP1p1s0 使用 2412MHz、信号 -65dBm、收发协商速率 6Mbps、Power save on；有线 enP8p1s0 DOWN。尝试关闭无线省电被 sudo 密码要求阻止，未修改该设置。本轮未重启运行栈。
## 2026-09-28 Astra 深度躯干测距容错调整

- 在线采样确认深度为 640×480 `16UC1`，全图有效深度约 52%–56%；躯干 ROI 有效率常在 27%–31%，原 `measure()` 的 30% 门槛和 IQR 阈值会频繁触发 `Tracked; torso depth rejected`。
- `yolo_person_tracker/depth.py` 将最低有效比例由 0.30 调为 0.15，并将离散度上限调整为 `max(0.35, 0.3*z)`；仍保留 0.2–8m 范围、中位数和最少样本检查，避免把全背景/稀疏噪声当作距离。
- 本机 3 项深度单测通过；Jetson 原生重建 `yolo_person_tracker` 成功。重启后在线连续采样已恢复 `Tracked; registered torso depth`。
## 2026-09-28 YOLO 人体框多区域深度测距

- 按用户要求，`yolo_person_tracker` 不再只依赖躯干 ROI；同一 YOLO 人体框内依次尝试躯干、头肩、下身、左侧和右侧区域，选择有效深度支持率最高的稳定区域。
- 每个候选区域仍限制在对应 YOLO 框内，并保留 0.2–8m 范围、最少样本、深度离散度和中位数过滤，避免跨目标或背景深度混入。
- TargetState 细节改为 `Tracked; registered body-part depth` / `Tracked; body-part depth rejected`，明确不再声称一定来自躯干。
- 本机深度单测和语法检查通过；Jetson 原生 `yolo_person_tracker` 构建成功并已重启。重启后在线当时无人/未形成稳定候选，尚未完成真人多部位深度实测。
## 2026-09-28 背对相机跟随优化

- 多区域测距进一步改为在同一 YOLO 框内优先选择“最近的稳定深度区域”，降低背景墙/地面有效像素较多时抢占人体距离的风险，适合背部、肩部或腿部部分深度可见的情况。
- 新增深度单测：躯干区域为空时，能从同一人体框的下身区域恢复距离；4 项深度单测通过。
- Jetson 已原生重建并重启 `yolo_person_tracker`。当前目标已释放，现场没有稳定目标可作真人背对相机验收；需要用户站到相机前重新锁定后验证跟随轨迹。
## 2026-09-28 数据集与 DJI Neo 方案评估

- 检索并核对 Bonn RGB-D Dynamic Dataset：单个 `rgbd_bonn_crowd` 约 515.9 MB，RGB/深度已配准；本机可用空间约 31 GB，但官方 ZIP 下载速度低于约 20 KB/s，无法在本轮合理完成，已清理未完成的部分文件。
- DJI Neo 官方规格/手册确认：原版 Neo 的跟随主要是视觉人体跟踪，只有向下视觉定位，明确不支持避障；Follow Me 丢失目标时悬停，目标接近时不后退。它可借鉴目标保持、丢失悬停和从后方跟随策略，不能直接替代当前 RGB-D 深度方案。
- 公开 RGB-D 数据集可用于算法回放，但不同相机的深度空洞和标定分布与 Astra S 不同；针对当前问题，优先录制 Astra S 的真实背对相机 ROS bag 更有价值。

## 2026-09-28 Mac 端 Astra RGB-D 录制入口

- 新增 `scripts/mac_record_rgbd.py` 与 `docs/archive/Mac端Astra RGB-D录制.md`。脚本使用 OpenNI2 同步采集彩色/深度，硬性要求深度到彩色配准，保存 16 位毫米深度 PNG、彩色 PNG、帧时间戳和元数据；缺少 SDK、相机或配准能力时明确退出，不把 RGB-only 视频冒充 RGB-D 数据。
- 本机已确认 Pillow/numpy 可用，但当前 USB 列表没有 Astra S，Python 也没有 OpenNI2 绑定，因此只完成脚本语法/帮助检查，尚未进行实机录制。插入相机并准备对应 OpenNI2 动态库后再做现场采集。

## 2026-09-28 拓展坞识别 Astra S

- Mac 通过 `ioreg -p IOUSB` 已识别 `ORBBEC ASTRA S`，说明拓展坞 USB 透传正常；`system_profiler SPUSBDataType` 未显示完整条目只是枚举工具差异。
- 已创建本地 `.venv-mac-rgbd`/`.venv-mac-rgbd39` 并安装 `openni`、Pillow、numpy。Python 3.14 的 `openni` 绑定不兼容，Python 3.9 可导入，但因缺少 `libOpenNI2.dylib` 尚不能初始化；官方 OpenNI_SDK 当前发布资产没有 macOS 二进制包。
- 尝试从上游源码构建 OpenNI2：补齐 Homebrew `libusb` 后，编译阶段通过，链接阶段因上游旧 Makefile 默认包含已废弃 i386 架构且 macOS CoreFoundation/IOKit 链接配置过时失败。临时源码和构建目录已清理；未把未验证二进制放入项目。

## 2026-09-28 找到 Astra S 的 macOS 适配库

- 从官方 OrbbecSDK v1.10.16 macOS ARM64/x86 发布包验证 `libOrbbecSDK.1.10.16.dylib`：Mac 实际识别并创建 `Astra S`，PID `0x0402`，固件 `RD109Y-007`，列出 IR/Color/Depth 三个传感器。该库内部兼容 Astra S 的传统 OpenNI 协议，绕过了缺少 macOS `libOpenNI2.dylib` 的问题。
- 新增 `scripts/mac_record_orbbec_rgbd.cpp` 与 `scripts/mac_record_orbbec_rgbd.sh`：使用 Orbbec SDK v1 的硬件 D2C 对齐和 `waitForFrames` 成对取帧，保存 RGB8/16 位毫米深度原始帧、时间戳和元数据。实测确认 Astra S 不支持新版 SDK 的显式 `enableFrameSync`，已移除该硬失败条件；项目录制器尚未完成一段正式数据采集。
- 录制器短测发现 Astra S 在当前拓展坞/USB2.0 链路下，SDK 能枚举并创建设备，但启动彩色流时报 `Match openni video mode failed`；尝试硬件/软件/关闭 D2C、320×240 与 640×480 配置均未形成帧。官方枚举与设备打开已验证，正式录制仍需调整 USB 直连/供电或使用 SDK 支持的确切模式。

## 2026-09-28 PR 复审修复：跟踪保鲜与连续语音超时

- 修复 `yolo_person_tracker` 的短时深度持有保鲜语义：为每个 track 额外记录真实测量时间戳，持有位置时把 `TargetState.observation_stamp` 回填到原测量时刻，避免“新发布头 + 旧位置”绕过下游 `target_timeout_s` 判定。
- 修复 `voice_command_router` 连续会话下的运动超时行为：`EXTERNAL` 模式超时后始终走 `_stop_motion(..., set_idle=True)`，撤销授权并退出手动模式；持续唤醒会话仍保留，仅取消“超时后继续保留授权”的不安全分支。
- 最小审查：本机为测试补齐 `pytest`/`numpy` 后，`yolo_person_tracker` 23 项与 `voice_command_router` 14 项测试全部通过；`parallel_validation` 的 Code Review/CodeQL 均无新增告警。

## 2026-09-28 Astra OpenNI Viewer 实机验证

- Mac 已安装 `/Applications/Astra OpenNI Viewer.app`。通过拓展坞连接的 Astra S 已在该应用中显示实时深度伪彩色画面，底部状态显示 `Capture Formats - Depth: Lossless | Image: Lossy | IR: Lossless`，证明 Viewer 的旧 OpenNI 适配链路能实际取流。
- 当前 Viewer 画面显示 `Image registration is off`；它适合先做深度/彩色流与录制验证，但要用于人体框深度测距仍需打开配准或保存原始流后按标定离线配准。其 File 菜单提供 Save/Save As，尚未把保存动作当作 RGB-D 数据录制完成。
- 已通过 Viewer 快捷键 `i` 打开配准，状态栏确认 `Image registration is on`；再用 `s` 开始、`x` 停止录制约 10 秒，生成约 87 MB 的 `Captured.oni`。日志显示彩色/深度约 30 FPS，已归档到 `data/rgbd-recordings/astra-viewer-20260928-152549/`，附带录制说明，可用于后续 ONI 原始流回放。
- 覆盖行为已实测：再次按 `s` 录制约 3 秒、按 `x` 停止后，固定路径 `~/Library/Orbbec/OpenNI-MacOSX-x64-2.3/Tools/Captured.oni` inode 未变、mtime 更新、大小由 91,036,130 变为 74,888,746 字节，确认新录制会原地覆盖旧文件。后续必须先归档再开始下一次录制。

## 2026-09-28 语音交接续办与本版本无雷达入口

- 用户明确本版本不启动雷达。start_robot.sh 固定 WITH_RADAR=false；start_project.sh 与 B/Foxglove 脚本仅在显式启用时加载 radar_install、检查 lslidar_driver，关闭时不再依赖雷达构建环境。运行 guard 保持 radar_required=false，交接文档同步说明无雷达障碍保护。
- 最小审查发现既有 guard 故障注入测试依赖旧默认值：未启用雷达却断言障碍 FAULT；已只为合成测试显式设置 radar_required=true，保留障碍/TF 故障覆盖，不影响实际启动配置。此前将该失败描述为时序问题不准确，现予更正。
- ARM64 Humble 容器主动包与底盘包构建、guard/真实 C++ 驱动伪串口专项及语音 pytest 通过，证据 artifacts/voice-targeted-verification.log。全量回归另在 API 示例模式切换时失败，未声明全量通过，日志 artifacts/voice-follow-regression-final.log。
- Bash 语法、ShellCheck、git diff --check 通过。复用原有镜像，临时容器及内部构建输出随 --rm 清理。Wi-Fi SSH 连接超时，未部署、未启动实物雷达或执行实车运动；远端最新控制架构仍需在线核对。

## 2026-09-28 Astra Viewer 自动归档

- 修改 `/Applications/Astra OpenNI Viewer.app/Contents/MacOS/launcher`：启动时先归档遗留 `Captured.oni`；Viewer 运行期间轮询文件，检测到录制停止且大小/mtime 稳定 3 秒后自动复制到 `data/rgbd-recordings/astra-viewer-auto-YYYYMMDD-HHMMSS/`。
- 已实测一轮 `s` 录制约 5 秒、`x` 停止，自动生成一份约 125 MB 的归档；启动初始化产生的两份旧测试归档已清理。`zsh -n` 与 `git diff --check` 通过。

## 2026-09-28 Astra Viewer 完整录制可用性检查

- 用户刚完成的一段自动归档录制位于 `data/rgbd-recordings/astra-viewer-auto-20260928-155338/Captured.oni`，文件大小 131,013,270 bytes（约 125 MiB），伴随自动归档 README。
- ONI 内容包含 `Astra`、`Depth`、`Image`、`oniPixelFormat`、`RegistrationType` 等容器/流元数据；文件不是空文件或截断到零长度。对应 Astra Viewer 会话约 104 秒，稳定区间 RGB/Depth 约 29.5–30 FPS。
- 会话日志有两段短暂 USB 帧损坏/序号跳变告警，主要集中在启动早期和约 92 秒处；约 90 秒处 FPS 短降至 26–27，随后恢复约 30 FPS。结论：录制可用于 ONI 回放和离线算法验证，但不视为逐帧无损数据；若训练需要连续无缺帧，建议改用直连 USB、避免扩展坞并分段录制。
- 本轮只读检查，未修改录制文件；`git diff --check` 通过。

- 2026-09-28 15:53 录制回放：为 Astra Viewer 启动器增加可选 `ASTRA_VIEWER_URI`，可通过应用方式加载指定 ONI 文件；已打开 `astra-viewer-auto-20260928-155338/Captured.oni`，画面同时显示深度伪彩与 RGB，确认该段可直接回放。`git diff --check` 通过。

- 2026-09-28 最新录制复核：归档中最新文件为 `astra-viewer-auto-20260928-160126/Captured.oni`，584,212,592 bytes；15:59:02、15:59:31、16:00:13、16:01:26 四个归档内容 SHA-1 相同，属于同一段录制的重复归档。已加载 16:01:26 回放，Astra Viewer 正常显示深度与 RGB。

- 2026-09-28 16:01 录制归档清理：用户确认保留 `astra-viewer-auto-20260928-160126`；删除 15:59:02、15:59:31、16:00:13 三个经 SHA-1 确认完全相同的重复目录，15:35 和 15:53 两段独立录制保留。

- 2026-09-28 录制归档去重：启动器增加 SHA-1 标记，重复启动/回放同一 `Captured.oni` 时跳过重复复制；文档同步说明。清理后保留四段不同内容（15:25、15:35、15:53、16:01），`git diff --check` 通过。

- 2026-09-28 配准状态核对：日志确认最新 16:01 录制会话曾成功设置 `Depth.Registration=1`（约会话 30.22–32.48 秒、33.20–33.68 秒），但随后又切回 0；因此该录制不是全程配准。回放状态栏显示 off 与文件实际曾短时开启并不矛盾。

- 2026-09-28 Astra Viewer 启动修复：回放请求清除后发现启动器 heredoc 终止符缩进导致 zsh parse error，已修正并用 `zsh -n`、实际启动和 Astra 实时画面验证；应用恢复正常打开，URI 为 `(NULL)`。

## 2026-09-28 网口部署语音版本（未完成最终语音验收）

- 用户接入网口后授权实际部署。通过 `roscar-ethernet` 同步白名单到 Jetson `/home/wheeltec/ROSCAR-current`，未同步凭据、权重或录制文件；远端 13 个主动包原生 Humble 构建成功。
- 重启后的项目栈确认相机、YOLO、person_follower、mini_akm 底盘、ASR/TTS 和 `motion_guard(radar_required=false)` 启动，未发现 `/scan` 或 `/radar/*`，无雷达节点。
- 现场语音启动暴露远端旧 overlay 的 Python 路径问题：`voice_command_router` 与 `deepseek_chat` 导入 `roscar_interfaces.msg` 失败并退出，ASR/TTS 仍在。当前已在本地源码加入活动工作区接口路径优先导入，并准备重新同步/重建。
- 修复同步过程中网口 SSH 被 `192.168.100.2` 主动断开，后续连接仍失败；因此本轮不能声称语音控制已在车上可用，也未发出任何运动指令。待 SSH 恢复后只需重新同步语音两个节点、重建并验收 `/voice/command`、`/voice/command_result` 和 `/chassis/cmd_vel`。

- 2026-09-28 16:27 新录制核对：Astra Viewer 会话先保持 `Depth.Registration=0`，约 11.67 秒成功切换为 `1`，之后至关闭保持开启；因关闭过快未触发自动归档，已从 `Tools/Captured.oni` 补归档并保留原始文件。

## 2026-09-28 网口语音部署完成

- 网口 SSH 恢复后，将接口路径和启动脚本修复同步到 `/home/wheeltec/ROSCAR-current`；远端清理旧 build/install 后重建语音接口、路由和 DeepSeek 包成功。
- 修复两处部署问题：语音脚本改用项目根 `install/`（不再误用 `ros2_ws/install`），并显式设置当前 `roscar_interfaces` Python/C 库路径；总入口同步改用项目根 install。
- 最终在线核对：`/motion_guard`、`/person_follower`、`/voice_command_router`、`/deepseek_chat`、ASR、TTS 和 `wheeltec_robot` 均运行；`/cmd_vel` 1 个发布者、1 个底盘订阅者；`/voice/command` 与 `/voice/command_result` 各 1 发布者/1 订阅者；`radar_required=false`。
- `/scan` 仅有 motion_guard 订阅者、无发布者；未启动 lslidar/radar 进程。未发送语音运动命令，未执行实车动作。

## 2026-09-28 Foxglove 语音状态面板补齐

- 网口核对确认 Jetson Foxglove Bridge 仍监听 `0.0.0.0:8765`，客户端已建立连接并订阅语音相关话题；桥接进程未失效。
- 当前语音失败点在唤醒后的 ASR 音频发送：日志出现 `WebSocketTimeoutException during SENDING_AUDIO`，随后本地 VAD 报未检测到超过能量阈值的语音；这不是 Foxglove 显示层故障。
- 为 `foxglove/b-radar-layout.json` 增加 `/voice_words`、`/voice/chat_state`、`/voice/command_result` Raw Messages 配置，并同步到 `/home/wheeltec/ROSCAR-current`。未启动雷达，未发送底盘运动指令。
- JSON 校验通过；尚未重新加载用户当前 Foxglove 窗口布局。

- 2026-09-28 16:53 新录制检查：最新归档 `astra-viewer-auto-20260928-165254/Captured.oni`，849,448,902 bytes，约 112 秒；会话约 1.46 秒处为 `Depth.Registration=0`，5.20 秒成功切换为 `1`，之后至关闭未再切回 0；RGB/Depth 长段约 29–30 FPS。该段后半程可用于配准 RGB-D 跟随优化，开头约 5 秒需单独标记为未配准。

- 2026-09-28 跟随锁定连续性优化首轮：YOLO 选择器新增默认 0.35 秒短时锁定保持窗口，选中轨迹短暂漏检时保留身份但没有当前深度位置，控制层仍因 `position_valid=false` 保持停车；轨迹恢复可继续使用同一锁定。新增 `track_hold_s` launch 参数，完善丢失状态测试。Python 编译及 yolo_person_tracker 18 项逻辑测试通过；未接入车辆、未宣称录制回放已完成识别率验收。

- 2026-09-28 跟随连续性优化第二轮：新增按 ByteTrack ID 的 XYZ 时间滤波（默认 alpha=0.35），大于 0.8 m 的跳变重置；深度无效不延续为有效位置。新增 `depth_smoothing_alpha`、`depth_jump_reset_m` launch 参数。YOLO 包 Python 编译及 20 项逻辑测试通过，未实机部署。

- 2026-09-28 跟随连续性优化第三轮：新增短窗口轨迹换 ID 重捕获，要求新框与上一目标中心距离（默认不超过 max(30 px, 25% 图像宽度)）及面积比 0.35–2.8 合理；远处或尺寸不符目标不继承锁定。新增 `reacquire_s`、`reacquire_center_fraction` 参数。22 项 YOLO/深度/状态逻辑测试通过，未实机部署。

## 2026-09-28 本版本取消雷达控制门禁

- 按用户要求，将语音交接文档、ROS 接口文档和 `motion_guard` 说明明确为：本版本不启动雷达，`radar_required` 固定为 `false`，模式切换、arm 和故障判定不等待 `/scan`、雷达 TF 或雷达净空结果。
- 保留模式、请求/目标时效、重复发布者、底盘自身停车和人工急停要求；未修改雷达驱动代码，也未启动雷达。
- 文档改动通过 `git diff --check` 审查。
## 2026-09-28：V5.1 语音控制移除蜂鸣器入口

## 2026-09-28：V5.1 语音控制移除蜂鸣器入口

- 在 V5 (`8510805`) 上定点修改，未应用基于旧版本的 stash：DeepSeek 不再向模型提供 `buzz`，结构化调用白名单也拒绝 `buzz`；语音路由不再订阅旧 `/voice/tool_call` 蜂鸣器 JSON 或接受 `BUZZ`，也不创建蜂鸣器发布者。
- 语音启动文件与配置删除蜂鸣器参数及 GPIO 节点，`run_voice_assistant.sh` 不再传 `enable_buzzer`。V5 的中文命令、本地规则、结构化运动/状态工具、讯飞 ASR/TTS 和唤醒应答保持原链路。
- 保留独立 `buzzer_gpio_node.py`、`parse_buzz_command` 及对应测试，便于以后单独评估硬件；更新项目和语音文档。当前版本标记为 V5.1。
- 本机结构检查通过（13 包）；语音相关纯逻辑测试 `21 passed, 2 skipped`，新增的两项路由行为测试因当前 WSL 缺少 ROS 2 `rclpy` 而跳过。Python 编译、语音 YAML 解析、Bash 语法及定点 `git diff --check` 均通过；未在 Jetson 部署或实车执行。

## 2026-09-28：离线语音独立分支和隔离实机验证

- 从 V5.1 `c84d838` 建立 `codex/offline-voice-v5.2`，工作树在 WSL `/home/ubuntu/works/ROS-CAR-offline-voice`；原 `/mnt/e/works/newcar/ROS-CAR` 工作树中的换行差异和 stash 未动。
- 新增 `offline_voice`：sherpa-onnx 流式 Paraformer INT8 ASR、MeloTTS、本机 Ollama/Qwen3 1.7B。沿用 V5.1 的本地命令路由和受限 `VoiceCommand` 工具；离线入口不读取讯飞/DeepSeek 密钥，HTTP 客户端只允许本机地址且禁用代理。`VOICE_BACKEND=online` 保留原入口作为回退。
- Jetson `/home/wheeltec/ROSCAR-offline` 隔离安装 sherpa-onnx 1.13.8、Ollama 0.34.0 JetPack 6、本地 Qwen3 模型及 ASR/TTS 模型。官方 Ollama 归档哈希已核对；模型和权重未加入 Git。端侧 ASR 样例识别为“昨天是 monday today is 零八二 the day after tomorrow 是星期三”；TTS “我在”生成 44.1 kHz、23552 样本；Qwen3 回答和 `query_status` 工具调用成功，热态工具调用约 0.75 秒。
- 发现车上现有 `/home/wheeltec/ROSCAR-current` 安装层比仓库 V5.1 旧，仍有 `buzz`。隔离 overlay 因此从本分支重建 `xfyun_speech`、`deepseek_ros2`、`voice_command_router`、`offline_voice` 四包成功；新安装的聊天与路由节点代码不含蜂鸣器调用。
- 在 ROS 域 183、`enable_wake_driver=false`、`voice_control_enabled=false` 下四个离线节点启动成功；`/voice/unhandled_text` 经本机 Qwen3 返回 `/voice/assistant_text`，TTS 节点无报错；手动 ASR 空唤醒正确忽略。单独发送“查询小车状态”时 Qwen3 发出结构化 `QUERY_STATUS`，禁用的路由返回“语音控制已关闭”，未产生车体动作。未验证真人发音的识别率和扬声器主观音质。
- 在线整车栈同时运行且 Qwen3 GPU 加载时，Jetson RAM 约 5.4 GiB 已用、1.7 GiB 可用、swap 约 101 MiB；停止隔离语音后约 3.4 GiB 可用。离线启动脚本的独立 Ollama 与 ROS 进程组经停止测试均退出，原 `/home/wheeltec/ROSCAR-current` 的在线语音、相机、感知和底盘进程仍运行，正式部署未切换。
- 本机 `offline_voice` 的 2 个 HTTP 客户端单测、14 包结构检查、Python 编译、Bash 语法和 `git diff --check` 通过；隔离 overlay 的 4 包 Jetson Humble 构建通过。根据用户要求，后续远端操作改为 WSL 中的 Paramiko 密钥连接。
- 代码已在 WSL 专用分支本地提交；尝试用 WSL Git 推送到贡献者 fork 时因 WSL 未配置 GitHub HTTPS 凭据而停止，尚未推送远端。车上正式部署和原仓库工作树未改。

- 2026-09-28 离线 ONI 评估入口：新增 `scripts/analyze_oni.cpp` / `scripts/analyze_oni.sh`，使用 Astra OpenNI 2.3 回放读取 RGB/Depth，输出帧数、时间跨度、分辨率和有效深度比例。最新 16:53 录制前 300 帧约 10.107 秒，640x480 RGB/Depth，深度 0.2–8m 有效率约 54.4%；短样本读取成功。完整 112 秒扫描在本机旧 x86 OpenNI 回放库上超过单次检查窗口，未宣称已完成全片逐帧识别率统计。

## 2026-09-28 语音改为持续控制会话

- `voice_command_router` 新增持续会话状态：首次 `/voice_words: 小车唤醒` 开启会话，ASR 每轮完成后自动调用 `/voice/start_listening` 进入下一轮；再次唤醒事件退出会话并执行停止/回到 IDLE。
- 持续会话不取消速度请求超时和底盘停车保护；无新运动指令时速度归零，只有会话保持语音监听授权。
- 已更新语音交接文档和路由器 README；本机 Python 语法检查通过，尚未完成 Jetson 编译和现场连续语音验收。

## 2026-09-28 修复持续语音监听衔接

- 发现持续会话中 ASR 发布文本时仍处于 busy 状态，路由器立即调用 `/voice/start_listening` 会被 ASR 拒绝，造成下一轮识别间歇失效。
- 路由器现将下一轮监听延迟约 350 ms，并由定时器在服务可用时发起，避免与 ASR 清理上一轮请求竞争。
- 本机语法检查通过；需在 Jetson 重编译并现场连续说多条命令验证。

- 2026-09-28 跟随连续性优化第四轮：深度测量加入人体候选区域小孔局部中值修复、多部位深度簇投票，并将默认人体区域有效阈值降至 8%；锁定保持默认 0.8 秒、换 ID 重捕获默认 1.2 秒。保留大跳变重置和无效深度停车语义。22 项逻辑测试及 Python 编译通过，未部署实车。

## 2026-09-28 放宽遥控模式语音同义词

- 现场 ASR 将“开始遥控”识别为“遥控模式”，原本地解析器将其判为不明确指令。
- 新增“遥控模式”“进入遥控”到 `EXTERNAL` 授权命令，并同步更新语音文档。

- 2026-09-28 有限位置保持与录制评估：新增 `position_hold_s` 默认 0.25 秒；深度短暂无效时输出带 `measurement_age_s` 的短时保持位置，超过窗口自动失效，控制 freshness 检查仍可停车。最新 16:53 ONI 以每 5 帧抽样（680 帧、约 113.3 秒）运行当前 YOLO26s + ByteTrack，检测到人 678/680 帧，单人 598 帧，多人 80 帧，零人 2 帧；按当前单人连续 3 帧确认的保守规则锁定约 92.3 秒（81.5%）。该统计未包含真实深度区域有效性，也未替代完整 ROS 节点实机验收。

## 2026-09-28 增加“开启遥控”语音别名

- Foxglove 实测 ASR 输出为“开启遥控”，解析器原先未收录，现加入 `EXTERNAL` 授权别名；同时加入“遥控”。

## 2026-09-28 修复首轮 ASR 失败后的持续监听恢复

- 持续会话首轮 ASR 若因能量阈值或网络错误失败，不会发布 `/voice/asr_text`，原路由器无法安排下一轮监听。
- 路由器现订阅 `/voice/asr_state`，持续会话中检测到 ASR 回到 `IDLE` 即重新排队监听，识别失败后也能恢复。
- 本机语法检查通过，待 Jetson 重编译和连续会话验收。

## 2026-09-28 增加持续监听保活

- 现场持续会话只有开启日志、没有后续 ASR 事件；在状态回调之外增加约 1 秒低频监听保活。
- ASR 忙时服务请求会被安全拒绝，空闲时自动接收下一轮；不改变速度、授权和停车保护。

## 2026-09-28 当前跟随逻辑部署

- 将人体跟随优化涉及的 `yolo_person_tracker`（检测框短暂保持、ID 近邻重捕获、深度多区域投票/小孔洞修复/平滑、0.25 秒有界位置保持）和 `perception_bringup` 启动参数部署到 Jetson `/home/wheeltec/ROSCAR-current`；远端源码与本地 SHA-256 一致。
- 远端 `yolo_person_tracker` 与 `perception_bringup` 原生 Humble 构建成功；远端跟踪器单元测试 22 项全部通过。在线 B 路线已由现有 supervisor 重新拉起，读回 `position_hold_s=0.25`、`depth_smoothing_alpha=0.35`、`depth_min_fraction=0.08`；`/cmd_vel` 抽样为零速，本轮未执行运动测试。
- 远端另有 `/home/wheeltec/ROSCAR` 开发副本同步并完成依赖构建；实际运行副本为 `/home/wheeltec/ROSCAR-current`。清理了错误复制到 `ros2_ws/src/` 顶层的临时 Python 文件。最小审查：`git diff --check` 通过。



## 2026-09-29 YOLO 三维卡尔曼与 TensorRT

- 用户确认仅修改 YOLO 三维位置滤波与 TensorRT；随后授权上车测试，要求与正在修改语音的朋友隔离。未修改语音源码或配置。板端代码验证使用 `/home/wheeltec/roscar-yolo-validation-20260929`，不覆盖正式源码，不再重启整套服务。
- `DepthTrackFilter` 替换为 XYZ+速度六维恒速卡尔曼，按实际观测间隔预测、Joseph 协方差更新；深度统计/异常值处理和 ByteTrack 框滤波保留。支持缺测有界预测、跳变/时钟倒退/长间断重置、过期轨迹清理。初始测量标准差 0.08m、加速度标准差 2m/s² 尚未实车标定。
- 修正发布测量年龄覆盖问题：计入观测到发布的延迟以及预测距离上次真实测量的间隔；发布时再次检查预测窗口，不让定时器刷新旧测量有效期。
- 本地 B 管理入口默认 `yolo26s-fp16.engine`，缺引擎报错；显式 MODEL_PATH 可选 PyTorch 基线。导出器增加跨进程锁和 4GiB 剩余磁盘检查。新增只读采帧、同帧后端基准和独立命名空间真实 RGB-D 验证脚本。
- 已检查 Jetson 约 98GiB 可用空间；复用 CUDA torch 2.6.0-rc1、TensorRT 10.3.0、Ultralytics 8.4.156，仅在 `.venv-yolo` 补 ONNX 1.17.0/protobuf 3.20.3。pip check 同时报告已有系统可见依赖不一致（系统 OpenCV 无 opencv-python 分发记录、jupyter/anyio、pipx/argcomplete），未为此替换系统环境或语音依赖。
- 板端开始验证前调用 `/control/disarm`；发现终止总入口会被 systemd 自动重启后，再次 disarm，并设 `/person_follower enabled=false`。用户后续限定只改本模块，本轮不再操作总服务。没有发送运动指令，也不自动恢复跟随。
- 引擎初次构建时网络安装完成与重试重叠，短暂出现两个构建进程；已终止重复进程，并给导出器补互斥锁。初次构建日志含内存不足跳过 tactic，最终性能必须以实际加载/同帧测试为准，不根据 FP16 标签宣称加速。
- 本机 Linux ARM64 Humble 8 个相关包构建通过；26 项逻辑测试、真实 ROS 合成 RGB-D（含预测总年龄与超时失效）及并发测试通过，日志 `artifacts/kalman-20260929.log`。Jetson 隔离目录两包原生构建与同组测试通过；并发测试退出时出现一条 rclpy Destroyable 清理警告，进程退出码为 0，断言通过，不据此宣称无任何运行告警。

- 2026-09-29 上车 B 隔离验证：在 `/home/wheeltec/roscar-yolo-validation-20260929` 使用独立 namespace `/validation_yolo_20260929`，只启动真实 YOLO RGB-D 感知，不启动跟随/底盘，不修改语音。TensorRT FP16 engine 成功加载，60 秒无推理错误；收到 568 条检测消息，参数读回 `kalman_measurement_std_m=0.08`、`kalman_acceleration_std_mps2=2.0`。现场窗口无人，状态为 SEARCHING/NOT_READY/STALE，未产生有效人体坐标，不能视为真人跟踪或卡尔曼坐标验收。结果保留在远端隔离目录 `artifacts/live-kalman.json`。
- 同一批 30 帧真实彩色图的后端对比：PyTorch 平均 35.508 ms、P95 40.058 ms；TensorRT 平均 25.653 ms、P95 28.273 ms；平均约 1.384 倍，检测数量一致率 1.0。画面无人，因此仅是推理/链路性能对比，不是人体识别准确率验收。结果保留在远端隔离目录 `artifacts/backend-comparison.json`。
- 首次 TensorRT 构建生成约 23 MB engine，Jetson 日志显示引擎生成约 848 秒、加载成功；构建期间出现低可用内存跳过 tactic 的警告，但最终引擎通过加载和空图 smoke test。正式运行仍未切换到该 engine；需后续有人在画面前时重复独立验证，并再评估内存与长期稳定性。
- 2026-09-29 真人 TensorRT+卡尔曼只读验收：用户现场对准人体后，在隔离目录与 `/validation_yolo_20260929` namespace 运行 45 秒，未启动跟随/底盘，语音不变。收到 152 条检测消息，状态 TRACKING 414 次，产生 414 条有效 XYZ；Z 范围 0.854–0.891m，中位数约 0.882m。`measurement_age_s` 最大约 0.494s，表明卡尔曼短时预测未刷新真实测量年龄；节点 error 为空。结果 `/home/wheeltec/roscar-yolo-validation-20260929/artifacts/live-kalman-person.json`。TensorRT 加载有跨设备 plan 通用性警告，当前 Jetson 上加载和推理成功；正式部署应继续使用本机生成的 engine。

## 2026-09-28：正式 ROS 域切换为离线语音

- 用户授权上机替换当前 DeepSeek 语音流程。先在 Jetson `/home/wheeltec/ROSCAR-backups/voice-online-20260928-214514.tar.gz` 备份在线脚本、三个在线包源码和安装结果，再通过 Paramiko 同步本分支的 `offline_voice`、V5.1 路由/语音包及启动脚本到 `/home/wheeltec/ROSCAR-current`。
- Jetson 正式工作区 `deepseek_ros2`、`voice_command_router`、`xfyun_speech`、`offline_voice` 四包构建成功；安装层检查确认聊天和路由实现不包含 `buzz`。项目总入口按原有 ROS 域 182、相机、跟随、底盘参数重启，语音后端改为 `VOICE_BACKEND=offline`，没有修改相机、跟随或底盘代码。
- 当前正式语音节点为 `offline_asr`、`offline_chat`、`offline_tts`、`voice_command_router` 和唤醒串口；原 `deepseek_chat`、`xfyun_asr`、`xfyun_tts` 已停止。实测文本“请查询小车当前状态，只返回状态，不要运动”返回结构化 `QUERY_STATUS`，结果为 FOLLOW/STANDBY、11.32 V、无跟随目标，未发送运动命令；TTS 话题“离线语音测试”发布成功，节点无错误。
- 切换后整车观察到约 1.8 GiB 可用内存、swap 使用约 49 MiB，Qwen3 1.7B 显示 100% GPU；未出现 OOM。真人说话识别、实际扬声器主观音质和运动口令仍需现场验收。若需回退，停止当前总入口并恢复备份，或将 `VOICE_BACKEND=online` 后按原参数重启。


## 2026-09-29：离线中文 ASR 更新

- 默认 ASR 切换为 sherpa-onnx SenseVoice Small INT8，固定中文、CPU 两线程；保留 Paraformer 后端和旧模型。
- 修复等待收音时限截断起音的问题，加入 400 ms 句首缓冲、80 ms 起音和 30 秒等待；TTS 打断时不发布残缺识别。新增实际收音方法的三个回归测试，全部通过。
- Jetson 已下载官方模型，`offline_voice` 原生构建成功；备份位于 `/home/wheeltec/ROSCAR-backups/asr-20260929-124403`，先热替换 ASR。之后 12:45:35 服务记录模块退出（143）并于 12:45:41 自动重启整套，临时 ASR 管理程序退出；当前由正常 launch 管理。启动日志确认 `sensevoice`，进程检查确认仅一个 ASR。未发送控制指令；未进行现场真人准确率验收。
- 同一 5.592 秒样例：SenseVoice 解码 0.49 秒/峰值 356 MiB，Paraformer 0.87 秒/343 MiB。切换后全车可用内存约 856 MiB，swap 使用约 759 MiB；该快照不能证明长期负载稳定，需观察现场运行。
- 回退步骤及临时进程生命周期已补充至离线语音部署文档。未提交或推送 Git。


## 2026-09-29：按用户要求恢复讯飞 ASR

- 默认混合方案为讯飞 ASR + 本地 Qwen + 本地 MeloTTS；保留完全离线开关 `ASR_BACKEND=offline`。未改变语音动作解析或运动参数。
- 复用车上私有讯飞凭据；仅检查是否配置，不输出密钥。真实 WebSocket 静音请求返回 code=0、status=2，鉴权和接口通信成功；未发布识别结果至 ROS，未发送运动指令。
- offline_voice 车上构建成功，脚本语法检查通过。旧方案备份至 `/home/wheeltec/ROSCAR-backups/xfyun-asr-20260929-130232/before.tar.gz`。旧后台 launch 未响应 SIGINT，随后向语音脚本发送 SIGTERM，触发现有清理与守护重启流程加载新方案。现场真人识别效果仍需验收。
## 2026-09-29：语音控制改为固定规则

- 按语音交接文档保留唤醒持续会话、遥控授权、跟随、停止、四方向驾驶、状态查询和导航未接入提示；识别不到固定指令时由路由器回复固定提示，不发运动命令。
- 离线语音启动文件不再启动 `offline_chat`；语音脚本不再启动或检查 Ollama；项目总入口不再要求 Ollama 文件。讯飞 ASR 与本地 TTS 保留，历史聊天源码保留供回退。
- 本地 `voice_command_router` 规则测试 14 项通过；修正其中一项沿用 0.15 m/s 旧上限的断言，使其与当前 0.2 m/s 上限一致。Shell 语法和 Python 编译检查通过。
- 车上修改前备份为 `/home/wheeltec/ROSCAR-backups/fixed-voice-20260929-135822/before.tar.gz`；Jetson 上 `voice_command_router`、`offline_voice` 两包构建成功。服务正常重启后，进程与日志显示讯飞 ASR、路由器、本地 TTS，未启动聊天节点或项目隔离的 Ollama。未发送运动指令；真人语音仍需现场验收。
## 2026-09-29：端侧 ASR 与 CUDA 可行性

- 整车运行时可用内存约 3.4 GiB、swap 未使用；隔离下载并测试 Qwen3-ASR 0.6B INT8、FireRedASR2 CTC INT8。模型比较与限制详见 `docs/archive/端侧ASR候选实测.md`。
- 五条仓库播报样例中，FireRedASR2 与 Qwen3-ASR 均识别到方向或停止，SenseVoice 在停止样例误识别。FireRedASR2 CPU 峰值 RSS 约 929 MiB、解码 1.07–1.30 秒；Qwen3-ASR 约 1489 MiB、1.64–2.21 秒。样本不代表真人准确率。
- 将 FireRedASR2 接为可选离线后端；车上备份 `/home/wheeltec/ROSCAR-backups/fire-red-asr-20260929-144623/before.tar.gz`，原生构建成功，独立 ROS 域启动确认加载。正式讯飞方案未切换，未发送运动命令。
- 车上安装独立 CUDA 评测 wheel 后，实际加载报缺少 `libcublas.so.10`；当前 JetPack 6.2 为 CUDA 12.6，需另按官方文档构建兼容版本才能测 GPU 加速。正式 Python 环境未替换。

## 2026-09-29：正式语音 ASR 切换为 Qwen3-ASR

- 按用户要求将 `offline_voice` 增加 Qwen3-ASR 0.6B INT8 本地后端，并将配置及语音脚本默认入口改为离线 Qwen3；固定规则控制和本地 TTS 保持运行，讯飞 ASR 仍可通过 `ASR_BACKEND=xfyun` 回退。
- 模型移入车上 `/home/wheeltec/ROSCAR-offline/models/sherpa-onnx-qwen3-asr-0.6B-int8-2026-03-25`；改动前备份为 `/home/wheeltec/ROSCAR-backups/qwen3-asr-20260929-145122/before.tar.gz`。正式工作区 `offline_voice` 原生 Humble 构建成功，独立 ROS 域启动确认模型加载，正式守护服务重启后日志再次确认 `qwen3` 且无讯飞 ASR 进程。
- 本地 Python 编译、ASR 收音回归测试 3 项、脚本语法和差异检查通过。正式切换后快照：7.4 GiB 内存中约 2.3 GiB 可用，swap 使用约 177 MiB，项目服务运行中。模型使用 CPU 两线程；真人准确率、持续运行和实际车辆动作留给现场测试。本轮未发布运动指令，也未提交或推送 Git。


## 2026-10-04 舌苔检测执行模式（来源分支历史记录，独立 clone）

- 从 main 59847c0 创建 codex/tongue-execution-mode；增加通用执行模式接口/manager 和 tongue_mode，语音词表显式启用，完成进入、检测、READY、重拍、重播、退出。
- router 保留唯一 ASR 入口；TTS 增加带 ID 的播放完成/失败/取消 action；guard 增加任务保持租约，拒绝持有期间 ARM/非 IDLE 切换，释放或超时不自动续动。
- 车端只采集原始彩色 JPEG 并调用冻结云端流水线，校验请求/采集/会话/模型版本和八标签。新帧窗口、源时间戳、唯一发布者、取消 socket、迟到结果丢弃、串行模式切换及心跳失联退出已实现。
- 独立 Ubuntu22.04/Humble x86_64 环境12包构建成功；55项单元与旧语音/保护回归通过，12个真实ROS/模拟相机音频odom云端场景通过，新租约服务和旧API控制回归通过。日志 artifacts/tongue-final-humble.log。没有SSH/部署Jetson或3090、没有实物/模型推理验收。
- 旧API测试将±0.16当越界，与当前±0.2配置不符；测试改从配置生成越界值，未更改保护限速。
- 共享测试chroot路径的workspace被外部绑定到源项目，后续复制发生误写；已撤回6个明确归属本任务的原文件改动并匹配初始SHA256，移出6组误加路径，保留其他工作。最终测试转到专用tongue-mode-01a07fde-validation根文件系统并核验无源目录绑定。恢复证据在舌象项目 ros_car_tongue_integration/source_recovery_20261004/，详见 docs/archive/舌苔检测模式验证记录.md。
- 使用、板端待验收清单和多模式合并约定见 docs/舌苔检测模式开发与部署说明.md 与 docs/执行模式模块接口与合并约定.md。本轮不push/merge原主分支。
## 2026-09-29：连续收音与简化语音控制

- 路由器改为单一会话管理者：重复硬件唤醒只刷新 30 秒会话；首次明确方向口令自动请求 `EXTERNAL` 与 `/control/arm`，必须等新鲜 `/control/state` 确认 `ARMED` 后执行同一条命令。“停止”停车但保留会话，“急停/退出控制”停车并结束会话。方向成功不逐条播报，常见短口令同义词增加；否定、疑问与含糊指令继续拒绝。
- 新 `continuous_asr_node` 保持麦克风采集，Silero VAD 分句（结束静音 0.7 秒），Qwen3-ASR 在独立线程解码；最多排队两句，结果带会话代次和 6 秒时效，TTS 播放与回声冷却期间暂停分句。旧 `asr_node` 和讯飞入口保留；`CONTINUOUS_ASR=false` 可回退旧逐轮收音。官方 Silero 模型 643854 字节，SHA-256 `9e2449e1087496d8d4caba907f23e0bd3f78d91fa552479bb9c23ac09cbb1fd6`。
- 本地 29 项相关测试通过；Python、Shell 语法与差异检查通过。Jetson 隔离工作区两包原生 Humble 构建成功，ROS 域 184 使用模拟 `arecord` 连续重放两句真实播报，每句均完整识别，解码约 1.8–2.0 秒；ROS 域 185 使用假的 guard 服务验证自动授权、重复唤醒、停止后重授权、急停、会话外拒绝与 `ARMED` 未确认时不发非零速度。
- 正式项目备份为 `/home/wheeltec/ROSCAR-backups/continuous-voice-20260929-192944/before.tar.gz`，SHA-256 `460409fba541dd5b05e4af8633080dfd27c72089a4086b221f3b93c0fdcaeb34`。源码同步后在正式根目录构建两包并由 systemd 重启加载；核实正式节点为 `continuous_asr_node`，参数 `vad_silence_s=0.7`、`session_timeout_s=30`、`legacy_listen_polling=false`，服务 active，`/voice/session_active=false`、`/cmd_vel` 零速。一次误用 `ros2_ws/install` 构建未被正式入口读取，发现后在根目录 `install` 正确重建。隔离测试残留的两个进程组已清理，可用内存恢复；正式切换后快照约 2.8 GiB 可用、733 MiB swap 已用。
- 本轮未发布实际运动指令；真人麦克风、嘈杂环境、实体底盘运动与长期稳定性仍待用户现场验收。
- 车载网络恢复后补传旧 ASR 唤醒归属和“识别中刷新会话时限”修正，在正式根目录重新构建 `voice_command_router`、`offline_voice`；隔离 ROS 域 185 假 guard 测试新增 0.5 秒会话超时场景并通过。重启正式守护服务后读回 `continuous_asr_node` 已加载、会话未激活、`/cmd_vel` 为零，约 2.4 GiB 内存可用、19 MiB swap 已用。尚未进行真人语音与实车动作验收。

## 2026-09-29：无意义 ASR 结果静默忽略

- 用户现场日志出现“真。”“嗯。”等无关识别，路由器之前会播报整段可用指令提示。现对未匹配固定指令或无法解析的含糊口令只记录日志，不发 TTS，继续监听；有效动作被运动门禁拒绝时仍播报失败原因。
- 本地 29 项相关测试、Python 编译与差异检查通过；车上隔离 ROS 域 185 假 guard 测试确认“嗯。”“真。”“前任”不产生 TTS，随后“前进”仍能自动授权，原有停止、急停和授权未确认安全路径通过。
- 改动前备份 `/home/wheeltec/ROSCAR-backups/silent-unknown-20260929-222043/before.tar.gz`，SHA-256 `52768f17c09e5c68d213a74c67347ccf2b5bb84f049c4d921fc16a63556caa63`。正式 `voice_command_router` 原生 Humble 构建成功；重启服务后读回新版源码与安装包哈希一致、连续 ASR 已加载、会话未激活、`/cmd_vel` 零速。未执行真人语音和实际底盘运动测试。


## 2026-10-01：本机新增 C Gemini/Pose 路线

- 用户确认 C 继承 B，其检测模型替换为 YOLO26s-pose；画面内所有跟踪人体输出站立、坐蹲、躺卧、跌倒、未知。本阶段只检测和显示，不接语音/运动；真人验收按用户回复延后，本轮不部署或切换小车。默认入口仍 B，C 显式 `route:=yolo_pose` / `scripts/start_c.sh`。
- Mac USB 与现有 Orbbec SDK v1.10.16 实测设备内部名 SV1301S_U3、序列号 AY2755200PW、固件 RD3013，深度 2bc5:0614 / UVC 2bc5:0511。10 秒 300 张原生 640×400 深度帧；保存样本有效深度约 51.6–52.2%。SDK libuvc 彩色打开失败 -3，改由 AVFoundation USB Camera 获得真实 640×480 JPEG；两路分别采样，不宣称同步 RGB-D 或物理配准已通过。SDK 不支持新版显式硬件同步。
- 深度单开时 Pipeline 内参为空；从设备 getCalibrationCameraParamList 第0项取得实际 RGB 640×480 / 深度640×400内参、畸变、深度到彩色外参，保存到序列号专用 JSON。显式软件校正/投影/z-buffer 保留原输入时间，严格核对序列号、尺寸、frame、编码、时间和标定；不继承 Astra 临时内参。Gemini 安装外参独立且未确认，DEPTH_REGISTERED 默认 false。
- 官方 Pose 权重 24,151,790 字节与官方 release digest 一致，SHA-256 a083adb42303728ae14c4bd6bd56d80da46f82fb2564dbd6f31dcc92ea321646；真实 Mac CPU 官方 bus.jpg 4 人各17点，重复静态帧 ID 延续，Gemini 实拍无人。不是现场人体/跌倒验收或 Jetson 性能验证；FP16 Pose 导出只准备入口，未在 Jetson 执行。
- 新增 PersonState/PersonStateArray、骨架 MarkerArray、逐人有界时序规则与性能统计，延续 ByteTrack 原检测索引、epoch ID、B 目标/选人/滤波/TF 契约。关节只用当帧真实邻域深度，拒绝洞/背景/跳变；静态躺卧不补报跌倒，安装未确认最多疑似；断流/遮挡/缺点中断连续计时。
- 官方 legacy Gemini ROS2 驱动固定 f7e71d9ce806e788cb48d8580aac2c778fba4214，独立下载源码在 Linux ARM64 Humble 编译 2 包成功（约71秒）；补齐 upstream 未声明的 nlohmann-json 与相关依赖，并为已安装 Ubuntu libuvc/glog 生成缺失 pkg-config 元数据。原驱动源码未改。证据 artifacts/gemini-driver-build.log；没有驱动实机运行证据。
- 最小审查修正骨架叠加污染原始预览、DELETE frame、ROS固定数组浮点类型、空/失效人体列表、缺配置错误及 C overlay 路径。回归发现 B measurement_age 从 NaN 起算，已按观测时间与真实测量年龄修复；两项既有测试限值假设与当前0.2m/s默认不一致，测试改读配置/固定PTY夹具限值，未改运动默认值；并发测试先确认状态订阅发现再计响应，保留原并发/过期要求。
- 本机 Python 逻辑37项、C入口3项通过；结构检查、ShellCheck、git diff --check通过。ROS最终回归结果在本条后补充。资料见 docs/方案C实现与验收.md；真实证据 artifacts/gemini-input-report.json、gemini-probe/、gemini-color.jpg、c-model-smoke.json。
- 最终 C 专项 `bash scripts/test_c_container.sh` 退出码0：14主动包编译（约11秒）、37项 B/C逻辑、C骨架/3D/失效/epoch/锁定/性能、真实ROS配准节点的单位/时间/尺寸/frame拒绝、B同步RGB-D/TF/并发、A适配器、35项语音测试、A/B/C/red/demo/非法route及对外API C默认IDLE/零速/缺模型拒绝全部通过。日志 artifacts/c-acceptance.log。
- 完整旧 `scripts/test_container.sh` 未取得单次全绿：旧API/guard测试间歇触发 request_timestamp 看门狗，旧并发测试曾受话题发现/完成时序影响。没有放宽产品时效或运动门禁；记录 artifacts/c-regression-watchdog-failure.log、c-regression-guard-timing-failure.log、c-acceptance-legacy-api-timing-failure.log。此前分段已观察到3底盘包构建、真实PTY、保护与回放测试通过，但不据此称整个旧套件本轮全通过。C最终专项按独立ROS域验证通过。
- 临时容器均 --rm，复用原有Humble镜像/本机Python/Orbbec SDK；任务产生的可重建相机下载源码和临时探针可执行文件清理，保留源码交付、Pose权重、设备标定和验证证据。实物配准/量距、真人动作、Foxglove客户端及Jetson部署/GPU仍待验收。

## 2026-10-02：记录 C 融合方案并评估论文/开源项目

- 先将讨论方案记录为 `docs/方案C多源人体感知融合设计.md`：覆盖近距离骨架辅助深度、远距离地面/关节几何、轨迹与身份分层、二维/三维状态融合；明确参考点、来源、误差、时间和未实现边界。
- 新增 `docs/方案C文献与开源项目评估.md`，依据 CCF 官方目录核对 TPAMI/TIP A 类期刊，筛选 SPNet、Metric3Dv2、OSNet 期刊扩展、HybrIK-X、MS-AAGCN、EfficientGCN 共 6 篇；KPR(ECCV)、Mono-RPF(ICRA)和 ROS2 接入项目单列，不混算期刊数量。OSNet 区分作者 2021 标注与正式 2022 卷期。
- 只读核查 9 个 GitHub 仓库的 README、提交、许可元数据与接口，读取 SPNet/KPR/Mono-RPF 三个相关源文件。发现 EfficientGCN 官方 GitHub 仅留迁移说明；Mono-RPF 局部源码有 reserve 后索引写入及过程噪声索引的静态风险，未运行验证。快照保留于 `artifacts/c-literature-20261002.json`，文档中保留可追溯链接和固定提交。
- 核对当前 `joints3d` 的人体参考深度前置条件，将其列为联合观测改进点；修正 C 验收文档“躯干深度”表述为实际的五区域测距，同步方案主文档链接。未修改生产算法、入口、接口或 AGENTS.md。
- 本轮为文档/研究工作，不下载权重、不安装环境、不执行外部仓库代码、不访问小车。未创建临时容器/镜像或构建产物；保留文档和约 212 KB 核验快照。最小审查完成：4 份相关文档的本地链接/代码块、两份新增文档空白、9 个固定提交与证据一致性、git diff --check 均通过；仅文档更新，未运行软件构建或算法测试。


## 2026-10-02：C 第一阶段骨架辅助真实深度融合

- 按用户“做吧”推进已说明的第一阶段，仅本机代码、测试和文档；未访问/部署小车、未采集新的真人动作。地面反投影、ReID、三维状态判断留在后续阶段，当前姿态与跌倒仍用二维规则。
- C 新增 `fusion.py`，统一收集当前帧 17 点真实邻域、肩髋缩小多边形及五个区域候选。优先独立且一致的肩髋深度，依次允许躯干区域、膝踝、无重叠时区域兜底；其他检测框像素排除，冲突拒绝，不用孤立手部或重复像素建立骨架深度依据。所有关节保持自己的真实深度，缺失 NaN，不补洞、不借预测。
- C 目标代表点改为框中心射线＋融合轴向深度，避免不同采样部位的像素坐标直接混合；它是虚拟点而非骨盆、质心或地面位置，后续几何定位须另建观测关系。沿用原卡尔曼测量噪声、短时保持和测量年龄，不因相关采样重复增加置信度。每人 detail 增加来源/拒绝原因；消息结构、锁定及 epoch 保持兼容。
- `pose.yaml` 默认 fusion_enabled=true，可关闭后重启对照原 C。B 五区域代码只提取共用采样/选择函数，200 个固定种子场景与提交 fb164b56d22032c74e2fc33090624765f16c3f15 的原函数 XYZ 逐值一致。合成对照证据 artifacts/c-depth-fusion-comparison.json：两肩稀疏深度从无效恢复 2m；肩髋2m/背景4m场景从背景4m改为2m；无深度保持无效。不是实际相机准确度或 Jetson 性能结论。
- 新增 15 项融合逻辑测试（总52项），覆盖稀疏肩/膝深度、背景、各关节独立Z、空洞、孤立手部、重复关键点、深度冲突、低置信度、混合邻域、骨架区域兜底、无骨架回退、多人重叠及非法输入。ROS 增加融合开/关、稀疏恢复、NaN、精确观测时间及保持超时验证。
- 最小审查修正 snapshot 扩展后的解包；ROS 新测试发现原新鲜时间戳经浮点还原会损失纳秒，改为新测量直接保留传感器原时间，只有旧测量保持沿用原转换。首次失败证据 artifacts/c-depth-fusion-stamp-failure.log。另一次旧并发测试等待完成超时，未改产品门限/测试时限，完整复跑通过；失败证据 artifacts/c-depth-fusion-concurrency-failure.log，不宣称已定位该间歇超时根因。
- 最终 `ROSCAR_C_TEST_LOG=.../c-depth-fusion-acceptance.log bash scripts/test_c_container.sh` 退出0：Linux ARM64 Humble 14主动包构建、52项感知逻辑、C开/关融合ROS、Gemini配准契约、B测距/选人/失效、TF、并发、A适配器、35项语音测试、所有感知路由及C对外API默认IDLE/缺模型/零速通过。不是完整旧 test_container.sh 全套或真实设备验收。
- 同步方案主文档、C验收、融合设计和研究实施状态；AGENTS仅新增长期C融合代表点/真实关节约定。复用现有 .venv 和 Humble 镜像，测试容器 --rm，构建输出随容器清理；临时重复控制台日志清理，保留测试/对照/失败证据，无新权重或环境下载。

## 2026-10-03：C 单目地面定位

- 上一轮对话只留下未测试、未接入的 `ground.py` 草稿；本轮核对后重写并补齐。仅本机，未访问/部署小车。
- `ground.py`：脚踝射线（含踝高补偿）→站立/未知姿态的框底→肩髋身高先验三级接地点估计；拒绝近水平射线、背后/超范围交点、图像下边缘截断、过大不确定度；`std_m` 由像素/踝高/身高先验有限差分传播；坐蹲仅脚踝，躺卧/跌倒不输出。
- 新增 `ground_localizer` 节点、PersonGround/PersonGroundArray 消息，随 `route:=yolo_pose` 启动。独立输出 `person_ground_states`、`ground_markers`、`target_state_ground`（source=yolo_ground）；按观测时间查 TF，每人恒速卡尔曼、逐样本噪声、真实测量龄和短时预测；`extrinsics_calibrated`/`ground_plane_confirmed` 默认 false，两份 mount yaml 新增 `ground_localizer` 段。不修改 C/B 原目标、不接运动。
- 验证：新增 `test_ground.py` 13 项、`tests/test_ground_runtime.py`（已加入 `scripts/test_c_container.sh`）。C 专项容器回归退出码0：14 主动包构建、65 项逻辑、含新 ROS 测试及 A/B/C/red/demo/路由、公共 API；`route:=yolo_pose` 实际启动三个节点，默认 `target_state_ground` NOT_READY 且无 `/cmd_vel`。日志 `artifacts/c-ground-test.log`。均为合成输入，不是实机精度；git diff --check、ShellCheck 通过。
- 首轮 ROS 测试失败两次均为测试自身问题（保持预测使新轨迹仍有效；墙钟间隔污染合成时间戳），已改测试，未放宽产品门限。
- 未做：现场安装外参/地面标定与已知距离量测；坡道/台阶；RGB-D 与单目来源切换迟滞；近距 RGB-D 个体身高学习；跟随器消费。


## 2026-10-03：独立验收其他 agent 的 C 单目地面定位

- 用户要求验收；本轮仅复核、执行测试和记录结果，不修改生产算法，不部署小车。新增 `docs/方案C单目地面定位独立验收.md`，在C验收文档标记暂不通过。
- 实际复现4项待修：脚遮挡仍用框底接地（真实X=3m估成5.656m）；UNKNOWN坐姿使用站立身高先验（3m估成5.285m）；肩3m/髋5m冲突直接聚合4m且std约0.437m；position_hold_s=0.25s时，真实测量龄约0.351s的预测仍position_valid=true。源码位置、修正方向及复现条件见独立验收文档；`artifacts/c_ground_review_probes.py`、`c-ground-review-probes.json`、`c-ground-review-probes.log`保留证据。
- 本轮完整C专项重跑：14主动包编译、65项逻辑、融合开/关、Gemini配准、B测距和TF通过；既有并发测试test_yolo_concurrency.py第79行assert done超时，整体退出1，记录 `artifacts/c-ground-review-regression.log`。该症状前次已有，不认定由新增地面功能引入，也不宣称本轮整套全绿。
- 后续项目独立补测退出0：地面ROS、A适配器、35项语音、A/B/C/red/demo/非法路由及C公共API通过，日志 `artifacts/c-ground-review-remaining.log`。四项反例使用实际算法及ROS节点执行；不是实物相机验收。当前默认未标定门槛、独立地面参考点、无运动消费的边界合理。
- 最小审查：新增报告与C验收链接、git diff --check通过。复用现有Humble镜像，测试容器均--rm，临时构建随容器删除，清理本轮重复控制台日志；保留复现代码/JSON/日志，不下载环境或权重，不修改AGENTS长期规则。


## 2026-10-03：修正 C 单目定位四项验收问题

- 按用户授权保留ROS接入框架，修改ground估计及失效策略，不访问/部署小车。删除框底接地路径，旧allow_box_bottom_fallback=true报错，默认必须双踝可用且一致；宁可输出无效，也不从被遮挡框底补定位。
- 身高先验默认关闭，增加height_prior_confirmed、height_prior_track_id及standing_stable_s。仅确认的epoch:track_id持续站立才允许，UNKNOWN/坐蹲不使用先验；该先验产生的预测在UNKNOWN时立即清除。断流、时间倒退和轨迹消失重置连续站立依据，epoch改变不会继承个体授权。
- 双脚/肩髋增加两两空间一致性和硬距离门槛，冲突不平均成虚构点，也不借另一来源掩盖；std加入候选离散且注明条件误差，不假称覆盖接地/标定模型错误。躺卧、跌倒及冲突立即清除旧预测。
- 预测生成与定时发布均按当前真实测量年龄检查min(position_hold_s,max_age_s)，保留精确原ROS测量时间戳。补传输延迟、仅定时器运行后的过期反例；姿态错误不再用上一帧位置掩盖。
- 修复前3项几何反例测试失败，证据artifacts/c-ground-fix-before.log；新增6项反例后逻辑总71项通过。原单踝可用的7m场景因现要求双踝且误差含离散被拒绝，距离单调性测试采用2m/6m，保留超远距及严格误差拒绝，并未放宽算法门槛。
- 最终C专项退出0，artifacts/c-ground-fix-final.log：Linux ARM64 Humble 14主动包构建（12.1秒）、71项感知逻辑、C融合两路径、配准、B测距/TF/并发、地面ROS、个体先验绑定/稳定站立/UNKNOWN/epoch测试、A适配器、35项语音及路由/C公共API通过。第一轮完整回归亦通过，日志c-ground-fix-regression.log；不宣称完整旧test_container.sh全套或实物验收。
- 同步两份mount配置、消息注释、C文档/主方案/独立验收修复状态；AGENTS仅补充长期接地/先验/预测契约。最小审查及git diff --check、脚本语法、文档链接检查完成；复用既有环境，无大文件下载，--rm清理测试构建，移除临时重复输出，保留全部验证证据。


## 2026-10-03：C 独立 OSNet ReID 身份观察层

- 用户同意在ByteTrack上方增加持久身份，本轮按已说明范围实现独立观察层。原epoch:track_id保留；新增会话UUID前缀身份、3帧确认、余弦距离/次佳间隔/多人一对一门槛、同轨迹换人核验、初始锚点防图库漂移。失踪保留默认30秒，每人8样本/最多64身份。缺质量和竞争时不输出确认ID，原可见轨迹遮挡时仍占用身份，防止旁人抢占；恢复需重新确认。时间倒退清空，换epoch只能凭外观重新匹配。
- 模型使用作者Torchreid固定提交f8cd150fdf77e8d9e1ed143b7f308c2c609ded50的OSNet-x0.25/MSMT17 ReID权重，不是ImageNet预训练。checkpoint 3,057,863字节，SHA256 6f57607fed9f502b9efed546108132ee715df5a5b6e6932c6269bacb47f59f99；架构原文件/许可证/SOURCE哈希保留在vendor。显式prepare_reid_model.py下载校验/严格加载/导出，运行无自动下载或备用模型。
- 本机已有PyTorch2.6/.venv复用，pip不可用改用已有uv补onnx1.17.0（下载15.9MiB，另安装protobuf依赖），未新建大型环境。启动前本机约18GiB可用。ONNX 891,011字节，SHA256 417218eb180df62da2eb178972118583149c69e52fe3b5d2003fd891e159f1a1；OpenCV DNN CPU与PyTorch归一化特征最大差1.9e-7，证据artifacts/reid-export.log。
- 新reid_observer只消费精确时间/frame对应的原RGB和PersonStateArray；独立单worker、消息队列20、最多8人、默认5Hz，忙时丢弃，过期完成/无效Pose不发布身份。质量门槛包括框尺寸/越界、检测置信度、可见肩髋与点数、躯干非退化、已跟踪框重叠、模糊。当前是骨架检查完整人体裁剪，不是部位训练网络，不利用骨长判断身份，也未加入不可靠的空间门控。
- 新PersonIdentity/PersonIdentityArray及person_identities话题，携带可见/核验状态、持久身份、原轨迹、余弦距离（非概率）、观测年龄与耗时；LOST身份无轨迹或位置。默认关闭时不加载模型、不订阅RGB；C launch和一键入口以REID_ENABLED/REID_MODEL_PATH/REID_CONFIG显式开启，缺模型独立层报错。Foxglove C布局增加身份面板。不改TargetState、lock/release、身高先验或运动。
- 真模型测试使用本机Ultralytics bus.jpg：整图4人被重叠/躯干缺点质量门槛拒绝，未放宽产品阈值。测试记录该限制，另用2个独立真实人体裁剪验证特征提取与ROS；相互距离约0.463，重复裁剪换轨迹能接回，换另一裁剪拒绝继承。这是静态照片/脚本造出的消失重现，不能称真实遮挡或跨视角准确率。Mac单次CPU约12.4/5.4ms；Mac上Linux ARM64 Humble OpenCV4.5.4约6.9/3.5ms，非Jetson性能/稳态FPS。跨平台特征差小于3.1e-7。证据artifacts/reid-smoke/及reid-arm64-model.log。
- 纯逻辑新增22项（身份18＋裁剪4），感知合计93项。ROS合成特征测试覆盖精确帧、缺模型、换轨迹、换人、低质量/模拟/过期拒绝，另阻塞worker验证心跳仍工作且不发布过期完成；真实ONNX ROS测试独立通过。最小审查补强多帧质量低下期间的身份保留与重新确认，避免只保留一帧后被其他人接走。
- 最终完整C专项退出0，artifacts/c-reid-final.log：Linux ARM64 Humble14包构建13.3秒、93项感知逻辑、C融合开/关、Gemini配准、B测距/TF/并发、地面定位/先验、ReID ROS、A适配器、35项语音、A/B/C/red/demo/非法路由及C公共API通过。真实模型专项test_reid_model_container.sh构建4包并运行实际ONNX/ROS通过；不是完整旧test_container.sh全套或现场验收。
- 已同步README、接口、模型清单、C/主方案和docs/方案C身份ReID接入与验收.md；AGENTS只新增长期身份隔离/显式模型入口规则。源码与模型来源哈希、JSON布局、文档链接、ShellCheck和git diff --check通过。未访问/部署小车、未设置自动锁定转移、未做真人/Jetson验收；ReID仍是外观假设，现场误认/漏认和时延待验证。
- 清理本任务onnx下载缓存、临时控制台重复输出和新模块Python缓存；保留可复用的工作环境依赖、权重/ONNX/校验文件及真实/合成验证证据。测试容器均--rm，构建输出随容器移除，未触碰其他业务容器或数据卷。


## 2026-10-03：C 可选 ReID 身份锁定恢复

- 用户在进度说明后授权继续，实施身份闭环阶段；没有扩展到车辆运动、三维姿态或近远定位混合。
- 新增C专用IdentitySelection，持久身份与epoch:track_id分离。仅在显式REID_LOCK_ENABLED/reid_lock_enabled开启时启用，组合launch要求同时开启ReID观察层；默认关闭，B及原C选人兼容。
- 新模式禁用原Selection的邻框自动接续、缺人保持和目标丢失后自动换人。初次绑定、换轨迹和失效恢复默认需3个不同采集时间的核验结果；检查精确已知RGB header、当帧/当前轨迹、一对一映射、采集年龄与重放。最多保留64个帧记录。
- 同ID外观矛盾、歧义、质量不足、断流或过期立即撤销位置授权；失踪不搬旧位置，新轨迹只用自己的深度/滤波。epoch后必须重新确认，释放清除身份且抑制自动锁定，显式重锁重新建立身份。没有转移个体身高先验。
- 最小审查发现ground_localizer原来只读取锁定ID，会绕过身份LOST状态；增加可选身份门控并由C组合launch同步传入，要求新鲜真实yolo TRACKING消息。光学深度无效不阻止已确认身份的地面几何估计；全体人员地面输出不受影响。
- 新增10项身份锁定逻辑测试和ROS锁定恢复测试，扩展地面目标身份门控与组合launch拒绝测试。初版ROS测试使用固定等待，确认帧数随调度抖动导致断流恢复断言失败；改成等待精确Pose帧进入已处理缓存及对应身份消息消费，保留逐次确认日志。针对性ROS锁定/地面测试已通过，证据artifacts/c-identity-lock-focused.log。
- 环境：既有Colima VZ日志明确报virtual machine is no longer live，docker查询挂起；清理已失效VM运行进程并重启原实例，复用roscar-humble-test镜像，没有安装新环境/删除镜像或卷。磁盘检查约19GiB可用。没有连接Jetson。
- 验收：最终Linux ARM64 Humble专项全回归退出0，14包构建13.2秒、103项感知逻辑、35项语音测试及C融合开/关、RGB-D配准契约、B测距/TF/并发、地面/先验、ReID观察层、身份锁定、A适配器、各route和公共API全部通过。证据artifacts/c-identity-lock-final.log；ShellCheck与git diff --check通过。真实多人、相似衣着和跨视角重识别准确率仍待验收；观察层旧模型验证证据沿用，本次未重跑模型导出或宣称实机通过。

- 清理：所有测试容器使用--rm，确认无残留测试容器；删除本轮临时控制台副本与两个新增模块的本机字节码，保留源码、模型和验收日志。原有三个业务容器随原Colima恢复后均healthy，未改配置/数据卷。


## 2026-10-04：C 近远统一定位与三维姿态增强

- 用户明确要求完成下一步1/2，实施软件接入、回归和文档；未连接Jetson、部署或启动车辆。
- 新增unified_localizer与纯逻辑unified.py。统一参考点为双踝中点的地面投影，输出person_positions、target_state_unified（source=yolo_unified）与position_markers；保留原光学框中心、独立单目接口和B行为。当前测量可来自真实双踝、身体深度投影或单目双踝；缺脚不做框底回退，不混入身高先验，不填补三维关节。
- 来源相关，不按独立测量加权平均。加入一致性/平面检查、初始与切换连续3次确认、位移限制、带距离项的条件误差估计、断流/倒退/epoch重建。深度重新出现的确认期仍可使用当帧有效单目；其它确认中无旧位置冒充，统一定位不预测。ReID身份门控传递到统一目标，失效/消失/超时删除Marker并清空列表。
- PersonState新增body_depth_valid/body_depth_m/body_depth_source以传递当帧躯体观测，缺失NaN、排除保持值；需要重建消息包。原TargetState结构与锁定服务兼容。
- 新增pose3d.py，真实双肩双髋/膝深度支持解剖检查、重力躯干角、大腿角、距地高度和米制下降量。重力/地面确认默认关闭；有可靠三维时使用basis=3d，缺失时basis=2d，矛盾几何未知。二维/三维依据切换清空候选时序，避免尺度跳变触发；未利用地面估计合成人体关节。
- 审查发现旧融合把沿光学Z倾斜的合理躯干当成深度冲突，且原跌倒规则不能跨越中间未知倾斜帧。增加完整四点躯干解剖一致性例外，保留各关节自己的测量及明显分离表面拒绝；时序仅在原1秒窗口内保留最近稳定基线。新测试覆盖向镜头方向连续倾倒、静态横卧、缓慢躺下、弯腰、缺点、错误深度、重力旋转和模式/epoch变化。
- 验证：本机124项感知逻辑通过。Linux ARM64 Humble最终14包构建15.0秒，124项逻辑、35项语音及C融合开/关、注册契约、B测距/TF/并发、地面/先验、ReID、身份锁定、统一定位、三维姿态、A适配器、各route、公共API全部通过，整套退出0。证据artifacts/c-unified-pose3d-final.log；逻辑单独证据artifacts/c-unified-pose3d-unit.log。
- 新ROS三维测试使用合成RGB-D深度片段，经实际邻域采样、融合和时序节点输出；统一ROS测试使用合成已知几何。不是相机标定、真人或实车准确率。现场真实多人、误报/漏报/触发延迟、Jetson驱动/TensorRT/性能仍待验收。
- 原ReID回归的固定短等待出现确认计数/等待断言失败；改为等待匹配RGB header的结果且保持采样间隔，独立ReID复测及最终全套通过。保留初轮和针对性日志；未放宽产品身份阈值。
- 文档：新增docs/方案C统一定位与三维姿态.md，同步README、接口、C验收、多源设计、方案主文档和AGENTS长期入口规则；Foxglove增加统一接地点、来源/误差与目标面板。配置保留安装/重力/地面未确认状态。
- 最小审查：确认原光学点不混入接地点滤波、源观测时间未刷新、缺失关节未补值、来源切换计数有界、身份隔离、旧B默认兼容。Python语法/布局JSON引用、ShellCheck与git diff --check通过。构建与回归复用现有镜像；运行前可用空间约21GiB，未创建新大型环境。

- 收尾补查：新增body_depth当前观测/无效NaN/排除预测的ROS断言，C融合开启及关闭两种路径均通过，证据artifacts/c-body-depth-contract.log。所有本轮测试容器已自动删除，构建输出随容器清理；删除两份/tmp控制台重复日志，保留artifacts验收证据及原三个业务容器。

## 2026-10-04：导出 C 整体流程图

- 按用户要求新增 docs/diagrams/方案C_整体流程.svg 与 2700×2400 PNG，覆盖采集、Pose/ByteTrack、联合深度、ReID锁定恢复、近远统一定位、三维状态和Foxglove；标明默认确认开关及实机验收边界。
- 使用已有 rsvg-convert 渲染，已目视检查文字、布局与连线；保留可编辑SVG，清理本轮临时生成脚本。未修改算法或部署。

- 按用户反馈简化 C 流程图措辞，保留结构和技术内容，同步重新导出 PNG；已目视检查文字无溢出。未改算法。

## 2026-10-04：C 二维/三维连续判断与位置融合

- 二维姿态逐帧连续记录，三维使用独立米制历史。短缺深度默认容忍0.35秒，缺失时间不计入横卧确认；超时只清理三维候选。可靠三维直立/高位证据可否决二维透视误判。三维确认的跌倒须恢复三维站立持续2秒才清除；新轨迹不继承事件。
- 原当前身体深度投影到可见躯干中心射线，再利用同轨迹此前身体与脚部的对应关系换算为脚下参考点。连续3次一致配对后可用，最多8条样本，关系默认0.75秒过期；仅站立时短暂缺脚可用，输出跟随当帧深度，不保持旧坐标、不填关节、不跨身份转移。
- 统一节点对身体换算、真实踝深度及单目接地点进行一致性检查和保守协方差交集融合，加入来源偏差项；相关观测不当独立样本累计置信度。有共同来源时连续输出，全部替换才重新确认。原光学TargetState保留。
- 新增14项连续性/融合逻辑测试并扩展ROS测试。初轮统一定位ROS确认断言失败，补充诊断输出后针对性及最终全套通过；未放宽产品阈值，单次失败根因未确定，初轮日志保留。
- 最终Linux ARM64 Humble专项退出0：14包构建15.2秒、138项感知逻辑、35项语音测试，以及C融合、配准、B测距/TF/并发、地面/先验、ReID/锁定、统一定位、三维姿态、A适配器、各route和公共API通过。证据artifacts/c-continuity-final.log。这是软件与合成输入验证，真实精度及误报率仍待实测；未连接或部署小车，安装确认仍默认关闭。
- 同步统一定位文档、接口、主方案、C验收及AGENTS长期规则，流程SVG/PNG重新导出并目视检查。最小审查检查参考点、当帧测量、来源相关性、过期及身份隔离；git diff --check通过。复用现有环境，测试容器和构建输出自动删除，保留验收证据，原三个业务容器保持healthy。

## 2026-10-07：当前电脑验证 C 方案

- 用户改为本机验证，停止继续车上部署。本轮未SSH、未切换在线B或启动车辆。恢复日志明确失效的原Colima，复用现有Humble镜像与Python环境；可用磁盘约20GiB，无新增大型下载。
- Gemini SDK真实采集300帧，640×400约29.97FPS，保存样本有效深度84.48%–85.81%；序列号AY2755200PW及设备标定与仓库一致。UVC640×480成功，画面朝天花板无人；无真人姿态、同步RGB-D或物理量距验收。
- 官方Pose真实示例4人/17点/静态ID延续通过，Mac CPU约122–132ms；相机无人静态图约143–216ms。OSNet真实ONNX独立裁剪测试通过，不代表现场身份恢复准确率。
- 14包构建、138项感知逻辑及多数ROS检查通过。首轮身份测试意外epoch变化失败；复测身份通过但三维跌倒同样因epoch变化失败。独立补测三维、A适配器、各route、公共API及35项语音测试全部通过。未修改代码或放宽阈值，保留失败，原因待查；不得称整套稳定通过。
- 新增docs/archive/方案C本机验证20261007.md，证据artifacts/local-validation-20261007/。最小审查核对统计、原始日志和验收范围；git diff --check通过。测试容器--rm、构建随容器清理，删除本轮/tmp重复控制台日志，保留真实采样及失败证据，不删业务容器/镜像/卷。

- 2026-10-07 按用户要求打开本机Gemini实时彩色预览：AVFoundation USB Camera，640×480/30FPS，ffplay 960×720窗口。运行日志确认持续解码与显示时钟推进；仅原始彩色预览，无骨架/深度叠加、无ROS/Foxglove接入，不录制视频。用户按Q或关闭窗口结束。未改算法或车上服务。

- 2026-10-07 新增scripts/preview_pose_mac.py，本机RGB实时人体框/COCO17骨架/ByteTrack ID/二维状态预览，复用C后端和pose.yaml规则。后台只保留最新帧，显示CPU推理速度；过期观测状态未知，采集间隔超过门槛重建epoch。未接同步深度、ReID、ROS或车辆，安装未确认时保持禁止确定跌倒。已启动真实USB相机并验证持续推理日志；启动样本无人，不能宣称真人状态验收。最小语法/差异检查通过。按Q或关闭窗口释放相机。

- 2026-10-07 用户授权录制：本机原始彩色预览与MJPEG录像已启动，随后SDK原生深度逐帧记录，目录data/recordings/gemini-20261007-session1。已验证两路时间表持续增加，保留主机接收时间用于后续匹配，不宣称硬件同步。开始前20GiB可用，最多180秒约3GB深度上限；停止后核验并清理临时采集程序，真实记录保留。

- 同次采集已按用户要求停止：彩色3657帧，ffprobe完整解码计数通过，实际接收约121.69秒；深度3248帧约108.02秒，3248个文件尺寸全部正确，两路主机时间重叠约107.99秒，总计1.6GB。末尾SDK发生USB请求超时并未自行退出，已对本任务确认PID发送TERM终止，缺失尾段不补造。capture-summary.json保留统计与同步限制，临时采集程序已清理，真实录像/深度保留。

## 2026-10-07：基于真实录像的优化评估

- 新增离线回放脚本analyze_gemini_recording.py，复用实际Pose/ByteTrack、二维规则、设备去畸变/D2C和深度融合。原始录像每6帧取1，共610帧，542帧通过主机接收时间40ms候选配对；不代表曝光同步，未启用未标定的三维/地面或ReID。
- 发现站立短暂跳坐蹲、转身轨迹1变4、坐地转躺卧误报站立。29–37秒40/40坐蹲；94–98秒19/20躺卧。对站立窗口有ID最大框189样本做0.3秒显示层切换确认试算，坐蹲输出7变0；仅同录像候选实验，有延迟，不接入正式算法或宣称泛化精度。
- 彩色最大采集间隔95.97ms，深度82.96ms，无本段超过1秒采集间断；不能据此解释先前ROS epoch失败。相机倾斜明显，三维改善需要实际标定。详见docs/archive/采集录像分析20261007.md。
- 已生成610帧骨架/状态MP4及逐帧JSONL、统计和抽样图，位于artifacts/recording-analysis-20261007。实际脚本运行退出0，ffprobe完整解码610帧；Python语法及git diff --check通过。最小审查核对离线时间基准、缺深度不填值、采样率和未标定边界。删除可重建的中间AVI，原始采集及分析证据保留。没有改正式阈值或车上程序。

## 2026-10-08：已有录像的深度、三维关节、ReID及epoch补充验证

- 用户要求完成无需重录的检查。本机实际Pose+OSNet回放610帧，新增置信度、三维坐标/有效性、ReID质量及身份输出；缓存重放逐帧校验Pose/深度/状态一致，ReID遮挡范围对齐正式已跟踪人体输入。新增summarize_recording_validation.py，不修改正式算法阈值。
- 542帧主机时间候选配对；有主体最大框的510个样本中488个有身体深度。应用正式关节跳变拒绝后，497个有ID样本中几何合理躯干148、有效双膝4、双踝107。黑色裤子区域大量空洞，不能称完整三维骨架通过。
- 90.122/90.320/90.518秒来源从躯干切下半身再返回，Z约2.909/1.826/2.948m；真实默认卡尔曼缓存重放仍保留约1.076/1.122m跳变。测距稳定性未通过，绝对误差无真值不能计算。49帧±100ms配对敏感性检查最大Z差约8.66/10.38cm，不等于真实同步误差。
- ReID在新轨迹0:4出现约2.01秒后接回person_0003，但同主体全段分裂成4个持久身份；歧义/质量拒绝保留，不能称身份稳定验收通过。5Hz离线回放不等于真实worker时延或锁定服务验收。
- epoch取证确认两次on_pair重置为ROS时间倒退72.7/22.1ms，而单调到达间隔97/114ms；Colima校时日志记录约119–180ms回拨。首个取证容器/tmp挂载不可见导致脚本未执行，换成项目内只读挂载后取得复现。
- 仅修正两个合成测试：MonotonicRosClock配合use_sim_time避免VM墙钟跳变，保留超时测试，新增主动回拨0.5秒失效断言。两项各连续3次通过；最终完整C专项退出0，14包构建21.2秒、138项感知逻辑、35项语音和相关ROS回归通过。正式时间倒退保护和虚拟机校时服务均未改。
- 报告docs/archive/已有录像补充验证20261008.md，证据artifacts/recording-validation-20261008/。最小审查核对原始/过滤后统计、候选时间配对、ReID输入质量、缓存一致性、时钟保护与实机边界；Python语法和git diff --check通过。未SSH/部署。测试容器和构建自动删除，清理本轮临时脚本、重复控制台日志及可重建AVI；保留原始数据、JSONL、图和失败/通过日志，不清理业务镜像/数据卷。

## 2026-10-08：三维位置时间门控与关节跳变修正

- 依据同日录像验证的测距跳变，`DepthTrackFilter` 新增可选 `DepthGate`（B/C共用，`depth_gate_enabled` 默认 true）：新息超过 0.35m+2m/s×距上次接受时间即拒绝，被拒不刷新测量时间、按真实年龄保持预测；重定位需一致证据跨 0.3s 后干净重初始化，拒绝期间超出基础噪声的点不以大增益混入。C 中 `pose_lower_body`/`regions` 视为无躯干佐证的退路来源：门限×0.6、噪声×2、不能单独起始轨迹；被门控的当帧人体深度不写入 PersonState。`GroundTrackFilter` 未启用门控，行为不变；`depth_gate_enabled:=false` 恢复旧逻辑。
- 关节跳变改为 `JointJumpGate`：按关节保存上次接受值，被拒值不再成为下一帧参考，重新出现的关节同样检查，允许量为 0.5m+2m/s×年龄（新参数 `pose_joint_jump_speed_mps`），超过 `pose_max_gap_s` 参考过期。
- 同录像复测（gate_check.py，正式类+节点默认参数，非ROS全流程、无真值）：5Hz 发布Z相邻变化>0.5m 由5次降为0，最大1.122→0.352m，输出528→525；新跑的30fps全帧回放（3657帧，未开ReID）由4次>0.5m（最大1.134m）降为0次>0.25m，拒绝23个（17个为新轨迹开头退路深度待确认），输出3218→3195；关节拒绝27→22，躯干/双膝/双踝可用数不变。结果写入 docs/archive/已有录像补充验证20261008.md，参数语义见 docs/方案B实现与验收.md 末节。
- 新增11项门控/关节单元测试（感知逻辑由138增至149项），test_pose_runtime 增加“退路深度1m跳变被扣留、不成为目标位置”ROS检查。test_identity_lock_runtime 原有 0:8 轨迹单帧 2→3m 并立即要求位置有效，与新设计冲突；改为断言该帧不发布3m、持续一致后重定位到3m，其余断言不变，连续3次通过。
- 回归：第一次完整C专项 test_yolo_runtime 墙钟边界断言失败（当时全帧回放占用CPU，追踪确认滤波未拒绝、行为同旧逻辑）；第二次为既有间歇的 test_yolo_concurrency 第79行超时（日志 artifacts/depth-gate-concurrency-failure.log）；第三次 identity lock 如上失败（artifacts/depth-gate-identity-failure.log）。修正后最终完整C专项退出0：14包构建、149项感知逻辑、35项语音及全部C/B/A路由与公共API ROS检查通过，日志 artifacts/depth-gate-regression-final.log。前两类失败未修改产品门限，不宣称其根因已定位。
- 门限为单段录像加常识初值，未经实车噪声标定；>5m 远距离可能偏紧。没有SSH/部署或车辆操作。最小审查核对拒绝不刷新时间、保持年龄、退路起始、地面滤波未变及接口兼容；结构检查与 git diff --check 通过。删除可重建的全帧 annotated.avi，保留 frames.jsonl 与对比结果。
- 2026-10-08 新增 docs/archive/补录视频要求20261008.md：按 ReID 两人（衣着差异/相近）、浅色裤子姿态、卷尺测距真值、空场景五段给出脚本、安装记录、标注格式和优先级。核对发现 10-07 Gemini 采集程序已清理、不在仓库，正式补录前需先恢复为仓库脚本并试录核对格式；当前磁盘约 17 GiB 可用，五段约 9–10 GB。仅文档，未录制。
- 2026-10-08 用户确认后执行 `git gc --prune=now`：.git 由 1.1G 降至 225M。清除的 3844 个无引用松散对象中约 915MB 与工作区现有文件（主要为曾暂存的厂商目录）逐字节相同，其余约 53MB 为未提交旧版本及与 65a68bc 重复的孤立提交 437f2e7。stash 保留，git fsck 无错误，工作区未改动。未清理 uv 缓存、Docker 镜像或 Astra 旧录像。

## 2026-10-08：ChArUco 标定检查入口

- 用户询问标定板与厂商“读取出厂内参”方法。从用户照片实测识别板为 OpenCV CharucoBoard((7,5))、DICT_5X5（ID 0–16 全检出、24 角点），标记边长按照片单应估算约 22 mm，需用户实尺复核；另一块 9×9/18 mm 棋盘格方向对称，只建议用于内参。
- 新增 `scripts/charuco_calib_mac.py`：Mac UVC 彩色实时显示板中心距离（出厂内参 PnP）与重投影误差，保存视图后对比独立标定与 `gemini_AY2755200PW.json` 出厂彩色内参，报告写入 artifacts。尺寸必须显式输入；分辨率不符直接报错。只检查彩色内参，不含深度、D2C 配准或安装外参。
- 验证：按出厂内参渲染 40 张合成视图离线运行，fx 偏差 −0.31%、主点约 1 px、出厂内参逐视图 PnP 中位 0.31 px。仅为合成数据，未连接相机实拍；UVC 640×480 与 SDK 出厂模式是否同一成像几何待实拍对比确认。
- 2026-10-08 用户复现门控漏洞：默认 0.5 秒超时下先接受 2m，再以 30Hz 交替 3/4m，第 16 帧直接接受 4m。原因是以“距上次接受”判断断流。已改为按最后一次输入（含被拒）计时；输入持续但一直被拒超过 `max_age_s` 时丢弃旧状态，之后任何新位置都需 0.3 秒一致确认。新增 3 项默认超时测试（含用户复现，90 帧全拒），单元测试 152 项通过；两段录像对比结果不变（该录像无超过 0.5 秒的连续拒绝，此前回放未覆盖这一情形）。
- 回归中 test_pose_runtime 第 93 行间歇失败：仅区域深度、无关键点的帧在断流超过 1 秒后到达时，按“退路不能单独起始轨迹”需 0.3 秒确认，这是上一轮门控引入的行为变化（此前靠时序通过）。测试改为先刷新轨迹再检查“已有轨迹缺关键点仍有效”，起始规则由单元测试覆盖；方案B/C文档已注明该延迟。另一次 test_yolo_runtime 第 165 行间歇失败经追踪与深度滤波无关（发布时墙钟新鲜度判断，疑似 Colima 回拨），单独 4 次全部通过，日志 artifacts/depth-gate-streak-yolo-runtime-failure.log。最终完整 C 专项退出 0，日志 artifacts/depth-gate-streak-regression.log。仅本机，无部署。
- 用户实拍 15 帧（A4 适合页面打印放大，实测格 40.3 mm/标记 29.6 mm，距离 0.36–1.33 m），证据 `artifacts/charuco-20261008-150604/`。独立标定 fx 453.0（出厂 452.4，+0.12%）、主点 cx +2.7/cy −1.3 px，均在独立标定主点不确定度约 ±2 px 内；同批视图出厂内参 PnP 中位 0.27 px、最大 0.78 px，独立标定 0.22/0.78 px。结论：出厂彩色内参与实拍一致，继续使用，不替换。覆盖集中于画面中心、四角未达（最大归一化半径 0.82），因此独立标定畸变不作为替换依据；本结论不涉及深度、D2C 配准或安装外参。首帧平均灰度 18/255 且蓝色通道显著偏高，开灯后是否仍偏蓝需另查 UVC 通道顺序。
- 新增 `scripts/charuco_mount_mac.py`：ChArUco 平放地面（红轴朝车前、绿轴朝车右），以卷尺量得的板原点位置及出厂彩色内参求 `base_footprint`→`camera_color_optical_frame` 外参，输出高度/俯仰/偏航/横滚、多帧高度离散及姿态告警，复用 `charuco_calib_mac.py` 的检测与内参读取。合成渲染（真值高 0.25 m、俯仰 20°、偏航 3°、横滚 1°，板距 0.30/0.38 m）恢复高度误差约 1 mm、俯仰 0.1–0.2°、偏航 0.06–0.24°、x 约 3 mm；板距 0.45 m 时合成图过小无法识别，需近放。四元数含 180° 情形往返误差 ≤1e-16，修正了一处退化分支错误。未实拍；x/y/偏航精度取决于卷尺与对齐，`camera_link` 换算需板上驱动 TF，未改任何 `extrinsics_calibrated`/`confirmed` 开关。厂商 mini_akm 静态 TF 以 base_footprint 为父系，base_link z+0.019 m，相机名义位置为原厂支架值，不代表 Gemini 实际安装。

## 2026-10-08：云台方案与串口协议草案

- 用户确认相机改装到车上独立云台（360° 舵机水平 + 180° 舵机俯仰），计划在相机支架加 MPU6050，由单独 MCU 读取后经串口与 Jetson 双向通信。新增 `docs/云台串口协议草案.md`：坐标链 odom→base_footprint→pan_link→tilt_link→{imu_link, camera_link}；云台 yaw 指令为相对车体关节角、pitch 为相对重力，distance 不下发云台；底盘跟随人在 base_footprint 的位置而不直接跟随云台角，目标丢失时底盘停车、云台单独搜索。
- pan 角两种来源同帧格式：方案 E AS5600 单圈绝对编码器（±170° 限位内无需回零，推荐）；方案 G MPU6050 竖直分量积分减 Jetson 下发的车体偏航率，零位霍尔开关分方向边沿回零并上报漂移。协议 460800 8N1 小端、CRC16-CCITT-FALSE，STATUS 60 字节载荷 200 Hz、COMMAND 28 字节 50 Hz、最小 RTT 时间同步、300 ms 指令超时停转保持、MCU 内软限位；`pan_valid=0` 时 Jetson 停发 pan 关节使相机到车体/odom 的 TF 缺失并失效。
- 校验：Python struct 核对各载荷长度（60/28/12/9/5 字节）与 200 Hz 带宽约占 30%；文中 C CRC 函数本机编译，`123456789` 得 0x29B1 与标准校验值一致。仅为设计草案，无固件、ROS 节点、URDF 或硬件验证；舵机/MCU 型号与 pan 方案待定。
- 按用户要求扩充并改名为 `docs/云台跟随设计与串口协议.md`（原 `docs/云台串口协议草案.md`）：新增坐标系原点/轴向/来源表、TF 发布归属及启用云台时须关闭的三处相机 TF（厂商 base_to_camera、感知 publish_mount_tf、导航 sensors.yaml camera），完整数据流（odom 中滤波、按观测时刻查 TF、ByteTrack 用 K·R·K⁻¹ 转动补偿），云台几何指向+画面 PI 微调+车体转速前馈+限速（运动模糊估算）+限位，底盘阿克曼纯追踪（κ=2sinα/d、cosα 减速、v=0 时 ω=0、不倒车、测量年龄>0.3 s 停车、侧方近距等待），状态机与失效处理、时延预算，以及云台运动学/最小转弯半径标定和 6 项系统级验收。仍为设计文档，无代码或实车验证；参数均为初值。
- 核对厂商 mini_akm URDF：`base_footprint` 原点为两轴之间车体中心的地面投影（后轴 x≈−0.0697 m、前轴 x≈+0.0736 m，轴距约 0.143 m，轮距约 0.16 m，轮半径约 0.034 m），并非先前口头所说的后轴中点。设计文档已改正：沿用厂商原点以与 base_link/laser 静态 TF 一致，纯追踪先平移到后轴 `x_r = x + 0.070`，跟随距离从后轴起算。
- 新增 `docs/diagrams/云台坐标系3D.html`（three.js r128 交互图，已发布为私有 Artifact）：按 URDF 尺寸建车，云台/相机/IMU 为示意位置；显示 odom→base_footprint→pan_link→tilt_link→{imu_link,camera_link}→光学系坐标轴与标签，可切换显示；手动或自动几何指向 pan/tilt（限位 ±170°/−30°…45°），实时显示 base_footprint→光学系变换、人相对后轴的 d/α 和纯追踪 v/ω；跟随演示按文档控制律积分自行车模型。本机 http 预览确认渲染、标签分离、自动对准、演示中“前进跟随”和限位提示正常；仅示意几何，不是实车数据。
- 用户暂定跟随距离 1.9 m（后轴起算）。设计文档更新：依 Gemini 出厂彩色内参（竖直 55.9°、水平 70.5°）与 1.7 m 身高，相机到人约 1.65–1.75 m 才能整人入画；tilt 改为对准头脚中点（1.9 m 时约抬头 15°）；pan 限位加回卷滞回（越过正后方且距限位朝向 ≤ 半视场−5° 时保持，超出才回卷）；新增 §4.1 位置来源优先级（光学躯干深度为控制主输入，统一接地点为后备/显示/跌倒，单目地面独立对照，单目仍在统一定位中作双踝无深度时的后备）与 §4.2 深色裤子应对（不依赖腿部深度、脚部改单目几何、待测红外曝光/激光参数、不做大空洞填补）。深度依据为既有录像 488/510 身体深度样本与 1.8–2.9 m 实际距离，绝对精度仍待 1/2/3 m 对比。
- 3D 图同步：d*=1.9 m、tilt 头脚居中、pan 45°/s 与 tilt 30°/s 限速、限位保持与回卷提示、整人入画判定读数。本机 http 预览（面板可见时）用滑块脚本验证：前方 2 m 时 tilt −16° 整人入画；跨越正后方小角度时保持 170° 并画面内跟踪；超出 30° 后回卷约 7 s 并提示暂时丢失。已重新发布到同一 Artifact。
- 设计文档补充：§4.3 用出厂内参指出深度竖直视场仅 45.3°（彩色 55.9°），横放 0.25 m 高时深度覆盖全身需约 2.14 m，1.9 m 跟随时脚在彩色内但出深度视场，双踝深度来源基本不可用；§4.4 候选“深度 RANSAC 地面在线拟合”，作为平面证据供单目双踝求交、核对 IMU 与地面确认，不取代单目、不自动确认地面；§4.5 云台对跌倒规则的影响（重力方向须逐帧取自 TF/IMU，直立改为逐帧 IMU 横滚判定，云台转动期间暂停二维下坠计时或改用重力系度量）；§4.2 加“确认 SDK 空洞填补关闭”；§14 记录相机竖装方案（彩色/深度整人入画 1.16/1.24 m）暂不实施。仅文档，未改代码。

## 2026-10-08：深度地面拟合与云台动态重力（初步）

- 新增 `yolo_person_tracker/floor_plane.py`：已配准深度下部采样、排除人体框，RANSAC（一半假设局部邻域取点）+ 法向预筛 35° + MAD 自适应收紧内点（5 mm–2 cm）+ 平面内两主方向 std ≥0.2 m 的窄条拒绝；连续 3 帧一致才 stable。新消息 `person_interfaces/FloorPlane`，pose 节点 `floor_fit_enabled`（默认 false）时按彩色帧 header 发布 `floor_plane`。
- `Pose3DConfig.up_source`（默认 static，行为不变）新增 floor/tf：逐帧重力与相机高度；缺失时本帧退二维且不复用旧值；横滚 >3° 时二维未知；重力方向变化 >2° 清空二维像素基线与疑似（保留已确认事件）；二维确认仍需 `pose_upright_confirmed`，三维仍需 gravity/ground 确认。tf 源按观测时刻查 `gravity_frame`。
- 统一定位 `floor_plane_enabled`（默认 false）：仅用完全相同时间戳的稳定实测地面，与双踝射线在光学系求交得 `mono_ankles_floor`，替代标定平面单目；与已确认地面不符则不用并注明。配置注释写入 pose.yaml 与 gemini/camera_mount.yaml。
- 验证（合成数据）：本机与 Humble 容器 171 项单元测试通过（新增地面 9、动态重力 7、实测地面统一定位 3）；抬头 15°/横滚 2°/墙 2.5 m/4 mm 噪声/10% 空洞的 10 个种子法向误差 ≤0.3°、高度 ≤1 cm，窄地板条判无效；2° 安装俯仰误差下标定平面单目偏 >0.3 m，实测地面 <5 cm。新增 `tests/test_floor_runtime.py` 并纳入 `scripts/test_c_container.sh`，完整 C 验收（含二维姿态两种融合、三维、统一、身份、路由与公共 API）退出码 0，日志 `artifacts/floor-gravity-c-acceptance.log`。开发中修正：初版 150 次全局随机采样在地板仅占约 18% 时会选错平面（最大 3.35°），墙脚一侧点使平面偏 0.4°。Mac 上每次拟合约 20 ms，Jetson 开销未测；未在真实地板、反光瓷砖或云台上验证，未部署。

## 2026-10-08：云台链路软件（无硬件）

- 已提交此前全部改动到分支 `claude/gimbal-floor-design`（3d57133）。
- 新增 `gimbal_interfaces`（GimbalCommand/GimbalStatus）与 `gimbal_bridge`：协议编解码与逐字节重同步、MCU 计数回绕展开与最小 RTT 时钟同步（含主机时钟跳变即时重新锚定，`clock_steps` 上报）、termios 原始串口、桥接节点（50 Hz 指令转发与 HOLD 心跳、ACK 服务、无同步/无效/CRC 超限/状态超时不发布 pan 或全部关节）、无 xacro 的 URDF 生成与 `gimbal_mount.yaml`（占位值，confirmed=false 时 launch 不发布 TF）、方案 E/G 的 MCU 模拟器、独立 `gimbal.launch.py`。`check_project.py` 包清单加入两包。
- 排查：Colima 虚拟机墙钟跳约 164 ms 导致 joint 时间戳偏未来，确认为环境时钟步进而非解回绕错误，据此加入跳变重锚（也覆盖 Jetson 无 RTC 开机 NTP 步进）；Node 子类方法名 `handle` 覆盖 rclpy 属性已改名；测试改为查 0.1 s 前的关节帧，避免追最新 TF；`ros2 run` 不转发 SIGTERM，测试直接运行 rsp 可执行文件。
- 验证：`scripts/test_gimbal_container.sh` 15 项单元测试与伪终端端到端测试连续 3 次通过（CRC 重同步、MCU 时钟回绕后时间戳单调且延迟 0–30 ms、TF 跟随指令 ±0.01 rad、HOLD 心跳不超时、归零服务、磁铁丢失/断口撤销 TF、陀螺方案未回零不发布 pan、launch 未确认不发布 TF 且非仿真拒绝放行），日志 artifacts/gimbal-test.log；结构检查 16 包通过。纯软件仿真，无真实舵机/编码器/IMU/USB 串口，未部署。
- 2026-10-08 新增 docs/现场实测要求20261008.md：列出板端前置条件（相机 ID/序列号、驱动提交、标定、chrony 校时方式、Pose FP16 engine）及 T1–T9 实测（物理配准、安装外参与地面、重力方向、测距与门控含 6m、同步延迟、Jetson 性能、两人身份锁定、受控姿态、Foxglove），给出依赖顺序、交付物与建议通过线（标明为待确认初值），各确认开关只在对应实测通过后打开。运动/雷达/导航不在本轮范围。仅文档，未上车。
- 按用户意见暂缓标定板深度精度实验，重写 `docs/archive/补录视频要求20261008.md`：新增 A 场次车载机位（实测高度、抬头使 1.9 m 处整人入画、地面入镜）下的模拟跌倒正例（A1/A2 1.9 m 侧向/朝向/背向/行走/椅子滑落，A3 3 m 含两段式跌倒）、易误报快速动作 A4、日常慢动作 A5（原 S2）、深色裤子 A6、遮挡出画 A7，B 场次保留两人 ReID（原 S3/S4）；原测距真值 S1 暂缓、空场景并入每段开头 5 s。写明垫子 ≥10 cm 与受控跌倒等安全要求、五点跌倒标注格式、优先级与约 16 GB 磁盘估算，以及采集程序与标注工具两项待写前提。仅文档，未录制。

## 2026-10-09：Mac 录制与标注工具

- 新增 `scripts/record_gemini_depth.cpp`（SDK v1.10.16 深度 640×400、存储前 zlib 1 级无损压缩为 `N.depth.z`、写 device.json/timestamps.csv、stop 文件或信号停止）、`scripts/record_gemini_mac.py`（编排：自动编译辅助程序、开录前磁盘检查、等深度出帧后录 UVC 彩色、实时预览含深度小图、停止时 SDK 卡死则 TERM/KILL、写 capture-summary.json 和 notes.md 模板）、`scripts/gemini_recording.py`（共享读取 raw/zlib 深度与汇总：帧数、重叠、最大间断、抽样解码校验）、`scripts/label_recording.py`（逐帧标注，五点跌倒与动作起止，顺序/成对检查，保存与续标）。`analyze_gemini_recording.py` 改用共享读取，兼容两种深度格式。
- 验证：10-07 录像抽 10 帧 zlib 1 级压缩比 7.16、约 3.1 ms/帧且无损；共享汇总在 10-07 录像复现 3657/3248 帧、重叠 107.99 s、最大间断 0.096/0.083 s；截取 90 帧彩色 + 95 帧压缩深度跑 `analyze_gemini_recording.py`，15/15 抽样帧配对深度并正常输出；`tests/test_recording_tools.py` 6 项（压缩/原始读取、间断/缺失/损坏报告、标注时间基准、顺序检查、撤销、保存续标）通过；无设备时辅助程序报“需要一台 SDK 深度设备”，越界时长拒绝。相机未连接，**未真机试录**，彩色采集需在终端获摄像头权限。补录文档更新命令、磁盘估算（约 3 MB/s，全部约 3.5 GB）与文件格式（labels.csv 增 frame、host_wall_ns）。
- 用户要求测真实跌倒：补录安排改为防护垫（≥20 cm）上真实速度跌倒，不再要求先屈膝放慢；A2 增绊倒前扑、晕倒式瘫软、后仰坐倒；标注方向新增 collapse、backward_sit（标注工具同步，6 项测试仍通过）。`docs/现场实测要求20261008.md`（另一会话所写，此前未入库）去掉“不做真实跌倒”，T8 改为日常姿态，新增 T10 板端真实跌倒：1.9 m/3 m 七类跌倒各 2 次与五类反例、侧拍手机视频定触垫时刻、检出率/疑似与确认延迟/误报的初始通过线。两份文档统一底线：只跌在防护垫上、有人看护、不在硬地面跌；结论不推广到无防护的意外跌倒。
- 按审阅意见修订补录安排：A0 增垫上侧躺可见性检查；A1 拆为 A1a 侧向、A1b 朝相机、A1c 背对相机行走前扑（跟随场景最常见，垫子纵放，1.6 m 起步避免低机位切头），每种 5 次；跌倒循环缩为约 20 秒；A4 拆两段并加踉跄后站稳、躺“沙发”；新增 A8 第二名参与者重复 A1 各 3 次；注明低机位加 20 cm 垫子的遮挡与垫面高于地面；优先级表改为压缩后用量（全部约 5 GB）。现场实测 T10 同步三种主要跌倒各 5 次与新增反例；标注工具加 walking_away、stumble_recover、sofa_lie，notes 模板加垫子厚度/朝向/位置。仅文档与工具枚举，测试 6 项通过。
- 2026-10-09 用户在终端真机试录 10 秒（gemini-20261009-test-10s）：设备 AY2755200PW/RD3013，读出标定与仓库 JSON 一致；彩色 294 帧约 29.4 FPS，深度 336 帧（比彩色早约 1.0 s 开始），重叠 9.997 s，深度最大间断 67 ms；zlib 存储 10 秒 35 MB；抽样深度有效 40–56%。辅助程序正常输出 DEPTH_DONE 退出（SDK 停流时仍报 usb_request_cancel 超时警告，未需强杀），SDK Log 写在录像目录内。`analyze_gemini_recording.py` 直接读取该录像，30/30 抽样帧配到深度，配对差 ≤16 ms，检出人体。彩色唯一较大间断 232 ms 出现在第 3 帧，系首次 imshow 建窗阻塞；已改为计时前先建窗并预读 3 帧，其余偶发约 60 ms 为单帧丢失。录制链路可用于正式补录。
- 录制程序支持只输入补录段号（A0…A8、B1、B2，不区分大小写）自动展开目录名与建议时长；同名目录非空时自动加 -partN，不再拒绝退出；自定义段名仍可用并拒绝空名、路径分隔和隐藏名。新增段名测试，录制工具测试 7 项通过；文档命令同步。

## 2026-10-09：跌倒检测首轮优化（补录录像，未标注）

- 新增 `scripts/replay_falls.py`（按录像时间重放 2d/3d-fixed/3d-floor/height 规则与变体开关，缓存地面拟合和身体高度）与 `scripts/evaluate_falls.py`（按 labels.csv 计检出、触垫后延迟、反例误报、标注外检出，含 1 项合成测试）。
- 跌倒规则新增默认关闭开关：`pose_gap_pause`、`pose_handover_s`（躺卧断轨时继承下方附近唯一新轨迹的状态）、`pose_confirm_lying_only`、`pose3d_knee_fallback`；新增 `height_fall.py` 无骨架身体顶高度线索，pose 节点 `height_fall_enabled`（默认 false），骨架直立否决下蹲，重力与地面未确认时最多疑似，结果仅写入 PersonPose.detail。
- 6 段录像目测：原规则跌倒段几乎全漏（低机位遮挡肩髋、躺卧低置信断轨、无直立基线、跌倒约 1.6 s 超过 1 s 窗口）；骨架开关仅小幅改善，高度+交接+骨架否决在 A1a/A1b/A1c 疑似 3/7/5、确认 1/6/3，A4a 无误报，A5 剩 2 次疑似。阈值在同批数据上调，地面拟合偏差约 0.3–0.5 m，录像段名与内容不符、看护人入画、相机移动。默认值待标注后复评。详见 `docs/跌倒检测评估记录.md`。
- 验证：单元 189 项通过；容器内 floor/身份/统一/地面运行测试各 3/3、ros_runtime yolo_pose 路由与 C API launch（读新 pose.yaml）通过。完整 C 验收在主机高负载时 pose3d/pose 运行测试偶发失败，HEAD 同样复现，记为既有时序不稳。未在 Jetson 或实车运行。

## 2026-10-10：标注评估与 E-FPDS 基线

- 用户已标 A1a（4 次，实为朝相机 2 次、背对相机前扑 2 次，方向已按画面改正，原文件备份于 artifacts/fall-eval-20261009/A1a-labels-orig.csv）与 A1b-part2（8 次左向侧倒）。
- `evaluate_falls.py` 改为只统计在本次跌倒窗口内新升起的告警（每人最后状态保持 1 s，避免不同轨迹交替出现造成假上升沿），上一事件遗留未解除的告警记为 carried_in、不算检出；多变体同批评估不再互相覆盖。录制工具测试 9 项通过。
- 标注评估（同批数据调参，仅初步）：原骨架规则 A1a 0/4、A1b 疑似 1/8 确认 0；最佳骨架开关组合 A1b 疑似 3 确认 2。高度+交接：A1a 疑似/确认 3/3（另 2 次标注外告警），A1b 7/7，确认延迟中位约 1.0 s；加骨架否决：A1a 3/1、A1b 7/6，标注外告警为 0。两段各有 1 次因前一次告警未解除（恢复需持续 2 s 直立）而不计检出。
- 下载 E-FPDS 测试集与老人子集（未下训练集、未下 YOLOv3 权重）至 data/external/fpds（不入库），新增 `scripts/evaluate_fpds.py`（尚未提交）。现有 YOLO26s-pose 对倒地人在 IoU≥0.5、置信度≥0.25 时召回 92%（中位 0.77），但在自录 A1a 躺卧帧中位仅 0.14–0.32；同帧转灰度后 detect 中位 0.37→0.75，提示自录画面严重偏蓝（平均 BGR≈165/123/40）可能是主因，通道互换与灰度副作用待查。另见 pose 模型漏检 E-FPDS 走廊远处/半身站立者约 36%（detect 约 1%）。
- 10-10 续：用户标完 A1c、A2a、A4a、A5，按画面改正方向与动作名（原件备份 artifacts/fall-eval-20261009/labels-orig/）。20 次跌倒/25 个反例汇总：原规则疑似 2、确认 0；骨架开关全开 5/2；高度+交接 15/13，A5 反例误报疑似 6、确认 3；加骨架否决 15/10，误报疑似 2、确认 0。A2a 椅子滑落因坐姿顶高低于 0.8 m 基线门限全漏；远处站立顶高偏低同时导致告警不解除与 A5 误报。详见 docs/跌倒检测评估记录.md §8。
- 10-10 续：高度线索的骨架否决改为仅高框（框高 ≥1.5×框宽）生效，`recovery_s` 默认 1 s，`replay_falls.py` 增加 upright/low/drop/recovery/confirm 与 `veto2d=<比值>` 变体。标注 20 跌倒/25 反例：交接+新否决疑似 16、确认 14、反例误报疑似 2/确认 0、确认延迟中位 1.06 s（旧否决 15/10）。单元 191 项通过，容器 floor 运行测试与 C API launch 通过；height_fall_enabled 仍默认关闭，门限同批数据选取，未上车。详见文档 §9。

## 2026-10-10：Gemini 彩色偏蓝排查（Mac）

- 新增 `scripts/uvc_controls.c`（libusb 读写 UVC 白平衡/曝光，不取流）、`scripts/color_check_mac.py`（实时 R/B 与白平衡切换、`--sweep`）、`scripts/gemini_color_probe.cpp`（SDK 彩色属性；Mac 上彩色接口被系统驱动占用不可用）。
- 结论：相机 UVC 参数均为出厂默认；同一场景 1920×1080 与 2592×1944 每次正常，1280×720/1280×960/640×480 大多偏青蓝（R/B 约 0.15–0.23），偶尔正常，手动色温无法纠正，疑为固件缩放模式色彩异常。10-09 正式录像全部偏蓝而试录恰好正常。640×480 未指定帧率时为 60 fps、画面偏暗。1280×960 与 640×480 同视场 2 倍，2592×1944 约 2560×1920 区域对应 640×480，1080p 上下被裁。建议 Mac 录制改用 2592×1944 裁剪缩放并加开录偏色检查；车上需按实际驱动与分辨率另查。详见 `docs/Gemini彩色偏蓝排查20261010.md`。仅 Mac 实测，未上车、未改录制程序。
- 10-10 续（接管另一会话后）：发现反光瓷砖使地面深度为倒影、且录制中相机被移动，单段地面拟合不可用。新增 `scripts/estimate_camera_geometry.py`（竖直线消失点逐帧重力 + 站立双踝相机高度），六段相机高度中位 0.47–0.63 m；`replay_falls.py --geometry` 与 `3d-geometry` 模式。高度线索新增 `hint_upright_min_m`（站立骨架低顶高基线/恢复）、未测时高框站立骨架恢复、`top_edge_px` 框顶截断只作下界。标注 20 跌倒/25 反例：疑似 17、确认 15、反例误报 0、标注外告警 0，确认延迟中位 1.15 s；三维骨架规则同几何下仍仅疑似 2。单元 194 项、录制工具 9 项通过，Humble 容器构建与 floor 运行测试 2/2、C API launch 通过；`height_fall_enabled` 仍默认关闭，同批数据调参，未上车。详见 docs/跌倒检测评估记录.md §10。另提交 `scripts/evaluate_fpds.py`（E-FPDS 召回，含 --preprocess gray）。
- 10-10 修复 Mac 录制偏蓝：新增 `scripts/gemini_color.py`（2592×1944 取流裁剪缩小到 640×480、开录偏色检查、`measure` 测量与原 640×480 模式的几何映射，结果存 `scripts/config/gemini_color_mode_AY2755200PW.json`）。`record_gemini_mac.py` 默认 `--color-mode full`，开录 R/B<0.5 拒绝、录中偏色预览警告并计入 problems，`device.json` 写换算内参（cx/cy 较出厂约 −8.2/−3.5 px）并保留出厂值；`charuco_calib_mac.py` 增 `--color-mode`。录制工具测试 13 项通过（新增裁剪、内参换算一致性、合成映射恢复、device.json 幂等）；真机 10 秒试录颜色正常（R/B 1.03–1.05，约 25 fps），分析脚本可读。换算内参未经标定板复核；车上彩色未查。
- 10-10 标定板复核录制彩色内参：`charuco_calib_mac.py` 报告增加只拟主点（固定焦距与畸变）及形式误差、4×4 覆盖格数、逐视图倾斜（左右/上下）与实时倾斜显示；`gemini_color.py apply-charuco` 按报告更新几何映射，要求 ≥12 视图、覆盖 ≥12 格、主点误差 <1.5 px、焦距差 <1%、左右与上下各 ≥3 张倾斜 ≥20°。用户首轮 13 张：cx 317.76±0.34 与换算值 317.55 一致，cy 235.5 比换算值 241.5 低 6 px，但 13 张倾斜都约 11° 且同一姿态（相机平移），主点与姿态退化，形式误差不可信，未应用；10-08 原模式数据同法得 cy 247.2±1.2（出厂 245.0）。录制工具测试 14 项通过。
- 10-10 第二轮 18 张（artifacts/charuco-full-20261010-b）：板距 0.24–0.34 m、均为上下倾斜 10–17°、左右约 0°，仍不满足倾斜门槛，未应用；只拟主点 cx 316.8、cy 242.8，与换算值 317.55/241.53 相差 −0.8/+1.3 px（第一轮 cy 235.5，两轮差 7 px，说明低倾斜下主点不稳定）；自由标定 fx 559 退化。结论：保持 SIFT 映射换算的录制内参不变，其精度依托 10-08 已核对的出厂内参（主点差约 2 px）与 0.25 px 级模式间映射。
- 10-10 将 `docs/Gemini彩色偏蓝排查20261010.md` 重写为完整的原因分析与解决方案报告（现象、影响、逐步排除过程、根因与不确定部分、取流与内参换算方案、防护、验证、遗留问题、相关文件）。仅文档。

## 2026-10-10：重拍安排

- 新增 `docs/重拍视频要求20261010.md`：按 10-09 录像暴露的问题（彩色偏蓝、相机中途移动、架设未记录、段名与内容不符、躺地过短、跌倒间隔过短、看护人入画、缺 A0/A3/A4b/A6–A8/B1 及真正快速躺下和踉跄）重排全部重拍；跌倒节奏为站稳 4 s → 跌倒 → 躺 4 s → 起身 → 站稳 4 s；朝相机前扑改为垫子纵放、从约 3.2 m 起倒；A2 拆为 A2a（后仰/绊倒/瘫软）、A2b（后仰坐倒/椅子滑落 ×3）；A0 增加地面平放标定板与两种躺姿可见性检查。10-08 安排加指向说明。
- `record_gemini_mac.py`：`--set-camera 高度cm 俯仰° 横滚°` 记录当天相机架设（`camera-setup-YYYYMMDD.json`，范围检查防止误填米），各段自动写入 notes.md 与 capture-summary；未记录时开录提醒。段号 A2 改为 A2a/A2b，A1 等段时长 150 s、A4a 170 s。录制工具测试 15 项通过。仅本机代码与文档，未录制。
- 10-10 PR #15 审阅意见修复：云台桥接串口写改为 `write_all`（非阻塞短写循环写完、20 ms 内不可写则关闭端口重开），新增 2 项测试；高度线索轨迹交接时按未观测间隔平移全部计时器（与 EnhancedPostureTracker 一致）；`evaluate_falls.py` 在无行的间隔中先输出已过期的告警水平，人消失超过保持时间后重现算新告警，carried_in 也计入过期；`gemini_color_probe.cpp` 显式包含 `<algorithm>`；深度辅助程序新增 `host_monotonic_ns`（macOS 用 CLOCK_UPTIME_RAW，实测与 Python `time.monotonic_ns` 同源，`steady_clock` 差约 1.6×10⁶ s 不可跨进程比较），`gemini_recording.pairing_key` 与回放脚本两路都有时用单调时间配对，旧录像仍用墙钟。验证：yolo 单元、录制工具 17 项、云台 17 项单元及容器伪终端端到端、floor 运行测试通过；深度辅助程序本机编译链接通过，未真机录制。
- 10-10 外参标定尝试：`charuco_mount_mac.py` 增加 `--color-mode full`（默认，与录制同一取流和换算内参，二者主点差约 8 px≈1°）并直接打印 `--set-camera` 行（横滚与录制/几何估计同号）。合成检查（含出厂畸变）：低机位（0.57 m、抬头 8°）下 1.6 m 内地面不入画，1.6–2.4 m 平放 A4 板约 80×15 px 检测不到；贴墙竖放板在 0.8–1.0 m 可检出，但近正对小平面板的姿态病态，俯仰误差 1–4°，不如手机水平仪，故未保留墙面模式。地面模式（相机下视、板 0.65 m）合成回归 57.8 cm/−35.7°/1.1°（真值 57/−35/1）。当前三脚架架设改用卷尺 + 手机水平仪；板标定留待车上近距离使用。仅本机合成验证，未实拍。

## 2026-10-10：当前补录机位相机实拍外参检查

- 用户要求调用本机相机测此次补录机位，并提供三格12.1cm（格40.333mm、标记29.578mm）及镜头中心离地实测9.3cm。真实彩色12帧两板各22–24角点，保留各板PnP米制结果；相对地面的竖直线粗估抬头约1.9°、横滚约0.2°。
- 地面接触关系尚未确认；将打印区域下边缘当作地面时估高25.7/26.1cm，与9.3cm不一致。补采真实深度89帧，抽查四帧板面中部左约1.53m、右约1.46m，与PnP尺度接近；不是同步RGB-D验收。没有以低重投影误差当作地面外参正确证据。
- 候选记录、图片、角点、深度与分析脚本在artifacts/camera-mount-check-20261010/，confirmed=false；未写录制正式camera-setup或ROS外参。角度仍需独立测量或明确板面/地面约束核验。相机进程均已退出，临时二进制与误落根目录日志清理；最小审查检查单位/坐标系/实测与候选边界，git diff --check通过。

- 2026-10-10 补录机位：用户卷尺实测镜头中心离地 25.8 cm（先前 9.3 cm 为误量）。角度取自 21:33 实拍帧：竖直线消失点抬头 1.74–1.93°、横滚 0.23–0.26°，走廊地平线独立估计抬头约 2.2°；标定板底边反推高度约 25 cm，与实测一致。已用 `--set-camera 25.8 2.0 0.2` 写入 `data/recordings/camera-setup-20261010.json`（未提交）。角度为场景估计，不是确认外参，未改任何 `*_confirmed`。
- 2026-10-10 A0 架设检查录像复核（`gemini-20261010-A0-setup-check`）：60 s、1499 彩色/1848 深度帧，无缺帧、无偏蓝（B/R 0.96–1.01），结束时 SDK 的 USB 取消警告不影响数据。竖直线俯仰 1.7–2.1°、横滚 0.2–0.3° 全程稳定，相机未动。问题：25.8 cm 机位下人站约 2 m 时头部出画（框顶贴图像上沿），约 3.1 m 以外才完整；两种躺姿未录；看护人腿全程在右侧画面边缘约 1.2–1.6 m。按视场计算，1.75 m 身高需离相机 ≥2.6 m，举手标记需 ≥3.2 m。建议升至方案 0.55–0.60 m 后重录 A0；深度为未配准粗查。
- 2026-10-10 用户说明车身相机就在约 26 cm，俯仰靠云台。重拍方案 §2 改为镜头离地约 0.26 m、云台抬头约 14° 且录制中固定不跟随，附 10–16° 的画面覆盖计算表（1.9 m 处上沿/最近可见地面）；示例 `--set-camera 26 14 0`。其余站位不变。
- 2026-10-10 云台调整后重新记录机位：镜头中心离地 27 cm（卷尺），抬头 15.1°、横滚 +0.5°（终端取帧、竖直线消失点 5 帧 14.9–15.2°）。人站约 2 m 时头顶第 53 行、脚第 434 行，双踝置信度 ≥0.98；最近可见地面约 1.1 m。`camera-setup-20261010.json` 已覆盖为 27/15.1/0.5；21:42 的 A0 属于旧机位（25.8 cm/2°），需重录。取帧经 osascript 调用“终端”完成（App 进程无摄像头权限）。
- 2026-10-10 A0 重录复核（`gemini-20261010-A0-setup-check-part2`，27 cm/15.1°/0.5°）：55.8 s、1392 彩色/1718 深度帧，无缺帧、无偏蓝（B/R 0.94）。全段竖直线俯仰 14.9–15.2°、横滚 0.42–0.55°，与记录一致、相机未动。1.9 m 站立框 78–427 行、3 m 处完整；侧躺框 341–425 行、趴卧框 356–453 行均完整入画；无看护人入画。趴卧时脸和脚踝被身体遮挡、置信度低属正常。开头没有 5 s 空场景（人已在画面内），仅影响背景参考。该机位可用于后续各段；旧 `gemini-20261010-A0-setup-check`（25.8 cm/2°）作废。
- 2026-10-10 晚间补录复核（27 cm/15.1°/0.5°）：A1a-part2、A1b、A1c、A2a、A2b、A3、A4、A5、B 共 9 段均无缺帧/偏蓝/问题项，逐秒竖直线俯仰中位 15.06–15.14°、横滚 0.47–0.49°，仅个别遮挡帧偏离 >1°，相机全程未动。内容粗看（每 2 s 缩略图）：A1a 侧倒 2 次、A1b 朝相机 1 次、A1c 走开中倒 1 次（均短于计划）；A2a 前段人站太近、跌前头部出画，后段约 40 s 靠墙站立；A2b 后仰坐倒 2 + 椅子滑落 3；A3 两人轮流，含多次侧倒/趴倒；A4 混合快速躺下/坐倒/侧倒，两人；A5 含慢躺下静卧约 16 s（负样本）；B 两人交叉遮挡。未录 A6–A8，A4 未拆分 a/b。待逐段标注后才有准确跌倒数。
- 2026-10-10 晚间 9 段候选预标注：`artifacts/fall-eval-20261010/run_poses.sh`（stride 2 姿态缓存）→ `prepare_candidates.sh`（消失点几何，`estimate_camera_geometry.py` 新增 `--fixed-height` 用卷尺 0.27 m；height+2d 回放，handover=1.5,veto2d）→ 新增 `scripts/fall_candidates.py`，把“人变低”（身体顶 <0.65 m、宽矮框或高度告警）区间写成 `notes=auto` 的五点跌倒候选；站起需身体顶 ≥1.2 m 或高瘦 STANDING 框，站起前 8 s 内的多段低位并为一次跌倒。候选数：A1a 2、A1b 1、A1c 1、A2a 5、A2b 5、A3 6、A4 5、A5 2（慢躺与近处走过，应为反例）、B 0。站立踝点估相机高 0.22–0.26 m，比卷尺低 1–5 cm，仅报告不采用。标注工具新增 `j/l` 跳转、`x` 删除最近、`y` 确认当前跌倒；`evaluate_falls.py` 不计未确认候选。新增 4 项测试，`tests/test_recording_tools.py` 21 项通过。候选来自检测器自身信号，不能替代看完整段。
- 2026-10-11 标注复核：用户确认 A1a、A1b、A1c 候选。逐帧核对后修正：A1a 两次触垫原标早 0.6–0.8 s（→3.44/19.88 s）、第 2 次站稳早 0.8 s（→32.0 s）、开始起身晚 3–4 s（→9.0/27.5 s，评估不使用）；A1b、A1c 触垫各早约 0.2 s，方向由默认 side_left 改为 toward / walking_away。原因是旧候选把触垫放在起倒与低位中点、低位区间被告警拖到站起之后。`fall_candidates.py` 改为：低位只按几何（身体顶、宽框），告警只补充几何未覆盖的起点；触垫取低位开始、起倒提前 0.6 s。A2a–A5 候选已按新规则重写（A1 三段保留已复核标注）。评估只用 fall_onset / impact / stand_stable。
- 2026-10-11 A2a 标注复核（5 次）：触垫按画面修正（3.40/18.00/91.69/105.20 s，原多早 0.3–0.8 s，第 4 次原晚 0.8 s）；第 5 次原触垫 123.0 s 实为 117.0 s（116.2 s 开始下沉、坐到垫上至 126.0 s，站稳 127.4 s）。方向：前两次面向相机后仰 `away`，第 3 次走动中绊倒 `walking`，第 4、5 次 `collapse`。第 4 次跪倒、第 5 次瘫坐，全程未躺平，身体顶约 0.8 m，高度线索可能判不到“低”。
- 2026-10-11 A2b 标注复核（5 次）：前两次后仰坐倒方向由 toward 改为 `backward_sit`；第 1 次起倒 5.6→5.1 s、触垫 6.6→7.0 s、站稳 16.8→17.1 s，第 2 次触垫 21.96→22.2 s；三次椅子滑落触垫准确，站稳各推后 0.2–0.3 s。
- 2026-10-11 A3 标注复核（6 次，3 m）：第 4 次原触垫 92.0 s 实为 88.6 s（88.2 s 前扑、88.8 s 趴下，站稳 95.0 s）；第 3、6 次起倒/触垫提前约 0.5–1.5 s（46.9/47.9、120.3/121.0 s，均为先跪后趴）；第 1–3 次站稳推后 0.7–0.9 s；84 s 后换人，第 4–6 次人员改为 B。
- 2026-10-11 A4 标注改为全反例（用户确认均为故意动作）：原确认的 5 个跌倒删除，按逐秒画面标 10 个动作——快速坐椅 2、快速坐垫 3、快速躺下 2（34–41 s 先跪后侧躺、98–109 s）、跪地 1、俯卧撑/平板 1、踉跄站稳 1（116–118 s）。0–30 s 为人员 A，之后为 B。
- 2026-10-11 A5 按逐秒画面直接标注（全反例，9 个动作）：下蹲 3、坐椅 1（30–42 s）、弯腰捡物 2、系鞋带 1、慢坐到垫子 1（68.6–83.5 s）、慢躺下并静卧 1（83.5–105.2 s）；两个自动候选删除。109–111 s 有人贴近相机走过，未标。
- 2026-10-11 10-10 独立录像复评（规则未调）：height 模式 20 次跌倒疑似 18、确认 13，确认延迟中位 1.48 s；19 个反例误报疑似 2、确认 1（A4 先跪后侧躺的快速躺下），标注外告警 1（A5 近距离走过）；2d 全 0。详见 docs/跌倒检测评估记录.md §11。复评中发现 A2a labels.csv 只剩表头（原因未查明），已按上一次逐帧修正后的完整列表重建；之后改标注一律用 with 写文件。
- 2026-10-11 未确认原因排查：A1a 第 2 次因跟踪 ID 重叠切换（0:4→0:17 同时出现 2 帧）未交接；`height_fall.HeightFallTracker.handover` 现可交接给 ≤1.5 s 内新出现、无自身证据的 ID（ROS 节点同一函数，仅 pose_handover_s>0 时生效，默认关）。新增 2 项测试，height/fall_robustness/pose 39 项、录像工具 21 项通过。10-10 确认 13→14，10-09 回归疑似 17→18、确认 15、0 误报。试验的上升迟滞无收益已删除。A3 第 4 次为趴卧脚朝相机时 YOLO 完全检测不到（3.2 s），规则无法补救。详见 docs/跌倒检测评估记录.md §11.1。
- 2026-10-11 坐姿跌倒排查：10-10 未确认 5 次中 2 次为疑似后检测器丢人 4.4–5.3 s（脚朝相机仰躺），1 次坐起被清零后再躺，2 次未真正躺低。`HeightFallConfig` 新增可选 `lost_hold_s`（疑似/确认中的人长缺口后仍可交接或同 ID 暂停计时）与 `sit_hold_s`（下降后坐起/下蹲否决时保持疑似，再躺低确认、站起取消），默认 0 关闭，`pose.yaml` 同步，`replay_falls.py` 变体 `lost=`/`sit=`。`lost=6,sit=3`：10-10 确认 14→17、10-09 疑似 18→19 确认 15→16，两批误报不变。修正初版同 ID 暂停误作用于短缺口导致 10-09 回退的问题。新增 3 项测试，height/fall_robustness/pose 42 项通过。默认值待新录像复评。详见 docs §11.2。
- 2026-10-11 近距离走过误报：A5 111.7 s 为人走到相机前后从左侧走出，贴边框只剩一条腿（0.37 m）被判快速下降。“侧边也按截断处理”会因躺下时腿出画暂停计时、延长基线而新增 A4 确认误报，已放弃；改为可选 `side_edge_px`（默认 0 关，`pose.yaml` 同步，ROS 节点用彩色图宽度传 `side`）：贴左右边的框不能发起疑似，其余处理不变。`+side=8` 后 10-10 标注外告警 1→0，检出与误报不变；10-09 不变。新增 1 项测试，height/fall_robustness/pose 43 项、录像工具 21 项通过。剩余误报为 A4 快速躺下（确认）与快速坐垫（疑似）。详见 docs §11.3。
- 2026-10-11 新增 `docs/跌倒检测整体逻辑.md`：按代码现状汇总 C 路线二维骨架规则、三维度量规则、2D/3D 合并、高度线索（测量、状态机、交接与三个可选项）、确认门槛、全部开关默认值、离线评估口径与当前效果、已知漏判和待审阅判断点，供用户审阅；未改代码。
- 2026-10-11 新增 CI：`.github/workflows/unit-tests.yml`（ubuntu-22.04、Python 3.10、固定 numpy 2.2.6 / opencv-python-headless 5.0.0.93 / pyyaml / pytest / websocket-client）调用新脚本 `scripts/ci_unit_tests.sh`，逐个跑未 COLCON_IGNORE 的 ros2_ws/src/*/test（10 个包 296 项）和录像工具 21 项；两项需要 rclpy 的测试（navigation_bringup status_validation、xfyun_speech asr_timeout）按名排除。本机全新虚拟环境验证通过，人为加入失败测试时脚本返回 1；ShellCheck 通过。仅单元测试，不代表编译或实机。
- 2026-10-11 新增 docs/diagrams/跌倒判断简图.svg（高度线索四步示意，固定浅色配色），插入 docs/跌倒检测整体逻辑.md 开头并配一句话说明。
- 2026-10-11 制作跌倒检测案例合集视频 `artifacts/fall-eval-20261010/fall_montage.mp4`（1280×720、25 fps、2 分 14 秒，脚本同目录 `montage.py`，不入库）：8 个案例（侧倒、朝相机、背对走动、后仰、椅子滑落含丢人保持、3 m 远处、慢躺反例、快速躺下已知误报），叠加检测框/骨架/头顶高度、深度示意、状态机、头顶高度曲线、数据流和报警横幅；数据为最佳组合离线回放，非实车。
- 2026-10-11 头顶显示：A1a 站立时判断用身体顶（95 分位）约 1.53–1.70 m，实际身高 1.78 m；深度覆盖头部、几何无误，偏低来自头部点少、95 分位落在肩颈。`HeightFallConfig.head_percentile`（99）与 `body_heights(..., head=True)` 只用于显示，ROS 节点在 detail 追加 `head~X.XXm`，规则仍用 95 分位（A1a 站立 99 分位 1.82–1.84 m）。新增 1 项测试。修正 `scripts/ci_unit_tests.sh` 相对解释器路径在进入包目录后失效的问题（CI 用系统 python3 不受影响），项目 .venv 补装 pytest 9.1.1、websocket-client 1.9.2；本机 `PYTHON=.venv/bin/python scripts/ci_unit_tests.sh` 全部通过。合集视频改为显示估计头顶与判断高度两条线，按用户要求去掉“离线回放/非实车”字样后重新渲染。
- 2026-10-11 处理 PR #16 Copilot 意见：`fall_candidates.py` 重跑时会在已确认跌倒上再生成 auto 候选，交错后评估会把真跌倒当未确认而漏计。现跳过与已确认跌倒（fall_onset..stand_stable）或已标反例动作重叠的候选，时间按帧号换算、不受起始标记影响。新增 1 项测试；真实数据 A1a/A4/A2b 干跑分别跳过 2/5/5 个、新增 0 个；单元测试全部通过。

## 2026-10-11：文档规整（主线 C）

- 新建 `docs/archive/`（含 README 登记原因），归档 12 份：A 骨架联调记录及错误日志、红色路线、Mac Astra 录制、09-14 环境检查、V5.1 语音交接、C 早期单次验证 3 份、10-08 补录安排、两份课程材料；09-20 两份代码审查合并为 `archive/代码审查20260920.md`；AGENTS.md 原“当前上下文”120 行原样移入 `archive/AGENTS历史上下文.md`。
- 合并：《连续语音控制与回退》与《离线语音部署与回退》→ `docs/语音入口与回退.md`（当前入口在前，历史部署在后）。改名：`跌倒检测优化20261009.md` → `跌倒检测评估记录.md`，与《跌倒检测整体逻辑》互链。《重拍视频要求20261010》并入原 10-08 安排的交付格式与“能与不能证明”（§9），不再依赖已归档文档。
- 改写 AGENTS.md（168→69 行：协作约定、项目概况、当前状态、C/B/云台/语音/CI 约定）、README（C 为主线、当前状态表、入口、目录与文档索引；去掉重复的 V5.1 行和“未配置远端”）、architecture、roadmap（C1 离线评估/C2 现场实测/C3 云台）、development；更新 vendor_inventory、人体跟随感知方案顶部、interfaces、perception_bringup/red_object_tracker README、deploy 与 foxglove README 的过时句子。
- 全仓库相对链接与 `docs/` 路径引用已同步（含 pose.yaml 注释、label_recording/record_gemini_mac 注释；本文件历史条目只替换路径）。PR #17 审查意见修正：首轮链接检查漏扫厂商目录，`chassis_vendor/README.md` 仍指向旧路径，已改；归档文档中指向未入库 artifacts 图片的链接改为文字说明；README 与 foxglove/README 原沿用“start_robot.sh 不启动跟随/运动始终关闭”的过时说法，实为底盘+语音+经 motion_guard 的自动跟随（MOTION_ENABLED、auto-arm，不启 N10P），已改正并写入 AGENTS 约定。扩展后的链接检查（含厂商目录）除一处外部 GitHub 路径外全部有效；`check_project.py` 结构检查、录像工具 22 项测试、pose.yaml 解析和 `git diff --check` 通过。仅文档与注释改动，未改代码逻辑、未部署。

## 2026-10-12：云端拍照任务 P0 / 分支起点

- 从 main@62a7c59 创建 codex/cloud-capture-tasks；原样登记用户提供的执行方案。只做本地提交，不 push、不 SSH、不改车端服务。
- 本机为 x86_64 / Ubuntu 22.04 / ROS 2 Humble；colcon、usb_cam、image_publisher、v4l-utils 已安装，无 /dev/video*。软件联调使用隔离域 187/190 + ROS_LOCALHOST_ONLY=1；真实 Gemini 相机与扬声器验收待设备到位。

### 云端拍照 P1：接口、目录、协议与 mock

- 新增两个独立包骨架、CaptureTask action、严格指令/回执与目录校验、播报禁用词、0600 凭据加载、可取消标准库 HTTP、10 分钟有界去重及 mock 云端/CLI。JPEG 路径不依赖 Pillow。结构检查登记 21 个包；未改原语音/舌苔/guard 包。
- 本阶段检查为纯 Python 单测、原有 CI、结构与 diff 检查；ROS 执行器和编译在 P2 后验收。

### 云端拍照 P2 / P3：执行器与桥接联调

- 实现完成确认播报、准备、新帧连拍、清晰度选优、质检、JPEG 编码、带取消上传和本地元数据记录；bridge 负责长轮询、ack、事件、心跳、10 分钟去重、TTL、匹配取消、网络/鉴权退避。假 TTS 和合成图像仅显式 bench/隔离域启用；speak 指令本轮返回 unsupported（方案可选项）。
- 本机 Humble x86_64 子集 colcon：18 包通过；27 项纯 Python 测试通过。原生 ROS 运行时 10 个场景通过，包含四任务 JPEG/SHA、新鲜帧、忙时/语音模式互斥、bench 速度发布者与相机发布者门控、播报迟到取消、上传取消/409、bridge 去重/过期/匹配取消/断网与401恢复、20 次任务资源检查（线程增量0、FD增量0）。robot 场景使用现有 motion_guard + 假 odom/KWS，验证申请/续租/释放及 ESTOP 拒绝，非实车。日志 artifacts/capture-validation。
- 用户已接入 Gemini 彩色 UVC，/dev/video0 有 ACL；用户选择只做采集测试，不做真人/PCB人工验收。真实图像采集另记，不混入模拟结果。

### 云端拍照 P4采集 / P5接入准备与审查

- 用户接入Gemini UVC后先测到1920×1080约14.1Hz，但首任务fresh_frame_timeout。定位本机usb_cam0.8.1的get_epoch_time_shift_us将tv_usec再除1000，造成约0.95秒时间戳偏差；未放宽新鲜度。新增本机独立构建脚本，固定官方提交cb2ae6b，只修微秒单位，源码/overlay在artifacts，不改系统或车端驱动。修正后采集14.75Hz；并行回归时13.66Hz，ROS帧龄0.070–0.094秒，R/B1.0112；1个相机发布者、0个速度发布者。
- 真实相机四任务均上传且SHA一致，仍用假播报；用户选择不做人工摆拍，PCB当前场景清晰度31.78低于门槛80，按warn如实上报。图片仅在忽略的artifacts。真人/舌体/安全帽/PCB内容与真实TTS未验收。
- 整机入口新增默认关闭WITH_CAPTURE_TASKS；开时复用Speech action，接底盘强制robot与唯一guard，无底盘bench禁止跟随/运动。两流程robot可共用停车租约；两个bench因guard要求冲突明确拒绝并记文档。补README/AGENTS长期约定、接口和实现验收文档。
- 最小审查补强：SIGINT/SIGTERM保持ROS运行以释放自身资源；取消/失败不保留显式调试图片；401/403非JSON响应也进入鉴权失败；修复上传鉴权失败与在途轮询的状态竞争。补TTL/入口门控/迟到租约释放与stop清理测试。受保护的7个旧包diff为零。
- 本机整仓21包Humble编译通过；运行时10场景含20任务资源增量0/0、原文字播报8项回归通过。最终纯Python/结构/diff与构建日志均在artifacts/capture-validation，均非Jetson或实车验收。

- 最终验收：新增37项纯Python测试通过，整仓CI通过（录像工具22项）；结构21包/355个Python文件、Shell语法、diff检查通过。复核版ROS运行时10场景通过，文字播报8项通过；真实采集任务PREPARE阶段SIGTERM返回CANCELLED并送达mock，入口进程已清理。迟到租约用短于原租约超时的断言确认主动释放。

- 去重复核：bridge保留完整10分钟原ack，不因超过2048条提前淘汰；新增跨容量原结果回放测试，缓存仍随时间到期清理。


## 2026-10-12：云端拍照验收修复

### 编号1–3：入口、失败通知、本机保护

- 原样登记用户的《云端拍照任务修复说明》及README索引。接底盘拍照须显式WITH_FOLLOWER=true，缺失退出2；保留robot和唯一guard，提示同时启动跟随器，更新入口帮助/AGENTS/实现文档。
- 上传内部中止改用upload_cancel；失败通知独立于任务TTL/安全检查，只有关闭、外部取消和TTS自身失败抑制。失败通知异常只附加事件，原始结果不变；robot仍先通知后释放租约，迟到语音接受仍取消。
- 本机脚本用grep完成时间戳和唯一TTS检查，ROS图查询失败明确退出；头文件/overlay可注入。增加CAPTURE_MOCK_FAIL_UPLOAD便于可重复的本机故障验收；mock请求计数按有效请求到达计，避免迟到的取消请求污染重试统计。
- 本机43项纯Python通过；Humble x86_64子集18包编译通过。ROS新增500三次/401、TTL、质检失败通知，TTS失败、ROS/cloud取消和SIGTERM抑制，robot假odom异常期间持有租约至通知完成。多线程测试替换节点前停止executor，避免rclpy销毁竞争；播报测试时限1.5秒覆盖CI调度抖动。本组完整ROS运行时13/13通过，20任务线程/FD增量0/0；标准PATH无rg时，真实独占假TTS及注入坏头文件均被入口拒绝。
- 真实Gemini本机入口（假TTS）500故障：三次请求后FAILED upload_http_500，日志收到安全失败原文。54帧1920×1080，13.67Hz，ROS帧龄0.086–0.114秒，1相机发布者/0速度发布者。没有扬声器听感、真人摆拍、Jetson或实车验收。日志 artifacts/capture-validation/repairs/，不提交图像或凭据。
- 最小审查：bash语法、结构与diff检查通过；protected十包不改。scripts中WITH_FOLLOWER=true仅剩start_robot.sh的既有显式整机配置，没有新增自动赋值；shellcheck本机未安装。


### 编号4–7：帧容差、可配置轮询、状态期限、URL前缀

- 编号4：ROS帧龄容许最多50ms超前（MAX_FUTURE_STAMP=0.05，与舌苔一致）；monotonic非负接收龄及采集窗口后条件保留。覆盖+30ms接受/+80ms拒绝、落后400ms接受/600ms拒绝、窗口前和负接收龄拒绝。
- 编号5：poll_wait_sec默认1、仅整数0–20，launch和CAPTURE_POLL_WAIT_SEC透传，outbox待发时0。GET总时限和实际socket预算同步wait+2（避免只改deadline而socket仍固定2秒）。协议说明默认约1Hz、目标10秒心跳和单线程调大wait的延迟；未重构线程。
- 编号6：执行器/bridge的模式状态按monotonic接收时刻6.5秒过期，注释注明manager失联6秒后的舌苔清理依据；解析失败active同样过期。bridge执行器状态1.5秒过期，ack unavailable优先于busy，心跳unknown/健康false，bridge_state含executor_stale。
- 编号7：CloudClient规范安全路径前缀并同时用于bridge与上传，拒绝空段/点段/编码/凭据（含空用户名）/query/fragment；生产request断言/v1/，mock工具独立admin_request。mock/CLI支持serve --prefix，CLI带前缀status/send通过，未改变生产接口范围。
- 本机ROS运行时14/14通过：一次active消息6.5秒后恢复、执行器停止后的unavailable与unknown心跳、/roscar前缀上传JPEG/SHA一致、poll_wait_sec=5取消约0.047秒、原13场景回归；20任务线程增量2、FD增量0（仍在既定上限内）。文字播报原8/8通过；Humble x86_64子集18包编译通过。
- 更新协议/实现验收文档，无新增文档。最小审查核对所有CloudClient生产路径、参数上下限/真实socket超时、过期优先级及finally通知/租约顺序；protected十包相对main仍零改动。不push、不SSH、不部署，模拟数据不作为实车或识别准确率验收。

- 最终统一检查：整仓纯Python CI通过（capture_task 74项、录像工具22项；沿用原有ROS依赖排除口径）；结构21包/358个Python文件、shell语法、git diff --check main..HEAD及工作区通过。最终子集重建18包通过，日志final-build.log。无shellcheck可执行文件。所有联调子进程已清理，保护包diff为空。


## 2026-10-13：云端拍照 ROS 服务门面

### 分支与方案登记

- 从已验收的codex/cloud-capture-tasks@08464e1新建codex/capture-ros-api，原样登记用户方案及README索引；基线分支不变。仅本地提交，不push、不SSH、不部署。
- 已阅读方案规定的六份入口文档。复用capture_task两包，不增加包；保护十包、既有action和bridge保持不变。执行器只允许source白名单和X-Task-Source头两处增量。
- 方案中的超时用例需分层：真实执行器的TTL会先于“TTL+speech_timeout+5”门面时限结束，因此慢上传首先验证failed；门面整体超时另用停滞action结果的故障注入验证，避免误报为真实执行器行为。
- 最小审查：当前仅方案/索引/工作记录，git diff --check通过；后续编译与运行时证据单独记录。


### 服务接口、门面与启动实现

- 新增capture_task_interfaces/RunCapture、CancelCapture srv及CMake登记，capture_task的api_logic/api_node和entry point。按tasks.yaml自动生成四服务，含请求/禁用词/有限数字校验、自动ros-UUID、原样结果映射及整体时限；门面不拥有TTS/相机/HTTP/guard。
- 门面单个在途服务、ReentrantCallbackGroup+多线程；0.2秒按task_id和本次接收时刻关联拒绝。取消仅作用于自身handle，外部任务返回not_owner；关闭/超时/取消-before-accept补挂回调处理迟到接受，覆盖接受回调与服务赋handle之间的竞争。已接受任务取消等待执行器结果，保留原detail。
- with_ros_api/CAPTURE_ROS_API均默认false；显式打开需拍照模块开启，非法布尔/组合退出2。执行器相对08464e1仅source白名单和X-Task-Source头两处。mock可选reject-unknown-task默认为关，接受带/不带新头的旧客户端；严格云端仅认可自己下发过的ID。
- 同步ROS接口手册（字段、CLI/Python、互斥/归属、超时两层、与tongue_mode区分）、HTTP增量/待云端确认、实现文档、README目录和AGENTS长期入口约定。显式task_id按srv定义原样保留，仅自动ID强制ros-；建议自定义ID也用ros-且每次唯一。
- 本机纯Python110项通过（本次新增36项）；原生Humble x86_64子集18包编译通过。新ROS运行时14/14、原拍照14/14、文字播报8/8通过。新场景含四任务JPEG/SHA+来源头、覆盖播报、无效请求未发goal、门面/云端并发与取消归属、语音模式拒绝、取消不补播、无执行器约2秒、严格云端404、慢上传TTL失败、停滞结果及迟到accept的门面timeout、SIGTERM、默认/显式launch服务集合。全是合成RGB/假TTS/mock，没有实车或真实云端/相机/扬声器验收。
- 最小审查：修正Node的services保留属性冲突；取消测试等待0.25秒状态刷新再断言空闲，未放宽取消完成。核对action/bridge/十个保护包零改动，执行器恰好两处增量。进一步统一检查及日志在artifacts/capture-validation/ros-api，图片不入库。

- CLI额外检查发现基线capture_task_interfaces未export build_type，colcon误识别为ros.catkin：Python加载虽可用，但source install后AMENT_PREFIX_PATH没有它，ros2 interface show报Unknown package。为实现标准srv/CLI交付，本轮补其package.xml的ament_cmake声明（无字段/行为变更）；这是方案列出的srv/CMake之外的必要构建元数据修正，不修改同样缺声明但受保护的execution_mode_interfaces。将复核重新配置、原接口回归和CLI，不把此前仅Python导入成功当成CLI可用。

- 最终统一验收：接口声明修正后重新配置/编译18包通过（execution_mode_interfaces仅有基线CATKIN变量未使用警告）；ros2 pkg prefix与两个srv的interface show可用，公开service call实际模拟上传成功。新ROS14/14、原拍照14/14、文字播报8/8再次通过；launch默认只含原executor/bridge，显式开启多一个api且只有预期五个/capture服务。
- 启动集合测试曾发现FakeTTS的ActionServer持有node handle，Node.destroy_node不能单独清理它；测试夹具显式destroy server后，跨context重新发现不再有遗留节点。此修正仅在新增测试，不改基线fake或protected包。
- 整仓CI通过（capture_task110项、录像工具22项，沿用ROS依赖排除口径）；结构21包/362个Python文件、Shell语法、文档目标与Python示例语法、diff检查通过。证据在artifacts/capture-validation/ros-api；没有实车或正式云端验收。准备本地提交及带08464e1前置提交的git bundle，基线分支保留原指针。

### 接口文档发布到 wlcb

- 用户授权通过 MeatShell 的 wlcb 会话发布接口文档；首次主机密钥由用户在 MeatShell 确认后连接成功。复用服务器已有 Nginx `/d/` 静态下载配置，文件位于 `/var/www/download/roscar/20261013-c6d23f1/`，没有修改 Nginx 配置或重启服务。
- 发布代码版本 c6d23f1 的文档快照：ROS接口使用文档、云端拍照任务接口协议、文字播报ROS接口，以及包含背景文档和五个自定义接口包字段定义的 ZIP（34 个文件，62427 字节）。打包产物只在忽略的 artifacts/interface-docs，不含凭据、图像、权重或构建产物。
- 下载前缀 `http://8.130.12.77/d/roscar/20261013-c6d23f1/`；文件为 `roscar-interface-docs-20261013-c6d23f1.zip`、`ros-api.md`、`capture-http-api.md`、`speech-api.md`。ZIP SHA256：`659dac7d5648be254e496a2d3787c1003009a0ec47c99c76d7d5e93657f5c574`。
- 最小审查：ZIP 结构与 CRC、包内逐文件 SHA256 通过；本机直连公网下载四个文件均返回 HTTP 200、Content-Disposition: attachment，内容与本地原文逐字节一致。此次只发布文档，没有部署小车程序、推送 Git 或进行实车验收。

## 2026-10-13：拍照 ROS 分支合并本地主线与接口手册重写

- 用户要求把添加 ROS 接口的分支合并回本地主线。先提交上一轮 wlcb 文档发布记录（a3a39ad），再将 main 从 62a7c59 快进到 codex/capture-ros-api@a3a39ad；没有冲突，原功能分支保留。云端拍照实现、七项修复和可选 ROS 门面均纳入 main，默认关闭参数不变。
- 对照实际 launch、srv/action、motion_guard、拍照门面/执行器/bridge 和 TTS 源码，重写 ROS接口使用文档、文字播报ROS接口、云端拍照任务接口协议；README 索引同步说明使用入口。按“选接口→构建/启动→调用→读结果→取消→排查”组织，不把历史试运行目录当新部署位置。
- 清除旧文档中的无 epoch arm 操作、缺失 SetControlMode.authority_epoch、DeepSeek 控车描述及雷达检查固定关闭的过时结论；补齐当前 STOP/ESTOP/FAULT 与复位语义、固定规则链路、B/C 感知接口和坐标区分。明确 prepare_sec 负数采用目录默认、ROS 字段省略为 0、bench 与 guard 入口不能并开、取消归属及两层时限。
- 拍照质检对照代码说明：宽度也是质量警告之一，默认 warn 可上传，fail 才拒绝；上传回执不是图片 URL 或推理结果，ROS 自建 task_id 仍须正式云端确认。HTTP 文档分开两种任务来源，列出方法方向、必填字段、回执/幂等与事件可靠性边界。
- 最小审查：三个文档的 3 个 Python 块 AST、22 个 Bash 块语法、7 个 JSON 块和 21 个本地链接通过；请求/结果与 srv/action 原文核对，git diff --check 通过。拍照纯 Python 回归 110/110 通过（从包目录使用 PYTHONPATH=.；首次从仓库根调用未设置路径造成导入失败，已纠正）。合并后语音、guard、tongue_mode 和 YOLO 包相对原 main@62a7c59 无改动。未重新编译或进行 ROS 运行时/实车验收，没有 push 或更新小车。

### 重写版文档下载同步

- 延续用户已授权的 wlcb 文档托管，发布 main@dab98ed 快照到 `/var/www/download/roscar/20261013-dab98ed/`，旧 c6d23f1 下载路径保留，Nginx 配置和其他服务不变。
- 新下载前缀 `http://8.130.12.77/d/roscar/20261013-dab98ed/`；ZIP 为 `roscar-interface-docs-20261013-dab98ed.zip`（38 文件、96695 字节），另有 `ros-api.md`、`capture-http-api.md`、`speech-api.md`。ZIP SHA256：`0b67707f026fe06af48d6ff92e8a47336a750d78e2a7055b0867417bbbf0de79`。
- ZIP CRC 和逐文件 SHA256 检查通过；本机无代理直连公网，四个文件均 HTTP 200、attachment，逐字节匹配本地。只发布文档，未更新小车程序或正式拍照云端业务实现。

## 2026-10-13：同步本地主线到 5060wsl

- 用户授权通过 MeatShell 的 5060wsl 会话，将仓库同步回 E 盘 works/newcar。现场发现 ROS-CAR、ROS-CAR-voice-tongue、ROS-CAR-cloud-capture、ROS-CAR-capture-ros-api 为同一 Git 仓库的 worktree；main 实际检出于 `/mnt/e/works/newcar/ROS-CAR-voice-tongue`，该工作区干净。ROS-CAR 仍在旧固定规则分支并有未提交修改，因此更新现有 main 工作区，保留其他工作区和本地数据。
- 通过增量 Git bundle 将 main 从 62a7c59 快进到 c43864e，带回独立云端拍照模块、七项修复、拍照 ROS 门面和重写接口手册；没有覆盖整个目录或复制构建产物、权重、图像、厂商原包与私有凭据。转移前保留 `codex/backup-main-before-wsl-sync-20261013`，指向 62a7c59。
- 最小审查：传输 bundle SHA256 与前置提交校验通过；目标 main 的 58 个变更路径逐一匹配本机 SHA256，工作区干净；其余三个 worktree 的 HEAD、分支、索引、未提交状态以及修改文件内容校验一致。三份接口文档的 Python 语法和本地链接在 WSL 检查通过，git diff --check 通过。
- 这次只同步源码、文档与 Git 历史，不构建、不启动 ROS 或硬件服务，也不推送 GitHub。随后将本条同步记录提交并增量同步到同一个 main 工作区，最终以两端 HEAD 一致为完成条件。


## 2026-10-11：ReID 双人录像离线评估

- 用 `analyze_gemini_recording.py --reid`（`reid.yaml` 默认值，主结果 stride 6 约 4–5 Hz 对齐 `sample_hz`，Pose 复用 stride 2 缓存）回放 10-10 B 与 10-09 B2。无身份标注：10-10 以衣着颜色作弱参考并人工看事件帧，10-09 人工逐张看全部确认输出裁剪。
- 10-10 B（两人衣着差异明显）：134 个确认输出 0 误认；63.6 s ByteTrack 对调轨迹后 ReID 按外观正确改绑。覆盖率低（单人 48%/69%，同框 18%），A 本人距离中位 0.30 跨 0.25 门槛；异人距离 p5 0.43。B 离开 41 s 后注册为新身份。
- 10-09 B2（偏蓝、实际 ≥4 人、浅色上衣相近）：0001 在 16.1 s 以距离 0.142 接到另一人，50 个输出中 44 个错误；0002 混有至少两人。15 Hz 对照下所有人并入同一身份，10-10 中 A 被拆成 4 个——`confirm_frames` 按样本不按时间。
- 结论写入 `docs/方案C身份ReID接入与验收.md` 文末：衣着相近多人场景不应启用 `REID_LOCK_ENABLED`，待重拍色彩正常的 B1/B2 并做人工身份标注。未改代码和默认值。证据与分析脚本在 `artifacts/reid-eval-20261011/`（不入库），已删除可重建的 12.5/15 Hz 标注 AVI。离线回放，不代表 worker 时延、锁定服务或 Jetson 实测。
- 2026-10-11 ReID 逻辑优化：缓存三段录像（10-10 B、10-09 B2、10-07 单人）的逐框 OSNet 特征，用实验版管理器按 3 个采样相位重放比较；B2 人工逐轨迹标注 W/G/D 三人，并补做灰度世界白平衡对照（原片三人间距离与同人自身几乎相同，白平衡后 G 可分、D/W 仍重叠）。`IdentityConfig` 新增 `co_visible_exclusion`、`verify_distance`、`reconfirm_on_overlap_only`、`confirm_min_interval_s`（默认等于原逻辑），`update()` 增加 `overlapped`，`reid_node` 与离线回放脚本传入因重叠被拒的轨迹；`reid.yaml` 启用这四项并把 `margin` 0.08→0.15。5 Hz 三相位合计：10-10 B 仍 0 误认，A 覆盖 0.25→0.41；白平衡 B2 误认 7→0；原片 B2 126→7；单人覆盖 0.36→0.42；15 Hz 下 A 不再被拆成 12 个身份。正式回放 10-10 B 中 A 单独时确认率 48%→68%。新增 6 项测试；本机 CI 通过；ARM64 Humble 容器 16 包构建、208 项单测、ReID/身份锁定/公共 API 运行时测试通过。参数在同批录像上选定，衣着相近、正常色彩的多人场景待重拍复核，ReID 与锁定默认仍关闭。详见 docs/方案C身份ReID接入与验收.md 末节。
- 2026-10-11 经用户同意下载作者 Model Zoo 的 MSMT17 OSNet-x1.0 权重（SHA-256 b7d73dc6…1cf2，安全模式只加载权重），`prepare_reid_model.py` 新增 `--arch x1_0`，导出 ONNX 与 PyTorch 最大差 5.3e-7；`OSNetBackend` 接受 x0.25/x1.0 校验文件，`models/manifest.json` 登记。同一录像标签对比：区分度 AUC B2 白平衡 0.650→0.712、原片 0.655→0.673、10-10 0.987→0.992；启用组合下 10-10 覆盖持平但 A 身份数 3→6，B2 原片误认 7→32，单人覆盖 0.42→0.46；耗时 6.6→16.6 ms/裁剪（Mac CPU）。没有明显收益，默认仍为 x0.25。详见 docs/方案C身份ReID接入与验收.md 末节。
- 2026-10-11 ReID 重叠采样：`appearance_crop` 新增 `mask_overlap`（节点参数同名，代码默认 false，`reid.yaml` 开启）。用关键点近似身体轮廓，按躯干深度、人体深度、框底依次判断前后，把更近者及较远者在自身轮廓外的像素涂成均值灰；自身躯干被挡超过 50% 仍拒绝。同框互斥改为连续 `confirm_frames` 次交叉匹配（持有者像本轨迹之前的身份）才撤销；轨迹漏检不超过 `max_gap_s` 时保留排斥（初版“自身解绑即清除”在 B2 中造成 W→G 误认）。三相位合计：10-10 两人同框确认率 20%→38%，对调后 18%→25%，覆盖 A/B 0.41/0.44→0.46/0.48，0 误认；正式回放同框 17%→49%，人工逐帧核对无误。白平衡 B2 新增 5 个误认，都是衣着相近的 D 第一次入画时被接到不在场的 W 的身份；15 Hz 下两份 B2 均为 0。离线回放脚本先做深度融合再取 ReID 裁剪。新增/修改 4 项测试；212 项单测、本机 CI、ARM64 Humble 容器构建与 ReID/锁定/公共 API/pose 运行时测试通过。详见 docs/方案C身份ReID接入与验收.md 末节。

## 2026-10-12：单目标跟踪器与选人联动

- 经用户同意下载 OpenCV Zoo VitTrack（714,726 字节，Apache-2.0，提交 fef72f8），登记 `models/manifest.json` 与 `.onnx.json` 校验文件。ROS Humble 的 OpenCV 4.5.4 无法加载（HardSwish），新增 `yolo_person_tracker/sot.py`：逐行移植 OpenCV 4.10 `tracker_vit.cpp` 前后处理，后端可选 onnxruntime / OpenCV DNN；与 OpenCV 自带实现单步对比 97% 帧框差 ≤1 px、最大 3 px。本机 .venv 用 uv 补装 onnxruntime 1.31.0。
- `TargetBridge`（深度门控、得分、时长停止）与 `BridgeArbiter`（一致时才刷新模板；换号冲突 3 帧释放；接续需跟踪框连续 2 帧确认且不得是曾与目标同框的轨迹；中断期间重叠判丢失；漏检时跟踪框深度作为退路测量补位置）。`TrackerNode` 新增 `sot_*` 参数（默认关闭，开启时关闭最近框接续），推理线程内运行并按提交时目标编号校验；`Selection` 新增 `nearest_reacquire` 与 `handover()`；launch 与启动脚本新增 `sot_enabled`/`sot_model_path`/`SOT_ENABLED`，暂不与 ReID 锁定同开。
- 录像模拟（正式 Selection，10-10 B 与 B2，相同重新锁定规则）：真正跟错帧 A 76→4、B 213→12、G 613→1、W 748→0、D 150→0；正确帧 B/G/W/D 增加、A 基本持平；无目标帧增加（如 G 194→837），即由跟错改为等待确认。评估中修正同帧刷新被误判时间倒退、中断期间换号后从错误轨迹重启、接续到同框轨迹、跟踪框停在别人身上仍报位置四个问题。剩余跟错逐段截图核对，多为重叠瞬间 1 帧或参考标签被遮挡者衣服污染。
- 测试：`test_sot.py` 13 项、`test_state.py` 新增 1 项；yolo_person_tracker 226 项单测通过；新增 ROS 运行时测试 `tests/test_sot_runtime.py` 并加入 `test_c_container.sh`。离线与合成验证，未在 Jetson 安装 onnxruntime 或测速，未实车。详见 `docs/方案C单目标跟踪联动.md`。
- 2026-10-12 单目标跟踪联动第二轮：①开启时 `track_hold_s` 置 0，目标消失后由跟踪器桥接或直接报丢失，不再沿用旧框；②冲突帧 `TargetState` 立即 `LOST`（Paused），节点与模拟原先不一致处已修正；③`ArbiterConfig.mask_refresh`/`sot_mask_refresh`（默认 true）：重叠但一致时用骨架掩码图像刷新模板；④与 ReID 锁定合用：`IdentitySelection(carry_s)` 区分无证据与反证，跟踪器连续一致时最长延续 3 s（`reid_lock_bridge_carry_s`），漏检不作废、跟踪器接续可带身份到新编号，冲突只作废授权由 ReID 自动重新确认；launch/节点取消互斥。六模式录像模拟：旧框压在别人身上全部归零；掩码刷新 A 跟错 6→2、G 正确 736→767、W 1009→977；ReID 锁定+联动（无人工重锁）10-10 A 正确 323→570 / 0 错、B 166→198 / 2 错（对调首瞬间）、B2 D 12→97，B2 G/W 因 ReID 无法授权全程无输出。新增/扩展测试；本机 CI 241 项、ARM64 Humble 完整 C 容器套件通过（一次 pose 运行时测试在 CPU 满载时偶发失败，空闲重跑通过）。详见 docs/方案C单目标跟踪联动.md 第二轮改进。
- 2026-10-12 四栏对比视频复核发现身份延续漏洞：B2 的 W 片段 51.2 s ReID 正确确认 W 在 #30，53.0–53.4 s 两人重叠时 ByteTrack 把 #30 换成 G、单目标跟踪器同时被带偏，延续使 W 的身份留在 G 身上约 2.5 s（32 帧跟错）。修正：`IdentitySelection` 新增 `trust_s`（2 s）与 `trusted_track`/`distrust()`，只延续用户锁定（或跟踪器连续接续）的轨迹，以及 ReID 持续确认满 2 s 的轨迹；冲突后清除可信；节点在目标与别人重叠的帧不延续身份。新增 2 项测试。整段模拟 ReID 锁定 + 联动：10-10 A 323→430 / 0 错、B 166→197 / 0 错，B2 D 回到 12（收益原本来自重叠期间延续），全部 0 错。本机 CI 257 项、ARM64 Humble 完整 C 容器套件通过；`test_pose_runtime` 首帧 0.3 s 固定等待偶发失败一次，单独连跑 3 次与整套重跑均通过，与本改动无关。四栏对比视频 `artifacts/reid-eval-20261011/sot/sot_comparison_v2.mp4`。
- 2026-10-12 按用户"更看重跟随稳定"重新评估：新增 `stability.py`（只计目标可见时的有效输出比例、中断频率/时长、跟错次数）。ReID 身份锁定可见时有效输出仅 0–52%、最长中断 21–114 s，不适合跟随。新增 `owner_selection.py`（`OwnerSelection`）与 C 参数 `reid_reacquire_enabled`（需 `sot_enabled`，与 `reid_lock_enabled` 互斥，launch/启动脚本 `REID_REACQUIRE_ENABLED`）：联动负责连续性，ReID 只绑定主人、连续 2 次否决、丢失后连续 2 次确认即自动找回。`IdentityManager` 新增 `pin()/unpin()`、`owner_views`（`reid.yaml` 设 24）、`update(..., focus)`；C 节点发布 `owner_focus`，ReID 节点据此固定主人记忆（不过期）并在未遮挡、已确认时补充多视角。模拟（可见时有效输出）：10-10 A 52%（ReID 锁定+联动）→80%/81%，B 40%→48%→66%（主人不过期+多视角），全部无长时间跟错；B2 因 ReID 无法绑定主人仅 3–24%。新增 10 项单测与运行时装配检查；本机 CI 273 项、ARM64 Humble 完整 C 容器套件通过。发现底盘控制层是稳定性主要瓶颈：`person_follower` 目标一帧不可用即零速度，`motion_guard` 跟随模式目标一帧无效即 FAULT 且不自动恢复；涉及运动安全，待用户确认后再改。详见 docs/方案C单目标跟踪联动.md 末节。

## 2026-10-12：倒地后丢人继续测量（离线）

- 诊断：10-10 倒地后检测器丢人的 4 次（A2b 3 次、A3 第 4 次）在最后可靠框上启动 VitTrack，全程跟住（得分 0.48–0.90，截图核对框在人身上，重检 IoU 0.7–0.85），框内与原位读深度身体顶均 0.21–0.33 m；3 次有人走出画面时 VitTrack 停在背景上得分仍 0.39–0.64，得分不能证明人在。
- `HeightFallConfig.continue_s`/`continue_min_m`（默认 0 关）、`HeightFallTracker.continuable()`/`yields()`、`update(continued=True)`：已疑似/确认/下降中丢失的身份继续在延续框测身体顶，只有 0.12–0.55 m 算测量；检测框覆盖延续框一半以上即永久结束，交接按最后检出框。`replay_falls.py --variant cont=<s>[,cont_min=<m>][,sot]`（原位读深度或 VitTrack 框）。初版延续不让位给检测、VitTrack 框参与交接造成 10-09 A2a 计漏 1 次与 1 次标注外告警，已修正。
- 复评（基线 `handover=1.5,veto2d,lost=6,sit=3,side=8`）：10-10 确认 17→18、延迟中位 1.68→1.42 s、最大 6.48→3.84 s；10-09 确认 16→18、中位 1.32→1.14 s；误报与标注外告警均不变（10-10 2/1/0，10-09 0/0/0）。VitTrack 与原位读深度结果相同或只差约 0.1 s（相机固定）。详见 `docs/跌倒检测评估记录.md` §11.4，逻辑文档同步。
- ROS 节点未接入（延续期间无检测框，`person_states` 的消费者 `reid_node`/`ground_node` 契约未定），`pose_node` 遇 `height_continue_s>0` 报错。新增 6 项测试；本机 CI（yolo_person_tracker 273 项、录像工具 22 项）通过；`pose_node.py` 仅 py_compile，未跑 ROS 运行时测试。同两批数据上的离线回放，非实车，默认关闭。
- 2026-10-12 节点接入：`pose_node` 在 `height_continue_s>0`（需 `height_fall_enabled`，否则启动报错）时发布 `person_states_continued`（PersonStateArray，延续中的人：最后检出框、置信度 0、关键点无效、detail `continued (no detection)`；失效时 valid=false），不混入 `person_states`，避免 `reid_node`/`ground_node` 处理无检测的人；节点只用最后检出框，VitTrack 延续仍只在离线回放。提取 `height_geometry()`/`cap_height_phase()` 与原逐人路径共用；`pose.yaml` 增加 `height_continue_s: 0.0`、`height_continue_min_m: 0.12`。新增 ROS 运行时测试 `tests/test_height_continue_runtime.py` 并加入 `test_c_container.sh`；ARM64 Humble 容器完整 C 套件通过（273 项单测与全部运行时测试）。合成输入，未在 Jetson 上运行或实测。interfaces、逻辑与评估文档、AGENTS 同步。
- 2026-10-12 用户确认加 0.6 s 跟随宽限：`motion_guard` 新增只读参数 `target_grace_s`（默认 0，上限 1 s，`follow.launch.py` 同名参数，`start_project.sh` 跟随入口 `FOLLOW_TARGET_GRACE_S` 默认 0.6）。仅 FOLLOW 且原因为 target_timeout/timestamp/invalid 时保持 ARMED，输出由最后有效指令线性衰减到零（雷达开启时为零），宽限内恢复则继续，超时仍 FAULT 锁存；其他故障不享受宽限。新增 `tests/test_motion_guard_grace_runtime.py`（关闭时立即 FAULT、0.3 s 缺口衰减并恢复、0.9 s 缺口 FAULT 并锁存、请求超时无宽限、上限校验）并加入 `test_c_container.sh`，ARM64 Humble 通过；原 motion_guard 单测、接 PTY 底盘驱动的 `test_motion_guard_runtime`、跟随回放、`test_control_entrypoints` 通过。`test_api_control` 一次失败后新旧代码各连跑 2 次均通过；`test_api_examples`（EXTERNAL 模式，宽限路径不触发、逐行等价）新代码 6 次过 3 次、旧代码 6 次过 5 次，失败信息两边均出现，判断为原有时序不稳定，待在负载较低的环境复核。未在实车验证制动距离。
- 2026-10-12 跌倒告警汇总：`person_interfaces` 新增 `FallAlarm.msg`；`pose_node` 每帧发布 `fall_alarm`（与 `person_states` 同 header；本帧 `person_states` 与 `person_states_continued` 中的最高阶段、对应 track_id/框/是否延续、疑似与确认人数、`geometry_confirmed`；同阶段优先有检测的人；失效时 valid=false）。汇总逻辑为纯 Python `fall_alarm.summarize()`（新增 3 项单测）。`test_height_continue_runtime.py` 增加告警检查：延续中疑似/确认、交接回新编号后阶段不回落。初版把 PersonState 的 numpy float32 框直接填入消息被 rosidl 拒绝（3D 姿态运行时测试暴露），已改为 Python float。ARM64 Humble 容器完整 C 套件（276 项单测与全部运行时测试）、本机 CI 通过。首版仍只发布状态，未接语音或运动；合成输入，未在 Jetson 上运行。interfaces、逻辑与评估文档、现场实测录制清单、AGENTS 同步。
- 2026-10-12 C 上车整合（底盘跟随，先不动云台）：核对确认 C 跟随控制律 `follow_control.py` 与 `a` 分支方案 A 红色跟随完全相同，差别只在发布路径（A 跟随器直发 `/cmd_vel`，现经 `motion_guard`）及目标丢失后 guard FAULT 锁存。按用户选定方案 2：`motion_guard` 新增只读参数 `target_auto_recover`（默认 false；`follow.launch.py` 同名参数；`start_project.sh` 跟随入口 `FOLLOW_TARGET_AUTO_RECOVER` 默认 true），仅当锁存原因为 target_timeout/timestamp/invalid 且本周期全部检查重新通过时自动回 ARMED（同 A 的“目标回来接着走”），请求/发布者/确认/雷达/TF 故障仍锁存，stop 后的 STANDBY 不受影响。跟随距离改为 `FOLLOW_TARGET_DISTANCE_M`（默认仍 1.0；按 27 cm/抬头 15.1° 机位与标定内参估算 1.0 m 时头脚均出画，首跑建议 1.8）。`foxglove/c-layout.json` 底部换为跟随控制：`/control/state`、跟随请求与 `/cmd_vel`/里程计速度图，右上加 `/perception/fall_alarm`，删去布局树中未使用的旧雷达/地图/语音面板配置。`tests/test_motion_guard_grace_runtime.py` 增加自动恢复（目标故障恢复、stop 不被覆盖、请求故障仍锁存）；ARM64 Humble 容器含底盘 overlay 的 `test_control_entrypoints`、`test_motion_guard_runtime`（真实底盘 PTY）、`test_follow_replay`、motion_guard/astra_body_adapter 33 项单测及本机 CI 通过，日志 `artifacts/guard-recover-test.log`。motion_guard README 中“跟随入口绕过 guard”的过时首段已改正。合成输入，未在实车验证。
- 同日只读 SSH 检查小车（Wi-Fi）：Gemini 两个 USB ID 在线，TensorRT 10.3、ultralytics 8.4.156 + CUDA 可用；`/home/wheeltec/ROSCAR-current` 仍为 9 月旧部署，无 Pose 权重/engine、无 Gemini 驱动构建、导出脚本不支持 `--task pose`，当时无 ROSCAR 进程运行。未改动板上任何文件。
- 2026-10-12 C 上车部署（用户确认隔离目录 `/home/wheeltec/ROSCAR-c`，未动 `ROSCAR-current`）：白名单同步当前工作区（含未提交改动）；板上原生构建 16 主动包 + 3 底盘包通过；`yolo26s-pose.pt` 哈希与 manifest 一致后在板上导出 Pose FP16 engine（531 s，23.5 MB，SHA-256 6e4c6005…3bfe，无低内存告警，加载与空图检查通过）；固定提交 f7e71d9 的 Gemini 驱动在 `ros2_ws/gemini_driver` 原生构建通过（2 min 14 s）。板上已有全部 apt 依赖（libuvc/glog 为 /usr/local 源码版，pkg-config 可见）、用户已在 video 组、设备节点已 0666，因此跳过 `build_gemini_camera.sh` 的 sudo/udev 步骤。`.venv-yolo`、`tools` 软链到 `ROSCAR-current`。
- 相机实测（ROS 域 183，无底盘/语音）：序列号 AY2755200PW，彩色 rgb8 640×480、frame `camera_color_optical_frame`、时间戳为系统时间；彩色 R/B 1.03–1.04（两次抽样，未见偏蓝，仅室内灯光一个场景）；驱动彩色时间戳间隔约 16.7 Hz（请求 30），深度 30 Hz；抽样画面主要朝天花板，相机俯仰需现场核对。
- 修复 `gemini_registration` 性能：原 `Registration.apply` 在 Jetson 每帧约 75–84 ms（`np.minimum.at` 35 ms、float64 矩阵乘 16 ms、有限性过滤 11 ms），节点 CPU 405%，对齐深度实收约 4–9 Hz、最长断档 1.5 s。改为预旋转固定射线、逐元素 float64 投影、只对多点落同一像素的冲突点用 `minimum.at`；5 组合成帧（含 15% 空洞与遮挡板）新旧输出逐像素完全相同；Jetson 75→42 ms/帧，Mac 45→23 ms；上车后节点 CPU 约 125%，对齐深度约 15 Hz（跟随彩色）、最长断档 271 ms。（试过 lexsort/argsort 键排序，在 NumPy 1.21 上不比 `minimum.at` 快，已弃用。）
- 修复 `start_project.sh` C 入口：Gemini 驱动 `setup.bash` 在 `set -u` 之后 source，colcon 脚本引用未定义 `COLCON_TRACE` 导致入口立即退出（C 入口首次上板暴露）；改为在 `set -u` 前 source。
- 完整 C 感知（`start_c.sh`，`WITH_VOICE=false`，`DEPTH_REGISTERED=false`）在板上运行 50 s：Pose engine 加载、日志无错误、无 `/cmd_vel`；`target_state` 20 Hz（SEARCHING，"RGB-D registration unverified; 2D detections only"），`person_states` 约 9 Hz，推理处理 33–37 ms（p95 ≤46 ms），observation age 约 125–138 ms，可用内存 4.1 GiB。画面无人，未做真人检测、骨架、测距或跟随验证。退出后进程全部清理。容器 276 项 C 单测、Gemini 对齐与 Pose ROS 运行时测试、本机 CI、ShellCheck 通过，日志 `artifacts/registration-opt-test.log`。
- 同日按用户反馈精简 `foxglove/c-layout.json`：只保留骨架画面、目标说明（`target_state.detail`）、距离/偏角曲线、`/control/state.data`、`/cmd_vel` 速度曲线 5 块，删去逐人状态、跌倒告警、三维骨架、ReID、统一定位、性能与跟随请求面板（画面叠加已含姿态/跌倒阶段/LOCKED）。
- 2026-10-12 C 实车跟随首跑（ROSCAR-c，ROS 域 183，用户在场）：先修 Foxglove 卡顿——Wi-Fi 仅 2.4 GHz、6 Mbit/s、−66 dBm 且省电开启，桥接 outbox 反复满、客户端约 30 s 掉线重连，期间 pose 节点输出一度降到 0.2 Hz（推测为慢订阅端经可靠 QoS 拖住发布，未证实）；改用网线（100 Mbit/s）后客户端稳定。`OMP_NUM_THREADS=1`（仅启动环境）使 pose 输入从 4–5 升到 6–7 帧/秒，整栈下对齐节点仍被挤到约 7–8 Hz，帧率瓶颈待后续处理。骨架画面正常（坐姿判 SITTING_CROUCHING）；框上编号/LOCKED 与姿态文字重叠需错开。
- 用户确认相机角度已固定无法调整，跳过卷尺量距，按当时测得距离跟随。`DEPTH_REGISTERED=true` 后自动锁定单人，6 s 内 98% 帧有效，读数 1.33 m（std 1.5 cm），measurement_age 中位 213 ms、最大 442 ms（接近 guard 0.5 s 超时）。以 `WITH_CHASSIS/WITH_FOLLOWER/MOTION_ENABLED=true`、三项跟随确认沿用临时授权、`FOLLOW_TARGET_DISTANCE_M=1.3`、`mini_akm`、`/dev/wheeltec_controller` 启动：`/cmd_vel` 恰 1 发布 1 订阅，guard 8 s 内 ARMED 154 次、目标类 FAULT 7 次均自动恢复；1.25–1.31 m 时几乎不前进，人走近到 0.7–0.8 m 停车不倒车；odom 线速度最高约 0.13 m/s。发现一处待查：指令角速度为负（右转）时 odom 回报为正，可能只是里程计符号约定，未单独核对。用户按测试清单（转向、直线跟随、丢失找回、走近）现场测完反馈“效果挺好”；各项细节数据因测试中网线断开、Wi-Fi 延迟 0.7–1.6 s 未抓取。无避障，未测制动距离。
- 2026-10-12 合并 origin/main（PR #18：语音控制、舌苔流程、`/voice/say` 文字播报、`MotionAuthority` 授权模型）到 `claude/c-onboard-follow`。远端 guard 禁止 auto_arm、目标丢失 FAULT 需显式复位，与当日实车跑通的 A 式跟随冲突；用户选择保留 auto_arm。整合方式：保留远端 `MotionAuthority`、epoch 授权、ESTOP 持久锁存、急停 KWS 心跳、TaskHold；跟随入口专用 `command_mode=FOLLOW` 启动 + `auto_arm`（仅 DISARMED+FOLLOW+全部检查通过）、`target_grace_s`、`target_auto_recover`（新增 `MotionAuthority.recover_follow()`，只恢复目标类 FAULT）。STOP 回 IDLE，不被自动授权撤销；ESTOP/急停通道/非目标故障仍按远端锁存。`start_project.sh` 新增 `FOLLOW_AUTO_ARM`/`FOLLOW_TARGET_AUTO_RECOVER`（默认随 `MOTION_ENABLED`）与 `FOLLOW_EMERGENCY_KWS_REQUIRED`（默认 true，无语音跟随须显式 false）。AGENTS 中“禁止 auto_arm”改为默认不自动授权并写明跟随入口例外。
- 合并时修复：guard 与 person_follower 的 `main()` 在停止信号落入 rclpy `take_message` 时抛 `RuntimeError` 退出码 1（远端与本地同有，`test_control_entrypoints` 偶发），改为仅在已收到停止信号时视为正常停止；`roscar_api/chassis.py` 示例在 set_mode 后可能收到切换前的旧状态而误判“模式已变”（origin/main 5 次失败 1 次），改为确认已进入 EXTERNAL 后才判定。远端 follower 改为需 ARMED_FOLLOW 才发非零请求，但未更新 `test_red_serial_runtime`、`test_review_safety`，两测试补授权状态（后者新增无授权/FAULT 时零输出断言）。`test_motion_guard_grace_runtime` 改写为 MotionAuthority 模型（auto_arm、宽限、自动恢复、STOP/ESTOP 不被撤销、非法配置拒绝）。
- 验证（ARM64 Humble 容器，合成输入）：C 验收套件全过；完整 `test_container.sh` 的 27 项逐个运行全部通过（整套串行运行时 `test_motion_guard_runtime`、`test_yolo_concurrency`、`test_api_examples` 各曾在负载下偶发超时，单独复跑通过）；`test_task_hold_runtime`、`test_speech_api_runtime`（8 项）通过。`test_voice_authority_runtime`、`test_voice_asr_runtime` 需真实 sherpa-onnx/KWS 权重，舌苔三项需 PIL，容器内未验证。未上板。
- 2026-10-12 交接：用户中断帧率优化，剩余工作交给 Codex。新增 `docs/archive/C上车跟随交接20261012.md`（分支未推送、板上为合并前代码、交接时纯感知栈状态待核实、帧率/标签/语音接口/推送重部署待办），README 文档索引同步。

- 2026-10-12 Codex 接手：21:55（北京时间）Wi-Fi SSH 只读核查未发现感知/底盘/跟随/语音进程，无活动 roscar 用户服务；仅遗留域 183 ROS CLI daemon。网线 SSH 连接被关闭，改用 Wi-Fi。修正交接正文；本次未执行停止或运动命令。最小审查：README 索引及文档状态一致性、git diff --check。
- 2026-10-12 Codex 续接：分支已推送，创建 PR #19（未合并）；通过 Wi-Fi 白名单 dry-run 后同步到 ROSCAR-c，19 包原生构建通过。纯感知探测未发现已连接的 Orbbec，相机等待设备，不能复测 FPS，随后停止本次临时服务。新增最终分辨率两行底色标签；C 默认 OMP_NUM_THREADS=1；16UC1 毫米深度作为显式试验选项保留 32FC1 默认；总入口语音/TTS 开启 SpeakText 与 /voice/say 单队列桥接。本机纯 Python 回归通过（tracker 278 项）；深度量化边界/精度测试通过，320×240 标签合成图人工目视检查通过。板端后续运行时与语音检查进行中，未启动底盘或授权运动。
- 本轮板端验证补充：19 包原生构建及 tracker 增量构建通过；双深度格式、FOLLOW 宽限/恢复、TaskHold 合成 ROS 测试通过。speech API 测试首次误用域 184 被前置检查拒绝，改为要求的域 186 后 8 项通过；入口测试旧 Foxglove persons 面板断言已随现有布局修正，5 项通过。实际语音总入口无底盘/运动关闭：Qwen3-ASR/MeloTTS 加载成功，共享录音及 KWS 心跳正常，guard IDLE/DISARMED、唯一 cmd_vel 且全零；/voice/say 返回 completed（可听性待用户确认）。相机仍未枚举，网口 DOWN，未做 FPS 或实车复验。AGENTS 仅更新总入口播报规则及修正旧验收状态矛盾。
- 本轮收尾：Pose 合成 ROS 集成与板端入口 5 项通过，27e0068 的 GitHub unit-tests 通过；临时感知/语音服务均已停止并核查，无本轮 guard/语音/感知残留进程。验证日志已取回本机 artifacts；保留运行所需 symlink-install 构建依赖，无新增环境/镜像。当前仍待现场可听性反馈、相机枚举/网线连接及实车复验。


## 2026-10-13：WSL PR 与远端 C 主线兼容合并

- 在 5060wsl 的独立工作区 `ROS-CAR-pr-capture-api`、分支 `codex/capture-ros-api-pr` 整合本地主线 c97ed0e 与远端 main 64a48f7；保留原 WSL 主线与其他工作区。保留远端 Gemini/C 感知、目标恢复与共有文字播报入口，加入独立云端拍照与可选 ROS 服务门面。
- 解决启动脚本、两份接口手册及工作记录冲突；拍照开启时强制关闭跟随自动授权/自动续跟并要求紧急 KWS 心跳，拍照关闭时保留远端原跟随选项。该限制不修改 motion_guard 实现。
- 新增启动入口回归，验证运动许可打开或显式传入自动恢复选项时，拍照入口仍要求逐次授权。验证结果及 PR 链接在完成后补记；本轮未部署小车，未做 WSL ROS 编译或实车验证。

- 5060wsl 本机验证：拍照包 113 项纯 Python 回归、完整 CI 脚本 2063 项 pytest 与 22 项录像工具测试、6 项 C 入口测试均通过；启动脚本 bash 语法、文档相对链接与 diff 空白检查通过。合并后的 C 感知、motion_guard、offline_voice、voice_command_router、roscar_api 源码与远端 main 一致；这些软件检查不代表 ROS 编译或实机验收。

- 已从 WSL 推送分支并创建 PR #22：https://github.com/Shimmersss/ROS-CAR/pull/22 ，目标 main，未合并。原 WSL main 工作区仍保持 c97ed0e，本次远端兼容合并仅位于 PR 工作区。


### PR #22 跟进远端同日更新

- 创建 PR 后远端合并了 #21（主人 10 秒重认领、阶段播报和公共 API），再次合并 ca34985 并保留全部新功能；更新接口手册的根目录 install、主人认领、阶段播报、舌苔及云台/导航章节。拍照与原语音入口限制继续保留。本次再做软件回归，不将其描述为 ROS 编译或实机验证。

- ca34985 合并后完整 CI 再次通过：2073 项 pytest、22 项录像工具测试及 1 项构建入口路径测试，另有 6 项 C 入口测试通过；文档链接、冲突标记、bash 语法和 diff 空白检查通过。原 WSL 其他三个工作区的分支、HEAD、状态与已修改文件哈希均保持；原 main 工作区保持 c97ed0e。最终核心源码（含舌苔）与远端 main 一致，拍照入口额外限制仅在显式开启时生效。
## 2026-10-13：Agent 控制接口速查文档

- 新增 `docs/Agent控制接口速查.md`，简述模式切换/epoch 授权、外部速度顺序、停车与急停、主人认领、文字播报、停车租约和必要状态监测；同步 README 索引。限速和主人等待时间以运行配置/消息为准，避免沿用历史值。
- 最小审查核对 srv 字段、guard 入口与参数、请求时间戳/唯一发布者及复位边界；检查文档链接与 diff 空白。本次仅文档，不修改代码、板端服务或运动状态，不把文档检查描述为实机验证。

## 2026-10-13：ROS 接口文档补充远程连接说明

- `docs/ROS接口使用文档.md` 新增 2.5 节“远程连接小车”：小车当前地址 192.168.31.145、SSH 用户 wheeltec（密码不入库）、Humble、域 182、`ROS_LOCALHOST_ONLY=0`；SSH 登录调用与同网段 DDS 直连两种方式、只编译接口包的命令、先查看实际运行接口、单人控制与不重复调用等注意事项；常见问题表增加远程无节点排查。
- 2026-10-14 只读核对小车 192.168.31.145：roscar-robot.service 运行固定机位主链（/home/wheeltec/ROSCAR-current，域 182、ROS_LOCALHOST_ONLY=0、fastdds_robot.xml 为 SHM+UDPv4 不限地址）；文档列出实查的服务/话题，/capture/* 未运行（开机入口 WITH_CAPTURE_TASKS=false），主链 motion_enabled=true。从 NAT 后的电脑可 SSH 但 DDS 发现不到节点（小车无法回连），同网段直连未实测。仅文档改动，未调用任何服务、未改板端配置。


## 2026-10-14：拉取远端最新主线

- 当前工作区原为已合入远端的 docs/remote-ros-access（4525776），无未提交改动；拉取 origin 后切回本地 main，将 38fe105 快进至 1faea7a，保留原文档分支及历史，未发生冲突。同步范围包含远程连接说明及 PR #25 的 ASR 运行开关、独立进程管理和内存释放逻辑；拍照、舌苔及其余现有功能保留。
- 最小审查：核对 ASR 入口、进程停止与路由会话清理；11 个 Python 文件及 2 个 shell 脚本语法检查通过，远端变更 diff 空白检查通过。完整 scripts/ci_unit_tests.sh 本机运行通过（2102 项 pytest、2 项跳过，另 22 项录像工具和 1 项入口路径测试）；日志位于忽略的 artifacts/remote-update-20261014/ci.log。
- 本次仅更新当前本地仓库并记录验证，未推送 GitHub、未同步另一台 WSL、未部署或操作小车。上述软件回归不代表 ROS 编译或实机验收。


## 2026-10-14：再次同步远端主线

- 拉取并合并 origin/main c897d3f（PR #26），保留此前本地同步记录，无冲突。更新包括默认 TTS 切换为 Matcha 中文女声 + Vocos、模型准备及启动检查，保持唯一播报队列与既有 ROS 接口。
- 最小审查核对模型加载及失败清理、启动依赖清单；offline_voice 软件测试 19 项通过、1 项因运行依赖缺失跳过，C 入口测试 6 项通过；改动 Python/shell 语法与远端 diff 空白检查通过。未进行 ROS 编译、实际模型合成或小车部署，未推送本地同步记录。


## 2026-10-14：Matcha 新语音部署到小车

- 经停车服务确认后停止旧服务，白名单部署 d5f2096 到 ROSCAR-matcha-20261014-d5f2096；617 个源码文件校验一致，排除厂商包/权重/私有配置。车端原生构建 21 包通过，现有驱动/底盘 overlay/Pose Python/权重复用；官方 Matcha-baker + Vocos 资产下载、传输及哈希校验通过。新 current 切换，保留旧目录与 before-matcha 备份。
- 原用户服务增加试运行 ExecStart 覆盖，强制 MOTION_ENABLED/FOLLOW_AUTO_ARM/FOLLOW_TARGET_AUTO_RECOVER=false，私有 env 未改；本次未恢复运动。首次启动的日志目录缺失已补齐，服务最终 active。
- 车端隔离 ASR ROS 回归 6 项、TTS 加载清理 7 项通过。真实 ASR 关闭后旧进程退出，RSS 1,285,200 KiB→0；再开启新进程成功。新女声测试句 SayText 返回 completed，用户现场确认声音正常、唤醒后查询状态播报与原逻辑一致。真实相机 587 帧 640×480 rgb8，787 条速度样本全零，IDLE/DISARMED/运动关闭。官方词典 shei2 token 警告保留，未据本次测试声称全词汇读音验收。
- 新增部署验证文档并维护 README 索引；AGENTS 仅更新当前部署入口/运动关闭覆盖事实。证据取回 artifacts/deploy-matcha-20261014/evidence，最小审查核对源码差异、模型来源哈希、服务/运动边界及文档链接。上述隔离合成测试与实际相机/语音测试分别记录，不声称跟随、制动、避障、测距标定或急停验收。


### Matcha 部署验证记录提交 PR

- 使用 codex/matcha-deployment-validation 分支提交本次车端部署文档、README 索引、当前运动关闭入口说明及同步/验证记录；无模型、凭据或构建产物。提交前检查文档索引、证据一致性与 diff 空白；代码实现已在远端 PR #25/#26 合并，本 PR 只补充部署结果与操作边界。通过已授权的 WSL GitHub 登录推送，不改变其现有工作区，不操作小车服务。

- 已推送 codex/matcha-deployment-validation 并创建 PR #27：https://github.com/Shimmersss/ROS-CAR/pull/27 ，目标 main，未合并。本次使用既有 WSL GitHub 授权；未修改车端服务或运动状态。


## 2026-10-15：同步远端并重新阅读项目

- fetch 后确认远端 main 为 0b2ffaa（PR #27 已合并），切回本地 main 并快进同步；与此前 PR 分支 6a312a8 的 tree 完全一致，无新增功能代码、无冲突，保留原分支。
- 重新阅读 README、架构、语音入口与最新部署记录，对照整机/C/固定机位启动脚本、Gemini 驱动参数、ASR manager/Matcha TTS、motion authority、主人生命周期/阶段播报、模式管理/舌苔流程以及独立拍照执行器/ROS 门面/任务目录。确认主线 C/默认 B、当前彩色 640×480/深度 640×400、PCB 目录 min_width=1280 但质量默认 warn；固定机位入口明确关闭舌苔与云端拍照。按 10-14 部署记录理解试运行运动关闭覆盖，不把历史私有 env 自动跟随值当作已恢复运动。
- 发现旧 README/architecture/语音入口说明仍残留“跌倒不接语音”或 Matcha 未部署等历史描述；当前源码已由阶段观察器消费新鲜 FallAlarm，Matcha 已有 10-14 现场播报记录，本次据代码和最新记录阅读，未顺带改写这些旧文档。
- 最小审查：确认快进结果与原 PR tree 一致、主要入口/参数及验证范围相符，并做 diff 空白检查。本次没有功能代码改动，未重复既有测试、未编译、未连接或操作小车、未推送远端；只新增本条本地工作记录。


## 2026-10-15：WSL 模拟云端下发四类真实拍照任务

- 根据用户要求使用 MeatShell 5060wsl (easytier)，在独立目录启动带临时鉴权的参考云端；WSL HTTP 入站直连超时，改为受限 SSH 反向隧道，未改路由器/防火墙。车端单独临时启动 capture 执行器+bridge，robot 模式复用已有 guard、原始相机与唯一 Matcha/Vocos，不增加速度/TTS 所有者，不改原开机服务。
- 面诊、舌诊、安全帽、PCB 依次 command accepted / uploaded；四张真实 640×480 JPEG 取回 WSL 并本机复核解码与 SHA-256，一致。PCB 因 min_width=1280 返回 width_below_minimum，默认 warn 仍上传。准备与完成 action 回执均通过，用户确认四项播报都听到且正常。
- 用户选择仅验证链路、不摆齐实物；回传图目视为天花板，没有实际诊断/目标识别或业务画质验收。全程 2686 条速度样本全零，里程计速度为零、运动始终关闭；最后 IDLE/DISARMED、TaskHold 释放。
- 已停止临时拍照服务/模拟云端/隧道并删除临时隧道密钥及 Bearer 凭据，保留图片/事件/回执及观察证据于两机和忽略的本地 artifacts。原机器人服务仍 active，未恢复运动。新增联调文档及 README 索引；最小审查核对任务结果、图片哈希/解码、8 次真实播报状态、停车保持和清理状态、文档链接及 diff 空白，无功能代码改动，不将此记录描述为推理、测距、制动或急停验收。


## 2026-10-15：PCB 采集质检匹配 640×480 模型输入

- 用户明确 PCB 缺陷模型默认输入 640×480，将 PCB 目录 min_width 从 1280 改为 640，直接使用当前 Gemini 原始 RGB；不切换相机分辨率、不插值放大、不改 HTTP/ROS 字段和其他三类任务。保留播报、3 秒准备、5 帧择优、JPEG 95、清晰度/亮度/色彩质检与停车租约。
- 更新已有目录、质量及流程回归：有效 640×480 PCB 在 fail 策略下也可采集上传，低于 640 的图片仍因宽度质检失败；同步接口手册、实现/执行方案，为旧 WSL 实测告警增加历史说明，不篡改原始记录。验证及板端同步结果完成后补记。

- 验证完成：capture_task 全部 113 项纯 Python 回归通过；上轮真实 640×480 PCB JPEG 按新目录复评无质检告警（复用已有照片，不是新实拍）。板端仅同步 tasks.yaml，校验原文件无并行改动并备份，安装目录哈希与本地一致；加载后的 PCB 配置为 min_width=640 / prepare_sec=3 / burst=5，原机器人服务 active，未重启整车或修改运动配置。配置在下次启动独立拍照模块时加载，不声称已重跑云端链路或 PCB 推理。


### PCB 640×480 修正与云端联调提交 PR

- 使用 codex/wsl-cloud-capture-trial 提交 PCB 最小宽度 1280→640 的配置/回归/文档更新及四类真实拍照联调记录，目标 main。图片、临时凭据、测试脚本和构建产物均位于忽略的 artifacts，不提交。已有 113 项 capture_task 回归、旧实拍复评及板端配置加载验证通过；提交前复核差异、验证边界和 diff 空白，不重复改变小车服务或运动状态。

- 已推送分支并创建 PR #28：https://github.com/Shimmersss/ROS-CAR/pull/28 ，目标 main，未合并；未操作或重启车端服务。

## 2026-10-15 拍照推理闭环启动

- 从 origin/main@44c7256 新建 codex/capture-inference-loop，保留原试验分支；纳入用户执行指南。
- 用户跳过真人/实物素材准备，确认 helmet 第三方权重可信并允许在 5060 隔离环境加载。仅开发与本机/WSL 验证；不改小车服务，不部署、不推送、不提 PR。
- 已建立五小时窗口定时续跑，工作中检查账户实际额度，耗尽即保存并停止，不消耗重置券或付费额度。
- 本次仅文档入口登记，最小审查为 git diff --check；尚未声称编译或运行通过。

### 拍照推理闭环：增量软件与初步检查

- 添加独立 inference_gateway、延迟加载 YOLO/冻结舌诊代理、有界单模型队列和标注 JPEG；面诊无权重明确不可用。
- capture_task 默认 upload 保持兼容；显式 infer 增加 /inspect 服务、Action JSON/JPEG、ID/尺寸/哈希校验、安全固定摘要；云端最终 event 后以独立有界图片队列返图，原图仅显式选择。未改 ASR/tongue_mode/motion_guard。
- 本机假后端与拍照包纯 Python 测试 135 项通过；完整 scripts/ci_unit_tests.sh 退出 0，结构检查通过。实际模型/ROS 运行时尚待验证，不属于实车通过。
- 旧 build/install 为普通复制安装，与 symlink-install 冲突；相关派生目录移到忽略的 artifacts/inference-loop 中留存，再重建子集，未删除源代码或其他工作树。

### 闭环阶段检查：GPU 与 ROS

- WSL 原件校验通过；torch2.8.0+cu128 sm_120 真实矩阵乘法通过，PCB check_env 退出0，PCB/helmet 两权重分别实际加载并在合成640×480输入推理成功；helmet names 实读为 helmet/no_helmet。
- Humble x86_64 capture_task_interfaces/execution_mode_interfaces/capture_task 三包编译通过；新隔离域189合成闭环6场景、旧capture_task14场景及API14场景均通过。覆盖JSON/JPEG/SHA、原图显式选择、模式互斥、取消/超时/断连；假播报不等于扬声器验收。
- 本机无视频设备且USB无Orbbec，B3新鲜相机验收待设备。WSL8200直连受阻，临时受限SSH转发127.0.0.1:18200至WSL127.0.0.1:8200成功；不改Windows防火墙。临时key和token仅忽略目录，完成须清理。

### 舌诊数值比较：按指南切换 CPU

- 对同一合成 RGB 和历史天花板 JPEG 分别使用原始 torch2.4/torchvision0.19 CPU 与 torch2.8/torchvision0.23 cu128，实际加载分割+10分类器。GPU自检通过，但完整pipeline标签最大分数差0.008267，超过1e-3；该数值比较判FAIL，不能宣称GPU舌诊通过。
- 曾以CPU参考环境作为临时替代继续诊断，GPU只留PCB/helmet；复核发现指南§4.3在数值失败时要求暂停报告，故不能把CPU替代当成已获确认接入。原包模型、源码、阈值和manifest均未改。素材不是真人舌照，不能推断舌象准确率。

### 闭环阶段收尾与明确暂停点

- 额外 CPU 诊断：原版本 CPU 服务八标签 HTTP 检查通过；合成 JPEG 的 20 次请求 p50/p95 为舌诊4516/4887 ms、helmet34/73 ms、PCB21/51 ms。原包45文件再次校验通过，保留最大差0.008267的GPU比较FAIL记录，没有调整阈值。
- 开发机 Humble 与真实 WSL 模型跨机链路：合成图的ROS四服务（face明确不可用）和云端三任务JSON/标注图/SHA通过；历史天花板回放舌诊retake而非伪成功。它们只证明回放与假播报链路，不是B3新鲜采集或真实播放验收。
- 已告知用户指南§4.3明确要求“不通过就停下来报告”，向用户提交具体CPU替代选择（完整ROS约5.4秒）；未收到确认前暂停舌诊接入。前述CPU结果仅额外诊断，不能记A2验收通过。
- 临时WSL网关/CPU舌诊、SSH转发均停止，三个端口关闭，临时key、authorized_keys条目与token已清理。模型环境和无凭据证据留存；不动小车主服务，不部署、不推送、不提PR、不合并。
- 续跑任务automation已改为每五小时第9分钟，当前窗口重置在10-16 03:08后接续；提示包含额度零即止、CPU待决、缺相机与车端授权边界，不因无人回复自行越过暂停点。

- 最终检查：完整CI退出0，pytest汇总2133项通过（2跳过），另录像工具22项、入口路径1项通过；拍照包/网关聚焦144项通过，隔离ROS闭环6项最终复验通过，旧上传/API各14项通过，结构检查21包/428个Python文件、git diff --check通过。最小审查补齐采集时间头校验、舌诊ROI原包字段、取消后的图片抑制及图片在途队列预算；未触及受保护运动/语音实现。账户当前五小时剩66%，当前暂停原因是指南数值门槛和待确认项，而非额度耗尽。

## 2026-10-16 用户确认舌诊直接使用 GPU

- 用户明确指示“舌诊也直接用gpu吧”，解除此前CPU替代方案待决暂停点，继续GPU接入。原数值比较FAIL（最大差0.008267>0.001）保留，不改冻结模型、阈值和manifest，不称数值对齐或准确率通过。
- 配置示例要求cuda，代理检查实际device；GPU配置收到CPU服务时拒绝，不静默回退。同步长期约定、使用说明、验收记录与定时续跑提示。B3相机实拍和B4小车单独授权仍待。

- 验证完成：GPU舌诊原包HTTP运行时成功（分割+10分类器/8标签），冻结45文件校验通过；三后端实际device均cuda，合成JPEG各20次HTTP请求成功，舌诊p50/p95=295/698ms，安全帽34/60ms，PCB21/44ms。nvidia-smi测量4519/8151MiB（含Windows快照，非绝对峰值）。
- Humble隔离域189合成回放+假TTS+真实WSL GPU模型的ROS四服务与云端三任务验证通过，face明确不可用，其余返回JSON和标注JPEG/hash正确；六个成功结果均cuda，旧/images为零、/cmd_vel发布者零。不是新鲜实拍、真实播放或小车验收。
- 网关14项单测通过；完整CI退出0，pytest2140通过2跳过，另录像22项、入口1项通过；结构/空白检查通过。接口未变，不重复构建或将旧构建称本轮编译。WSL仅手动GPU进程运行，private token0600；清理临时SSH隧道和key，根配置更新GPU，未动小车、未推送/PR/合并。

- 提交后差异检查发现记录脚本误用文档缓冲区覆盖WORKLOG，已从上一个提交恢复全部历史并补回本轮记录；本地未推送提交已修正，模型及测试不受影响。

## 2026-10-16 WSL到小车：静音实车拍照推理测试

- 用户明确授权小车部署测试并要求先关闭语音播报。先将USB声卡PCM及两个PulseAudio输出静音，确认STOP回执和IDLE/DISARMED、motion_enabled=false；全程不授权运动。保留真实TTS完成确认但硬件不出声，不宣称可听播报通过。
- 经5060 WSL受限SSH部署隔离目录ROSCAR-capture-infer-2b27f36，Jetson原生3包构建成功46s，反向隧道连接WSL三GPU网关与mock，复用现有真实Gemini、唯一guard/TTS及静止里程计。
- 首轮遗漏同名旧拍照适配服务，发现2个capture Action server；暂停试验，仅停c518-capture-adapter.service后单实例完整复测。首轮证据保留并排除最终验收；整车主服务、相机和guard未重启。
- 最终ROS三任务及WSL云端三任务均返回：舌诊无舌体retake，无标注图；安全帽/PCB analyzed并返回JSON+JPEG，SHA匹配，原/images调用0。真实640×480相机输入，未摆标准实物；PCB云端有1处疑似不作为准确率。ROS耗时19.92/19.55/22.45s、云端19.08/15.07/23.60s，含TTS静音播放完成、准备/连拍与网络。
- 单实例阶段cmd_vel4656条、odom4660条，观测最大速度均0；227次硬件静音检查0失败。6任务租约均申请/释放，13次状态转变含初始空闲，最终租约inactive。旧观察器tts_playing并非实际播报话题，不用其计数作为验证依据。
- 临时capture三节点、观察器、WSL mock、隧道及私钥/token/authorized_keys条目均清理。旧c518适配恢复active；整车主服务全程active无配置改动，最终IDLE/DISARMED、运动关闭、TaskHold已释放。小车保持静音。隔离部署保留，未永久切主入口infer，未推送或提PR。
- 证据在忽略的artifacts/inference-loop/robot-20261016/evidence.zip及summary.json。阶段结束CI2140通过2跳过、录像22项/入口1项通过，结构21包/429Python文件及diff空白检查通过；本轮只追加部署验收记录，无产品代码变更。

- 本轮授权的无标准素材静音部署测试已完成，定时续跑automation已停用（保留可恢复），避免继续空转检查。真人/标准实物准确率、可听播报及永久主入口切换留给用户后续明确任务，不自动开启。

## 2026-10-16 拍照推理闭环合并本地主线

- 按用户要求，将 codex/capture-inference-loop@169bf6f 快进合并到本地 main（原 cd13d93），保留全部主线和分支提交，无冲突；保留来源分支，未推送远端。
- 三个模型继续使用现有 5060 WSL 推理部署，不修改业务逻辑、模型、阈值或接口。本次通过带认证的 /health/ready 实时确认 tongue=cuda、helmet=cuda:0、pcb=cuda:0 均 ready；面诊未配置，不计入这三个模型。舌诊数值比较失败及用户允许GPU的例外记录继续保留。
- 本次未重新部署或更改小车入口：上次隔离 infer 测试已停止，原 upload 适配已恢复，小车仍保留静音。WSL 推理为现有手动运行服务，不据此宣称已设置开机启动或永久切换车端入口。
- 最小审查：快进合并不产生代码冲突或逻辑改动；git diff --check 与项目结构检查通过。沿用分支已记录的CI和静音实车测试结果，本次未重复实机测试。

## 2026-10-16 常驻部署现有推理逻辑并恢复小车出声

- 用户明确授权车端部署与恢复播报。58项相关车端源文件与本地主线473ecff逐项SHA一致，复用此前Jetson原生3包overlay；未修改产品逻辑、模型或阈值，未重启整车主服务，运动仍关闭。
- 新roscar-capture-inference.service已enabled/active、Linger=yes，替换并禁用旧c518上传适配，服务互斥。infer ROS门面仅注册/inspect/*，沿用with_bridge=false，不保留mock或擅自启用HTTP轮询。WSL三GPU网关经专用受限SSH反向转发到车端127.0.0.1:18200，断线循环重连；WSL本身仍手动服务，无开机自启。token0600，本地中转已删。
- USB PCM及两个PulseAudio输出解除静音，真实/voice/say完成，用户确认能听到且正常。常驻服务下真实640×480相机舌诊retake22.05s、安全帽analyzed16.94s、PCB analyzed24.43s，JSON/JPEG/SHA与GPU设备检查通过；无标准实物，不称准确率通过。
- 观察cmd_vel1280条、odom1271条，最大速度均0；3任务停车租约全部释放，最终IDLE/DISARMED、motion_enabled=false、无fault；仅1个capture/语音Action server、RGB与速度发布者各1。早期CLI图缓存曾显示旧服务/缺失节点，使用新rclpy节点逐节点查询确认当前唯一活跃门面为/inspect，未按缓存结果重复启动节点。
- 同步AGENTS当前入口、验收说明与回退命令。最小审查为哈希、unit校验、真实链路、结构/空白检查；只改文档，不重复全量CI。证据在忽略的artifacts/inference-loop/onboard-20261016/report.json；未推送或提PR。

## 2026-10-16 模型入库、云端迁移与接口文档核对

- 用户明确要求当前三个模型文件包含在仓库并分别向main及demo提PR；指定资产例外纳入models/inference，3个二进制通过Git LFS，合计1,727,778,985字节。PCB/helmet与WSL部署权重SHA一致，舌诊原始ZIP SHA a96a781b…20150e，解压45项冻结文件校验通过，不重新打包或改变阈值。非指定权重、凭据、实拍图片与环境仍不入库。
- 新增纯标准库prepare_inference_deployment.py：校验LFS/源哈希，校验舌诊冻结文件，生成本机路径、两环境启动脚本、独立私有token；默认运行目录被Git忽略。不安装模型环境、不启动推理、不修改车端。已用真实资产执行准备及再次执行，确认token保留、权限0600、自定义8200/8096以外端口、shell语法及路径正确；这不等于新电脑GPU部署验收。
- 新增云端推理部署与迁移说明，明确inference_url/18200隧道/8200网关/8096舌诊及cloud_url上传端口的区别，包含新机器环境、token轮换、转发迁移、systemd drop-in、回退和验证。当前with_bridge=false，ROS结果不会额外HTTP上传，不改业务逻辑。
- 只读核对车端当前srv/action定义及3类真实结果。更新ROS手册中旧运行接口、运动开启状态、overlay与取消路径；新增返回值说明和无图JSON样例，明确ROS result_json字符串、保存脚本analysis对象、默认空Header、无舌体labels={}、PCB result无iou_threshold等实际差异。README索引和AGENTS指定资产规则同步。
- 最小审查包含真实资产/45文件校验、准备工具功能执行、完整纯Python CI、结构和diff空白检查；未重新编译ROS或触发新的小车拍照，沿用已记录实机样例，不声称准确率通过。PR目标demo实际为demo/showcase-20261016，集成时保留其运动/跌倒和语音改动，不用main覆盖demo源码。

### Demo 定向集成与最小审查

- 从origin/demo/showcase-20261016@558f36e单独建立codex/inference-models-demo，移入PCB640质检、拍照推理及本轮模型/文档；保留demo运动、跌倒、跟随、语音源码与README/ROS文档中的demo入口。与demo基线比对这些业务目录无差异，仅公共启动/CI增加显式infer配置及网关检查。
- 两目标完整纯Python CI退出0。demo原结构脚本仍只列21包，基线已有demo_interfaces/demo_motion导致检查失败；本集成分支补全为23包后通过，不改业务逻辑。主分支准备工具已用真实3资产/45冻结文件验证；demo工具与模型文件与主PR一致。未重复实机拍照或宣称新电脑GPU验收。

- 接口复审进一步修正远程排错中的旧/capture启动建议与“最长95秒”：当前应查/inspect，95秒仅对应默认TTL60的门面预算，显式TTL180时约215秒。主目标CI2140项pytest、demo2166项pytest通过，另各自录像/入口工具通过；结构main21包430Python、demo23包442Python。

### 模型远端上传与双目标PR

- 通过5060 WSL既有GitHub授权，在新建隔离发布仓库导入Git bundle，未改其E盘已有工作区。3个LFS对象实际上传100%（约1.7GB），两个head均推送成功，随后分别创建：main目标PR #29 https://github.com/Shimmersss/ROS-CAR/pull/29 ，demo/showcase-20261016目标PR #30 https://github.com/Shimmersss/ROS-CAR/pull/30 。均未合并，并已附加到当前聊天。
- 主目标完整CI2140项pytest通过，demo2166项pytest通过，另录像与入口工具通过；两目标结构检查通过。demo核心业务目录保持基线不变。GitHub远端CI与可合并状态另行核查；本次未购买LFS额度，未修改在线模型/小车服务。

- PR30创建后demo目标更新至b1b7352，已合并其最新跌倒确认改进，保留全部上游源码和新增文档，仅解决README索引冲突；新完整CI 2172项pytest通过，结构检查另行核对。发现PR29远端CI缺Pillow（本机已有所以未暴露），将补齐CI与capture_task运行依赖声明，不改校验逻辑。

- 修复远端CI依赖缺口：CI测试入口在GITHUB_ACTIONS环境中显式安装Pillow10.4.0，capture_task声明python3-pil，以支持新增JPEG尺寸探测。保持原模型、接口及校验实现不变；本机相关151项回归通过，远端结果待最终重跑。

- GitHub既有OAuth授权缺workflow scope，拒绝推送workflow文件改动；改为在原CI脚本的GitHub环境分支补齐Pillow，无需扩大授权或更换登录。移除未发布提交中的workflow编辑，保留依赖修复；未绕过测试。

## 2026-10-16：5060 推理服务托管与隧道修复

- 验收发现小车经 127.0.0.1:18200 访问网关无响应：WSL 的手动重连循环仍在，但小车 sshd 未检测到旧隧道断线，旧会话持续占用 18200，新连接 `remote port forwarding failed`。WSL 网关/舌诊/隧道均为手动进程，无开机自启。
- **操作事故**：清理小车旧会话时误用 `ps -u wheeltec -C sshd`（条件为并集），向 wheeltec 用户全部运行超 1 小时的进程发送 SIGTERM，主服务（感知/guard/底盘/相机/语音）、推理服务和桌面会话被终止；当时运动未授权、无速度发布者，驱动按 SIGTERM 清理停车。已立即停止操作并报告，用户重启小车后两项服务与桌面恢复，18200 旧会话随之清除。以后按 PID 精确核对后再结束进程。
- 新增 `services/inference_gateway/deploy/roscar-infer`：tongue/gateway/tunnel 三个独立守护循环（进程组、pid、日志、崩溃自动重启、网关等待舌诊就绪）；start/stop/restart/status/logs/test、stop-legacy（精确命令行匹配并支持 --dry-run）、WSL boot 与 Windows 登录计划任务的安装/卸载。安装到 5060 `/root/roscar-models/bin/roscar-infer`，与仓库版本哈希一致。
- 5060 实测：dry-run 仅列出 4 个已知旧进程后完成迁移，约 30 秒网关就绪；`test` 四任务结果符合预期（pcb/helmet ok 且标注图 SHA 正确，tongue 合成图 retake，face 不可用）；强制杀网关子进程后 5 秒自动恢复；停隧道时小车 18200 立即释放，重启后重新绑定，小车经隧道 /health/ready 三模型 ready。`/etc/wsl.conf` 增加 boot 命令（已备份），注册当前用户登录计划任务 `ROSCAR WSL inference` 并手动触发验证运行。未做 `wsl --shutdown`/Windows 重启的实际开机验证。
- 遗留：小车 sshd 无 ClientAlive，异常断网后旧会话仍可能占用 18200 约 2 小时；文档给出需用户 sudo 一次的配置。新增 `docs/5060推理服务启停.md` 并登记 README。仅本地提交，未推送。

## 2026-10-19：Demo 按需 ROS 模式、面诊采集与常驻语音

- 用户现场确认当前跟随及跌倒效果良好，授权整理完整 ROS 调用、自启动、互斥与内存管理；面诊明确只交付采集，返回模型未接入。此前 60 秒实车跟随记录 `data/demo-trials/20261019-201841-gpu-follow60` 已 STOP，录制自然收尾 returncode=0（140.43 秒含准备），不作为本轮接口静止验证的运动记录。保留原算法、1.3 m、0.2 m/s、当前转向和跌倒暂停参数。
- 新 `demo_motion/runtime_manager` 和 `SetRuntimeMode`：语音/唯一 TTS、底盘、唯一 motion_guard 与轻量控制器常驻；FOLLOW/PERCEPTION、ROS_CONTROL、RELATIVE、FACE、FACE_UPLOAD、PCB、HELMET、TONGUE 互斥。新模式先 STOP、取消自身 goal，等待旧 cgroup、相机和租约释放；不恢复旧授权、不清非目标故障或 ESTOP。FOLLOW 调用自身认领并以零请求和当前 epoch 授权，无需额外人工授权步骤；开机仍 IDLE/DISARMED，不加载相机/模型、不录制。
- ROS 速度经 `/robot/cmd_vel` 输入，调度器独占 `/chassis/cmd_vel`；保留时间戳/支持轴校验、0.2 秒输入超时及 Ackermann 曲率限制，授权前的输入不复用。跟随内部请求仅透传原时间戳；原相对运动接口在 RELATIVE 模式独占，通过同一速度出口。修复相对控制器退出时向已关闭 ROS context 发布零的清理异常。
- 面诊新增 `/face/capture`（CaptureFace）：复用原新鲜采集、TTS 完成确认、TaskHold、静止里程计与质量检查，以 collect 模式直接返回原始 JPEG 和采集时间戳，明确 `model_not_integrated`；原图不落盘、无模型或模拟结论。CaptureTask.Result 增加独立 original_image，与 annotated_image 分开，板端统一重编译接口及客户端。旧 `/capture/face` 上传保留，但既有接收端对 ROS 自建 task_id 返回 upload_http_404，此外部接入问题未宣称解决。
- 按模式只开必要资源：采集仅原始 RGB、不启深度/配准/本机 Pose/ReID/VitTrack；退出直接终止模型进程释放内存。车端稳态待机可用内存约 3.8 GB，旧全栈约 2.2 GB；感知运行时约 2.3 GB。该快照受 ASR 预热/缓存影响，不作为固定内存保证。
- 部署 `/home/wheeltec/ROSCAR-demo-20261016`，current 不变；`roscar-robot.service` 改用 `deploy/systemd/roscar-demo-runtime.service`，enabled、Restart=no。旧持久与运行时 drop-in 存于 `/home/wheeltec/.config/roscar/backups/demo-runtime-20261019-203900`；旧 capture-inference/c518 适配常驻服务停用。唯一重型单元 BindsTo 核心服务，整个 cgroup 退出后才允许下一模式。保留原私有凭据、模型与部署备份。
- 软件验证：完整纯 Python CI 脚本通过；demo_motion 20 项、采集 flow 11 项通过。Jetson Humble 实际 colcon 构建 demo_interfaces、capture_task_interfaces、capture_task、demo_motion、motion_guard 通过；隔离 ROS 域 228 用真实 manager/guard 与合成输入验证冷启动待机、零握手、FOLLOW→ROS_CONTROL、陈旧/授权前输入、面诊未接模型、采集后清理、取消旧推理再启动新模式、STOP 取消待启动跟随；旧相对运动合成 ROS 回归通过，采集 API 14 项与推理 API 6 项回归通过。launch 默认兼容检查通过。隔离输入/假模型不算实车识别。
- 车端静止接口验证：PERCEPTION 加载真实相机/Pose 后退出；面诊 collect 返回真实 640×480 JPEG（约 31 KB）及 model_not_integrated，RGB=1、深度/人体发布者=0；PCB/安全帽真实网关返回 analyzed 和标注图（空场景无目标），舌苔真实网关对无舌体画面返回 retake；不据此声称内容准确率通过。ROS_CONTROL 仅以零请求进入/退出，RELATIVE 加载及退出；`/voice/say` 返回 completed/Playback completed。整段观察非零底盘命令=0，最终相机=0、/cmd_vel 唯一、IDLE/DISARMED、无 TaskHold。
- 故障生命周期实测：在无运动的 RELATIVE 模式强制结束核心主进程，核心 failed 且子模式 inactive，没有自动重启；人工 start 后回到 IDLE/DISARMED、无相机/录像、唯一底盘出口。验证用户服务重启与故障清理，未做断电重启验收。
- 最小审查：逐项核对取消代次、晚到授权/goal、唯一速度发布者、故障锁存、模式白名单、无 shell 输入拼接、完整 cgroup 退出、图像/凭据不入 Git、collect 不访问 HTTP/模型；修复旧发现信息滞留导致清理误超时，优雅 SIGINT 并使用有上限等待；终态 goal 不重复取消。接口文档/README 索引、demo 入口说明及长期 AGENTS 入口同步维护。
- 验证证据保留本机 `artifacts/demo-runtime-validation/` 和车端 `artifacts/demo-runtime-onboard.json`、`demo-face-onboard.json`、`demo-runtime-lifecycle.json` 及日志；不提交图像/录像/模型。只提交、推送 demo/showcase-20261016，main 不变。剩余边界：旧上传接收端接入、机械/绝对测距标定、各模型内容准确率及断电开机现场验收。
- 收尾清理：车端仅删除本任务五个包的可重建 build 目录约 12 MB，保留 install、源码、原始录制、模型、服务备份和全部验证证据；没有创建新环境、容器或下载大文件。

## 2026-10-19：最新 ROS 调用 Markdown 手册

- 按用户要求扩充 `docs/interfaces/Demo按需模式ROS接口.md` 为当前 demo 的完整调用文档：SSH/ROS 环境、模式及返回值、跟随/停车、流式前进后退与弧线转向、距离/角度动作、面诊原图、PCB/安全帽/舌苔、语音 service/action、取消、状态与故障、自启动与日志。注明对应运行实现 31d3693，强调面诊模型未接入、旧上传 404、任务时限不等于整个切换耗时、旧 target_id 不跨感知进程复用。
- 旧通用接口手册顶部与 interfaces 索引引导到此最新文档，避免混用旧 `/chassis/cmd_vel` 直接输入与 demo 的 `/robot/cmd_vel`。未修改运行代码或参数。
- 最小审查：19 个 service、2 个 action、4 个速度示例对照消息定义核对字段，Bash/Python 片段语法及相对文档链接检查通过，git diff --check 通过。未执行运动示例、未重启车端程序；只读确认核心 active、按需子模式 inactive。证据 `artifacts/demo-runtime-validation/document-call-review.log`。文档同步车端并推送 demo/showcase-20261016，main 不变。


## 2026-10-20：恢复收音与核对开机自启动

- 现场只读检查发现核心/底盘正常，但这次开机共享收音因 ALSA Device or resource busy 失败，采集线程退出后节点仍在线，实际 /voice/audio 连续 6 秒无帧。当前设备已无占用。按用户授权恢复：保持 IDLE/DISARMED，先重启核心恢复当前采集，再部署自动恢复修复；没有调用跟随、ROS 运动或录制。
- offline_voice 新增单所有者 CaptureLoop：启动占用、短帧、录音子进程退出后关闭旧进程，按 1/2/4/5 秒重试；停止可打断等待，不会停止后另启录音。重连序号留出缺口，旧半句必须作废，不伪造 PCM/健康心跳，不清 KWS、ESTOP 或底盘故障锁存。ArecordCapture 新增可选读超时（共享采集启用 2 秒，其他调用默认兼容旧阻塞读取），关闭回收管道避免重复重试泄漏。
- 完整纯 Python CI 通过；新增 8 项测试覆盖占用恢复、断流序号、短帧丢弃、停止/重试竞争，以及真实子进程管道的超时、拼接、退出和旧默认兼容。Jetson Humble 实际构建 xfyun_speech/offline_voice 通过。
- 车端真人麦克风/ALSA 实测（不保存录音）：停在 IDLE 后暂时独占配置麦克风并启动服务，确认错误期间零音频帧，释放后 2.078 秒恢复，连续收到 75 帧；精确核对 audio_node 的唯一 arecord 子 PID 后仅终止此子进程，随后新 PID 自动接续，核心 PID 不变，序号缺口有效。/voice/say 返回 completed，播报期间收到 100 个真实音频帧。最终 1 音频发布者、1 录音进程、1 /cmd_vel、0 相机发布者，非零速度命令=0，IDLE/DISARMED，无锁存故障。
- 自启动核对：roscar-robot.service enabled/active，Linger=yes，指向当前 demo，旧整车/旧拍照服务未启用；Restart=no 保留，避免进程故障自动恢复运动授权。验证了启动时麦克风占用及服务启动恢复，没有断电或整机重启，不宣称完成断电开机验收。
- 最小审查核对单录音所有者、真实帧时效、序号失效、资源关闭和 shutdown/start 互斥；保留凭据与原始录制，未创建新环境或大文件。证据在本机及车端 artifacts/audio-recovery-20261020/，文档补充收音状态检查。仅 demo 分支，不改 main。
