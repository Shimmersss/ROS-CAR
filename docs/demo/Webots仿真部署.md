# 在新 Mac 上部署 Webots 导航仿真

两套场景都从仓库生成，无需原电脑、Jetson、车载传感器、推理模型或历史运行记录。验证平台为 Apple Silicon Mac、Webots R2025a、Python 3.12、Colima 的 Linux ARM64 容器和 ROS 2 Humble。以下命令在 Mac 的图形登录会话执行。Linux、Windows 和 Intel Mac 未做整套验证。

| 想验证什么 | 启动入口 | 位姿来源与范围 |
| --- | --- | --- |
| 现用场地上的导航、避障和停车 | `scripts/run_field_sim.sh` | Webots 真值定位，运行 Nav2、MPPI、网关和 motion_guard，不检验定位精度 |
| 旧走廊的定位与绕障 | `scripts/run_webots.sh` | 模拟 MID360 和 IMU，运行 Point-LIO、small_gicp 与 Nav2。真值用来评分，未接实车 guard |

## 1. 安装主机软件

先用 `df -h "$HOME"` 查看空间。首次安装 Webots、Colima 虚拟机及 ROS 镜像需要数 GB，建议留出 15 GB。依赖下载需要能访问 GitHub、Python 软件源、Docker Hub、Ubuntu 和 ROS 软件源。

1. 从 [Webots R2025a 发布页](https://github.com/cyberbotics/webots/releases/tag/R2025a) 下载 macOS 版，将 Webots.app 放入 `~/Applications` 或 `/Applications`。手动打开一次，处理首次启动提示后退出。其他位置可设置 `export WEBOTS_APP="/实际路径/Webots.app"`。如同时指定 `WEBOTS_HOME`，优先用它指向的 `Webots.app/Contents`。
2. 下面用 Homebrew 安装 [Python 3.12](https://formulae.brew.sh/formula/python@3.12)、Git、Docker CLI 和 [Colima](https://github.com/abiosoft/colima)。已有可用的本机 Docker 时复用即可，无需再开一台虚拟机。新建 Colima 时可按本机验证配置分配 4 核和 6 GiB 内存。

```bash
brew install git python@3.12 docker colima
colima start --cpu 4 --memory 6
```

## 2. 取代码并准备依赖

建议选用户主目录下不含空格的路径。仿真不需要 Git LFS 中的推理模型。以下命令只取仿真所需目录，已经有完整仓库可直接从校验地图开始。使用未合并的 PR 时，先将 `SIM_REF` 设为对应分支名。

```bash
cd "$HOME"
GIT_LFS_SKIP_SMUDGE=1 git clone --depth 1 --filter=blob:none --sparse \
  --branch "${SIM_REF:-main}" https://github.com/Shimmersss/ROS-CAR.git ROSCAR-sim
cd ROSCAR-sim
git sparse-checkout set simulation scripts deploy tests docs/demo/data/20261217 \
  ros2_ws/src/{astra_body_adapter,bodyreader_msg,capture_task,capture_task_interfaces,demo_interfaces,demo_motion,execution_mode_interfaces,mid360_vendor,motion_guard,navigation_bringup,perception_bringup,person_interfaces,red_object_tracker,roscar_interfaces,yolo_person_tracker}
shasum -a 256 -c simulation/maps/SHA256SUMS
scripts/prepare_sim_env.sh --prepare
```

五个地图文件应全部显示 `OK`。准备脚本优先复用项目的 `.venv` 和本地镜像。新建环境时使用 [固定版本的三个 Python 包](../../simulation/requirements.txt)，有 uv 时使用 uv，否则用 pip。可在命令前设置 `PYTHON="$(brew --prefix python@3.12)/bin/python3.12"`。Docker 连接优先使用已有的 `DOCKER_HOST` 或 `DOCKER_CONTEXT`，其次查找默认 Colima 套接字。

- `scripts/prepare_sim_env.sh --check` 仅检查依赖。它会用只读、断网、自动回收的容器检查镜像内容。
- `scripts/prepare_sim_env.sh --prepare` 只补当前场地的依赖。若缺镜像，会从 `ros:humble-ros-base-jammy` 依次构建 `roscar-humble-test`、`roscar-navigation-test`。
- `scripts/prepare_sim_env.sh --prepare --all` 另用仓内 MID360 源码构建走廊定位镜像 `roscar-webots:humble`，首次编译较慢。之后用 `scripts/prepare_sim_env.sh --check --all` 复查。

本机不需要另装 ROS。仓库保存 Docker 构建文件，基础镜像和 APT 软件包随上游更新。记录 `git rev-parse HEAD`、准备脚本输出和 `docker image ls` 可帮助复查版本。

## 3. 先跑当前场地

在仓库根目录运行。首次检查会用全新的临时构建卷，启动 Webots、容器和网页控制器，向仿真车发送一次直行 3 米的目标，随后自动退出。

```bash
scripts/run_field_sim.sh --smoke
```

命令成功退出，末行 JSON 应有 `"reached": true`、`"contacts": 0` 和不超过 0.10 的 `error_m`。计时、速度与轨迹会随主机负载变化。这个检查只评估本次仿真。接下来可交互操作。

```bash
scripts/run_field_sim.sh
```

等终端出现 `Field page` 后，进入[三维页面](http://127.0.0.1:8790/)，点击「开始导航」，在小地图上点空地。可放置行人、停车或换起点。关闭 Webots 窗口结束。需要批量比较时，保持仿真开启，在另一个终端进入同一仓库运行 `.venv/bin/python scripts/field_sim/trial.py straight turnaround gap`。此命令会重新摆车并发出仿真目标。更多场景和速度选项见[场地说明](../MID360导航接入.md#mac-上的仿真场地当前地图车端导航程序)。

## 4. 再跑旧走廊的定位链

```bash
scripts/prepare_sim_env.sh --prepare --all
WEBOTS_CONTROLLER=mppi WEBOTS_TRIAL=1 WEBOTS_BATCH=1 WEBOTS_SCENARIO=chair scripts/run_webots.sh
```

这次仿真从原点到 (3.1, 0) 米，途中有一把四腿椅。脚本检查 MPPI 是否实际运行、目标成功、接触次数为零、终点误差不超过 10 cm 和末秒停车情况。仅执行 `scripts/run_webots.sh` 时默认使用 RPP，可在[小地图](http://127.0.0.1:18769/)选点，另有[只读看板](http://127.0.0.1:18770/live)。其他选项见[走廊场景与 MPPI 对照](导航实机调试计划.md#webots-本机绕障对照)。

## 5. 文件与故障定位

- 当前场地使用 [field](../../simulation/maps/field/) 的 YAML、PGM 栅格和二进制 XYZ 点云。换图可用 `FIELD_MAP=/绝对路径/场地.yaml scripts/run_field_sim.sh`，同目录提供 YAML 引用的 PGM 和与 YAML 同名的 PCD。内置自动试验的坐标只对应默认图。
- 走廊使用 [legacy](../../simulation/maps/legacy/) 的 YAML 和 PGM，按地面和墙面生成定位参考点云。试验中的椅子、行人等动态障碍不会写入参考图。不要把仿真点云传到实车定位。
- 两个入口共用[车模生成器](../../simulation/prepare_vehicle.py)、上装、关节、碰撞体、惯量和[实测几何](data/20261217/observations.json)。默认底盘和轮组由代码绘制。原厂 8 件外观 STL 未随仓库分发。若持有对应厂商包，设置 `WHEELTEC_MESH_DIR` 指向其中的 `wheeltec_robot_urdf/meshes/mini_akm_robot_meshes` 再启动。程序逐件校验 SHA-256，不匹配会指出文件。取消该变量即可恢复默认外观。
- 可单独执行 `.venv/bin/python -B scripts/field_sim/scene.py` 和 `.venv/bin/python -B scripts/webots/scene.py` 检查生成步骤。默认场地应有 9362 个占据格、707 个碰撞盒，走廊有 3605 个占据格和 118426 个参考点。生成成功只表明场景输入完整。
- 容器启动失败先查 `scripts/prepare_sim_env.sh --check --all` 和终端打印的日志目录。新机若无法连接 Docker，核对 Colima 是否已启动、环境变量是否仍指向其他主机。当前场地占用本机端口 8790 和 18773，走廊使用 18768 至 18770。只读看板会在最后一帧后约 180 秒退出。
- 场地日志在 `artifacts/field-sim/runs/`，走廊日志与回放在 `artifacts/webots-roscar/` 的时间戳子目录。所有生成文件和运行记录都在 Git 忽略的 `artifacts/` 下，复现无需复制它们。交互场地保留 `roscar-field-build` 编译卷，自动直行检查的临时卷随容器删除。清理前确认没有其他任务使用相关卷或镜像，保留需要的试验记录。
