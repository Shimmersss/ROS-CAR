# 第三方代码、库与模型

根目录 [LICENSE](LICENSE) 只覆盖 ROSCAR 自有内容。下列内容归各自权利人所有，按各自许可使用；本仓库对它们的本地修改也沿用原许可。整理于 2026-12-25，不构成法律意见。

## 仓库内的代码

路径均相对 `ros2_ws/src/`，另有说明的除外。

| 路径 | 来源 | 许可 |
|---|---|---|
| `chassis_vendor/serial` | [wjwwood/serial](https://github.com/wjwwood/serial) | MIT（以源码文件头为准，package.xml 写的是 Apache 2.0） |
| `mid360_vendor/livox_ros_driver2` | [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) 的 SMBU 分支 | MIT，内含 RapidJSON（见其 `license.txt`） |
| `mid360_vendor/livox_ros_driver2/Livox-SDK2` | [Livox-SDK/Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) 预编译库 | MIT |
| `mid360_vendor/point_lio` | [hku-mars/Point-LIO](https://github.com/hku-mars/Point-LIO) 的 SMBU 分支 | 自身为 BSD-3-Clause，但包含下面两项 GPL-2.0 代码，**整体分发或分发其二进制时按 GPL-2.0 处理** |
| `mid360_vendor/point_lio/include/IKFoM` | [hku-mars/IKFoM](https://github.com/hku-mars/IKFoM) | GPL-2.0（目录 LICENSE；各文件头另写 BSD-3-Clause） |
| `mid360_vendor/point_lio/include/ivox` | [gaoxiang12/faster-lio](https://github.com/gaoxiang12/faster-lio) | GPL-2.0，`hilbert.hpp` 为 MIT |
| `mid360_vendor/point_lio/include/matplotlibcpp.h` | [lava/matplotlib-cpp](https://github.com/lava/matplotlib-cpp) | MIT |
| `mid360_vendor/small_gicp_relocalization` | [SMBU-PolarBear-Robotics-Team/small_gicp_relocalization](https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization) | Apache-2.0 |
| `mid360_vendor/thirdparty/small_gicp` | [koide3/small_gicp](https://github.com/koide3/small_gicp) | MIT |
| `radar_vendor/ldlidar_ros2` | [ldrobotSensorTeam/ldlidar_ros2](https://github.com/ldrobotSensorTeam/ldlidar_ros2) | MIT |
| `radar_vendor/lslidar_ros2` | 镭神智能 | Apache-2.0 |
| `radar_vendor/pointcloud_to_laserscan-humble` | [ros-perception/pointcloud_to_laserscan](https://github.com/ros-perception/pointcloud_to_laserscan) | BSD-3-Clause |
| `radar_vendor/rplidar_ros` | [Slamtec/rplidar_ros](https://github.com/Slamtec/rplidar_ros) | BSD-2-Clause |
| `yolo_person_tracker/yolo_person_tracker/vendor` | [KaiyangZhou/deep-person-reid](https://github.com/KaiyangZhou/deep-person-reid) | MIT |
| `scripts/nav_console/icons.svg`（仓库根目录下） | [Lucide](https://github.com/lucide-icons/lucide) | ISC，见 `LICENSE-lucide` |

## 不随仓库分发的内容

下列内容没有许可声明或属于专有，**本项目无权再分发，仓库里也没有**。需要时请向权利人取得。

| 内容 | 权利人 | 用途与取得方式 |
|---|---|---|
| `turn_on_wheeltec_robot`、`wheeltec_robot_msg` | WHEELTEC | 底盘驱动。购买小车时随资料提供；`scripts/prepare_chassis_source.py` 从本机原厂包取用并校验 |
| `bodyreader_msg`、`wheeltec_radar`、`double_lidar_fusion` | WHEELTEC | 现行功能不需要 |
| `wheeltec_mic`、`wheeltec_mic_aiui`、`tts_make_ros2` | WHEELTEC、科大讯飞 | 可选的硬件唤醒节点来自 `wheeltec_mic`；讯飞的库受其开放平台协议约束 |
| 舌诊交付包 `tongue_cloud_server_20261015.zip` | 模型提供方 | 舌诊推理。向项目维护者索取，大小与哈希见 `models/inference/manifest.json` |

`deploy/patches/wheeltec_robot.patch` 是 ROSCAR 对底盘驱动的修改。其中以 `-` 开头的行引自 WHEELTEC 原文件，只用于定位改动。

## 模型

| 模型 | 是否在仓库内 | 许可 |
|---|---|---|
| `models/inference/pcb/best.pt`（YOLO26m） | 是，Git LFS | 文件内写明 AGPL-3.0（Ultralytics）；训练数据许可不明 |
| `models/inference/helmet/helmet-yolov8l.pt` | 是，Git LFS | 文件内写明 AGPL-3.0（Ultralytics）；提供者未附单独许可 |
| 舌诊（DeepLabV3 + 10 个 ConvNeXt） | 否 | 交付包未附许可，见上节 |
| YOLO26s、YOLO26s-pose、YOLO11n | 否，自行下载 | AGPL-3.0 / Enterprise |
| VitTrack | 否，自行下载 | Apache-2.0 |
| OSNet（MSMT17） | 否，自行下载 | 结构为 MIT，权重和数据集按上游条款 |

逐个文件的来源与哈希见 [models/manifest.json](models/manifest.json) 和 [models/inference/manifest.json](models/inference/manifest.json)。

## 运行时依赖

安装脚本会下载其他依赖，不随仓库分发，按各自许可使用。其中 [Ultralytics](https://github.com/ultralytics/ultralytics) 是 AGPL-3.0 / Enterprise 双许可，由 `yolo_person_tracker/backend.py`、`services/inference_gateway/backends/yolo.py` 和几个模型脚本直接调用。AGPL-3.0 不允许附加“禁止商业”这类限制，因此把这些代码与 Ultralytics 组合分发，或作为网络服务提供时，须遵守 AGPL-3.0 或取得 Ultralytics Enterprise 许可；本项目的许可证不能替代它。
