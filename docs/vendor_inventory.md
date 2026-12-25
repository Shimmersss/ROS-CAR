# 厂商参考资料索引

原目录：JP6.2_wheeltec_ros2_src_20260903/。来源为用户下载的 WHEELTEC Humble/Orin 源码包，约 2.4 GB；保持原样，本次框架不改其文件。

| 相对原目录 | 内容与已知事项 |
|---|---|
| ros2_astra_camera-master/astra_camera | 当前相机启动选用的 OpenNI 驱动，含 ARM64 库 |
| OrbbecSDK_ROS2-main | 另一驱动，需按相机支持选择 |
| turn_on_wheeltec_robot/launch/wheeltec_camera.launch.py | 相机启动及压缩重发布；不等于全部参数已在实现中生效 |
| turn_on_wheeltec_robot/config/wheeltec_param.yaml | 默认 mini_mec、astra_pro，不代表实物配置 |
| wheeltec_bodyreader/bodyreader | SDK 骨架调用、叉腰锁定、质心和简化 PD |
| wheeltec_bodyreader/bodyreader/scripts/display.py | 骨架绘图 + 平均 RGB 恢复目标 ID |
| wheeltec_bodyreader/bodyreader_msg | 原厂人体消息，Bodyposture 无 header |
| ultralytics_ros2 | 仅 predict 检测；默认交通标志模型，待改人体输入和跟踪 |
| ultralytics_ros2/model/yolo11n.pt | 早期评估的附带权重（B/C 现用官方 YOLO26s / YOLO26s-pose），哈希见 models/manifest.json |
| simple_follower_ros2 | visualTracker 是 HSV 颜色目标测距，不是人体识别 |

厂商许可证不统一，保留原许可与出处；本项目的目录组织不代表重新授权。当前文档仍保留旧绝对路径链接，避免移动原包导致失效。

新环境恢复时，先克隆/复制主动项目，再从原始备份放回这个厂商目录；Git 不负责保存 2.4 GB 原包。淘宝信息目录同理作为原始资料本地备份。

## 已迁入的串口代码（2026-09-14）

底盘驱动 turn_on_wheeltec_robot 和 wheeltec_robot_msg 没有再分发许可，2026-12-25 起不在仓库内，只保留文件清单、SHA-256 和我们的补丁；depend/serial_ros2（目录 `serial`，MIT）仍在 `ros2_ws/src/chassis_vendor/`。`scripts/build_chassis.sh` 从本机原包取源码，校验后打补丁编译。该驱动已于 2026-09-16 在 Jetson 构建，按 `mini_akm` 收发里程计。协议与启用待办见 [串口说明](../ros2_ws/src/chassis_vendor/README.md)。

## 其他迁入的厂商包

`ros2_ws/src/radar_vendor/`（N10P 等雷达驱动，见 [N10P 雷达接入](N10P雷达接入.md)）默认 COLCON_IGNORE，按需独立构建。`wheeltec_mic/`、`wheeltec_mic_aiui/`、`tts_make_ros2/`、`bodyreader_msg/` 含讯飞或轮趣未授权内容，已移出仓库，需要时从原包取用。许可一览见 [第三方声明](../THIRD_PARTY_NOTICES.md)。
