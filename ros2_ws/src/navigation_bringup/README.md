# navigation_bringup

MID360 建图、已有地图定位和 Nav2 目标点导航，另保留 N10P 与 Nav2 绕障跟人入口。整车使用见 `docs/demo/README.md`，参数与限制见 `docs/MID360导航接入.md`，旧跟人链路见 `docs/导航与自动绕障.md`。

目标点导航（`task:=goal`）：

- `goal_navigator`：接收目标，绑定授权，等待障碍或数据恢复，记录上次位置。
- `global_relocalize` / `global_match`：静止时用点云在地图上搜索或确认车的位置。
- 规划用 Smac Hybrid-A*。`nav_controller:=rpp`（默认）只前进；`nav_controller:=mppi` 需同时开启倒车规划、方向停车保护和矩形轮廓，由 `mppi.py` 生成限值，`speed_profile.py` 按弯道和净空限速。
- `ackermann_smoother`：分段平滑前进、倒车路径，检查车身扫过的区域。
- `escape.py`：规划轮廓贴住障碍且连续规划失败时慢速退开，指令仍经 guard 检查。未实车验证。

通用说明：

- `navigation.launch.py mode:=mapping|localization|external`；默认不运动、不打开底盘串口。
- `lidar:=mid360`（默认）：MID360 驱动 + Point-LIO + `lio_odom_bridge`（唯一 odom→base_footprint）+ `mid360_scan`（/scan）；建图加 `cloud_map_recorder`，定位用 small_gicp（`cloud_map:=*.pcd`）。安装外参未确认时报错。`lidar:=n10p` 保持原 N10P/轮式里程计/AMCL。详见 `docs/MID360导航接入.md`。
- `mid360_sensor.launch.py`：只起驱动和 Point-LIO 做雷达联调，不启动导航或运动。
- `odom_tf`：使用真实里程计时间，广播平面 odom→base_footprint，兼容厂商 position.z 存航向。
- `follow_goal`（`task:=follow`，launch 默认）：观测时刻 TF、1m 留距、目标序列化取消、目标/里程计失效锁存。
- `velocity_adapter`：仅在已授权导航状态下，把 Humble 原始 Twist 转换为时戳请求；不发布最终速度。
- `motion_guard`：仍独占 /cmd_vel。不能并开其他直接跟随请求节点。

安装配置中的外参、里程计和车辆几何确认默认均关闭。Foxglove 布局位于 `foxglove/navigation-layout.json`。运行软件测试使用 `scripts/test_navigation_container.sh`，不需连接硬件。
