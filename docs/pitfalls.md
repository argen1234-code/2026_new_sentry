# 踩坑记录

> 每条按「现象 / 根因 / 修正 / 涉及文件 / 验证方式 / 日期」记录。新增条目追加在末尾或按主题插入，
> 不要删除历史条目（结论被推翻时标注「已修订」并写清新结论）。
> 母工程对比基线：`reference/pb2025_sentry_nav`，克隆于 2026-10-23，commit `9bfcfee`。

---

## 1. 导航「原地打转不前进」/ 前进却横移 90°

- **现象**：导航启动后车体自转，或下发前进指令车体横移；LIO 测得实际走向比命令稳定多 +45°。
- **根因**：
  1. 固件 `wz` 符号整体取反——下发 `+1.0 rad/s`（REP-103 逆时针）时 MID360 陀螺仪
     `gyro.z` 实测为负，车体实际顺时针转。
  2. 轮系相对 `base_footprint` 转过 45°，ROS 侧缺少补偿。
- **修正**：
  - 固件 `chas_inv_cal`：`wz_speed = -wz_set * CHASSIS_OMNI_ROTATE_RADIUS`；
    `chas_for_cal` 的 `*wz` 同步取负；`Omni_chassis.c` 两处 `yaw_force` 取负。
    **两棵树（`chassis_fw`、`sentinel`）都要改。**
  - ROS 侧 `cmd_vel_to_unified` 的 `frame_yaw` 改为 `-0.7853981634`（每 tick 重读，
    `ros2 param set` 即时生效，无需重启）。
    **已修订（2026-10-29）**：上面这条数值已过时。代码与运行中参数现为
    `-2.356194490192345`（−135°），启动日志打印 `frame_yaw=-2.3562`；以代码为准，
    依据是当日实车跑通（先验图 + GICP，map 系横向误差 p50 2.1 cm / p90 5.8 cm，全程 74 s
    无碰撞无恢复）。若换成 −45° 会整体偏 90°，车会横着走。
    注意该偏角是**轮系相对 `base_footprint` 的安装偏角**，与云台无关；当前阶段车上没有
    云台（`use_gimbal: false`），只有底盘，换底盘或改轮系安装后仍需重测。
  - 「顺时针 90°」（205/207 吃 `-vx`、206/208 吃 `+vy`）是 45° 修正的一部分历史，**别回退**。
- **涉及文件**：`stm32_ws/`（`chassis_fw` / `sentinel` 的底盘标定与 `Omni_chassis.c`）、
  `ros_ws/src/sentry_hardware/usb_bridge/usb_bridge/cmd_vel_to_unified.py`
- **验证方式**：自转方向只看 `/livox/imu` 的 `angular_velocity.z`（与 LIO 无关的独立信源）；
  平移看 `/odometry` 在起始车体系里的位移方向角。
- **补充实测（2026-10-23，键盘直连）**：以雷达安装方向为 0°，`W/S/A/D` 的现实运动方向
  分别为逆时针 135°、顺时针 45°、顺时针 135°、逆时针 45°，详见
  [`chassis_speed_reference.md`](chassis_speed_reference.md) 第 3 节。
- **日期**：2026-10-23

## 2. 底盘速度环跟不上目标（约 0.25 m/s 死区，稳态仅 ~35%）

- **现象**：`/cmd_vel` → `/unified_cmd` → USB → `chassis_fw` 全链路通，但车速远低于目标。
  实测 vx 阶跃（右/左轮稳态）：

  | vx 目标 (m/s) | 0.05–0.20 | 0.25 | 0.30 | 0.50 | 0.60 |
  |---|---|---|---|---|---|
  | 轮速 (m/s) | 0 | 0.034 | 0.092 | 0.178 | 0.212 |

- **根因**：轮系静/动摩擦大（稳态转矩约 2.4–3 N·m/轮），而 `CHASSIS_SPEED_PI_KP=1600`
  只产生约 0.4 A 电流。**不是 ROS 侧问题**：MCU 持续收到 vx=200 mm/s、mode=2，
  `online_mask=15`，电流与反馈均正常。
- **修正**：待定。方向是提高速度环 P/积分限幅或加大静摩擦前馈
  （`CHASSIS_FF_STATIC_CURRENT`）；改完需重新烧录并复测死区表。
- **涉及文件**：`stm32_ws/` 底盘固件（速度环参数）
- **验证方式**：重跑上表的 vx 阶跃，看稳态轮速是否达标
- **日期**：2026-10-23
- **参考**：推荐速度与方向约定见 [`chassis_speed_reference.md`](chassis_speed_reference.md)

## 3. `/livox/imu` 订阅读不到数据（QoS / 发现延迟）

- **现象**：新写的订阅节点在 `ros2 topic echo` 正常的情况下读不到 IMU，或启动头几秒是 “NO DATA”。
- **根因**：`/livox/imu` 的 publisher 是 RELIABLE，订阅端用 `qos_profile_sensor_data`
  （BEST_EFFORT）会不匹配；另外节点发现需要 2–3 s。
- **修正**：订阅端使用 RELIABLE QoS；启动后留足 2–3 s 再判读。
- **涉及文件**：任何订阅 `/livox/imu` 的节点
- **验证方式**：`ros2 topic info /livox/imu --verbose` 看 QoS 是否匹配
- **日期**：2026-10-23

## 4. 建图得到的 2D 地图很稀疏（只有行驶轨迹 + 周围一圈）

- **现象**：`slam_toolbox` 出的栅格只有车走过的区域和车周约 4 m，房间远处大片 unknown；
  同期 PCD 却覆盖整个房间。
- **根因**：2D 栅格由 `terrain_map_ext` 转激光而来，而 `terrain_analysis_ext.localTerrainMapRadius: 4.0`
  只发布车周 4 m 的地形点；再经 `pointcloud_to_laserscan` 的 `min_height: 0.08` 过滤，
  只留下离地 8 cm 以上的点。
- **修正**：2D 地图只作代价地图静态层与 RViz 参考，**不追求覆盖全场地**；全场结构以 PCD 为准。
  真要更大的 2D 图，需调大 `localTerrainMapRadius` 并把车开遍全场，代价是局部代价地图变慢。
- **涉及文件**：`sentry_perception_bringup/config/perception.yaml`、`sentry_localization_bringup/config/slam_toolbox.yaml`
- **验证方式**：建图时 `ros2 topic hz /obstacle_scan` ≈10–20 Hz；跑完后看 `map_saver_cli` 的
  occupied/free/unknown 比例
- **日期**：2026-10-23
- **已修订（2026-10-24）**：上述数值已过期。实际生效的是 `nav2_params.yaml` 的
  `terrain_analysis_ext.localTerrainMapRadius: 6.0`、`pointcloud_to_laserscan`
  高度带 **0.16–0.50 m**、量程 0.5–10.0 m；本条引用的
  `sentry_localization_bringup/config/slam_toolbox.yaml` 当前**没有被任何 launch 加载**。
  实测比例见 [`corridor_baseline.md`](corridor_baseline.md)：occupied 1.8% / free 26.7% / unknown 71.5%。

## 5. GICP 看起来「偏了 90°」，其实是先验坐标系的比对基准错了

- **现象**：用实时点云暴力搜索先验 PCD 的 yaw，最好解落在 +65°，而 GICP 给出 −27°，误以为 GICP 错了。
- **根因**：`point_lio` 落盘的 PCD 在 `camera_init` 系；`loam_interface` 与
  `small_gicp_relocalization::loadGlobalMap()` **都会再乘一次** `base_footprint→front_mid360` 外参
  （`t=(0,−0.2,0.12)`，yaw −90°）。用**原始先验**做残差比对，等于人为多转了 90°。
- **修正**：比对基准用 `E * prior`（`E` 为上述外参），而不是原始 PCD。改正后 GICP 的 p70 残差
  0.132 m、99.3% 在 0.3 m 内，暴力搜索最优解也落在 −25°，与 GICP 一致。
- **涉及文件**：`sentry_perception/loam_interface/src/loam_interface.cpp`、
  `sentry_localization/small_gicp_relocalization/src/small_gicp_relocalization.cpp`
- **验证方式**：对 `E*prior` 做最近邻距离统计（p70 < 0.2 m 视为可用）
- **日期**：2026-10-23

## 6. 代价地图被障碍层糊死，规划器报“起始位姿是障碍”

- **现象**：机器人静止、周围无接触，`ComputePathToPose` 全部失败：
  “Either of the start or goal pose are an obstacle!”。机器人所在格 cost=99（内切），
  1–2 m 环内 63% 内切 + 20% 致命。
- **根因**：`intensity_voxel_layer.min_obstacle_intensity: 0.0` 把 terrain 点云里大量低强度
  （地面/拖尾）点也当障碍收进代价地图，每格再按 0.26 m 内切半径膨胀。
- **修正**：按母工程把 `min_obstacle_intensity` 改为 `0.1`、`max_obstacle_intensity` 改为 `2.0`、
  `max_obstacle_height` 改为 `2.0`、`obstacle_min_range` 改为 `0.2`，并去掉
  `observation_persistence`/`clearing`/`raytrace_*`/`use_footprint_filter`。改后机器人格 cost=0，
  8 个方向的目标全部规划成功（路径最大 cost 68，无内切/致命格）。
- **涉及文件**：`pb2025_nav_bringup/config/reality/nav2_params.yaml`（local + global 两处）
- **验证方式**：看 `/global_costmap/costmap` 中机器人格的 cost；再发 8 个方向目标，
  检查返回路径的逐格 cost 是否 < 99
- **日期**：2026-10-23

## 7. 代价地图永远等不到 `/map`（StaticLayer QoS）

- **现象**：`planner_server` 卡在 `waitForCostmap()` 的死循环里，不报错、不出路径。
- **根因**：`nav2_costmap_2d::StaticLayer` 默认按 VOLATILE 订阅 `/map`，而 `map_server`/`slam_toolbox`
  以 TRANSIENT_LOCAL 发布；QoS 不兼容时静态层收不到地图，`isCurrent()` 永远为 false。
- **修正**：`static_layer.map_subscribe_transient_local: True`。
- **涉及文件**：`pb2025_nav_bringup/config/reality/nav2_params.yaml`（local + global 两处）
- **验证方式**：启动后 `ros2 topic info /map --verbose` 看发布/订阅 QoS；`/global_costmap/costmap` 应有内容
- **日期**：2026-10-23

## 8. 建图 PCD 丢失（`pcd_save.interval: -1`）

- **现象**：建图跑了很久，结束时没有 `scans.pcd`，或只有 0 字节文件。
- **根因**：`point_lio` 的 `pcd_save.interval: -1` 表示**退出时一次性写盘**；直接 `kill`/`pkill`
  节点不会触发写盘。另外建图入口此前还硬编码了 `pcd_save.pcd_save_en: False`。
- **修正**：建图入口 `sentry_localization/mapping.launch.py` 打开 `pcd_save_en`；结束建图用
  Ctrl-C 让节点正常退出。`pcd_save` 只在建图入口打开，导航入口不打开，避免重复攒 100 MB+。
- **涉及文件**：`sentry_localization_bringup/launch/mapping.launch.py`、`config/point_lio_mid360.yaml`
- **验证方式**：结束前 `ls -lh src/sentry_localization/point_lio/PCD/scans.pcd`，退出后文件大小不再变化
- **日期**：2026-10-23

## 9. 键鼠遥控直接 kill 后遥控器也失效（`app_chassis_usb_armed` 锁存）

- **现象**：用 `ros2 run usb_bridge keyboard_teleop` 让车动过之后直接 `kill`/关终端，
  再拨下位机遥控器，底盘不动；重新上电才恢复。
- **根因**：固件只在 USB 指令带非零速度时置 `app_chassis_usb_armed = 1`。之后只要 USB 指令
  不再有效（断流、门控关闭、桥退出）且该位仍为 1，`app_chassis_fill_cmd` 每周期在 RC 输入之上
  写 `force_stop = 1`，底盘控制器因此拒绝输出。只有再次收到**新鲜且带 MOTION_ENABLE 的 USB 指令**
  （包括零速）才会清 `armed`。
- **修正**：退出键盘节点用 Ctrl-C（节点退出前会补发 10 帧零速，经桥写成零速 USB 指令解除锁存）；
  已经 `kill -9` 的话，重新启动一次 `usb_bridge`/键盘节点让它发零速，或重启底盘电。
- **涉及文件**：`stm32_ws/legacy/Apps/app_chassis.c`（`app_chassis_fill_cmd`）、
  `usb_bridge/usb_bridge/keyboard_teleop.py`（退出时补发零速）
- **验证方式**：`ros2 topic echo /usb_bridge/state` 观察 `force_stop` 位；Ctrl-C 后应回 0
- **日期**：2026-10-23

## 10. 新建地图/先验资产后 `map_server` 加载失败、GICP 输出恒等 `map→odom`

- **现象**：`sentry.launch.py` 里 `map_server` 报找不到 `.../map/reality/lab.yaml`；
  GICP 打印 `Couldn't read PCD file: ...`，之后 `map→odom` 不再更新，Nav2 拿不到定位。
- **根因**：`install/` 是按**文件**建的 symlink，`pb2025_nav_bringup` 用
  `ament_auto_package(INSTALL_TO_SHARE launch map pcd ...)` 在**配置时**枚举文件；
  lab 资产是在上一次 build 之后才加进来的，install 里没有对应 symlink。
- **修正**：新增/改名任何地图、PCD、launch、rviz 文件后重新
  `colcon build --symlink-install --packages-select pb2025_nav_bringup`。
- **涉及文件**：`pb2025_nav_bringup/CMakeLists.txt`、`map/reality/`、`pcd/reality/`
- **验证方式**：`ls -l install/pb2025_nav_bringup/share/pb2025_nav_bringup/map/reality/`
- **日期**：2026-10-23

## 11. 建图与定位的 Point-LIO 参数不是同一份

- **现象**：改 `point_lio_mid360.yaml` 的 `filter_size_surf`，建图的点云密度毫无变化；
  反过来在导航时看到 PCD 越攒越大。
- **根因**：`sentry_localization/mapping.launch.py` 加载的是 `nav2_params.yaml` 里的
  `point_lio` 块（`filter_size_surf 0.1`、`point_filter_num 8`、`scan_line 16`、
  `tf_send_en False`、`pcd_save_en True`），只有 `localization.launch.py` 用
  `config/point_lio_mid360.yaml`（`0.5 / 4 / 4 / True`）。两处互不影响。
- **修正**：按入口改对应文件；定位入口在 launch 里显式覆盖
  `pcd_save.pcd_save_en: False`，避免退出时覆盖 `PCD/scans.pcd`。
- **涉及文件**：`pb2025_nav_bringup/config/reality/nav2_params.yaml`、
  `sentry_localization_bringup/config/point_lio_mid360.yaml`、
  `sentry_localization_bringup/launch/{mapping,localization}.launch.py`
- **验证方式**：启动时看 point_lio 订阅到的参数（`ros2 param get /point_lio filter_size_surf`）
- **日期**：2026-10-23

## 12. 静止起栈时 `/map` 是 0×0，`planner_server` 永久死锁

- **现象**：`slam:=true` 起栈后车不动，发导航目标后 `planner_server` 接受目标却永不返回
  （连 `(0,0)` 都挂住），容器 CPU 接近空闲——所有线程都在 sleeping。
  日志里两个代价地图反复报 `Received map message is malformed. Rejecting.`
- **根因**：`slam_toolbox` 的 `minimum_travel_distance / minimum_travel_heading = 0.1`，
  车完全静止时一帧都不入图，按 2 Hz 持续发布 **width=0 height=0 的空图**。第一个目标永久占住
  `plan_mutex`，后续全部排队。
- **修正**：发目标前先看 `/map` 的 width/height，非 0 再发。空图时用键盘遥控先走 0.5 m 让 slam
  入第一帧，或改 yaml 把两个门限设为 0（`minimum_travel_distance` 在 configure 时被缓存成成员
  变量，运行时 `ros2 param set` **无效**，必须改 yaml 重启）。
- **涉及文件**：`pb2025_nav_bringup/config/reality/nav2_params.yaml`（`slam_toolbox` 块）、
  `pb2025_nav_bringup/config/reality/nav2_params.yaml`（local/global 的 `static_layer`）
- **验证方式**：`ros2 topic echo --once /map --field info` 看 width/height；
  `grep -c malformed` 应为 0（死锁时实测 150 s 内 1530 次）
- **日期**：2026-10-24

## 13. 建图收尾时地形节点 SIGABRT（-6）、Nav2 容器被 SIGKILL

- **现象**：Ctrl-C 停栈后 `launch.log` 报 `terrainAnalysis` / `terrainAnalysisExt` 与
  `livox_ros_driver2_node` 以 **exit code -6（SIGABRT）** 退出；
  `component_container_isolated`（nav2）与 `referee_serial_bridge_node` 收到 SIGINT 5 s 无响应，
  升级 SIGTERM 后仍无响应，最后被 **SIGKILL**。
- **根因**：未定。只发生在关闭阶段，运行期间 0 条 ERROR，不影响本次建图结果
  （`scans.pcd` 仍按预期在 16:55:49 写盘）。
- **修正**：暂无。判读一份包之前先看 `launch.log` 里这些错误的时间戳是否全在收尾窗口内——
  是则属于已知关闭噪声，不是运行期故障。
- **涉及文件**：无（`terrain_analysis*` 的析构顺序 / `livox_ros_driver2` 的退出路径待查）
- **验证方式**：`awk '{t=substr($1,1,10); if (t>START && t<END && $0~/\[ERROR\]/) c++} END{print c+0}' launch.log`
- **日期**：2026-10-24

## 14. `scans.pcd` 每次建图重写，体积进 git 不合适

- **现象**：每次 `slam:=true` 跑完，`ros_ws/src/sentry_localization/point_lio/PCD/scans.pcd`
  都会被重写；一次 15 m 走廊来回就长到 **153 MB**（此前一次是 42.8 MB，仓库里原本只有
  298 KB）。`git status` 因此长期挂着一个巨大的二进制改动。
- **根因**：`point_lio` 的 `pcd_save.pcd_save_en` 在建图入口打开，产物直接落在源码树内。
- **修正**：该文件不应进版本库。建议加入 `.gitignore` 并 `git rm --cached`（**未执行，待决定**）。
- **涉及文件**：`ros_ws/src/sentry_localization/point_lio/PCD/scans.pcd`、`.gitignore`
- **验证方式**：`git status --short | grep scans.pcd` 应无输出
- **日期**：2026-10-24

## 15. 膨胀带只有 2 格时，规划器完全没有居中倾向

- **现象**：2.3–4.3 m 宽的走廊，全局路径从墙边走、车在走廊里横向摆幅 1.14 m，
  怎么看都像"走到哪算哪"，但规划没有报错、也不撞。
- **根因**：`inflation_radius: 0.35` 与 `robot_radius: 0.26` 只差 **0.09 m（2 格）**，
  `cost_scaling_factor: 5.0` 又让代价在出内切圈第 2 格就衰减到 63。
  实测基线包的 `/local_costmap/costmap` 整张图只有 **12 个取值**，离墙 0.10 m 以外全是 0。
  Theta* 的单格代价是 `26 + 0.9 × costmap_cost`，代价场一片 0 就等于按最短线走。
- **修正**：把半径铺到走廊半宽量级——现为 `inflation_radius: 1.04`、`cost_scaling_factor: 3.0`
  （`1.04 = 0.26 + 3×0.26`）。加大半径**不会**引起误判碰撞：控制器只在
  `getCost >= INSCRIBED_INFLATED_OBSTACLE (253)` 时判碰撞，那圈由 `robot_radius` 决定。
- **涉及文件**：`pb2025_nav_bringup/config/reality/nav2_params.yaml`（local/global 两处）、
  `pb_omni_pid_pursuit_controller/src/omni_pid_pursuit_controller.cpp:505`
- **验证方式**：`ros2 topic echo --once /local_costmap/costmap --field data` 后数不同取值个数
  （改前 12，改后 79）；`ros2 topic hz /global_costmap/costmap` 不应变慢（基线 0.80 Hz）
- **日期**：2026-10-24

## 16. RViz 里代价地图的青色/品红是固定特殊色，不在渐变里

- **现象**：按"蓝→紫→红"的直觉解读膨胀区颜色，得出"最靠近车的是红色、蓝色在中间"的结论，
  与数值完全对不上。
- **根因**：`librviz_default_plugins.so` 的 `makeCostmapPalette()` 把两个特殊值单独写死：
  `99 = INSCRIBED_INFLATED_OBSTACLE` 是**纯青** (0,255,255)，
  `100 = LETHAL_OBSTACLE` 是**纯品红** (255,0,255)；中间 1→98 才是蓝→紫→绿→红→黄的渐变，
  255（未知）是灰绿。所以"青"= 内切圈边缘，"品红"= 致命障碍，其余都是代价梯度。
- **修正**：判参数一律落到数值，不凭颜色。要确认调色板本身，写个小程序链接
  `librviz_default_plugins` 调用 `makeMapPalette() / makeCostmapPalette() / makeRawPalette()`
  做全量转储即可（本次用的临时程序未入库）。
- **涉及文件**：`/opt/ros/humble/lib/librviz_default_plugins.so`
- **验证方式**：`ros2 topic echo --once /local_costmap/costmap --field data` 的直方图，
  与 RViz 上看到的色带逐段对照
- **日期**：2026-10-24

## 17. ROS 格式 `.pgm` 的第 0 行是图像顶部（y 最大）

- **现象**：拿 `maps/*.pgm` 做离线分析，算出走廊在 y −7.6…−3.8、只有 50 列同时有上下墙；
  而实际走廊在 y −1.2…+1.5，290 列都有墙。整张图被判成上下镜像。
- **根因**：ROS 存图沿用图像行序，**第 0 行是 y 最大那一行**。按
  `y = origin.y + row * resolution` 算，整张图上下翻转。
- **修正**：正确换算是 `y = origin.y + (height - 1 - row) * resolution`。
  写出前用已知点自检：`(0, 0)` 必须落在自由格上。
- **涉及文件**：任何直接解析 `maps/*.pgm` 的离线脚本（本次是临时脚本，未入库）。
  注意**消息和文件行序相反**：`OccupancyGrid` 的 `data` 从 row 0 = `origin.y` 开始，
  和 `.pgm` 正好上下颠倒；`ros_ws/tools/gap_report.py` 读的是 bag 里的消息，
  按 `y = oy + row*res` 是对的，不要据此"修正"它
- **验证方式**：把 `/odometry` 的若干位姿投影到地图上，应全部落在 free 格；
  行序反了会全落在 unknown 或障碍区
- **日期**：2026-10-24

## 18. 静止时 LETHAL 格逐帧换一批（看着像噪点，其实是身份抖动）

- **现象**：车不动，代价地图致命格数稳定（869–901），但每帧落点都换；
  全局相邻帧 LETHAL 的 IoU 只有 0.32、局部 0.42，路径带上的格尤其跳。
- **根因**：`IntensityVoxelLayer::updateBounds` 每周期 `resetMaps()` 重画
  （`pb_nav2_plugins/src/layers/intensity_voxel_layer.cpp:130`），而
  `observation_persistence` 默认 0.0 ⇒ 每张图只投影最新一帧地形云；地形源
  `decayTime: 0.2 s` 导致每帧覆盖不同（84% 的体素只在 ≤20% 帧出现）。
  另有一个陷阱：仅调大 persistence 不够，**代价地图发布频率必须与持久化窗口对齐**，
  否则相邻两张图来自互不重叠的观测窗（全局曾发 1 Hz、pers 0.5 s，等于没加）。
- **修正**：`mark_threshold: 1`；局部 `terrain_map` persistence 1.0 s；
  全局 `terrain_map_ext` persistence 1.5 s；全局 `publish_frequency` 1.0→2.0。
  实测全局 IoU 0.32→0.72、局部 0.42→0.75，路径带 0.77/0.75。完整方法见
  [lethal_flicker_fix.md](lethal_flicker_fix.md)。
- **涉及文件**：`ros_ws/src/sentry_navigation/pb2025_nav_bringup/config/reality/nav2_params.yaml`；
  代码侧只读参考 `pb_nav2_plugins/src/layers/intensity_voxel_layer.cpp:130`
- **验证方式**：静止起栈（`enable_motion:=false`）录 25 s
  `terrain_map|terrain_map_ext|costmap`，算相邻帧 LETHAL 的 `|A∩B|/|A∪B|`，
  要求全局/局部都 ≥0.70；不要只看格数。动态障碍尾迹（≤persistence）需动车另验
- **日期**：2026-10-25

## 19. 巡航中段的「曲率降速带」是地图里的实体隔断，不是控制器抖动

- **现象**：0.9 m/s 配置下，去程约 5–16 s、回程约 58–70 s 各有一段 11–13 s 的降速，
  指令从 0.9 掉到 0.40–0.51 并稳定在那里，看着像曲率估计在抖。**去程回程落在同一段走廊**
  （x ≈ 2.6–5.8），不是随机出现。
- **根因**：`maps/corridor_1029_run1.pgm` 在 **x ≈ 3.7、y = +0.2…−0.4** 有一道
  0.10 m 厚（2 格）、0.6 m 长的实体隔断，把走廊分成北 0.9 m（y +0.3…+1.2）和
  南 0.4 m（y −0.9…−0.5）两条通道。全局路径必须绕墙做 S 弯，用 `curvature_forward_dist
  1.2 / backward_dist 0.6` 量出的曲率达到 **0.86–1.00**（0.4 m 窗口更到 1.4–1.9），
  超过 `curvature_max 0.7`，按 `reduction_ratio_at_high_curvature 0.5` 降到 0.45。
  **这是设计行为，不是缺陷**——以 0.9 m/s 直冲 0.9 m 宽通道才是错的。
- **修正 / 结论**：不要把降速段当抖动去动 `curvature_min` / `curvature_max`。
  调参只能改「过渡方式」，改不了「要不要降速」：
  - `curvature_forward_dist 0.7 → 1.2`、`curvature_backward_dist 0.3 → 0.6`：
    估计变连续，0.9↔0.11 的锯齿消失，改为平滑降到 ~0.42。满速↔半速翻转 26→19 次，
    `|Δv|`/0.2 s 的 p90 0.29→0.23、p99 0.50→0.40，去程 45→35 s。**定稿采用。**
  - `reduction_ratio_at_high_curvature 0.5 → 0.75`：那段提到 ~0.67，全程 74.4→72.8 s，
    但抖动指标回到 p90 0.28 / p99 0.50（接近未改前的水平），故**回退为 0.5**。
- **排查时排除过的两个假设**（都不成立，别再走）：
  速度尖峰与 `/cmd_vel` 角速度相关性仅 0.107；与重规划时刻无关联（落差前 0.15 s 内有
  重规划的比例 38%，随机基线 40%）。
- **涉及文件**：`pb2025_nav_bringup/config/reality/nav2_params.yaml`（`FollowPath` 曲率四项）、
  `maps/corridor_1029_run1.pgm`；只读参考
  `pb_omni_pid_pursuit_controller/src/omni_pid_pursuit_controller.cpp:566-593`
- **验证方式**：逐秒打印 `/cmd_vel` 的 `|v|` 与 **map 系**（不是 odom 系，见 #21）路径曲率。
  **降速段里曲率接近 0，才是真的抖动**；曲率高则是真实弯道。
- **日期**：2026-10-29

## 20. 用「最近邻采样」跨真实数据缺口做分析，会凭空造出不存在的行为

- **现象**：曾据同一个 bag 判定出两条「铁证」——「末端偏航锁死 5.5 s，指令恒为
  `vx=vy=0, w=0.20`」「起步 8 s 只有 0.05 m/s」。据此把 `yaw_goal_tolerance` 改成 6.28，
  结论全错，已回退。
- **根因**：
  1. `/cmd_vel` 在没有导航目标时**根本不发布**。整段 100 s 的 bag 里它只有一个
     **10.5 s 的缺口**，且比 `/odometry` 晚 7.7 s 才开始。
  2. 用 `bisect` 找最近邻时，缺口两侧的样本会被拉到缺口内部的任意时刻，于是缺口被
     「填满」成一条看似连续的低速/零速序列——凭空生成的行为。
  3. 每个 topic 的首样本时间不同，用全局 `t0` 做时间轴会整体错位。
- **修正**：每个 topic **单独**取 `t0`；下任何时序结论前先打印该 topic 的采样间隔分位数
  和最大缺口；间隔 > 1 s 的区间标记为「无数据」，既不插值也不参与判读。
  `ros_ws/tools/replay/an_run.py` 已按 topic 单独排序，缺口处直接判为无数据。
- **涉及文件**：`ros_ws/tools/replay/an_run.py`（`load()` / `nearest()`）
- **验证方式**：`dead_cmd_s` 这类指标算完之后，用 `ros2 topic hz` 的原始分布复核一遍；
  若某段「异常」正好横跨一个缺口，先怀疑分析而不是控制器。
- **日期**：2026-10-29

## 21. 在 odom 系里比横向误差，会被 LIO 漂移放大成米级

- **现象**：拿 `/odometry` 的位姿直接与 `/plan` 求最近距离，得到 **0.4–1.1 m** 的横向误差，
  看上去跟踪完全失效。
- **根因**：`/plan` 在 **map 系**，`/odometry` 在 **odom 系**，两者之间隔着 LIO 位姿，
  一趟 74 s 会漂 0.4–1.1 m。误差量里绝大部分是漂移，不是跟踪误差。
- **修正**：用 `/tf` 的 `map → odom` 把 odom 位姿先投回 map 系再求距离。同一段数据的
  真实横向误差是 **p50 0.021 m / p90 0.058 m**。
- **涉及文件**：`ros_ws/tools/replay/an_run.py`（`to_map()`）
- **验证方式**：同一段 bag 分别按两种坐标系算，差值应等于 LIO 漂移量级；若两者接近，
  说明这段根本没漂，可用 odom 系省事。
- **日期**：2026-10-29

## 22. `map_server` 起栈后停在 `unconfigured`，日志里只有「Configuring map_server」

- **现象**：`lifecycle_manager` 打印 `Configuring map_server` 之后**再无输出**，
  `map_server` 自己连一行 `Configuring` 都没打印，`/map` 没有发布者，Nav2 整体起不来。
  同一份配置在另一次启动里 1.6 ms 就配置完成——是**间歇性**的。
- **根因**：未查明（现象可复现但非必现；怀疑是启动期资源竞争让 configure 回调没被调起）。
  已知和地图文件本身无关——同一张图重启后正常。
- **修正**：不用重启整栈，手动推生命周期即可：
  ```bash
  ros2 lifecycle set /map_server configure
  ros2 lifecycle set /map_server activate
  ```
  仍失败就重起整栈（实测每次重起都能好）。
- **涉及文件**：无代码改动
- **验证方式**：**发目标前必须两项都满足**——
  `ros2 lifecycle get /map_server` 应为 `active [3]`，`ros2 topic info /map` 发布者数应为 1。
- **日期**：2026-10-29

## 23. A→B 掉头时平移停住约 4 s（`use_rotate_to_heading`）

- **现象**：每趟任务在 A→B 掉头处，平移停止约 4 s（实测 R0 4.3 s、R1' 3.9 s、R2 4.0 s），
  期间 `vx=vy=0`、`wz` 从 1.1 降到 0.6，之后才重新起步。这是全程**唯一**的平移停顿
  （`/cmd_vel` 全程 100 Hz 无断流，实际速度无 <0.05 m/s 的短暂停顿）。
- **根因**：`use_rotate_to_heading: true` + 阈值 0.7 rad。偏差超过 40° 时控制器把
  `lin_dist` 置 0，**先原地转完再走**（`omni_pid_pursuit_controller.cpp:264-268`）。
  掉头时偏差接近 180°，所以必然触发。
- **未改的原因（2026-10-29 决定保持现状）**：本车是**圆形车体**（`body_radius 0.26`，
  costmap 用 `robot_radius: 0.26`）且 MID360 为 360°，车头朝向既不影响通行也不影响感知，
  理论上可以照母工程用 `enable_rotation: false` 彻底不转。但那需要**连带**把
  `yaw_goal_tolerance` 放到 6.28（母工程即如此），否则 `SimpleGoalChecker` 要求终点朝向
  ±17°、车又转不了，目标会判失败。本次不改，留作后续选项。
- **另一个必须知道的区别**：母工程「纯平移」的前提是**雷达装在云台 yaw 轴上**，
  `fake_vel_transform` 用 `gimbal_yaw → gimbal_yaw_fake` 把导航坐标系与车体转动解耦。
  **本车没有云台**（`use_gimbal: false`，`gimbal_yaw` 是 `base_link` 的固定子帧，
  `front_mid360` 挂在它下面随车体转），所以那套机制在这里不存在，不能直接照搬。
- **涉及文件**：`pb2025_nav_bringup/config/reality/nav2_params.yaml`（`enable_rotation`、
  `use_rotate_to_heading`、`general_goal_checker.yaw_goal_tolerance`）
- **验证方式**：`/cmd_vel` 里筛 `|v| < 0.05 且 |wz| > 0.3` 的连续段，就是原地转向段；
  当前应只有 1 段、约 4 s。
- **日期**：2026-10-29

## 24. 回放台的总时长是伪指标，用它比快慢会得到相反的结论

- **现象**：2026-10-30 五个变体跑同一个 `scenario_c`，总时长 201.6–206.1 s（差 2.2%），
  但"移动中位速"差 89%（0.249 → 0.470 m/s）。按时长排序会得出"提速没用"的错误结论。
- **根因**：`goal_schedule.py` 按**录包里的时刻**发目标（`t_origin + goal["t"]`，
  [goal_schedule.py:70-75](../ros_ws/tools/replay/goal_schedule.py)），不等上一个目标结束。
  总时长由时刻表决定，不由车跑得多快决定。
- **修正**：改用**每目标到点滞后** `lag_k = (s_k − s_0) − (t_k − t_0)`，
  `s_k` 取 bt_navigator 的 `Goal succeeded` 时刻。时长只做一致性检查。
  详见 [`nav2_tuning.md`](nav2_tuning.md) 第六节。
- **涉及文件**：`ros_ws/tools/replay/goal_schedule.py`、`ros_ws/tools/replay/metrics.py`
- **验证方式**：同一变体跑两次，时长差 <2% 而滞后会随速度明显变化。
- **日期**：2026-10-30

## 25. `cmd_accel_p95` 被重复帧放大 1.6 倍，会造出「超过底盘能力」的假警报

- **现象**：某变体指令加速度 p95 报 4.42 m/s²，高于底盘斜坡 2.5，看着像"发得比车做得快"；
  但该变体的 `max_accel` 设的就是 2.5，理论上不可能超。
- **根因**：`metrics.py::cmd_accel()` 对相邻两帧直接求导。`/cmd_vel` 是 20 Hz 内容被
  96 Hz 的发布架发出来的，实测 **83% 相邻帧完全相同**，真正的变化落在 0.05 s 边界上，
  却拿 0.01 s 的帧间隔去除 ⇒ 系统性放大 **约 1.6 倍**。
- **修正**：判断"车跟不跟得动"要先去重再求导（只保留真正变化的帧），
  对照关系才对得上（max_accel 3.0 → 去重 p95 3.04）。去重代码见
  [`nav2_tuning.md`](nav2_tuning.md) 第六节。**`metrics.py` 本身未改**，改它会打断已跑完的
  变体之间的可比性。
- **涉及文件**：`ros_ws/tools/replay/metrics.py`
- **验证方式**：同一段包，原始 p95 / 去重 p95 的比值应稳定在 1.6 附近。
- **日期**：2026-10-30

## 26. 回放台的 plant 模型没有最高速饱和，测不出真车能跑多快

- **现象**：台架上把 `v_linear_max` 抬到 1.5，移动中位速就跟着涨 70%，看起来车能跑多快
  取决于参数。
- **根因**：`plant_measured.json` 是从实录里拟合的线性模型（`v_gain 0.55`、
  `deadband_v 0.1406`、一阶滞后），**没有饱和项**，指令给多快它就按比例放大到多快。
  真车还叠着速度环死区与增益压制。
- **修正**：台架只用来定"指令该开到多少"，不能用来断言"车能跑多快"。
  抬 `v_linear_max` 时必须同步 `usb_bridge.launch.py` 的 `max_vx`，否则被更紧的一处
  静默截断（见 [`parameters.md`](parameters.md) §4.2）；真车速只能上车量 `/odometry`。
- **涉及文件**：`ros_ws/tools/replay/plant_measured.json`、
  `ros_ws/src/sentry_hardware/usb_bridge/launch/usb_bridge.launch.py`
- **验证方式**：台架上 `max_velocity` 设 1.5 与 2.0，移动中位速应严格按比例变化（说明无饱和）；
  真车上同样改，`/odometry` 的速度会撞到一个平台。
- **日期**：2026-10-30

## 27. OpenOCD 报 `CMSIS-DAP command CMD_INFO failed`，探针不响应

- **现象**：`lsusb` 能看到 `faed:4870 Horco CMSIS-DAP`，但 OpenOCD 一连就失败：
  v2 后端报 `CMD_INFO failed`，强制 HID 后端报 `error writing data: Connection timed out`。
  换速度、显式 `transport select swd`、重试多次均无效。
- **根因**：探针自身固件挂死（`CMD_INFO` 是探针级命令，与目标板无关），USB 重新枚举即可。
- **修正**：**拔插调试器**（USB 重新上电）后即恢复；
  之后 `Info : SWD DPIDR 0x6ba02477`、`Cortex-M7 r1p2 detected` 正常。
- **涉及文件**：无（工具链）
- **验证方式**：拔插后 `openocd ... -c "init; shutdown"` 能打印 `Examination succeed`。
- **日期**：2026-11-12

## 28. OpenOCD 的 `mdw` 在本机版本不打印输出；`puts` 语法也不同

- **现象**：`init; reset halt; mdw 0x24000000 17` 没有任何输出，也不报错；
  `puts SNAP [read_memory ...]` 报 `invalid command name "SNAP"`；
  `echo SNAP1 [read_memory ...]` 报 `echo [-n] string`。
- **根因**：该 xpack OpenOCD 0.12 的 Tcl 兼容层里 `puts` 是 `puts channel string` 形式，
  `echo` 只接受单个字符串参数；`mdw` 在此构建下不产生可见回显。
- **修正**：用 `read_memory` + `puts stdout`：

  ```bash
  openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg \
    -c "init; reset halt; resume; sleep 1000; halt; \
        puts stdout \"SNAP [read_memory 0x24000000 32 17]\"; resume; shutdown"
  ```

  另注意：地址要带 `0x`（裸数字按十进制解析）；读计数时命令里**不要带 `reset`**，
  否则 RAM 被重新初始化、计数清零。`reset halt` 后 RAM 内容不被清除，重启后要等
  `bsp_odom_uart_init()` 清零再读。
- **涉及文件**：无（工具链）
- **验证方式**：命令能打印 `SNAP 0x4f444f4d ...`。
- **日期**：2026-11-12

## 29. H7 的 DMA 访问不到 DTCM：串口 DMA 缓冲必须放 RAM_D1

- **现象**：UART7 的 DMA 接收缓冲若按普通全局变量声明，会随 `.bss` 落到 DTCM
  （`0x20000000`），DMA 收不到数据或数据不动。
- **根因**：STM32H7 的 DTCM 不挂在 AHB 矩阵上，DMA 无法访问；而
  `STM32H723VGTx_FLASH.ld` 把 `.data/.bss` 都放在 DTCMRAM。
- **修正**：新增 `.odom_dma (NOLOAD)` 段映射到 `RAM_D1 (0x24000000)`，
  缓冲与调试结构用 `__attribute__((section(".odom_dma"), aligned(32)))`；
  NOLOAD 段不会被启动代码清零，必须在 `init` 里手动清零。
  本工程未开 D-Cache（全树无 `SCB_EnableDCache`），所以不需要 `SCB_InvalidateDCache_by_Addr`。
- **涉及文件**：`stm32_ws/chassis_fw/STM32H723VGTx_FLASH.ld`、
  `stm32_ws/chassis_fw/App/bsp/bsp_odom_uart.c`
- **验证方式**：`arm-none-eabi-nm -S build/chassis_fw.elf | grep g_odom_dbg` 地址为
  `0x24xxxxxx`；OpenOCD 读到的 `rx_bytes` 持续增长。
- **日期**：2026-11-12

## 30. `LoadComposableNodes` 不评估 `ComposableNode` 自带的 condition

- **现象**：`navigation_launch.py` 里给 `sensor_scan_generation` 的 `ComposableNode` 加了
  `IfCondition(use_wheel_fusion 为 false)`，但 `use_wheel_fusion:=true` 时它仍被加载，
  与 `wheel_odom_fusion` 同时发布 `odom→base_footprint`（TF 双发布者，位姿来回抽搐）。
- **根因**：Humble 的 `launch_ros.actions.LoadComposableNodes.execute()` 把
  `composable_node_descriptions` 直接转成加载请求，**从不读 `description.condition`**
  （已用 `inspect.getsource` 核实）。写在描述上的条件等于死代码。
- **修正**：条件必须挂在**动作**上——另建一个带 `condition=` 的 `LoadComposableNodes`，
  里面只放这一个组件；非组合分支用 `Node(condition=...)`。
- **涉及文件**：`ros_ws/src/sentry_navigation/pb2025_nav_bringup/launch/navigation_launch.py`
- **验证方式**：`use_composition` × `use_wheel_fusion` 四种组合逐一启动，
  `ros2 node list` 与 `ros2 topic info /odometry -v` 确认只有一个 `odom→base_footprint` 发布者。
- **日期**：2026-11-12

## 31. `ros2 bag play --topics` 会把 bag 路径当话题名吃掉

- **现象**：`ros2 bag play --topics /tf_static /wheel_odom /lidar_odometry <bag>` 报
  `the following arguments are required: bag_path`，回放根本没开始。
- **根因**：Humble 的 `--topics` 是 `nargs='+'`，位置参数必须写在它前面。
- **修正**：`ros2 bag play <bag> --topics /tf_static /wheel_odom /lidar_odometry`。
- **涉及文件**：无（工具链）
- **验证方式**：命令能正常回放并打印 `Opened database ... READ_ONLY`。
- **日期**：2026-11-12

## 32. 只改 `lookahead_time` 收前瞻，会被 `min_lookahead_dist` 悄悄钳回去

- **现象**：把 `lookahead_time` 1.0 → 0.7 想把弯道前瞻从 0.58 m 收到 0.41 m，
  实测 `/lookahead_point` 到车心的距离仍是 **0.50 m**，横偏只降 8 cm。
- **根因**：`getLookAheadDistance()`（`omni_pid_pursuit_controller.cpp:559`）先算
  `v × lookahead_time`，再 `clamp` 到 `[min_lookahead_dist, max_lookahead_dist]`。
  弯道速度约 0.58 m/s，0.58×0.7 = 0.41 < `min_lookahead_dist: 0.5`，于是被钳回 0.5。
  参数照样"生效"，只是生效后的值等于没改。
- **修正**：**成对改**——`lookahead_time` 1.0→0.7 同时 `min_lookahead_dist` 0.5→0.4。
  改完用 `/lookahead_point` 模长中位数复核实际前瞻，而不是只看参数值。
- **涉及文件**：`ros_ws/src/sentry_navigation/pb2025_nav_bringup/config/reality/nav2_params.yaml`
  （`controller_server.FollowPath`）；逻辑在
  `ros_ws/src/sentry_navigation/pb_omni_pid_pursuit_controller/src/omni_pid_pursuit_controller.cpp`
- **验证方式**：实车录包后统计 `/lookahead_point` 的 `hypot(x,y)`：弯道中位 0.56 → 0.40 m；
  回程弯道 map 系横偏峰值 20.4 → 9.4 cm。
- **日期**：2026-11-13

## 33. `use_gimbal: false` 时 base 系就是底盘系，按"世界系"算方向差会造出假的 20–30° 滞后

- **现象**：分析过弯方向跟踪时，把 `/cmd_vel_controller` 的方向减去 `/odometry` 的偏航
  再与 LIO 实测位移方向比较，得到"自转时平移方向滞后 20–30°"，并据此判定"边转边平移"
  是过弯横偏主因。
- **根因**：`fake_vel_transform` 的 `gimbal_yaw → gimbal_yaw_fake` 旋转量为
  `-current_robot_base_angle_`。当前训练底盘没有独立云台 yaw，配置里
  `use_gimbal: False`，该变换**恒等**（录包实测该 TF yaw = 0.0°），
  于是 Nav2 的 base 系 = 底盘系，控制器输出的 x/y 本来就是底盘系分量。
  再减一次偏航等于把坐标系多转了一次，误差凭空多出一个 `ψ`。
- **修正**：统一口径——**指令就是底盘系**，实测位移方向用 `LIO 世界方向 − odom 偏航`
  转到底盘系后直接与指令比。按此口径重算，弯道段方向误差中位只有 −5…+1°、
  p90 10–15°；之前引用的 20–30° 是特定瞬间，不具代表性。
  另外比较横偏时必须先套 `map→odom`（本轮三份包的 `t_y` 在 −0.014…−0.068 m 之间，
  直接拿 odom 位姿比 map 系 plan 会凭空多出 2–7 cm）。
- **涉及文件**：无（分析口径）；相关实现
  `ros_ws/src/sentry_navigation/fake_vel_transform/src/fake_vel_transform.cpp:135-145`
- **验证方式**：录包里查 `ros2 run tf2_ros tf2_echo gimbal_yaw gimbal_yaw_fake`，
  yaw 恒为 0；换成底盘系口径后，"不转时误差中位 ±2°、转动时误差不再有系统性偏置"，
  且与轮速里程计方向互相印证（两路独立数据一致）。
- **日期**：2026-11-13

## 34. `max_vy` 逐轴钳位作用在旋转后的坐标系上，会截断并带偏直行指令

- **现象**：`v_linear_max` 从 0.9 提到 1.2，底盘实测只从 0.74/0.91 涨到 0.79/0.99 m/s，
  看起来像底盘速度环饱和（差点据此改固件 PI/电流限幅）。
- **根因**：`cmd_vel_to_unified.py:120-121` 先把 `/cmd_vel` 用 `frame_yaw = −135°`
  旋转到固件车体系，**再逐轴**钳位 `max_vx 1.2 / max_vy 0.6`。一条 ROS +x 的直行指令
  变成 `(±0.707v, ±0.707v)`，v > 0.85 时 `vy` 分量顶到 0.6：模长被砍（1.20→1.06）、
  方向偏约 10°。round05b 录包 `/unified_cmd` 实证：`/cmd_vel (+1.20,−0.03)` →
  下位机 `(−0.87,−0.60)`，且 `vy` 恒等于 −0.60。
- **修正**：`max_vy` 0.6 → 1.2（与 `max_vx` 对称）。真实横移仍由 `velocity_smoother`
  的 0.6 限制，不会因此变快。改后 6A 扫描：指令 1.2 → 轮速 1.16、LIO 1.24 m/s，
  每轮电流 1.2–2.0 A（限幅 4.5 A）。
- **涉及文件**：`ros_ws/src/sentry_hardware/usb_bridge/launch/usb_bridge.launch.py`
- **验证方式**：录包对比 `/cmd_vel` 与 `/unified_cmd` 的模长与方向；
  或直接 `ros2 topic echo /unified_cmd` 看 `vy_mm_s` 是否卡在 ±600。
- **日期**：2026-11-13

## 35. 同时起两套栈：节点重复、TF 多源、`/global_costmap/costmap` 停发、RViz 全灰

- **现象**：RViz 里全局图层一片灰，像"全局规划没发布"；`ros2 node list` 里每个 nav2
  节点出现 3 次；`/local_costmap/costmap` 有 3 个发布者；实车栈的 usb_bridge / livox /
  map_server / point_lio 全部不存在（抢串口和雷达端口失败后退出）。
- **根因**：两个 `ros2 launch sentry_bringup sentry.launch.py` 同时在跑（一套是调试脚本起的，
  一套是人工在终端起的），且参数不同。重复节点名让生命周期管理、代价地图发布和 TF 互相踩。
  录包取证：某轮 `/global_costmap/costmap` 全包 0 条、`/plan` 正常 49 条——**规划本身没坏，
  RViz 只是拿不到全局代价地图**（规划器用内部栅格，不发话题也能工作）。
- **修正**：全停后只起一套；起栈后按四条核验再发目标：
  `ros2 node list | sort | uniq -c`（应全为 1）、`/map_server` active、`/map` 发布者 1、
  `/global_costmap/costmap` 有频率。
- **涉及文件**：无（操作纪律）
- **验证方式**：单栈重启后 `/global_costmap/costmap` 约 1.67 Hz（`ros2 topic hz`）。
- **日期**：2026-11-13

## 36. 多次起停后 `/dev/shm` 被 fastrtps 端口文件占满，导致 map_server 卡 unconfigured、action 结果收不到

- **现象**：同一会话里反复起停栈之后，出现一串"互不相关"的怪问题：
  `map_server` 停在 `unconfigured`、`ros2 action send_goal` 拿不到 result（客户端 `status=-1`）、
  `ros2` CLI 与 rviz2 偶发段错误。日志里反复出现
  `RTPS_TRANSPORT_SHM: Failed init_port fastrtps_portXXXX: open_and_lock_file failed`。
- **根因**：`tools/stop_ros_stack.sh` 的进程清单里**没有 `map_server` 和 nav2 容器**，
  多次起停后积累了多个孤儿 `map_server`（实测同时存活 2 个）和 ros2 daemon 的 DDS 参与者；
  每个参与者都会在 `/dev/shm` 创建 fastrtps 端口/信号量文件，堆积到 104 个后端口锁冲突，
  新建的 DDS 参与者（代价地图、action server、CLI）随机失败。
- **修正**：
  1. `stop_ros_stack.sh` 的清单补上 `map_server`、`component_conta`；
  2. 起栈前确认无残留：`pgrep -af 'map_server|component_conta|usb_bridge|livox'`；
  3. 清理：`ros2 daemon stop` + 无 ROS 进程时 `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`。
- **涉及文件**：`ros_ws/tools/stop_ros_stack.sh`
- **验证方式**：清理后单栈启动，`ros2 topic hz /diagnostics` 正常、`/map` 有发布者、
  `ros2 action send_goal` 能收到 result。
- **日期**：2026-11-13

## 37. 达妙反馈 `state=13` 是「通讯丢失」锁存故障，单发使能 0xFC 无效

- **现象**：MCU 复位而电机不断电后，roll（含大 yaw、pitch）反馈 `state` 一直是 13，
  MIT 位置指令被忽略，roll 不动；整车断电重启后恢复（`state` 变 1）。
  补发多少次 `0xFC` 使能都没用，原 Keil 固件同样失败。
- **根因**：达妙反馈字节高 4 位是故障码：`0xD(13)=通讯丢失`，是驱动器在总线静默
  （MCU 复位期间约 2.5 s）后**锁存**的保护故障。锁存后必须先发 **清除错误 `0xFB`**，
  再发 `0xFC` 使能。固件里只有使能/存零点命令，没有清错命令。
- **修正**：`bsp_fdcan.c` 新增 `MOTOR_Clear_err[8]={FF×7,0xFB}` 与 `Motor_Clear_err()`；
  `gimbal_behaviour.c` 在总模式变化沿检测「反馈新鲜且 `state==13`」后，**连续下发 0xFB + 0xFC**。
  其它故障码（8–12、14）与健康电机零操作。
- **涉及文件**：`stm32_ws/sentinel/User/BSP/bsp_fdcan.c/.h`、
  `stm32_ws/sentinel/User/APP_Support/gimbal/gimbal_behaviour.c`
- **验证方式**：录包 `/gimbal/roll_debug`：`motor_state` 13→1，`roll_pos` 走向 +87°，`roll_tor` 明显增大。
  命令字节与电控 `can_bsp.c` 的 `MOTOR_Clear_err` 一致（双源确认）。
- **日期**：2026-11-20

## 38. 清错后电机上报 `state=0`，补使能不能用 `state==13` 做前提

- **现象**：加了清错后，录包里 `motor_state` 从 13 变成 **0**，但 `roll_pos` 依然不动，
  `roll_tor` 只有噪声量级——清错成功、使能没发。
- **根因**：0 = 无故障但**未使能**。第一版把使能放在 50 ms 后的定时服务里，并再次检查
  `state==13` 才发 `0xFC`，此时状态已是 0，条件不成立，使能被自己跳过。
- **修正**：清错与使能**背靠背连续下发**（与电控 `double_yaw_pitch.c` 的
  `Motor_clear_err(); Motor_enable();` 写法一致），去掉定时服务与二次判断；
  是否动作只看进入时是否为 13。
- **涉及文件**：`stm32_ws/sentinel/User/APP_Support/gimbal/gimbal_behaviour.c`
- **验证方式**：同一录包话题，`motor_state` 13→1；反汇编确认 `Motor_Clear_err` 与 `Motor_ENABLE`
  四对相邻调用。
- **日期**：2026-11-20

## 39. 构建只重新链接 ELF，`sentinel_fw.bin` 不刷新，用它比对 flash 会误判

- **现象**：改完固件、`cmake --build` 成功，烧录后行为像"新代码没进去"。
  用 `sentinel_fw.bin` 与 OpenOCD 导出的 flash 比对，报不一致且长度对不上。
- **根因**：CMake 目标只产出 ELF，`.bin` 是上次构建留下的**陈旧文件**（本次 mtime 停在 17:27）。
  ELF 导出长度 0x1d820，旧 bin 为 0x1d7b8，误判为"没烧进去"。
- **修正**：判断运行镜像一律用 `sentinel_fw.elf` 现导出：
  `arm-none-eabi-objcopy -O binary sentinel_fw.elf /tmp/from_elf.bin` 再与 flash 比对；
  需要 `.bin` 时显式重新 `objcopy`。
- **涉及文件**：`stm32_ws/sentinel/gcc/CMakeLists.txt`
- **验证方式**：`openocd -c "init; halt; dump_image ...; resume"` 导出 flash，
  与 ELF 导出逐字节一致（0 差异），且有效长度 0x1d820。
- **日期**：2026-11-20

## 40. 残留 `slam_toolbox` 让 `/map` 出现两条交替流（表现为"建图漂移"）

- **现象**：`move_1700` 里 `/map` 每 0.5 s 在两组尺寸间交替（旧图 253×187 与新图
  114×178→339×353 各自独立增长），`global_costmap` 的 StaticLayer 反复 Resize，
  RViz 里地图像在漂/重影。
- **根因**：上一轮停栈遗留的 `slam_toolbox` 装在 `/opt/ros/humble/lib/` 下，
  **不在 `$WS/install/`**，停栈脚本没杀到；下一轮起栈后两个实例同时往 `/map` 发图。
  包内证据：t=0 第一帧就是 253×187，而本包内的 slam_toolbox 才刚启动。
- **修正**：`kill_nav_stack.sh` / `stop_nav_safe.sh` 补 `[s]lam_toolbox`、
  `[p]ointcloud_to_laserscan`、`[l]ifecycle_manager` 三个进程名兜底，残留检查同步覆盖。
- **涉及文件**：`ros_ws/tools/kill_nav_stack.sh`、`ros_ws/tools/stop_nav_safe.sh`
- **验证方式**：起栈后 `ros2 topic info /map -v` 只有 1 个 publisher；
  `nav_fix2_1730`、`nav_fix3_1747`、`map_1802` 的 `/map` 均为单流。
- **日期**：2026-11-21

## 41. 导航走弧线/镜像：`gimbal_yaw` 帧倒置 + 云台角被算两次

- **现象**：模式 4 给目标点后车朝目标的反方向/镜像方向走（两轮实测 −102°、−104°，
  目标方位约 +16°/−11°），路径点数只增不减，最终撞墙或报"起点在障碍里"。
- **根因（两层）**：
  1. CAD 链 `base_footprint→base_link rpy(90,0,90)` + `base_link→gimbal_big_yaw
     rpy(90,0,0)+关节`，使 `gimbal_yaw` 的 z 轴 = (0,0,−1)（倒置）。`fake_vel_transform`
     按"z 朝上"发布 `Rz(−ψ)`，虚拟帧实际以约 2× 慢扫角速度旋转，控制器把目标 y 镜像
     （目标 +27° 被当成 −27°）。
  2. bridge 的 `gimbal_yaw_sign` 改为 −1 后 `/joint_states` 的关节角 = 物理逆时针角，
     而 `cmd_vel_to_unified` 仍是 `frame_yaw − 关节角`，与 fake 变换叠加后净旋转 ≈ −2·关节角。
- **修正**：
  - URDF `gimbal_yaw_fixed_joint` 加 `rpy="π 0 0"` 把 `gimbal_yaw` 摆正；
  - `fake_vel_transform` 增加 `base_z_up_` 自动判向（正立帧用母工程原符号，倒置帧自动取反）；
  - `cmd_vel_to_unified` 的 CRUISE 换算改为 `yaw = cruise_frame_yaw(+90°) + 关节角`
    （HOLD 仍用 `frame_yaw=−135°`）。
- **涉及文件**：`ros_ws/src/sentry_description/urdf/sentry_2026_full.urdf`、
  `ros_ws/src/sentry_navigation/fake_vel_transform/`、
  `ros_ws/src/sentry_hardware/usb_bridge/usb_bridge/cmd_vel_to_unified.py`
- **验证方式**：TF 链复合虚拟帧速率 34°/s → 0.88°/s；离线回放
  `ros_ws/tools/nav_replay_check.py` 方向误差中位 148° → 8.5°；实车 `nav_fix3_1747`
  四目标全部到达（停稳距 0.085–0.118 m、路程/直线 1.01）。
- **日期**：2026-11-21

## 42. 分析脚本混用纳秒/秒时间戳，误判"底盘完全没动"

- **现象**：脚本输出让我判断 `nav_fix2_1730` 里底盘完全没有平移，实际车平移 1.02 m 后撞墙。
- **根因**：脚本中 `/goal_pose` 的时间戳用纳秒整数，`odom→base_footprint` 存的是秒；
  `min(..., key=lambda v: abs(v[0] - (tg+dt)))` 两者差 9 个数量级，永远返回列表第一帧。
- **修正**：所有时间统一成秒再比较；判读位姿前先打印首末样本自检。
- **验证方式**：同一包 `odom→base_footprint` 首末 (−0.027,0.039) → (−0.292,−0.999)，
  与 `/odometry` 位移一致。
- **日期**：2026-11-21

## 43. 建图 2D 地图与先验 PCD 存在 0.2–0.4 m 局部偏差（观察项）

- **现象**：`map_1802` 建图后，2D 地图的墙与同趟 PCD 的墙平行但局部错开 0.2–0.4 m；
  地图占用格到最近 PCD 点中位约 65 cm，互相关无稳定平移解。
- **根因（推断）**：`use_scan_matching=false`，地图由 `obstacle_scan` 按 LIO 位姿直接栅格化，
  0.375 rad/s 慢扫下单帧转 1.9°，墙被抹厚/偏移；PCD 由 point_lio 用 IMU 逐点去畸变，更锐。
- **处置**：先验图模式下留意静态代价地图与实墙是否偏移；若明显，可关慢扫重扫，
  或评估打开 `use_scan_matching` 后重测。
- **涉及文件**：`pb2025_nav_bringup/config/reality/nav2_params.yaml`（slam_toolbox 段）、建图产物
- **日期**：2026-11-21

## 44. referee_serial_bridge 与底盘 CDC 抢 `/dev/ttyACM0`，底盘帧率塌到 ~7 帧/s

- **现象**：起全栈后 `/usb_bridge/state` 反复 link timeout、底盘遥测 rx 只有 ~7 帧/s，
  探针门禁报"未收到 /odometry"；只起 `usb_bridge` 时一切正常（~260 帧/s）。
- **根因**：`sentry.launch.py` 的 `referee_device` 默认 `/dev/ttyACM0`，与底盘串口相同，
  两个读者分抢同一字节流；launch 的 `enable_referee` 描述里本就写了这个冲突。
- **修正**：手动调参/回放用 `enable_referee:=false`；确实要裁判时显式
  `referee_device:=/dev/ttyACM1`。
- **涉及文件**：`ros_ws/src/sentry_bringup/launch/sentry.launch.py`
- **验证方式**：关裁判后 rx ~260 帧/s、无 link timeout；开启时 ~7 帧/s。
- **日期**：2026-11-22

## 45. gicp 锚点偏 0.2–2.8 m：规划失败/目标被取消，需起始位姿门槛 + `/initialpose`

- **现象**：起栈后 `map→base_footprint` 的起始位姿偏离基准起点 0.2–2.8 m。轻则规划器
  `Could not generate path`（车停在半路），重则 `localization_supervisor` 判 DEGRADED 取消目标；
  还可能表现为 `/odometry` 在走而 map 位姿几乎不动（gicp 把运动抵消）。
- **根因**：LIO odom 原点随起步姿态/位置变化，gicp 在窄走廊里可能锁到错误最小解；
  增量修正超过 0.30 m / 0.20 rad 会被拒绝，DEGRADED 后要等全局重定位（约 30 s）。
- **修正**：起栈后先量起始 map 位姿与基准起点 (0.03,−0.23) 的偏差；>0.15–0.20 m 就发
  `/initialpose`（small_gicp 会校验），仍不收敛则中止并人工摆车；实车 A/B 脚本已内置此门槛。
- **验证方式**：偏差 0.19→0.12 m 后目标一次成功；未校正的 1.1 m / 2.8 m 案例均失败。
- **日期**：2026-11-23

## 46. 回放的 jitter（抖动）是"相邻规划重锚定"，不是车体抖动

- **现象**：相同参数下 jitter p90 0.18–0.23 m，易被当作车体抖动；换更快的参数时抖动反而变大。
- **根因**：`metrics.jitter` 取相邻两条 plan 在后一条 plan 时刻车体坐标系下的横向差；每次重规划
  都把路径锚定到已前进的新位姿，差值随两次规划间的位移增长（实测 corr +0.93）。实车还叠加
  LIO 位姿噪声。
- **修正**：评判平滑度改用弯道横偏（对 plan）/指令加速度；jitter 只用于同速、同路径对比。
- **涉及文件**：`ros_ws/tools/replay/metrics.py`
- **日期**：2026-11-22

## 47. 遥控在位即停栈；接管后云台停在慢扫角，roll 抬起跟随时会追角抖动

- **现象**：起栈/发目标后不久守卫停栈（操作手并未动摇杆）；接管后 roll 抬起状态下遥控驾驶时
  车抖、前进方向"跟头走"。
- **根因**：固件 0x04/0x20 只要 SBUS 帧新鲜（≤100 ms）就判遥控接管，不看摇杆是否动作。
  CRUISE 慢扫 3.14 rad/s，停栈时大 yaw 停在任意角（实测 155°）；roll 抬起时底盘行为是
  `CHASSIS_FOLLOW_GIMBAL_YAW`（1 kHz、Kp=25 的 joint-nulling 环），会持续追这个误差；
  收 roll 后走 YAW_HOLD、跟随环被清零 → 抖动消失。
- **修正/操作**：跑 A/B 期间发射端断电；接管后若要带 roll 驾驶，先用遥控把大 yaw 转回车体正前
  （joint≈0），或先收 roll 再驾驶。
- **验证方式**：`/chassis/state.mode` 为 1（FOLLOW）时轮速 13 s 内方向翻转 11 次；
  收 roll 后抖动消失；上位机 fake 帧/URDF/gimbal_yaw 偏置均未改动。
- **日期**：2026-11-22/23

## 48. 回放 plant 必须补减速度上限，否则复现不了实车"刹不住"

- **现象**：阶段 54 的贴墙失败在虚拟回放里复现不了（回放规划间距 0.39 m，实车 0.10 m）。
- **根因**：`plant_v14` 没有减速度上限（实车开环实测 0.9–1.1 m/s²），latency 只有 0.05 s。
- **修正**：`kinematic_sim.py` 新增 `accel_limit/decel_limit`；`plant_brake1122.json` 取
  decel 1.1、latency 0.15、lag_tau 0.2。注意回放的车横向仍是理想的，复现不了实车那 0.4 m 偏航外扩。
- **涉及文件**：`ros_ws/tools/replay/kinematic_sim.py`、`plant_brake1122.json`
- **日期**：2026-11-22

## 49. TF 链与里程计不一致（3 m 级）导致打分数据作废

- **现象**：某轮实车回放包的末尾 `/odometry` 在 (−0.09,−0.32)，而 `TF odom→base_footprint`
  在 (3.06,−1.24)；`/plan` 起点与 TF 位姿差约 3 m；打分工具算出横偏 2.4 m、终点 3.2 m。
- **根因**：起栈初期 TF 树一度断开（日志 `Tf has two or more unconnected trees`、
  `Invalid frame ID "odom"`），TF 链与 LIO 里程计未一致；参数本身无关（该轮只改了 smoother）。
- **修正**：起栈后新增预检——`/odometry` 位置与 `TF odom→base_footprint` 位置差 ≤0.3 m
  才发目标（正常轮实测 0.11 m）；不一致则停栈重启。
- **涉及文件**：`tools/replay/run_variant.py` 之外的实车流程；怀疑 `map→odom`/`odom→base`
  的发布时序与多源。
- **验证方式**：基线/CB1 两轮 `/odometry` 与 TF 位置一致（0.17 vs 0.17），打分为正常值。
- **日期**：2026-11-23

## 50. 打分表"过弯平滑/起步加速度"逐样本求导会被指令台阶放大

- **现象**：item5 算出 4.05 rad/s²、item13 算出 11.55 m/s²，与实测车身 jerk（P95 3.49）
  和 smoother 的 1.5 m/s² 上限不符；同一参数不同轮次差 3–5 倍。
- **根因**：`/cmd_vel` 是台阶式更新（同一值连续 3–4 帧后跳变），逐样本差分的 dt 只有几毫秒，
  台阶被放大成尖峰。
- **修正**：`nav_score.py` 先重采样到 0.1 s 网格再做斜率（item5/item13）；基线分从 59.5 修正到 64.6。
- **涉及文件**：`ros_ws/tools/nav_tune/nav_score.py`
- **日期**：2026-11-23

## 51. 固定位置的 "有指令不动" 卡顿（**已修订：doctor.py 误报，车本来在动**）

> **2026-11-23 修订**：原"系统性卡顿"结论作废。原因是 `doctor.py` 的判据漏了 `abs()`。
> 补上后 6 个阶段 60 包全部 0 段。原记录保留在下方。

- **原现象**：基线、CB1、S2 的每一轮在 (3.5–3.9, −0.2…−0.4) 或 (2.9,−1.4) 出现 1.7–3.4 s
  的"有指令但不动"（doctor WARN）；参数变化只改变时长，不消除。
- **真根因**：`tools/nav_tune/doctor.py` 的判据
  `math.hypot(vx,vy) > 0.20 and o[4] < 0.05 and o[5] < 0.05` **缺 `abs()`**——
  `vx`、`vy` 同时为负（本车返程等方向很常见）时条件成立，而车实际在动
  （同一时刻 TF 速度 0.48–0.51 m/s、odom 窗口位置在变）。
- **修正**：判据改为 `abs(o[4]) < 0.05 and abs(o[5]) < 0.05`（`doctor.py:118`）。
- **涉及文件**：`ros_ws/tools/nav_tune/doctor.py`
- **验证方式**：baseline/cb1/s2c 共 6 个阶段 60 包复跑，卡顿段全部为 0；原报的
  1.7/1.9/2.3/3.4 s 全部消失。
- **日期**：2026-11-23

## 52. 抬 roll 后大 yaw 停在错误角度（**状态：未解决；2026-11-23 的修复已回滚**）

> **2026-11-23 回滚**：本条根因（IMU/编码器累计角 1.6% 标度差）与修复**存疑**，已按用户要求烧回
> 修复前的固件（与备份逐字节一致）。问题现象仍存在、根因未定案。下面的修复记录仅作历史参考。

- **现象**：遥控抬 roll 后大 yaw 停偏（2026-11-23 实测关节 −80.5°，离朝前 81°），
  前进方向与头朝向不符；断电/复位/重烧后消失，跑过导航（慢扫累计）后必再出现。
- **根因**：`chassis_yaw = HWT906 连续 yaw − 编码器解缠角`。两者是两条独立累计器，
  标度差 1.6%（25 s 慢扫：编码器 −4500.6° vs IMU +4575.4°，比值 0.984；两次 DAP 快照
  间头转 75.6° 时 chassis_yaw 变 0.84°）。一轮导航累计约 72°、一天约 29 rad。
  抬 roll 时跟随原点把该漂移值直接当世界角目标；GYRO 环用 `rad_format` 比误差，
  318 圈被折叠成 0.4° → PID 认为到位，保持错姿态。
- **修正**：两处 `chassis_yaw = rad_format(absolute − rad_format(relative))`；前馈差分
  `rad_format(target − last)`。详见 [`gimbal_yaw_target.md`](gimbal_yaw_target.md)。
- **涉及文件**：`stm32_ws/sentinel/User/APP/gimbal_task.c`、
  `stm32_ws/sentinel/User/APP_Support/gimbal/gimbal_behaviour.c`
- **验证方式**：烧录后先慢扫累计约 9700°，再抬 roll → `raw − FWD = −0.56°`（回朝前；
  同累计量下旧固件偏 ~155° 量级）；导航态慢扫 −177.8 vs −177.7 °/s（新旧一致）；
  DAP 抓取 `gimbal_control` 快照对照（`~/bags/r61_diag/`）。
- **日期**：2026-11-23

## 53. 锚点门槛参考点过时，正常摆放被判超差废轮

- **现象**：阶段 61 第一轮起栈后 `start pose dev 0.27 m → initialpose 后 0.24 m →
  ANCHOR STILL OFF -> ABORT`，车没动、本轮作废。
- **根因**：脚本的参考点 `(0.03, −0.23)` 与所有历史成功起点（实测约 `(−0.05, −0.05)`）
  相差 0.19–0.24 m，正常摆放永远擦线/超差。
- **修正**：参考点改为 `(−0.05, −0.05)`，阈值仍 0.20 m（仍能拦住 1.3 m 级真错位）。
- **涉及文件**：`ros_ws/tools/nav_tune/nav_round.sh`（原 `/tmp` 脚本已废弃）
- **验证方式**：baseline/cb1/s2c 三包首帧对参考点偏差 ≤0.056 m；新脚本两轮实车
  `dev 0.01–0.04 m` 直接通过。
- **日期**：2026-11-23

## 54. 录包 TF 稀疏（2.9 / 1.7 Hz），轨迹类指标算出伪值

- **现象**：`s2c_1123_b` 的 `/tf` 只录到 61 帧/25 s（2.9 Hz），i7 算出 2.85 m 伪横偏；
  `r61_base2_b` 216 帧/125 s（1.7 Hz），整包不可用。
- **根因**：录包期间 `/tf` 丢帧（CPU/写盘压力），录制结束没人检查，分析时才发现。
- **修正**：每轮录完检查 **TF odom→base ≥10 Hz 且 ≥200 帧**，不达标判该包不可用；
  已写进 `nav_round.sh` 的 TF gate（返回码非 0）。
- **涉及文件**：`ros_ws/tools/nav_tune/nav_round.sh`
- **验证方式**：`r61_base_a/b` 552/526 帧、20.0 Hz 通过；`r61_base2_b` 被 gate 判不可用。
- **补充（2026-11-23）**：该现象多发于**每次起栈的第一遍（a 包）**：`r62_p2b_B_a` 2.8 Hz、
  `r62_p3_B_a` 6.4 Hz，而同次起栈的 b 包均 20 Hz。处置：同一配置下**至少保留一包可用**，
  不足则重跑该配置。
- **日期**：2026-11-23

## 55. bt_navigator goal 响应超时 → 目标没进 BT，车"不回来"

- **现象**：脚本发回程目标后车停在远点不动；日志
  `bt_navigator.rclcpp_action: Failed to send goal response ... (timeout)`，
  之后无 `Received a goal`；脚本这边看起来"发过了"。
- **根因**：`ros2 action send_goal ... | tail` 的客户端未及时消费服务端响应，服务端发响应
  超时；目标没有进入行为树，车自然不动。
- **修正**：改用 `tools/nav_tune/send_goal.py`（rclpy 客户端）：goal 响应超时判定"未送达"
  并**安全重发**（服务端日志无 `Received a goal`，不会产生重复目标）；goal 已接受但结果
  超时则**不重发**，避免重复执行。
- **涉及文件**：`ros_ws/tools/nav_tune/send_goal.py`、`nav_round.sh`
- **补充（2026-11-23）**：客户端原来的 `SEND_TIMEOUT=30 s` 会在响应丢失时**白等 30 s** 才重发
  （实测起栈→首目标被拖到 51 s）；已降为 **8 s**（响应正常 ~0.1–1 s）。另加 **ABORTED 后
  6 s 安全重试一次**（目标已结束，不产生重复；用于幽灵致命格导致的规划中止）。
- **验证方式**：修复后起栈→首目标 16 s；`Failed to send goal response` 出现 0 次时直接通过。
- **日期**：2026-11-23

## 56. 导航参数 A/B 被"速度正反馈"污染（同参数轮间 i3 0.50–0.63 m/s）

- **现象**：同参数（S2）、同路线，一天的实车轮次里 i3 在 0.50–0.63 m/s 间跳、指令峰 0.75–1.34 m/s；
  i5/i6/i7 跟着速度变，参数 A/B 的差异被淹没（R1/R2 直接看原始分都会误判）。
- **根因**：`pb_omni_pid_pursuit_controller` 的前瞻 `clamp(实速×0.6, 0.35, 1.0)`，线速度输出 ∝ 前瞻
  → 正反馈：起跑初值不同即锁定不同速度档。实测速度链（`r61_s2diag`）：控制器输出 ≈ `/cmd_vel`
  （smoother 非瓶颈）、里程计 twist = 位姿差分（LIO 速度可信）→ 差异来自控制器自身。
  相关系数：速度–i5 +0.59、速度–i6 +0.54、速度–i7 +0.39。
- **处置**：参数 A/B 一律**按同速度带对照**（阶段 61 的 R1/R2 均据此否决）；报告里同时给用时代价。
  要彻底消除需固定前瞻或统一限速，属新机制，需单独评估。
- **涉及文件**：`ros_ws/src/sentry_navigation/pb_omni_pid_pursuit_controller/src/omni_pid_pursuit_controller.cpp`
  （`getLookAheadDistance` / `applyCurvatureLimitation`）
- **验证方式**：8 个实车包的速度链三段对比 + 相关分析；`docs/execution_and_corner_tuning.md` §7.5
- **日期**：2026-11-23

## 57. 起栈后底盘自己转一个角度（auto_nav_ready 的 FOLLOW 中间态）

- **现象**：每次起栈、roll 抬起后，底盘会在 1 s 内转一个角度（大小随头部/底盘夹角变化）。
- **根因**：`cmd_vel_to_unified._nav_ready_step()` 抬 roll 后先设 `host_mode = FOLLOW`、等
  `ready_buffer_s = 1.0 s` 再切 `CRUISE`。固件把 **FOLLOW + roll 抬起** 映射为
  `CHASSIS_FOLLOW_GIMBAL_YAW`（`chassis_behaviour.c:76-80`），这 1 s 内底盘跟随环把底盘转到与
  头部对齐；切 CRUISE 后航向纠偏被强制关闭，角度就保留下来。
- **影响**：破坏实车 A/B 的"固定初始朝向"；修复前（yaw 漂移 bug 在时）会转几十度。
- **处置**：曾试把中间态改 `HOST_MODE_STOP`（底盘 NO_MOVE）并验证起栈不转，但按用户要求
  **已回滚为 FOLLOW**（2026-11-23，固件问题未解决前不改起栈流程）。后续若要改，改这一行即可。
- **涉及文件**：`ros_ws/src/sentry_hardware/usb_bridge/usb_bridge/cmd_vel_to_unified.py`
- **验证方式**：起栈瞬间 `/chassis/state` 的 wz / TF base yaw 前后对比
- **日期**：2026-11-23

## 58. 起栈时定位无法收敛：修正量 0.35 m 被各向同性门限拒 → 全局重定位锚错

- **现象**：起栈后锚点门槛轮询 40 s 不收敛（TF `map→base` 在 1.4–1.8 m 间跳），偶尔 TF 直接消失；
  手动初值其实通过了（inlier 0.91），但后续跟踪的修正 ~0.35 m、inlier 0.95–0.97 却 `converged=0`，
  被 `max_correction_trans 0.30` 拒绝，连续 6 次进 DEGRADED，之后全局重定位在重复走廊里**锚到
  1.5 m 外的相似位置**。传感器与 LIO 健康（点云 20 Hz、TF 105 Hz、静止时 LIO 漂 ~0.003 m/s）。
- **根因**：验收是**各向同性**的——走廊纵向的偏差属弱观测方向，修正量大不代表配准错；一刀切
  拒绝反而触发更坏的全局重定位。参考东北大学 TDT：白化后**弱方向不限/强方向才限**，初始化要求
  **位移 ≥3 m** 才可信，重定位用 Scan Context 描述子而非均匀网格初值。
- **处置（进行中）**：见 `docs/localization_robustness_plan.md`（P0 回放台、P1 observability shadow
  已由另一路 agent 落地，编译通过）；导航 A/B 侧用锚点门槛 + 重试兜底。
- **涉及文件**：`ros_ws/src/sentry_localization/small_gicp_relocalization/`、
  `sentry_localization_bringup/config/small_gicp.yaml`、`ros_ws/tools/loc/`
- **验证方式**：定位回放台场景 S1（静止起点）复现 + `loc_scorecard.py` 指标对比
- **日期**：2026-11-23

## 59. i5（过弯平滑 P95|dω/dt|）在本车是空转指标：CRUISE 下 ω 指令到不了底盘

- **现象**：i5 常年 1.6–2.1 波动，与速度带相关；调 `rotation_kp/kd`、`v_angular_max`、
  smoother 角加速度只让 i5 数字变化，实车运动无任何改变。
- **根因**（三源核实）：
  1. `usb_bridge/cmd_vel_to_unified.py:528-534`：CRUISE 且 `gimbal_spin_rate≠0` 时 `wz` 被整个
     覆盖为云台慢扫转速，"路径自己的 wz 不下发"；
  2. 录包 `/unified_cmd.wz_mdeg_s` 全程恒为 179910 mdeg/s（=3.14 rad/s 慢扫），
     而控制器 `/cmd_vel_controller` 原始 ω 有 44.9% 样本顶在 0.8 上限、每 33 ms 整幅 ±1.6 反转；
  3. 固件 `legacy_proto.h:90`："4 CRUISE：底盘 YAW_HOLD 只平移"；
     `chassis_control.c:433-450` 在 CRUISE 下航向控制直接 `return 0.0f`。
  实测：移动样本 `|行驶方向 − 底盘朝向|` 中位 89°、P95 172°，底盘实际角速度 P95 仅 0.32 rad/s。
- **修正**：`nav_score.py` 把 i5 标 N/A（权重 0），新增 **i20 过弯段速度 p50**（权重 9），
  并新增 `tools/nav_tune/segment_time.py` 过弯秒表（弧长投影、弯区间固定取自参考包）。
- **验证方式**：同参数下 i5 随机波动而不影响过弯秒表；旋转类参数 A/B 结果全部落回噪声带。
- **日期**：2026-11-24

## 60. 手动初值用 `gimbal_yaw` 合成 → 种子被云台关节角拧 ~95°，起跑滑位/撞车

- **现象**：起跑锚点反复落在 0.6–2.7 m 外且朝向差 85–100°；一次带 28° 朝向误差通过
  位置门后上路撞车。回放里"正确的"手动初值也稳定偏离 1.2–1.7 m。
- **根因**：`small_gicp_relocalization.cpp` 的 `initialPoseCallback` 用
  `lookupTransform(robot_base_frame_, …)` 合成 `T_map_odom`，而配置 `robot_base_frame: gimbal_yaw`；
  `gimbal_yaw` 挂在 `gimbal_big_yaw`（导航慢扫 3.14 rad/s）之下，相对 odom 的 yaw 是时变的。
  诊断日志实测 `T_base_odom yaw = −94.55° → −97.56°`。
- **修正**：改用 `base_frame_`（`base_footprint`，时间不变）合成：
  `T_map_odom = T_map_base_footprint · T_base_footprint_odom`。
- **验证方式**：回放 S6 `T_base_odom yaw` 由 −94.55° 变为 −6.71°，手动初值 inlier 1.00 被接受；
  实车锚点 dev 0.09 m / 朝向 0.08 rad。详见 `docs/localization_startup_fix.md`。
- **日期**：2026-11-24

## 61. 手动初值只当种子会锁死局部极小：需要"贴近初值"验收 + 启动保持

- **现象**：关闭全部验收（对齐北极熊"全接受"）后，0.5 rad 朝向错的位姿被直接接受并上路；
  恢复 `max_correction` 后又出现"初值 inlier 0.93 但 converged=0 被拒、错锚留在原地"。
- **根因**：① 手动初值只被当作 GICP 种子，注册落点若在 0.7–1.7 m 外仍按 inlier 接受为新锚点，
  之后指向真值的修正全被 0.30 m 闸门拒掉 → 连续拒绝 → DEGRADED；② 手动初值分支要求
  `converged`，与连续跟踪路径的 `converged || inlier ≥ recovery` 不一致。
- **修正**：手动初值分支与连续路径同判据；再加"注册必须贴近初值"
  （`init_max_shift 0.60 m / 0.25 rad`）；通过后**锚点取用户位姿**；随后启动保持
  （1.5 m / 8 s 内只接受 ≤0.12 m）。关掉 `max_correction_yaw` 的做法已回退。
- **验证方式**：回放 S5（偏 0.5 m）被拒且系统 PASS；S6（贴近真值）接受并走完启动保持；
  修复前 S5b 为 FAIL（DEGRADED 23 帧、连续拒绝 20）。
- **日期**：2026-11-24

## 62. 过弯时间是"安全余量"的直接兑换：膨胀 0.55 吃掉 10 cm 墙距，叠加提速会撞

- **现象**：`inflation 0.55` 把过弯拉到 3.40 s/腿（−10%）、路径 −5%，但车心到墙最小间距
  从 0.46–0.49 m 降到 **0.36–0.40 m**（车体外接圆半径 0.386 m）；再叠加 `speed_scale 1.7`
  的组合轮出现 **车体中心格致命 1 帧**（医生判 FAIL）。
- **根因**：CRUISE 下底盘航向不受控，窄口里车体可能以任意角度进入；代价地图按内切半径判定
  不会报警，但外接圆已经越过。
- **修正/结论**：过弯安全判据应改成"车心到墙 ≥ 外接圆 0.386 m + 余量"（本文档实测以 0.42 m 为门）；
  `0.62` 是这条曲线上的拐点（墙距回到 0.47–0.50 m、0.12 m 致命格 0）；`1.04/3.0` 居中配置
  墙距最好（p50 0.90 m）但过弯时间与基线持平。
- **验证方式**：`tools/nav_tune/scan_score.py` 与 2D 地图占用格独立量墙距；
  `doctor.py --contact-radius 0.12` 判车心致命格。
- **日期**：2026-11-24

## 63. 电池随时间衰减会污染跨时间 A/B（直道速度 0.68→0.49）

- **现象**：同一晚上 00:28→02:16 的四次实车运行，直道速度 p50 单调下滑 0.68→0.61→0.56→0.49，
  弯道速度却略升；按 i3 比较会把后跑的配置全部判为"更慢"。
- **根因**：电池电压下降导致底盘实际出力下降，与参数无关。
- **修正**：跨轮比较只用**同轮 a/b** 或**过弯秒表/弯内横偏**等与速度带弱相关的指标；
  严格的 A/B 应"基线↔候选背靠背交错跑"（需要额外的起栈/重参数）。
- **验证方式**：直道/弯道速度分开统计的斜率对比（本文数据）。
- **日期**：2026-11-24

## 64. BT 里 `SmoothPath` 放在 PipelineSequence 中只平滑一次（每条腿）

- **现象**：接入 SimpleSmoother 后日志只有 4 次 `Received a path to smooth`（每条腿 1 次），
  而规划器 2.2 Hz 重规划；整条腿跟的是开局旧路径，i3 −17%。
- **根因**：`SmoothPath` 与 `ComputePathToPose` 同级放在 `PipelineSequence` 下，
  BT action 节点成功后不再重发；必须与规划器一起放进 `RateController` 的 `Sequence` 内。
- **修正**：`<RateController hz="3"><Sequence><ComputePathToPose/><SmoothPath/></Sequence></RateController>`。
  但实测（C1b）即使按 3 Hz 平滑，SimpleSmoother 会把尖角摊成弧、曲率 >0.7 的弧长变长，
  控制器减速更久、整趟更慢（i3 0.655→0.509）→ **路径平滑这条路否决**。
- **验证方式**：日志平滑请求次数、i3、过弯秒表。
- **日期**：2026-11-24
