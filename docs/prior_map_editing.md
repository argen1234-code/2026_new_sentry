# 先验地图（2D PGM + 3D PCD）修改与接入经验

> 适用工程：`2026_new_sentry`
> 日期：2026-12-25
> 场景：新建干净先验图后，手工清理隧道/通道障碍，重新接入重定位与导航栈。

## 0. 总原则

1. **原始图只读，派生图编辑**：永远保留 `*_raw.*` / 建图原始输出，只修改 `*_edit.*`。
2. **2D 管规划，3D 管定位**：
   - 2D PGM/YAML：Nav2 静态层、全局规划、局部静态层；
   - 3D PCD：small_gicp 先验匹配定位；
   - 实时 `/terrain_map` / `/terrain_map_ext` 由 `IntensityVoxelLayer` 单独过滤。
3. **改完必须验证四件事**：
   - `map_server` 加载尺寸/分辨率/原点正确；
   - small_gicp 加载点数正确；
   - 全局规划器能生成路径；
   - 隧道区域全局/局部代价地图内没有意外 lethal/inscribed 格。
4. **所有地图语义（洞口触发区、中心线、过滤区）都在 2D map 坐标系维护**，不要标在 3D PCD 里。

## 1. 建图输出与备份

建图入口：

```bash
ros2 launch sentry_bringup full_localization.launch.py slam:=true run:=map_test_scene
```

建图结束后按一次 `Ctrl-C`，脚本自动收尾并生成：

```text
~/2026_new_sentry/maps/<run>.pgm
~/2026_new_sentry/maps/<run>.yaml
~/2026_new_sentry/maps/<run>.pcd          原始 PCD
~/2026_new_sentry/maps/<run>_prior.pcd    0.1m 降采样先验 PCD
~/bags/<run>/                             建图录包
```

历史地图放在 `~/2026_new_sentry/maps`；接入工程的目录：

```text
ros_ws/src/sentry_navigation/pb2025_nav_bringup/map/reality/
ros_ws/src/sentry_navigation/pb2025_nav_bringup/pcd/reality/
```

## 2. 2D 先验地图修改

### 2.1 建立 raw/edit 副本

```bash
cd ~/2026_new_sentry/ros_ws/src/sentry_navigation/pb2025_nav_bringup/map/reality

cp -n map_test_scene.pgm map_test_scene_raw.pgm
cp -n map_test_scene.yaml map_test_scene_raw.yaml
cp map_test_scene.pgm map_test_scene_edit.pgm
cp map_test_scene.yaml map_test_scene_edit.yaml

sed -i 's/^image:.*/image: map_test_scene_raw.pgm/' map_test_scene_raw.yaml
sed -i 's/^image:.*/image: map_test_scene_edit.pgm/' map_test_scene_edit.yaml
```

### 2.2 PGM 约定

```text
0    = occupied / 障碍（黑）
205  = unknown / 未知（灰）
254  = free / 可通行（白）
```

- 不缩放、不裁剪、不改宽高；
- 如果要裁剪/平移，必须同步改 YAML 的 `origin`；
- 不要改 `resolution`、`origin`、`negate` 等元数据，除非明确知道影响。

### 2.3 使用 2D 编辑器

工具：

```bash
cd ~/2026_new_sentry/ros_ws/src/sentry_navigation/pb2025_nav_bringup/map/reality
python3 ~/2026_new_sentry/ros_ws/tools/map_edit/map_edit_gui.py \
  --pgm map_test_scene_edit.pgm --yaml map_test_scene_edit.yaml
```

功能：

- `Free 254` / `Occupied 0` / `Unknown 205`
- `Brush` / `Rect` 两种工具；
- 状态栏显示 map 坐标 `(x, y)`、行列、当前值；
- `Undo` / `Save` / `Reload`；
- `Zoom +/-`。

保存后校验：

```bash
python3 - <<'PY'
import yaml, numpy as np
from PIL import Image
m = yaml.safe_load(open('map_test_scene_edit.yaml'))
img = np.array(Image.open('map_test_scene_edit.pgm'))
vals, counts = np.unique(img, return_counts=True)
print('shape', img.shape)
print('resolution', m['resolution'], 'origin', m['origin'])
print('values', dict(zip(vals.tolist(), counts.tolist())))
print('changed', int((img != np.array(Image.open('map_test_scene_raw.pgm'))).sum()))
PY
```

注意：

- 只允许出现 `0/205/254`（或原图已有合法值）；
- 检查改动统计是否符合预期；
- 检查通道净空：车体 footprint 中心到障碍必须大于 **footprint 内切半径 0.273 m + 余量**，否则膨胀层会把路径/起点标成 `99`（inscribed/lethal），ThetaStar 会拒绝规划。

## 3. 3D 先验 PCD 修改

### 3.1 建立 raw/edit 副本

```bash
cd ~/2026_new_sentry/ros_ws/src/sentry_navigation/pb2025_nav_bringup/pcd/reality

cp -n map_test_scene.pcd map_test_scene_raw.pcd
cp map_test_scene.pcd map_test_scene_edit.pcd
```

### 3.2 使用 PCD 编辑器

工具：

```bash
cd ~/2026_new_sentry/ros_ws/src/sentry_navigation/pb2025_nav_bringup/pcd/reality
python3 ~/2026_new_sentry/ros_ws/tools/map_edit/pcd_edit_gui.py \
  --pcd map_test_scene_edit.pcd \
  --xmin -5.64 --xmax 7.71 --ymin -6.93 --ymax 14.12 --scale 2
```

操作：

1. 左键拖矩形选择 XY 区域；
2. 填 `Z min` / `Z max`；
3. 点 `Delete selected` 删除矩形+高度范围内的点；
4. `Undo` 可撤销；
5. `Save` 写回 `binary_compressed` PCD。

典型删除规则：

```text
清理洞内非地面障碍：Z min = -0.05, Z max = 99
只清理高处顶棚/离群点：Z min = 3.0, Z max = 99
```

原则：

- 不做平移/旋转/缩放，不改变点云坐标系；
- 保持 `FIELDS/SIZE/TYPE/COUNT` 字段结构；
- 只改 `*_edit.pcd`，`*_raw.pcd` 不动。

### 3.3 PCD 校验

```bash
pcl_convert_pcd_ascii_binary map_test_scene_edit.pcd /tmp/edit_check.pcd 0
```

检查：

- 点数小于 raw，减少量来自预期 ROI；
- 坐标范围、地面 z 保留正常；
- 用 `pcl_viewer map_test_scene_edit.pcd` 做 3D 目视检查；
- 保存格式为 `binary_compressed`。

## 4. 接入 `map_profiles.yaml`

编辑后切换：

```yaml
maps:
  map_test_scene:
    map_yaml: map/reality/map_test_scene_edit.yaml
    prior_pcd: pcd/reality/map_test_scene_edit.pcd
    ref_x: 0.0595        # 从建图录包起点 TF/odom 提取
    ref_y: 0.0419
    ref_yaw: 0.0815
    gx: ...
    gy: ...
    yaw_out: ...
    bx: ...
    by: ...
    yaw_back: ...
```

注意：

- 新地图的 `ref_x/ref_y/ref_yaw` 必须从这次建图起点提取，不能沿用旧图；
- 旧图清理后旧 profile 不能再用；
- 重建：

```bash
cd ~/2026_new_sentry/ros_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select pb2025_nav_bringup sentry_bringup
```

- `nav2_params.yaml` 等 YAML 在 install 中多为软链接，改完重启栈即可；launch 文件如为拷贝，改完必须重新 build 对应包。

## 5. 隧道语义配置

### 5.1 标记触发区域（2D map 坐标）

使用：

```bash
python3 ~/2026_new_sentry/ros_ws/tools/map_edit/map_mark_gui.py \
  --pgm map_test_scene_edit.pgm --yaml map_test_scene_edit.yaml \
  --out /tmp/map_test_scene_align_zone1.yaml
```

写进 `sentry_bringup/config/tunnel_points.yaml`：

```yaml
align_areas:
  map_test_scene:
    zones:
      - id: tunnel_1
        polygon: [[x1, y1], [x2, y2], [x3, y3], [x4, y4]]
        axis_yaw: 1.6715          # 可由长边平均方向自动计算
        entry_trigger_dist: 0.0   # 进入多边形即触发
        leave_margin: 0.40        # 完全离开边界 0.40m 才恢复原模式
        yaw_tol: 0.12
        yaw_kp: 1.4
        min_wz: 0.08
        max_wz: 0.80
        angular_sign: 1.0
```

### 5.2 触发/恢复注意点

- 多洞使用 `zones` 列表，每个洞独立锁存；
- 锁存解除条件必须使用 `_left_zone()`（完全离开多边形外 `leave_margin`）；
  不能再用“距洞中心 > exit_radius + 0.30”，否则车出洞恢复时离中心可能不足 2 m，导致再次进洞不触发。
- 进入触发区记录 `origin_mode`：
  - 从 CRUISE(4) 进入，完全离开后恢复 CRUISE(4)；
  - 从模式 6 进入，保持原模式；
- 出洞恢复使用 `TUNNEL_EXIT(7)` 锁 yaw，等 roll 抬起后再回 CRUISE(4)，避免抬 roll 时 yaw 跳变。

### 5.3 实时点云过滤（局部/全局代价地图）

只改先验图不能滤掉实时扫描到的洞顶，需要在 `nav2_params.yaml` 的
`local_costmap.intensity_voxel_layer` 和 `global_costmap.intensity_voxel_layer`
两处配置 map 坐标系多边形：

```yaml
tunnel_filter_enabled: true
tunnel_filter_margin: 0.15
tunnel_filter_polygon: [x1, y1, x2, y2, ...]
```

- 层会用 TF 将 map 多边形转换到局部代价地图的 `odom` 坐标；
- 多边形内实时点不写入代价地图；
- 静态 2D 地图的墙/膨胀仍由 `static_layer` 决定，因此 2D 地图本身必须清干净。

### 5.4 全局中心线吸引（可选）

`global_costmap.intensity_voxel_layer`：

```yaml
centerline_attract_enabled: true
centerline_x1: ...
centerline_y1: ...
centerline_x2: ...
centerline_y2: ...
centerline_half_width: 0.65
centerline_max_cost: 220.0
```

使 ThetaStar 路径被吸到洞轴中心线；只对 global costmap 启用。

## 6. 关键问题与踩坑

### 6.1 起点在 lethal/inscribed 区域时不动

- 控制器已有“起点 footprint 碰撞仍继续开”逻辑；
- 但 ThetaStar 仍会在规划器层面拒绝：
  `Either of the start or goal pose are an obstacle!`
- 解决：
  - 优先清 2D 地图通道净空；
  - 或启用 `pb_nav2_plugins/EscapeThetaStarPlanner` 包装插件：
    - 起点格 ≥252 时，仅规划期间临时清起点 0.40 m 内 lethal 格，规划后恢复；
    - 插件文件：`pb_nav2_plugins` 的 `src/planners/escape_theta_star_planner.cpp`；
    - `nav2_params.yaml` planner `plugin` 指向 `pb_nav2_plugins/EscapeThetaStarPlanner`。

### 6.2 隧道中心有障碍导致路径绕行

- 先检查全局代价地图在隧道末端/入口是否为 `99/100`；
- 可能是实时 `terrain_map_ext` 未过滤，或 2D 静态地图墙/膨胀未清；
- 同步检查：
  - `tunnel_filter_*`；
  - 2D PGM 对应区域是否 free；
  - 是否残留旧图坐标的隧道配置。

### 6.3 洞触发区标在 2D 还是 3D？

- **标在 2D map 坐标系**；
- 3D PCD 只影响 GICP 定位与先验匹配，不参与模式 6 触发判定。

### 6.4 清理旧地图后不要沿用旧隧道 ROI

- 新图坐标系/地图范围可能变化；
- 旧 `tunnel_filter_polygon`、`centerline_*`、`align_areas`、`map_profiles` 均需重新确认；
- 未重新标定前应先关闭旧隧道过滤/中心线/自动对准，避免误滤真实障碍或误触发。

### 6.5 地图保存/格式坑

- `pcl_convert_pcd_ascii_binary` 用 `2` 输出 `binary_compressed`；
- `map_server` 读取 PGM 必须保持宽高和 origin；
- 对比删除点云时不要只用 ASCII 四舍五入文本，用 KDTree 或最大距离容差匹配，避免误判；
- 不要用旧 `.bin` 判断固件，但这里地图/PCD 同理：以最终文件/加载日志点数为准。

## 7. 推荐验证命令

```bash
# 编译
cd ~/2026_new_sentry/ros_ws
colcon build --symlink-install --packages-select \
  pb2025_nav_bringup sentry_bringup pb_nav2_plugins

# headless 验证新图
ros2 launch sentry_bringup sentry.launch.py \
  slam:=false chassis_transport:=usb enable_motion:=false \
  enable_referee:=false enable_decision:=false \
  auto_lift_roll:=false auto_nav_ready:=false \
  auto_tunnel_align:=false use_wheel_fusion:=true \
  visualization:=headless \
  map:=.../map_test_scene_edit.yaml \
  prior_pcd_file:=.../map_test_scene_edit.pcd
```

日志确认：

```text
Read map ...map_test_scene_edit.pgm: 267 X 421 map @ 0.05 m/cell
Loaded global map with 176074 points
Created global planner plugin GridBased of type pb_nav2_plugins/EscapeThetaStarPlanner
```

再用 `ComputePathToPose` 测：
- 起点到洞内目标；
- 起点到洞外终点；
- 确认 `SUCCEEDED` 且路径没有异常绕行。

## 8. 当前 `map_test_scene` 经验记录

- 新图原始尺寸：`267 × 421`，`resolution 0.05`，`origin [-5.64, -6.93, 0]`；
- 2D 手工清障区域：`x[-0.84,-0.24], y[1.62,2.07]` 等；
- 3D 删除区域：
  - `x[-1.20,-0.40], y[0.93,3.03]` 876 点；
  - `x[5.20,6.10], y[5.93,8.03]` 688 点；
  - 177638 → 176074 点；
- 两个洞触发区：
  - `tunnel_1` 中心 `(-0.64, 1.88)`，axis `+95.8°`
  - `tunnel_2` 中心 `(5.78, 7.11)`，axis `+95.4°`
- 实时洞顶过滤 ROI 目前只配了 `tunnel_1` 附近矩形；
- `map_test_scene_edit` 已设为 `map_profiles.yaml` 中 `map_test_scene` 的默认路径。
