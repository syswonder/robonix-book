---
title: 建图与定位服务使用指南
---

# 建图与定位服务使用指南

本页面向需要在机器人上建立第一张地图，并在这张地图上执行导航任务的工程师。阅读前，机器人应已接入可用的雷达或 RGB-D 相机和底盘里程计，并能通过 `rbnx boot` 启动部署。读完本页，可以根据传感器选择 RTAB-Map 或 SLAM Toolbox，完成建图与保存，加载地图进行定位，并根据机器人在图上的位置、朝向及实时扫描判断是否可以开始导航。

接口清单与载荷定义见[空间地图接口页](../interface-catalog/service/map.md)。

本页依据 [`service-map-rbnx`](https://github.com/syswonder/service-map-rbnx) 的 [`bd90230f`](https://github.com/syswonder/service-map-rbnx/tree/bd90230f8250fb5b211d20d497b915c876546381) 编写。该仓库独立于 Robonix 主仓库演进，部署依赖、配置字段和默认值见该版本的[中文 README](https://github.com/syswonder/service-map-rbnx/blob/bd90230f8250fb5b211d20d497b915c876546381/README.zh-CN.md)与 [`config.spec`](https://github.com/syswonder/service-map-rbnx/blob/bd90230f8250fb5b211d20d497b915c876546381/config.spec)。

## 服务负责什么

建图服务根据传感器数据生成二维占据栅格，记录哪里有障碍、哪里可通行、哪里还没有观察到，供导航规划路径。重新加载同一张已保存的地图时，服务沿用这张地图的坐标原点和方向。定位时，服务把实时传感器数据与地图对齐，求出机器人在这套坐标中的位置和朝向，也就是它的位姿。场景服务也用这套坐标记录对象位置。[导航服务](./navigation.md) · [场景服务](./scene.md)

## 选择建图算法

部署清单里的 `algo` 决定建图引擎。用二维雷达和底盘里程计时，可以按 SLAM Toolbox 的示例接入。用 RGB-D 相机（同时提供彩色图和深度图）或直接用三维点云建图时，可以选 RTAB-Map。

| 算法 | 传感器与里程计 | 适用流程 |
| --- | --- | --- |
| [`rtabmap`](#rtab-map)（默认） | 二维或三维雷达、RGB-D，可组合使用。支持外部或内部里程计 | 建图、保存数据库、在已保存地图上定位 |
| [`slam_toolbox`](#slam-toolbox) | 二维 `LaserScan`（也可由三维点云投影）和连续的里程计 TF | 二维建图、未知起点定位、增量建图、检查点恢复、区域重建 |

两套示例都用 `demo-map` 保存第一张地图。如果在同一个地图存储目录里试用两种算法，第二张地图要用新 ID，并将后续加载配置改为该 ID。

## 传感器绑定

`sensor_providers` 把传感器角色映射到 Atlas 上的提供方 ID，例如 `front_lidar`。在 `robonix_manifest.yaml` 里填写这个 ID，服务启动时通过能力约定找到实际的 ROS 话题。

| 角色 | 输入 |
| --- | --- |
| `lidar2d` | 原生二维雷达的 `LaserScan` |
| `scan_converter` | 单独部署的 `service-pcld2lscan-rbnx` 输出的投影 `LaserScan` |
| `lidar3d` | 三维雷达的 `PointCloud2` |
| `rgb`、`depth` | RGB-D 图像，两项同时绑定 |
| `odom` | 外部底盘里程计 |
| `imu` | RTAB-Map 使用内部雷达 ICP 里程计时可接入 IMU，由 Madgwick 滤波 |

`lidar2d` 与 `scan_converter` 二选一。用三维雷达接入 SLAM Toolbox 时，先部署转换服务，再绑定 `scan_converter`。

TF 记录 ROS 坐标系之间的变换。`odom → base_link` 给出底盘的连续运动，`base_link → 传感器坐标系` 给出传感器相对于机身的位置和朝向。地图服务需要在每帧扫描的时间戳上查到这两段变换，才能把扫描放到正确的位置。SLAM Toolbox 和使用外部里程计的 RTAB-Map 都依赖上游发布 `odom → base_link`。RTAB-Map 也可用内部里程计估计运动。

## 启动配置

默认坐标系为 `map`、`odom`、`base_link`。`odom_frame` 和 `base_frame` 要与机器人 TF 树及导航配置一致，`map_frame` 保持默认。各节点的 ROS domain、网络和时钟要一致。所有传感器、TF 发布者和消费者都用同一个仿真时钟时，才设置 `use_sim_time: true`。

把选定算法的 `mapping` 条目加入现有部署清单，将示例中的提供方 ID 换成实际值。x86_64 Docker 使用默认清单。Jetson Docker 和原生部署在与 `url` 同级的位置用 `manifest` 指定清单，分别填 `package_manifest.jetson-docker.yaml` 和 `package_manifest.jetson-native.yaml`。

Jetson 原生部署的依赖装在机器人主机上。构建前在终端执行 `source /opt/ros/humble/setup.bash`，并确认已安装以下软件包。

- **两种算法都需要** `ros-humble-rtabmap-ros` 和 `ros-humble-imu-filter-madgwick`。原生构建脚本会检查这两个包，即使部署选择了 SLAM Toolbox。
- **使用 SLAM Toolbox 时**，还需安装 `slam_toolbox` **2.6.10**。位姿图工具的构建精确检查这个版本。编译需要 CMake 3.16 或更高版本、C++ 编译器（`build-essential`）、`ros-humble-ament-cmake`、`libeigen3-dev`、`libtbb-dev`，以及 Boost 的 `libboost-serialization-dev`、`libboost-filesystem-dev`、`libboost-system-dev` 和 `libboost-thread-dev`。在 Jetson 上用实际运行的 SLAM Toolbox 和同一套 Boost 库构建。
- **启用 AMCL 或 Beluga 时**，还需安装 `ros-humble-nav2-map-server` 和 `ros-humble-nav2-lifecycle-manager`，并按所选定位器安装 `ros-humble-nav2-amcl` 或 `beluga_amcl`。

在机器人部署目录执行以下命令。

```bash
rbnx build -f robonix_manifest.yaml
rbnx boot -f robonix_manifest.yaml
```

`map_mode`、`map_id` 和 `mapping_base_map_id` 决定地图服务启动时的行为。Robonix 已在运行时，修改这些字段后需要重启部署。如果当前有要保留的建图进度，先保存地图。然后在部署目录执行 `rbnx shutdown -f robonix_manifest.yaml`，等部署停止后，再用 `rbnx boot -f robonix_manifest.yaml` 启动。

地图 Web 界面默认监听 `http://127.0.0.1:8091`。从远程工作站操作时，可以先建立 SSH 转发，再访问同一地址。示例中的 `ROBOT_USER` 和 `ROBOT_HOST` 分别替换为 SSH 用户名和机器人地址。界面没有内置鉴权，远程访问时保留回环监听或使用带认证的代理。设置 `webui_port: 0` 可关闭 HTTP 界面和 API。

```bash
ssh -N -L 8091:127.0.0.1:8091 ROBOT_USER@ROBOT_HOST
```

地图储存在服务启动环境的 `MAPPING_MAPS_DIR`，SLAM Toolbox 检查点储存在 `MAPPING_CHECKPOINT_DIR`。Docker 默认使用 `/mapping/maps` 和 `/mapping/slam-checkpoints`，启动器会挂载显式指定的目录。原生部署默认使用包目录下的 `maps`，检查点默认在地图目录旁的 `slam-checkpoints`。清理部署缓存前，将地图目录和检查点备份到持久化位置。

首次走图和验证导航时，使用清空的测试区域和低速设置，确保操作员能立即急停。

## RTAB-Map

### 配置输入和二维栅格

下面的最小配置使用三维雷达和底盘里程计。用二维雷达或 RGB-D 相机时，按示例后的说明调整传感器绑定。

```yaml
service:
  - name: mapping
    url: https://github.com/syswonder/service-map-rbnx
    config:
      algo: rtabmap
      sensor_providers:
        lidar3d: roof_lidar
        odom: base_chassis
      occupancy_sources: [lidar]
```

- 二维雷达使用 `lidar2d` 或 `scan_converter`。RGB-D 同时绑定 `rgb`、`depth`，可用 `occupancy_sources: [depth]`，也可在雷达可用时用 `[lidar, depth]`。省略该字段时，栅格默认使用所有已解析的雷达和 RGB-D 输入。
- `occupancy_sources` 与参数文件或内联参数中的 `Grid/Sensor`、`Grid/FromDepth` 互斥。用其中一种方式指定栅格输入。

### 建图、保存与定位

1. 以 `map_mode: mapping`（默认）启动。服务创建一个空的运行数据库。低速走过需要建图的区域，最后回到已走过的位置。算法认出同一处地方时，可以用这次闭环修正一路积累的误差。观察地图中同一面墙是否重合。
2. 在 Web 界面点击 `Save`，用新 ID 保存，例如 `demo-map`。运行库默认在 `/tmp/robonix-mapping-runtime`，正式地图数据库位于 `<maps>/<map_id>/rtabmap.db`。
3. 加载 `demo-map` 并进入定位模式。根据是否要把它设为启动时加载的地图，选择以下操作。
   - **启动时加载。** 在服务的 `config` 下设置 `map_mode: localization` 和 `map_id: demo-map`，保存清单后重启 Robonix。服务启动时会加载这张地图。
   - **运行中加载。** 在 Web 界面打开 `Maps`，在 `demo-map` 条目上点击 `Load`。服务立即开始加载并切到定位模式，无需重启 Robonix。
4. 地图上显示的位置有偏差时，点击 `Pose`，在机器人实际位置按下并朝机头方向拖动。ROS 客户端可发布 `/initialpose`。确认位姿持续更新，实时传感器数据与地图对齐，再启动导航。

加载时，RTAB-Map 将已保存的数据库复制到运行目录，并用副本定位。Web 界面顶部的 `Mapping` 和 `Localization` 用于切换当前会话的模式，也无需重启。要换一张已保存的地图，请从 `Maps` 加载。从定位切回建图时，旧图可能暂时从实时占据栅格中消失，直到新旧轨迹通过闭环重新连接。需要恢复到已保存版本时重新加载，建立新图时以建图模式重启。加载、重置或重启前先保存有用进度，重置会重新建立地图坐标原点。

### 调整 RTAB-Map 参数

需要定制参数时，将模板复制到机器人部署目录下的 `config/rtabmap_params.yaml`，并在服务的 `config` 中添加 `params_file: config/rtabmap_params.yaml`。再用 `rtabmap_params` 覆盖少数与当前机器人有关的值，例如滤除机身回波所用的 `Grid/FootprintLength` 和 `Grid/FootprintWidth`。[RTAB-Map 参数模板](https://github.com/syswonder/service-map-rbnx/blob/bd90230f8250fb5b211d20d497b915c876546381/config/rtabmap_params.template.yaml)

- 用 `Grid/RangeMin` 和 `Grid/RangeMax` 设置参与建图的传感器距离范围，用 `Grid/CellSize` 设置栅格分辨率。
- `Grid/RayTracing` 决定是否沿激光束更新空闲栅格。设为 `true` 时，RTAB-Map 可以把雷达与回波之间经过的格子标为空闲。例如箱子移走后，雷达扫到后面的墙，地图就可以清除箱子原来留下的障碍记录。设为 `false` 时会关闭这种更新方式，仍可利用地面回波等观测标记空地。

  取值要看实际送入 RTAB-Map 的扫描。开启后，如果旧障碍能清掉、仍在现场的障碍能保留，可以用 `true`。如果稀疏的扫描被画成一条条放射状的空地，或激光从障碍下方穿过时把障碍误清，可以用 `false` 对比，检查剩余观测能否提供足够的空闲区域。

  | 部署与雷达 | 示例取值 | 取值依据 |
  | --- | --- | --- |
  | Webots TIAGo，模拟 Hokuyo 二维雷达 | `true` | 一帧扫描覆盖连续的一段角度，可沿激光束更新障碍移走后露出的空地。[Webots 建图参数](https://github.com/syswonder/robonix/blob/a9785926ed9d95bca0da2a0213a5048439f301ea/examples/webots/config/rtabmap_params.yaml) |
  | Lite3，Livox MID-360 三维雷达 | `true` | 该部署用 MID-360 点云生成二维占据栅格，并开启射线追踪更新空闲区域。更换输入或点云处理方式后重新验证。[Lite3 建图参数](https://github.com/syswonder/robot-deep_robotics-lite3/blob/main/config/rtabmap_params.yaml) |
  | Go2，Unitree UniLiDAR 三维雷达 | `false` | 每批点云覆盖的方向少且不固定，逐批做射线追踪容易画出放射状的空地。该配置可用地面回波标记已观测到的空闲区域。[Go2 建图参数](https://github.com/syswonder/robot-unitree-go2/blob/main/config/rtabmap_params.yaml) |

  换雷达或调整点云处理后，用同一条短路线分别测试两个取值。先移走一个已入图的障碍，检查旧记录能否清除。再观察一个激光能从下方穿过、底盘仍需避让的障碍，检查它是否被误清。对比两次的占据栅格，再决定取值。

- 带逐点时间的三维点云可开启 `deskew_lidar` 补偿扫描期间的运动，使用外部里程计时依赖 odom TF。旋转时出现匹配问题，先排查 TF，再按实测调整 `Icp/MaxCorrespondenceDistance` 等门限。
- 参数文件路径相对于部署清单解析，内联的 `rtabmap_params` 最后生效。服务会将 `Grid/CellSize` 一类含斜杠的参数转成字符串，`publish_null_when_lost` 等原生 ROS 参数遵循各自的类型。让服务按运行模式设置 `Mem/IncrementalMemory` 和 `Mem/InitWMWithAllNodes`。

### 分离定位与导航里程计

需要内部 ICP 里程计做建图定位，同时用低延迟底盘里程计做导航时，设置 `navigation_odom_bridge: true`。将 RTAB-Map 的 `odom_frame` 设为私有坐标系（如 `odom_icp`），`navigation_odom_topic` 和 `navigation_odom_frame` 分别指向底盘话题和坐标系（如 `/odom` 和 `odom`）。这两个 odom frame 必须不同，配置中省略 `sensor_providers.odom`。底盘发布 `odom → base_link`，地图服务通过时间对齐的轨迹计算 `map → odom`。

## SLAM Toolbox

### 配置二维扫描与里程计

```yaml
service:
  - name: mapping
    url: https://github.com/syswonder/service-map-rbnx
    config:
      algo: slam_toolbox
      sensor_providers:
        lidar2d: front_lidar
        odom: base_chassis
      localizer: amcl
      map_mode: mapping
```

示例设置 `localizer: amcl`，用于加载地图后从未知起点定位。部署环境需要 Nav2 map server 和 `nav2_amcl`。装有 `beluga_amcl` 的部署也可设置 `localizer: beluga`。取默认值 `none` 时，需要给出接近实际位置和朝向的位姿初值。

### 从零建图

1. 要在启动时从空图开始，在部署清单中设置 `map_mode: mapping` 并省略 `mapping_base_map_id`，然后启动 Robonix。如果部署已经在运行，可以重启以应用清单，或直接在 Web 界面点击 `New mapping session`。后者无需重启，会替换当前的实时地图。
2. 遥控机器人或用已部署的探索能力低速走图。回到已走过的区域时，检查实时扫描能否与图上的墙体对齐。
3. 在 Web 界面点击 `Save`，用新 ID 保存，例如 `demo-map`。保存后可以在 `Maps` 中找到这张地图。

### 在已保存地图上定位

**启动时加载。** 在部署条目的 `config` 下设置以下字段。保存清单后重启 Robonix，地图服务会在启动时加载 `demo-map` 并开始定位。

```yaml
map_mode: localization
map_id: demo-map
```

**运行中加载。** 在 Web 界面打开 `Maps`，在 `demo-map` 条目上点击 `Load`。服务随即开始加载和定位，无需重启 Robonix。

1. 把机器人停在指定地图已覆盖、结构容易辨认的位置。启用 AMCL 或 Beluga 且未给出位姿初值时，服务先用当前扫描在这张地图内搜索。
2. 明确的匹配可自动进入验证。有歧义时，界面最多显示五个编号候选，服务也会尝试用粒子滤波器逐步缩小搜索范围。核对位置和朝向后再选。如果所有候选都不匹配，可以点击 `Pose` 手动指定机器人的位置和朝向。也可以将机器人移到地图已覆盖、结构更容易辨认的位置，停稳后点击 `Relocalize`。新一轮定位会使旧候选失效。
3. 等 Web 界面显示 `Localization ready`。确认红色标记的位置和朝向与实际机器人一致，实时激光点也落在图上的墙体附近，再启动导航。

在已保存的地图上定位时，如果实时扫描持续对不上地图，或服务长时间收不到新扫描，当前位姿可能失效，服务会尝试重新定位。机器人被搬动后也可点 `Relocalize`，等位姿重新有效后再继续任务。

### 调整 SLAM Toolbox 参数

`slam_toolbox_params` 可覆盖以下默认值，键须在表中，值须为正数。

| 参数 | 默认值 | 用途 |
| --- | ---: | --- |
| `min_travel_m` | 0.1 | 新增图节点所需的移动距离（米） |
| `min_heading_rad` | 0.1 | 新增图节点所需的转动角度（弧度） |
| `scan_buffer` | 30 | 用于匹配的近期扫描数量（整数） |
| `loop_search_m` | 2.5 | 闭环搜索半径（米） |

服务会检查扫描对应的 TF、倾斜与运动异常。可选 `scan_height_guard_enabled: true` 会拒收相对首帧高度变化超过 4 cm 的扫描。正常移动的机身若需要升降，可保留默认关闭。倾角检测需要 TF 中的完整姿态。

### 从已有地图继续建图

服务已经运行时，在 Web 界面打开 `Maps`，在要续建的地图条目上点击 `Continue mapping`，无需重启 Robonix。

要在启动时续建，在部署条目的 `config` 下设置以下字段，保存清单后重启 Robonix。建图模式下只设置 `map_id` 会启动空会话。

```yaml
map_mode: mapping
mapping_base_map_id: demo-map
```

服务先验证机器人在基础图中的位姿，再交给建图引擎。定位成功后补扫新增区域，另存为 `demo-map-v2`。从建图切到定位时，服务会保留包含新增观测的当前图快照供定位和恢复建图使用。仍需通过 `Save` 生成可在部署配置中引用的正式地图。

### 从检查点恢复

检查点保存建图过程中的位姿图。例如建图途中发现地图已经变形，可以恢复到变形前的检查点再继续建图。在 `Checkpoints` 查看已有记录，进入复杂路段前可点 `Save checkpoint now` 手动保存一份。

默认每新增 20 平方米已知区域就触发一次检查点（`checkpoint_area_m2`），相邻两次自动保存至少间隔 15 秒（`checkpoint_min_interval_s`）。在已知区域内巡检时，最长间隔默认是 60 秒（`checkpoint_max_interval_s`）。每个会话保留最近 20 份完整快照（`checkpoint_keep`），历史会话需要单独清理。

1. 在 `Checkpoints` 选择会话和版本，找不到旧会话时切换至 `All history`，核对地图和缩略图。
2. 点击 `Restore`。服务校验快照并试加载。打开恢复预览后，将机器人放在该快照已覆盖的已知自由区域，保持静止并确认位置。确认后才启动定位。
3. 完成候选确认和实时扫描验证，再补扫并用新 ID 保存。若建图进入 `suspect` 并停止，先检查里程计、扫描对齐和图变形，再选择此前可信的检查点。

### 重建发生变化的区域

区域重建会移除与选区相交的历史激光观测，再通过补扫重建局部地图。移动家具或改变隔断后，可以用它更新原生图。

1. 在 `Maps` 选择没有活动栅格编辑的 SLAM Toolbox 地图，打开 `Local rebuild`。
2. 框选矩形或闭合多边形，点 `Prepare local rebuild`，检查清理后的工作预览。与选区相交的射线也可能带走选区外的一部分观测。
3. 将机器人放到选区外且预览中仍保留的已知自由区域，确认位置，点击 `Localize and start rebuilding`。完成初始定位后进入选区补扫。
4. 另存新 ID，重新加载并验证定位。保存若提示图连通性检查失败，补扫连接区域后重试。服务重启或地图上下文变化后，重新准备选区。

### 编辑导航栅格

在 `Maps → Edit grid` 修改障碍、自由或未知单元并保存栅格版本。栅格编辑保留地图几何和原生位姿图。SLAM Toolbox 在已保存地图定位时，通过地图能力发布有效编辑栅格（当前话题为 `/robonix/map/navigation_grid`）。导航和场景应通过能力解析该话题，显式订阅 `/map` 的 Nav2 静态层等配置需同步更新。建图使用实时栅格。RTAB-Map 的编辑结果可用于导出。

正在执行的初始化使用开始时的栅格版本，更新后可重新加载或定位。备份地图时一并保留 `.grid-edits`。版本操作见 [栅格编辑参考](https://github.com/syswonder/service-map-rbnx/blob/bd90230f8250fb5b211d20d497b915c876546381/docs/grid-editor.md)。

## 地图文件与运行时操作

每份正式地图保存在 `<maps>/<map_id>/`，包括 `meta.yaml`、`occupancy.pgm`、`occupancy.yaml`、`occupancy.png` 和算法专用文件。RTAB-Map 使用 `rtabmap.db`，SLAM Toolbox 使用 `posegraph.posegraph` 和 `posegraph.data`。加载要求算法匹配且专用文件齐全。保存使用新地图 ID，已有 ID 会被拒绝。

程序可通过 Atlas 调用 `save_map`、`list_maps`、`load_map`、`pose_estimate` 和 `switch_mode` 等能力。检查响应的 `ok` 和 `detail`，涉及异步定位时还应等待位姿就绪。SLAM Toolbox 的 `get_pose_candidates` 返回当前定位的缓存候选，使用前核对 `map_id` 和 `generation`。空列表可出现在搜索、验证或完成阶段。续建、检查点和区域重建另有 Web API。持久化地图坐标的消费者应跟踪地图生命周期的身份和 `generation`，在加载、重置或新会话后检查旧坐标是否仍适用。接口见 [空间地图](../interface-catalog/service/map.md)和 [地图服务能力说明](https://github.com/syswonder/service-map-rbnx/blob/bd90230f8250fb5b211d20d497b915c876546381/CAPABILITY.md)。

## 接入新传感器后的验证顺序

先检查 Atlas 绑定，再检查里程计、传感器频率和 TF。以下使用常见话题和坐标系，运行前换成部署中的实际值。

```bash
rbnx caps -v
rbnx logs -t mapping -l info
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link front_lidar_link
ros2 run tf2_ros tf2_echo map odom
```

1. 静止时检查位姿是否跳变，缓慢直行和原地旋转时检查平移与偏航是否符合实际运动。分别确认 `odom → base_link` 和 `map → odom` 各有一个发布方。
2. 若转弯时墙面出现扇形、重影或错位，先查传感器外参、扫描时间戳、里程计和时钟，再调整算法参数。
3. 用包含直行、旋转、闭环的固定路线对比结果。RTAB-Map 可检查 `Grid/CellSize`、`RGBD/LinearUpdate`、`RGBD/AngularUpdate` 和 `Rtabmap/DetectionRate`。SLAM Toolbox 可检查扫描门控、运动阈值和闭环搜索半径。
4. 保存并重新加载地图。确认位姿有效、实时扫描与地图对齐，再检查导航是否订阅了正确的栅格，最后测试目标点。[导航使用指南](./navigation.md)

## 定位常见问题

| 现象 | 检查方法 |
| --- | --- |
| 定位模式启动失败或无法加载 | 核对地图 ID、算法、存储挂载以及数据库或位姿图文件是否齐全。 |
| SLAM Toolbox 无扫描或图不增长 | 核对 `LaserScan` 提供方和扫描时间戳上的 TF，再检查倾斜、高度保护、里程计突跳和新增节点阈值。 |
| 地图已显示，机器人仍未就绪 | 查看定位状态和最新扫描。加载地图或看到恢复预览后，还需要等位姿通过验证。 |
| RTAB-Map 运行中切回建图后只看见局部图 | 回到可闭环的已知区域，或重启并加载已保存版本。 |
| 编辑栅格后导航仍走原路径 | 确认 SLAM Toolbox 正在已保存地图上定位，再检查导航的静态层实际订阅的话题。 |
