---
title: 空间地图
---
<span id="空间地图-robonixservicemap"></span>
# 空间地图

`map` 服务是算法无关的 SLAM 与定位输出面。它把占据栅格、地图坐标系位姿、全局点云、融合里程和地图生命周期统一成 `robonix/service/map/*` 能力约定。导航、Scene 和可视化按能力约定消费这些结果，不依赖具体 SLAM 引擎。

部署配置、参数体系与排障步骤见[建图与定位服务使用指南](../../components/mapping.md)，本页只描述接口。

能力约定 TOML 在 `capabilities/service/map/`；直接使用的IDL 文件位于 `capabilities/lib/{map,lifecycle,common_interfaces}/`。

新软件包省略 Driver 条目，由框架自动注册共享的 `robonix/lifecycle/driver`；显式选择共享 Driver 的行为相同。未实现生命周期回调时，框架记录警告并执行空操作。

:::warning[后向兼容：空间地图命名空间 Driver]
`robonix/service/map/driver`、`lifecycle/Driver` 和 `service/map/driver.v1.toml` 只用于仍由软件包自行维护 Driver TOML 的旧实现。目前仍可使用，但计划迁移到共享 Driver；两种 Driver 不能同时注册。详见[生命周期兼容流程](../../integration-guide/packaging-spec.md#42-已有命名空间-driver-的兼容流程)。
:::

## 接口

| 能力约定 ID | 模式 | 参考实现传输 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|---|
| `robonix/service/map/lifecycle` | `topic_out` | ROS 2 话题（瞬态本地） | [`map/MapLifecycle`](../../reference/idl.md#map-msg-maplifecycle-msg) | `service/map/lifecycle.v1.toml` |
| `robonix/service/map/occupancy_grid` | `topic_out` | ROS 2 话题 | [`nav_msgs/OccupancyGrid`](../../reference/idl.md#common-interfaces-nav-msgs-msg-occupancygrid-msg) | `service/map/occupancy_grid.v1.toml` |
| `robonix/service/map/pose` | `topic_out` | ROS 2 话题 | [`geometry_msgs/PoseWithCovarianceStamped`](../../reference/idl.md#common-interfaces-geometry-msgs-msg-posewithcovariancestamped-msg) | `service/map/pose.v1.toml` |
| `robonix/service/map/odom` | `topic_out` | ROS 2 话题（未绑定外部里程计时） | [`nav_msgs/Odometry`](../../reference/idl.md#common-interfaces-nav-msgs-msg-odometry-msg) | `service/map/odom.v1.toml` |
| `robonix/service/map/pointcloud` | `topic_out` | ROS 2 话题 | [`sensor_msgs/PointCloud2`](../../reference/idl.md#common-interfaces-sensor-msgs-msg-pointcloud2-msg) | `service/map/pointcloud.v1.toml` |
| `robonix/service/map/save_map` | `rpc` | gRPC + MCP | [`map/SaveMap`](../../reference/idl.md#map-srv-savemap-srv) | `service/map/save_map.v1.toml` |
| `robonix/service/map/load_map` | `rpc` | gRPC + MCP | [`map/LoadMap`](../../reference/idl.md#map-srv-loadmap-srv) | `service/map/load_map.v1.toml` |
| `robonix/service/map/delete_map` | `rpc` | gRPC + MCP（软件包清单漏列） | [`map/DeleteMap`](../../reference/idl.md#map-srv-deletemap-srv) | `service/map/delete_map.v1.toml` |
| `robonix/service/map/reset_map` | `rpc` | gRPC + MCP（软件包清单漏列） | [`map/ResetMap`](../../reference/idl.md#map-srv-resetmap-srv) | `service/map/reset_map.v1.toml` |
| `robonix/service/map/switch_mode` | `rpc` | gRPC + MCP | [`map/SwitchMode`](../../reference/idl.md#map-srv-switchmode-srv) | `service/map/switch_mode.v1.toml` |
| `robonix/service/map/get_mode` | `rpc` | gRPC + MCP（软件包清单漏列） | [`map/GetMode`](../../reference/idl.md#map-srv-getmode-srv) | `service/map/get_mode.v1.toml` |
| `robonix/service/map/get_pose` | `rpc` | gRPC + MCP（软件包清单漏列） | [`map/GetPose`](../../reference/idl.md#map-srv-getpose-srv) | `service/map/get_pose.v1.toml` |
| `robonix/service/map/pose_estimate` | `rpc` | gRPC + MCP | [`map/PoseEstimate`](../../reference/idl.md#map-srv-poseestimate-srv) | `service/map/pose_estimate.v1.toml` |
| `robonix/service/map/list_maps` | `rpc` | gRPC + MCP | [`map/ListMaps`](../../reference/idl.md#map-srv-listmaps-srv) | `service/map/list_maps.v1.toml` |

`robonix/service/map/pose` 是 <strong>map 帧</strong>的机器人位姿（融合定位结果），与底盘原语 `robonix/primitive/chassis/odom`（odom 帧、未消除漂移）分工不同。

`robonix/service/map/odom` 是建图算法自带里程计的可选输出。部署通过 `sensor_providers.odom` 绑定外部底盘里程计时，参考实现会刻意跳过这条能力声明，避免同一机器人出现两个 odom 提供方；消费者应改用绑定的底盘原语，而不是等待 Mapping 重发同一数据。

输入侧由 `sensor_providers` 选择并绑定 `lidar2d`、`lidar3d`、`rgb`、`depth`、`imu`、`odom` 角色；只解析实际绑定的 Atlas 提供方。默认 RTAB-Map 可使用二维或三维激光雷达、RGB-D 和可选外部里程计；DLIO 路径需要三维激光雷达和 IMU。

外部里程计模式下，底盘原语同时提供 `nav_msgs/Odometry` 和 `odom → base_link` TF；当前 RTAB-Map 参考实现在传感器时间戳查询 TF，而不是再同步一份 `/odom` 订阅。Mapping 负责发布 `map → odom`。详细配置、参数表和验证命令见[建图参数与里程计接入](../../components/mapping.md#接入新传感器后的验证顺序)。

参考实现位于主仓库 [`services/mapping`](https://github.com/syswonder/robonix/tree/dev/services/mapping)（室外 GNSS 路网建图与定位见 [`services/mapping_outdoor`](https://github.com/syswonder/robonix/tree/dev/services/mapping_outdoor) 与 [`services/localization_outdoor`](https://github.com/syswonder/robonix/tree/dev/services/localization_outdoor)）。`algo` 默认使用 `rtabmap`（支持 2D/3D 雷达与 RGB-D，数据库持久化），也支持 `slam_toolbox`（面向 2D 激光雷达与纯 CPU，支持位姿图序列化、增量建图与检查点恢复），两者均为持续维护路径；`dlio` 与 `fastlio2` 仅作为固定 LiDAR-Inertial 遗留路径保留，不支持定位模式。机器人部署可在 `config.params_file` 中指定本机 `config/rtabmap_params.yaml`；调用 `save_map(map_id)` 与 `load_map(map_id)` 可在建图与定位模式间复用持久化地图。

输出话题的适配面覆盖各个 `algo`，但地图数据库、`pose_estimate`、模式切换和重置的实现直接调用 RTAB-Map 数据库或 ROS 服务。选择 DLIO 或 FAST-LIO2 时不能假设这些管理 RPC 可用，应按响应中的 `ok` 和 `detail` 处理失败。

> 实现文档：[README（部署、`params_file` 与传感器绑定）](https://github.com/syswonder/robonix/blob/dev/services/mapping/README.md) · [`config.spec`（全部配置字段、类型与默认值）](https://github.com/syswonder/robonix/blob/dev/services/mapping/config.spec) · [实现注册](https://github.com/syswonder/robonix/blob/dev/services/mapping/src/mapping_rbnx/atlas_bridge.py)

RTAB-Map 参数名、默认值和上游说明以 [`Parameters.h`](https://github.com/introlab/rtabmap/blob/master/corelib/include/rtabmap/core/Parameters.h) 为准。以 service 提供的 template 为起点，在 deployment 的 YAML 中增加或修改本体所需参数；运行时只读取这份 deployment 文件，不隐式叠加上游配置。

> 上游已知缺陷：三份软件包清单都漏列 `get_mode`、`get_pose`、`delete_map`、`reset_map`，但实现已同时注册其 gRPC 服务端和 MCP 工具。依赖软件包清单枚举能力的工具看不到这四项；调用方应先从 Atlas 确认实际注册状态。


## 参考

- RTAB-Map 论文：Labbé M, Michaud F。[RTAB-Map as an open-source lidar and visual simultaneous localization and mapping library for large-scale and long-term online operation](https://doi.org/10.1002/rob.21831)。*Journal of Field Robotics*, 2018。
- 建图服务实现：主仓库 [`services/mapping`](https://github.com/syswonder/robonix/tree/dev/services/mapping) 与室外建图 [`services/mapping_outdoor`](https://github.com/syswonder/robonix/tree/dev/services/mapping_outdoor)。
