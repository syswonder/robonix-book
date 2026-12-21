---
title: 场景服务
---
<span id="scene-robonixsystemscene"></span>
# 场景服务（Scene）

场景服务维护**世界状态**。它把相机、深度图和视觉语言模型检测结果融合成对象注册表与场景图，用来回答四个问题：屋里有什么、在哪里、彼此是什么关系、去某个对象附近的导航目标是什么。它是规划器向大语言模型提供环境事实的主要来源。

能力约定 TOML 在 `capabilities/system/scene/`。部署配置、内部机制与排障步骤见[场景服务使用指南](../../components/scene.md)，本页只描述接口。

## 接口

| 能力约定 ID | 模式 | 当前实现传输 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|---|
| `robonix/system/scene/list_objects` | `rpc` | MCP | [`semantic_map/ListObjects`](../../reference/idl.md#semantic-map-srv-listobjects-srv) | `system/scene/list_objects.v1.toml` |
| `robonix/system/scene/list_relations` | `rpc` | MCP | [`semantic_map/ListRelations`](../../reference/idl.md#semantic-map-srv-listrelations-srv) | `system/scene/list_relations.v1.toml` |
| `robonix/system/scene/get_scene_graph` | `rpc` | MCP | [`semantic_map/GetSceneGraph`](../../reference/idl.md#semantic-map-srv-getscenegraph-srv) | `system/scene/get_scene_graph.v1.toml` |
| `robonix/system/scene/get_object_context` | `rpc` | MCP | [`semantic_map/GetObjectContext`](../../reference/idl.md#semantic-map-srv-getobjectcontext-srv) | `system/scene/get_object_context.v1.toml` |
| `robonix/system/scene/get_robot_context` | `rpc` | MCP | [`semantic_map/GetRobotContext`](../../reference/idl.md#semantic-map-srv-getrobotcontext-srv) | `system/scene/get_robot_context.v1.toml` |
| `robonix/system/scene/goal_near` | `rpc` | MCP | [`semantic_map/GoalNear`](../../reference/idl.md#semantic-map-srv-goalnear-srv) | `system/scene/goal_near.v1.toml` |
| `robonix/system/scene/goal_room` | `rpc` | MCP | [`semantic_map/GoalRoom`](../../reference/idl.md#semantic-map-srv-goalroom-srv) | `system/scene/goal_room.v1.toml` |
| `robonix/system/scene/list_regions` | `rpc` | MCP | [`semantic_map/ListRegions`](../../reference/idl.md#semantic-map-srv-listregions-srv) | `system/scene/list_regions.v1.toml` |

内置场景服务通过MCP提供上表 8 条 `rpc` 能力约定。`get_robot_context` 在同一快照中返回机器人位姿、所在房间或区域、附近对象与时效状态，适合在规划前一次获取当前环境上下文。

`list_objects` 返回可见物理对象、机器人和兼容用途的房间条目，可用其稳定 ID 调用 `goal_near` 或 `goal_room`；新消费方应改用 `list_regions` 获取完整房间几何（多边形、朝向）与时效状态。过期（stale）标记仍然可见并被显式标出，不会被隐藏。`goal_near` 只接受物理对象，房间或命名区域应交给 `goal_room`。两个目标接口都需要已经收到且非空的 `occupancy_grid` 才能给出 `reachable=true`；否则只返回失败原因，不能直接作为[导航服务](../service/navigation.md)目标。

输入侧：场景服务通过 Atlas 以完整能力约定 ID 发现 ROS 2 输入。输入包括相机彩色图、深度图、内参、外参、地图位姿、里程计、占据栅格、地图生命周期，以及二维和三维雷达。这些 `contract_id` 不是 ROS 2 话题名；Scene 通过 `ConnectCapability` 获取实际端点后订阅。米制 RGB-D 投影首先通过 TF2 查询当前定位世界帧到选中相机光学帧的完整变换。只在 TF2 不可用时，才组合 `robonix/service/map/pose`（或 `robonix/service/map/odom`）与 `robonix/primitive/camera/extrinsics`；再失败才使用仅供 bring-up 的机身位姿、偏航角和配置相机高度近似。新部署必须提供连通世界帧、机身帧与相机光学帧的完整 URDF/TF；当前源码不提供 `robonix/system/soma/sensor_extrinsics`。

激光雷达数据不直接创建视觉语义对象；它是否参与场景融合取决于当前服务配置和处理链。上表是只读查询接口；`system/scene` 还通过 HTTP 提供标记的增删改查，以及地图保存、加载、删除和位姿估计操作。这些 HTTP 路由不属于 `robonix/system/scene/*` 标准能力约定。参考实现位于 `system/scene`。

## 地图绑定与对象持久化

Scene 启动时优先读取 Mapping 发布并保持的 `robonix/service/map/lifecycle`，以其中的 `map_id` 和 `generation` 绑定当前坐标系；没有该广播时，才依次回退到部署配置 `map_id`、`SCENE_MAP_ID` 和 `"default"`。每次启动默认建立新的实时对象会话，对象只有在地图界面执行 Save 时才与地图快照一起持久化，并在 Load 对应地图时恢复。`SCENE_RESTORE_ON_START` 只用于显式选择启动热恢复。

当前实现会监视运行期间的地图身份和 `generation` 变化并自动处理坐标系失效。同一地图的 `generation` 提升意味着坐标原点改变，来自 reset 或重建图。此时 Scene 自动 flush 所有派生对象，重新观测会在新坐标系中重建它们。全部用户房间标记被置为过期（stale）。标记是用户资产，系统只标记、不删除，等用户在地图界面确认仍有效或重新绘制。Mapping 在 Scene 之外切换到另一张地图时，Scene 同样 flush 失效对象，并暂停语义保存。恢复的条件是在地图界面 Load 目标地图完成重新绑定，或重启 Scene。

### 地图与房间标记的界面语义

室内空间地图只写入一次，此后地图文件本身不可变。对同一 `map_id` 再次 Save 会返回 409 并附带指引：要编辑该地图的房间和对象，以定位模式 Load 它；要重建地图文件，先删除该地图再重新保存。房间标记是用户资产。地图重建（`generation` 提升）不删除它们，只标为过期，界面上以黄色显示并出现“map was rebuilt — review stale rooms”横幅。用户对每个过期标记点击“Still valid”确认仍有效即可清除 stale，也可以重新绘制。

室外路网保存后也不可覆盖。删除室外地图后原 ID 仍然保留，重新保存需要使用新 ID。

Scene Web 管理界面没有内置鉴权。部署时请核对 `system.scene.config.web_host` 和 `SCENE_WEB_HOST`，只允许本机操作时将监听地址设为 `127.0.0.1`。

## 室外页面请求 {/* #outdoor-http */}

以下接口对应 [Scene 室外页面实现](https://github.com/syswonder/robonix/blob/6a35780a0e27ed6c66a880754131053bc7290d7a/system/scene/scene_service/outdoor.py)。表中的操作由 [室外页面](../../components/scene.md#outdoor-navigation) 发出，使用 HTTP `POST` 和 JSON 请求体。页面通过 `GET /api/outdoor/state` 读取状态。

| 路径 | 参数与结果 |
| --- | --- |
| `/api/outdoor/capture` | `action` 可取 `start`、`pause`、`resume`、`stop`。结束采集生成草稿，尚未保存地图。 |
| `/api/outdoor/preview_merge`、`/api/outdoor/apply_merge` | 先预览，再用合并的 `preview_id`、`decisions` 和 `choices` 应用选择。 |
| `/api/maps/save`、`/api/maps/load` | 室外请求传入 `map_id` 和 `map_type: outdoor`。保存与加载是两次操作。 |
| `/api/outdoor/plan_route` | 传入 `map_id`、`version`、`goal` 和 `blocked_road_ids`，可指定 `start`。成功后返回路线和本次路线的 `preview_id`。 |
| `/api/outdoor/execute` | 提交路线的 `preview_id` 与 `request_id`。页面为每次成功的预览保留一个 32 位小写十六进制请求 ID。同一请求重试复用该 ID。 |
| `/api/outdoor/cancel` | 将当前任务的 `task_id` 作为 `run_id` 传入，随后确认任务状态和停车结果。 |

合并预览和路线预览使用各自的 `preview_id`，不能混用。Scene 最多保留最近 16 条路线预览。执行时，Scene 检查预览是否存在、是否超过 120 秒，以及当前地图 ID 和版本是否与预览一致。通过录制状态和导航就绪检查后，Scene 用当前位姿替换预览起点，重新规划并提交路线。

## 室外语义目标 {/* #outdoor-semantic-targets */}

Scene 通过模型上下文协议（MCP）提供以下能力，均以已加载的室外地图为准。

| 能力约定 ID | 输入与结果 |
| --- | --- |
| `robonix/system/scene/list_outdoor_targets` | 返回 `map_id`、`map_version` 和 `targets`。从命名地点、区域和道路中选择 `enabled` 为真的目标，读取 `target_id`。 |
| `robonix/system/scene/resolve_outdoor_target` | 传入上述 `map_id`、`map_version` 与 `target_id`。成功时返回 `execution_json`。若地图已切换或版本变化，须重新列出目标。 |

解析目标不会启动运动。调用方将 `execution_json` 原样作为 [`robonix/service/navigation_outdoor/follow_reference`](https://github.com/syswonder/robonix/blob/6a35780a0e27ed6c66a880754131053bc7290d7a/capabilities/service/navigation_outdoor/follow_reference.v1.toml) 的 `request_json`。Executor 通过 `follow_reference/status` 跟踪执行，通过 `follow_reference/cancel` 取消任务。Pilot 下发室外语义导航的端到端实车链路尚未验证。
