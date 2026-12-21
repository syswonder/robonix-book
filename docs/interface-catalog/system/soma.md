---
title: 本体服务
---
<span id="soma-robonixsystemsoma"></span>
# 本体服务（Soma）

本体服务是本体数据与部署启动层。它原样读取一台机器人的 Soma YAML 和 URDF，并从 YAML 中解析底盘轮廓；在接入设备健康原语时还会按 `robot.components` 树归一化组件路径和类别。运行时监视器从 Atlas 发现 ROS 2 `arm/joint_states`、`gripper/state` 与 `chassis/odom`，据此生成关节、夹爪和底盘运行状态快照；健康服务订阅本体服务的健康流并做阈值判断。

在 `rbnx boot` 中，本体服务负责两阶段软件包生命周期：先启动所有原语并执行 `Driver(CMD_INIT)`、`Driver(CMD_ACTIVATE)`；原语全部进入 `ACTIVE` 后，本体服务才注册自身能力并进入 `ACTIVE`。等 `rbnx` 通过私有管道发出 `stage2` 触发后，本体服务再启动技能并只执行 `Driver(CMD_INIT)`；技能的首次 `CMD_ACTIVATE` 由执行器在第一次MCP调用前完成。

能力约定 TOML 在 `capabilities/system/soma/`，IDL 文件在 `capabilities/lib/soma/`。

## 接口

| 能力约定 ID | 模式 | 当前实现传输 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|---|
| `robonix/system/soma/footprint` | `rpc` | gRPC | [`soma/GetFootprint`](../../reference/idl.md#soma-srv-getfootprint-srv) | `system/soma/footprint.v1.toml` |
| `robonix/system/soma/get_yaml` | `rpc` | gRPC | [`soma/GetYaml`](../../reference/idl.md#soma-srv-getyaml-srv) | `system/soma/get_yaml.v1.toml` |
| `robonix/system/soma/get_urdf` | `rpc` | gRPC | [`soma/GetUrdf`](../../reference/idl.md#soma-srv-geturdf-srv) | `system/soma/get_urdf.v1.toml` |
| `robonix/system/soma/get_health` | `rpc` | gRPC | [`soma/GetHealth`](../../reference/idl.md#soma-srv-gethealth-srv) | `system/soma/get_health.v1.toml` |
| `robonix/system/soma/health` | `rpc_server_stream` | gRPC | [`soma/StreamHealth`](../../reference/idl.md#soma-srv-streamhealth-srv) | `system/soma/health.v1.toml` |

上表只列内置 `robonix-soma` 当前实际注册的 5 条能力。源码树仍包含 `robonix/system/soma/description` 的 TOML 和 `GetDescription.srv`，但 Soma 没有实现或声明它，因此它不是可调用接口。当前源码树没有 `robonix/system/soma/sensor_extrinsics` 能力约定或实现，不应把它写入新清单。

## 运行状态如何聚合

原语全部进入 `ACTIVE` 后，Soma 通过 Atlas 发现三类提供方，条件是**能力约定 ID 精确匹配且传输为 ROS 2**。Soma 为每条已连接通道启动运行状态订阅：

| 输入能力 | 聚合结果 | 当前判定 |
|---|---|---|
| `robonix/primitive/chassis/odom` | 底盘组件、线速度、角速度和 `moving` 指标 | 样本年龄不超过 2 秒才新鲜；线速度模长大于 `0.02 m/s` 或角速度模长大于 `0.03 rad/s` 时为移动 |
| `robonix/primitive/arm/joint_states` | 机械臂、关节位置和 `ActuatorState` | 样本年龄不超过 2 秒才新鲜；关节名和位置按数组索引对应 |
| `robonix/primitive/gripper/state` | 夹爪组件、开口宽度以及 `grasp_state`、`motion_state` 指标 | 样本年龄从 `GripperState.stamp` 起算，`stamp` 为 `(0, 0)` 时才从 Soma 收到样本的时刻起算，不超过 2 秒才新鲜；`opening_width_valid` 为 `false` 或枚举值为 `UNKNOWN` 时对应标量质量标为 `UNAVAILABLE`；样本新鲜但读数越出约定（开口宽度为负数或非有限值、枚举码未定义）时标为 `INVALID`；样本不新鲜时，有效读数和越界读数都标为 `STALE` |

发现只以 Atlas 中实际注册的能力为准；仅在 `soma.yaml` 的 `exports` 写出路径不会创建提供方。反过来，Soma 也不会核对 YAML 声明与 Atlas 结果是否一致。没有发现任何 ROS 2 关节状态、夹爪状态或里程计源时，本体 YAML 与 URDF 接口仍可工作。日志和健康快照会明确记录缺少运行状态源。

夹爪运行状态直接来自 [`robonix/primitive/gripper/state`](../primitive/gripper.md)，生成 `body/gripper/<provider_id>` 组件：开口宽度 `opening_width_m` 写入对应 `ActuatorState.position`（单位 `m`），设备上报的接触状态和开合运动状态分别写入 `grasp_state` 与 `motion_state` 指标。当已启动的原语软件包在 `rbnx-build/codegen/ros2_idl/install` 下构建了 `gripper` 消息叠加层时，Soma 用默认命令启动运行状态读取器时会自动将该路径加入子进程环境。`runtime_reader_command` 改为经 `docker exec` 在容器内启动读取器时（Webots 示例即如此），读取器运行在容器的环境中，需要在命令中自行加入 `-e PYTHONPATH -e LD_LIBRARY_PATH -e AMENT_PREFIX_PATH`，并把软件包目录挂载到容器内的相同路径。设备健康原语发布的快照在其 TTL 租约期内优先：期间 `get_health` 和 `health` 返回该原语的快照，由 ROS 2 运行状态（含夹爪状态）生成的快照暂停发布，租约到期后恢复。

健康快照的 TTL 为 2 秒。快照当前包含 body、arm、joint、gripper、chassis、actuator 六类状态，速度与夹爪指标，以及新鲜度和运行状态 reader 警告。它不会从这些运动样本推断安全：`power_sources`、`safety`、`safety_endpoints` 和 `faults` 当前为空或未知。需要电源、急停、保护停止和设备故障时，应由设备健康原语提供真实样本，再由 [Vitals](vitals.md) 做规范化和阈值评估。

## 各接口的边界

- `get_yaml` 返回启动时读取的原始 Soma YAML。请求中的 `robot_id` 可以为空或等于已加载 ID；其他 ID 返回 `NOT_FOUND`。一个 Soma 进程不会在多个机器人之间路由。
- `get_urdf` 返回 `urdf.path` 指向文件的原始文本。请求设置 `include_assets` 时，还会读取并随响应返回 URDF 引用的 mesh 资源文件（`UrdfAsset[] assets`，含路径和数据）。Soma 只保证文件可读，不解析 URDF XML，也不校验 link、joint、root 或 TF 完整性。
- `footprint` 返回 YAML 中声明的多边形，以及 Soma 计算的内切、外接半径。缺少 `robot.footprint` 不影响 Soma 启动，但该 RPC 返回 `FAILED_PRECONDITION`。
- `get_health` 返回最近快照，`health` 持续推送快照。未接入设备健康原语时，两者只反映 ROS 2 关节状态、夹爪状态与里程计聚合，不是完整设备健康或安全证明；接入 `robonix/primitive/health/stream` 后则在其租约期内输出设备健康快照。
- `description` 只有源码约定，没有当前服务实现；`sensor_extrinsics` 不存在。传感器几何关系应由完整 URDF/TF 表达，相机兼容外参由 `robonix/primitive/camera/extrinsics` 提供。

`soma.yaml` 的强制字段、完整移动操作机器人示例和验收流程见[机器人本体接入指南](../../integration-guide/vendor-onboarding.md#32-创建-somayaml)；本体描述文件的自动选择、`system.soma` 参数和日志诊断见[系统部署与启动流程](../../architecture/deployment-and-startup.md#soma-sidecar-与进程配置)。

导航服务的 footprint 当前来自部署自己的 Nav2 参数文件。场景服务的机器人位姿来自地图服务，相机到世界帧的主路径来自完整 URDF/TF；地图位姿与 `robonix/primitive/camera/extrinsics` 的组合只是 TF2 不可用时的兼容回退。这些路径都不依赖未实现的 Soma 接口。

`get_health` / `health` 对外提供最新健康快照；[健康服务](vitals.md)消费该流、执行阈值评估，并提供规范化健康快照。存在 `robonix/primitive/health/stream` 提供方时，Soma 会将其电机温度、电源、安全状态和故障聚合进 `SomaHealthSnapshot`；仅依赖 ROS 2 运行状态回退时，上述电源、安全和故障字段保持为空。
