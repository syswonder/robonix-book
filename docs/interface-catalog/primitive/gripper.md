# 夹爪

夹爪原语（Primitive）将二指或平行夹爪的开口宽度定位、自适应夹紧、张开、运动停止与状态反馈统一为 `robonix/primitive/gripper/*` 能力约定（Contract）。能力约定 TOML 位于 `capabilities/primitive/gripper/`，消息与服务定义位于 `capabilities/lib/gripper/`。

软件包（Package）省略 Driver 条目，由框架自动注册共享的 `robonix/lifecycle/driver`；显式选择共享 Driver 的行为相同。建议把上电自检或需要扫动行程的激活流程放入生命周期 Driver 的激活阶段（或由提供方配置项显式门控），并在软件包文档中说明现场安全前提，不要把 `open` 当作校准或激活命令。

软件包边界建议按硬件通信链路划分（推荐做法，不是能力约定的一部分）：使用独立串口、RS-485、CAN 或网络链路的夹爪单独建立原语软件包；经机械臂控制器同一厂商 SDK 驱动的夹爪可与机械臂放在同一原语软件包中，但对外能力约定统一使用 `robonix/primitive/gripper/*`，不通过 `robonix/primitive/arm/joint_command` 下发夹爪命令。

## 接口

| 能力约定 ID | 模式 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|
| `robonix/primitive/gripper/info` | `rpc` | [`gripper/GetGripperInfo`](../../reference/idl.md#gripper-srv-getgripperinfo-srv) | `primitive/gripper/info.v1.toml` |
| `robonix/primitive/gripper/move` | `rpc` | [`gripper/Move`](../../reference/idl.md#gripper-srv-move-srv) | `primitive/gripper/move.v1.toml` |
| `robonix/primitive/gripper/grip` | `rpc` | [`gripper/Grip`](../../reference/idl.md#gripper-srv-grip-srv) | `primitive/gripper/grip.v1.toml` |
| `robonix/primitive/gripper/open` | `rpc` | [`gripper/Open`](../../reference/idl.md#gripper-srv-open-srv) | `primitive/gripper/open.v1.toml` |
| `robonix/primitive/gripper/stop` | `rpc` | [`gripper/Stop`](../../reference/idl.md#gripper-srv-stop-srv) | `primitive/gripper/stop.v1.toml` |
| `robonix/primitive/gripper/state` | `topic_out` | [`gripper/GripperState`](../../reference/idl.md#gripper-msg-gripperstate-msg) | `primitive/gripper/state.v1.toml` |

不同硬件可按实际能力声明子集，以下两项相互独立：只有经过验证的连续位置控制才声明 `move`，开关式夹爪可以不声明；`opening_width_range_valid` 只表示 `info` 中的开口宽度范围是否已知，开关式夹爪知道宽度范围时同样可以标为 `true`；范围未知也不妨碍提供 `open`。调用方先通过 Atlas 发现提供方声明的能力，再调用 `info` 读取静态元数据。

## 控制与观测模型

`info` 返回当前指尖与配置下的静态能力边界：

- `min_opening_width_m`、`max_opening_width_m`（由 `opening_width_range_valid` 标记有效）：当前指尖内侧之间的可用净开口宽度范围，单位为米。范围有效时，`open` 的目标位置即 `max_opening_width_m`。更换指尖或修改配置后需重启提供方。
- `min_gripping_force_n`、`max_gripping_force_n`（由 `gripping_force_range_valid` 标记有效）：单个夹持面可实现的法向夹持力范围，单位为牛；换算口径未知时必须将有效标志置为 `false`。
- `grip_with_expected_object_width_supported` 与 `grip_without_expected_object_width_supported`：声明 `grip` 接受带预期物体宽度的请求、不带预期宽度的自适应闭合请求，或同时支持两者；未声明 `grip` 时两者均为 `false`。

控制命令的请求与返回规则：

- `move`、`grip`、`open` 的 `relative_speed` 与 `grip` 的 `relative_effort` 必须是闭区间 `[0, 1]` 内的有限值。`0` 表示使用该操作配置的默认值，不会沿用前一次命令留下的设置；大于 `0` 的值要求 `info` 中对应的 `*_configurable` 标志为 `true`。
- `grip` 中的 `expected_object_width_m`（当 `expected_object_width_valid=true` 时）是预期物体尺寸判据，不是夹爪位置目标；不提供预期宽度时，夹爪按设备能力自适应闭合。
- `stop` 在 `move`、`grip` 或 `open` 执行期间必须可随时下发，用于停止夹爪运动而不主动张开或释放使能，但不提供安全等级急停或持续保持力保证。
- 越界值、非有限值或提供方不支持的请求形式必须在下发前以 `ok=false` 拒绝，不能静默截断或回退默认值。所有命令返回 `ok=true` 只表示请求已接受并下发，不证明到位或已夹住物体。

`state` 按采集周期发布 [`GripperState`](../../reference/idl.md#gripper-msg-gripperstate-msg)，包含三项观测与本轮采集时间戳：

- `opening_width_m` 与 `opening_width_valid`：当前夹持面净开口宽度（米）；无有效新读数时 `opening_width_valid=false`。
- `grasp_state`：[`GraspState`](../../reference/idl.md#gripper-msg-graspstate-msg) 枚举，取值 `UNKNOWN=0`、`NOT_HOLDING=1`、`HOLDING=2`、`SLIPPING=3`，只能来自设备自身的接触或滑移观测；命令下发成功、位置到达或开口不再变化都不能单独推断 `HOLDING`。
- `motion_state`：[`MotionState`](../../reference/idl.md#gripper-msg-motionstate-msg) 枚举，取值 `UNKNOWN=0`、`MOVING=1`、`STOPPED=2`，独立于接触状态报告夹爪是否仍在开合运动。`STOPPED` 既不表示到位，也不表示夹持成功。建议调用方等待一次夹持结束时，先观察 `motion_state=STOPPED` 再读取 `grasp_state`，避免把“仍在闭合”与“空抓到位”混淆。
- `stamp`：本轮采集开始时刻的 Unix 纪元时间；未知时为 `(sec=0, nanosec=0)`，不能用消息发布时间冒充采集时间。

通信超时和硬件故障码不在 `GripperState` 中编码；读取失败或不支持的观测项应置为 `UNKNOWN`（或 `opening_width_valid=false`），设备故障通过[设备健康](health.md)原语上报。使用 ROS 2 传输时，`gripper/msg/GripperState` 不属于 ROS 2 发行版内置消息：`scripts/build.sh` 需运行 `rbnx codegen -p "$PKG" --ros2` 并在 `rbnx-build/codegen/ros2_idl` 下执行 `colcon build --packages-select gripper`，`scripts/start.sh` 需先加载系统 ROS 2 环境再加载 `rbnx-build/codegen/ros2_idl/install/setup.bash`，详见[构建 ROS 2 叠加工作区](../../integration-guide/build-and-codegen.md#构建-ros-2-叠加工作区)。

当前 Webots Tiago Lite 部署没有机械臂或夹爪原语；本页描述的是标准能力约定，不表示示例部署已经注册这些接口。
