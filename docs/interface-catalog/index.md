# 接口目录


本目录罗列 Robonix 在 `capabilities/` 下随仓库分发的标准能力约定。能力约定描述接口名称、数据类型和交互方式，不指定由哪个提供方实现，也不记录某次运行中的网络地址。完整概念见[命名空间与能力约定](../architecture/namespace-and-contracts.md)。

每条能力约定由 `capabilities/<kind>/` 下的一份 TOML 和 `capabilities/lib/` 下的消息或服务定义共同描述。`rbnx codegen` 按软件包的构建目标生成代码，产物是 gRPC 接口、模型上下文协议（Model Context Protocol，MCP）类型辅助代码或 ROS 2 消息包；一次构建只生成明确请求的产物。详见[软件包构建与代码生成](../integration-guide/build-and-codegen.md)。

## 按命名空间组织

标准业务能力约定按原语、服务和系统接口组织；`robonix/skill/*` 由技能软件包自行定义。生命周期管理使用一个跨类别共享命名空间：

| 命名空间 | 含义 | 域 |
|----------|------|----|
| `robonix/primitive/*` | 原语：低层设备抽象 | [机械臂](primitive/arm.md) · [夹爪](primitive/gripper.md) · [灵巧手](primitive/hand.md) · [音频](primitive/audio.md) · [相机](primitive/camera.md) · [底盘](primitive/chassis.md) · [四足底盘](primitive/quadruped.md) · [设备健康](primitive/health.md) · [惯性测量单元](primitive/imu.md) · [激光雷达](primitive/lidar.md) · [机器人描述](primitive/robot-description.md) · [卫星定位](primitive/gnss.md) |
| `robonix/service/*` | 服务：可替换的通用能力 | [空间地图](service/map.md) · [导航](service/navigation.md) · [语音](service/speech.md) · [声纹](service/voiceprint.md) · [记忆](service/memory.md) · [结果验证](service/verifier.md) |
| `robonix/system/*` | Robonix 自身组件对外暴露的接口 | [规划器](system/pilot.md) · [执行器](system/executor.md) · [交互服务](system/liaison.md) · [场景服务](system/scene.md) · [本体服务](system/soma.md) · [健康服务](system/vitals.md) · [时间服务](system/chronos.md) · [身份认证](system/keystone.md) · [安全策略](system/sentinel.md) |
| `robonix/lifecycle/*` | 跨原语、服务和技能复用的生命周期管理接口 | `robonix/lifecycle/driver` |

各域页面重点介绍常用接口。硬件时钟、无人机和室外定位、建图、导航等接口的完整列表见[标准能力约定](../reference/contracts.md)。

完整的 12 个系统组件（含不对外暴露能力约定的）见 [系统组件](../architecture/components.md)。

`robonix/system/*` 是命名空间，不表示层次。系统组件分核心系统组件和系统级服务两层，这个前缀下两层的成员都有：Vitals、Keystone、Sentinel 属核心，Pilot 属系统级服务。

## 怎么读每张表

每个域页面都是一张接口表：

- **能力约定 ID**：接口名称，例如 `robonix/primitive/camera/rgb`。多个提供方可以暴露同一个接口；运行时由提供方 ID 区分具体设备。Atlas 按能力约定 ID 合并接口定义，重复定义会保留后加载者并给出警告。
- **模式**：调用方与提供方的交互方式，包括一次请求响应、流式请求响应和单向话题。表中保留运行时使用的 `rpc`、`rpc_server_stream`、`rpc_client_stream`、`rpc_bidirectional_stream`、`topic_out` 与 `topic_in` 原值；语义见[命名空间与能力约定](../architecture/namespace-and-contracts.md)。
- **载荷（IDL）**：接口定义语言（Interface Definition Language，IDL）描述的消息或服务类型，解析到 `capabilities/lib/` 下的 `.msg` 或 `.srv`。Robonix 自带的 ROS 2 消息定义也从这里生成，使不同 ROS 2 发行版上的 Robonix 组件使用同一套数据结构。
- **能力约定 TOML**：能力约定描述文件相对 `capabilities/` 的路径；绝对路径见 `rbnx path capabilities`。

`robonix/lifecycle/driver` 是提供方共享的生命周期入口，不是业务数据接口。新软件包省略 Driver 条目时由框架自动使用该约定，不创建自己的 Driver TOML；显式声明共享 Driver 也受支持。

:::warning[后向兼容：已有命名空间 Driver]
各领域页面仍列出的 `<provider-namespace>/driver` 是已有软件包自己维护的兼容接口。目前仍可使用，但计划迁移到共享 Driver，且不能与共享 Driver 同时注册。完整兼容与迁移流程见[软件包与部署清单规范](../integration-guide/packaging-spec.md#42-已有命名空间-driver-的兼容流程)。
:::
