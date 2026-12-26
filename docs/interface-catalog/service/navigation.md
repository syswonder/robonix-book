---
title: 导航
---
<span id="导航-robonixservicenavigation"></span>
# 导航

导航服务承担<strong>目标式</strong>运动：消费方给出地图坐标系中的目标，服务内部完成路径规划与避障。当前参考实现由 Nav2 产生速度，并经最终速度保护器发布 ROS 2 话题 `/cmd_vel`；底盘如何接收该话题由机器人部署完成。该话题名不是 `robonix/primitive/chassis/twist_in` 能力约定 ID，当前参考实现也不通过 Atlas 解析这条契约。智能体和规划器应调用导航的 MCP 能力，不直接生成瞬时速度命令。

部署配置、参数体系与排障步骤见[导航服务使用指南](../../components/navigation.md)，本页只描述接口。

能力约定 TOML 在 `capabilities/service/navigation/`；直接使用的IDL 文件位于 `capabilities/lib/{navigation,lifecycle,common_interfaces}/`。

新软件包省略 Driver 条目，由框架自动注册共享的 `robonix/lifecycle/driver`；显式选择共享 Driver 的行为相同。未实现生命周期回调时，框架记录警告并执行空操作。

:::warning[后向兼容：导航服务命名空间 Driver]
`robonix/service/navigation/driver`、`lifecycle/Driver` 和 `service/navigation/driver.v1.toml` 只用于仍由软件包自行维护 Driver TOML 的旧实现。目前仍可使用，但计划迁移到共享 Driver；两种 Driver 不能同时注册。详见[生命周期兼容流程](../../integration-guide/packaging-spec.md#42-已有命名空间-driver-的兼容流程)。
:::

## 接口

| 能力约定 ID | 模式 | 参考实现传输 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|---|
| `robonix/service/navigation/navigate` | `rpc` | gRPC + MCP | [`navigation/Navigate`](../../reference/idl.md#navigation-srv-navigate-srv) | `service/navigation/navigate.v1.toml` |
| `robonix/service/navigation/navigate/status` | `rpc` | gRPC + MCP | [`navigation/GetNavigationStatus`](../../reference/idl.md#navigation-srv-getnavigationstatus-srv) | `service/navigation/navigate/status.v1.toml` |
| `robonix/service/navigation/navigate/cancel` | `rpc` | gRPC + MCP | [`navigation/CancelNavigation`](../../reference/idl.md#navigation-srv-cancelnavigation-srv) | `service/navigation/navigate/cancel.v1.toml` |
| `robonix/service/navigation/adjust_speed` | `rpc` | gRPC + MCP | [`navigation/AdjustNavigationSpeed`](../../reference/idl.md#navigation-srv-adjustnavigationspeed-srv) | `service/navigation/adjust_speed.v1.toml` |
| `robonix/service/navigation/set_speed_limit` | `rpc` | gRPC + MCP | [`navigation/SetNavigationSpeedLimit`](../../reference/idl.md#navigation-srv-setnavigationspeedlimit-srv) | `service/navigation/set_speed_limit.v1.toml` |
| `robonix/service/navigation/get_speed_limit` | `rpc` | gRPC + MCP | [`navigation/GetNavigationSpeedLimit`](../../reference/idl.md#navigation-srv-getnavigationspeedlimit-srv) | `service/navigation/get_speed_limit.v1.toml` |

三条速度接口构成动态速度策略：`adjust_speed` 按部署配置的百分比步长把当前导航调快、调慢或恢复默认；`set_speed_limit` 直接设置部署最大速度的显式百分比；`get_speed_limit` 只读地返回配置上限与当前生效限速。前两者默认作用于当前导航目标、目标结束后自动恢复，`persist=true` 时改为作用于提供方会话。

`navigate(goal: geometry_msgs/PoseStamped)` 返回提供方分配的 `run_id`，消费方用它通过 `navigate/status` / `navigate/cancel` 寻址同一个目标。`detail` 只是一句人类可读的说明（接受或拒绝的原因），不是结构化数据，消费方不应解析其内容。

参考实现位于主仓库 [`services/navigation`](https://github.com/syswonder/robonix/tree/dev/services/navigation)（室外导航见 [`services/navigation_outdoor`](https://github.com/syswonder/robonix/tree/dev/services/navigation_outdoor)）。它把 `navigate`、`navigate/status`、`navigate/cancel` 接到 Nav2 的 `navigate_to_pose` 动作；`provider_ids` 必须绑定地图、底盘里程计和激光雷达。使用三维激光雷达时，改绑 `scan_cloud` 并显式配置 `scan_projection`。机器人部署仓库必须保存完整 `config/nav2_params.yaml` 并通过 `config.params_file` 引用；可用 `bt_xml_file` 指定本体行为树。共享仓库的 `config/nav2_params.example.yml` 只是中性模板，不是机器人配置组合。

缺少所选提供方时，`Driver(CMD_INIT)` 返回 `Deferred`；配置无效或 Nav2 启动失败时返回错误并清理子进程。部署程序应区分这两类结果，不能把 `Deferred` 当成已可导航。

> 实现文档：[README（部署目标、`params_file` 与 3D 雷达配置）](https://github.com/syswonder/robonix/blob/dev/services/navigation/README.md) · [`config.spec`（全部配置字段、类型与默认值）](https://github.com/syswonder/robonix/blob/dev/services/navigation/config.spec) · [实现注册](https://github.com/syswonder/robonix/blob/dev/services/navigation/nav2_wrapper/atlas_bridge.py)

各 server 与 plugin 的参数见 Nav2 官方 [Configuration Guide](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/)。本体尺寸、footprint、costmap、planner 和 controller 的实机调优见 [Tuning Guide](https://docs.nav2.org/rolling/configuration_and_development/tuning_guide/)。


## 参考

- Nav2 论文：Macenski S, Martín F, White R, Clavero J G。[The Marathon 2: A Navigation System](https://doi.org/10.1109/IROS45743.2020.9341207)。*IEEE/RSJ IROS*, 2020。
- 导航服务实现：主仓库 [`services/navigation`](https://github.com/syswonder/robonix/tree/dev/services/navigation) 与室外导航 [`services/navigation_outdoor`](https://github.com/syswonder/robonix/tree/dev/services/navigation_outdoor)。
