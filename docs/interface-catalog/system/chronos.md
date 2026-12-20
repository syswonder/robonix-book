---
title: 时间服务
---
<span id="chronos-robonixsystemchronos"></span>
# 时间服务（Chronos）

时间服务（Chronos）是 Robonix 的只读、无特权时间组件，由进程内时钟库（`system/chronos/clock`）与可选独立 Linux 守护进程 `robonix-chronos`（`system/chronos`）组成。它负责提供一致的参考时间、时钟质量报告、设备时钟到参考时钟的仿射转换模型，以及面向规划器的本地挂钟查询工具。Chronos 不修改宿主机系统时间，也不运行精确时间协议（Precision Time Protocol，PTP）监督；是否启用守护进程及是否使用其报告由部署与消费方自主决定。

能力约定 TOML 在 `capabilities/system/chronos/`，IDL 文件在 `capabilities/lib/chronos/`。部署配置、内部机制、进程内时钟库用法与排障步骤见[时间服务使用指南](../../components/chronos.md)，本页只描述接口与边界。

## 接口

| 能力约定 ID | 模式 | 当前实现传输 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|---|
| `robonix/system/chronos/quality` | `topic_out` | gRPC | [`chronos/ClockQualitySnapshot`](../../reference/idl.md#chronos-msg-clockqualitysnapshot-msg) | `system/chronos/quality.v1.toml` |
| `robonix/system/chronos/reference_time` | `topic_out` | gRPC | [`chronos/ReferenceQuality`](../../reference/idl.md#chronos-msg-referencequality-msg) | `system/chronos/reference_time.v1.toml` |
| `robonix/system/chronos/conversion_models` | `topic_out` | gRPC | [`chronos/ClockModelsSnapshot`](../../reference/idl.md#chronos-msg-clockmodelssnapshot-msg) | `system/chronos/conversion_models.v1.toml` |
| `robonix/system/chronos/observe_device_timestamp` | `rpc` | gRPC | [`chronos/ObserveDeviceTimestamp`](../../reference/idl.md#chronos-srv-observedevicetimestamp-srv) | `system/chronos/observe_device_timestamp.v1.toml` |
| `robonix/system/chronos/get_wall_time` | `rpc` | MCP | [`chronos/GetWallTime`](../../reference/idl.md#chronos-srv-getwalltime-srv) | `system/chronos/get_wall_time.v1.toml` |

内置 `robonix-chronos` 注册上表 5 条标准能力约定，并同时注册共享的 `robonix/lifecycle/driver`（gRPC）用于生命周期管理。

## 各接口的行为与边界

### 快照流（`quality`、`reference_time`、`conversion_models`）

三条服务端流均从最新缓存快照开始发送，慢速消费方自动合并到最新帧，不会形成无界积压。停用（`CMD_DEACTIVATE`）会立即终止已有流并返回 `UNAVAILABLE`，重新激活不会恢复旧流。

- `quality` 发布参考时钟质量、刷新健康状态以及直接域（`direct_domains`）与仿射域（`affine_domains`）质量报告。在首次成功采样之前，`report_available` 为 `false`，消费方必须忽略 `reference`、`observed_steady_ns` 和域数组；所有带 `has_*` 标志的可选字段在标志为 `false` 时载荷会被清零。
- `reference_time` 发布当前参考时钟读数与代际（`generation`），刷新间隔不超过 100 毫秒，独立于较慢的 `quality.refresh_interval_ns`。
- `conversion_models` 为延迟加入的消费方提供全部仿射域的完整视图。模型变化与心跳仅在每次质量刷新（`quality.refresh_interval_ns`）时检查；无变化且已有快照时，会在距上次发布满 10 秒后的首次质量刷新检查时发送一次心跳。

### 设备观测上报（`observe_device_timestamp`）

生产方通过该 RPC 提交原始设备时间戳（`domain_id`、`session_id`、`device_generation`、`sequence_id`、`device_timestamp_ns`），由 Chronos 在入口处即时采样宿主机参考时间完成配对，不接受调用方自行填写参考时间。

- 响应中的 `accepted=true` 仅在核心拟合接受该观测后返回，不代表仅进入队列。
- 当前已有 64 条未完成观测、内部队列已满或入口采样无法立即获取时钟锁时，直接返回 `RESOURCE_EXHAUSTED`，避免排队等待引入配对延迟。
- 每个域维护最近 64 个已退役 `session_id` 的滑动窗口，拒绝退役会话、过时 `device_generation` 以及重复或乱序的 `sequence_id`（返回 `FAILED_PRECONDITION`）。超出窗口的旧会话 ID 会被淘汰，生产方在会话退役后不应继续发送。
- 收到新的 `session_id` 或更高的 `device_generation` 时，Chronos 重置对应时钟域并返回 `accepted=false`，要求生产方提交下一条新鲜观测，不拿跨越重置边界的样本参与拟合。

### 本地转换模型语义（`conversion_models`）

`ClockModelSnapshot` 将域当前状态（`generation`、`reference_generation`、`model_version`、`state`、`reason`）与保留的模型参数 `ClockModelParameters` 分开携带，因为保留系数可能属于更早的代际。消费方使用参数在本地执行换算时应遵守以下规则：

- 先检查 `has_model`、模型 `state`、`generation` 与 `reference_generation`。
- 当 `has_wrap_period=false` 时，直接用原始设备时间戳作为 `normalized_device_ns`。当 `has_wrap_period=true` 时，根据 `wrap_period_ns`、`latest_raw_device_ns` 和 `wrap_offset_ns` 展开回绕，得到 `normalized_device_ns`。
- 两种情况都要检查 `normalized_device_ns` 是否落在闭区间 `[valid_from_device_ns, valid_until_device_ns]` 内。越界时，有回绕的模型返回 `TimestampOutsideModel` 错误。无回绕的模型允许外推，但结果中的 `within_validity=false`，不确定度 `uncertainty_ns` 为 `u64::MAX`。
- 定义 `delta = normalized_device_ns - device_anchor_ns`，使用带溢出检查的 128 位整数算术计算 `reference_anchor_ns + delta + round(delta * rate_adjust_ppb / 1e9) + residual_offset_ns`，其中 `delta * rate_adjust_ppb / 1e9` 采用最近整数、精确半值远离零（ties away from zero）的舍入规则。

### 挂钟时间工具（`get_wall_time`）

`robonix/system/chronos/get_wall_time` 通过模型上下文协议（Model Context Protocol，MCP）暴露在与 gRPC 相同的监听地址的 `/mcp` 路径上（默认 `http://127.0.0.1:50094/mcp`）。规划器（Pilot）通过 Atlas 发现该工具，执行器（Executor）通过 MCP 调用。

- 该工具不接受任何参数；响应的 `datetime` 字段是 RFC 3339 时间字符串，精确到秒，包含本地 UTC 偏移。
- 时区默认跟随 Chronos 进程所在宿主机，可通过 `TZ` 环境变量覆盖。
- Chronos 处于非 `ACTIVE` 状态、无法读取挂钟时间或无法解析本地时区时，调用返回错误。

### 生命周期（`robonix/lifecycle/driver`）

`robonix-chronos` 启动注册能力后，会在 10 秒预算内自调用 `Driver(CMD_INIT)` 与 `Driver(CMD_ACTIVATE)` 进入 `ACTIVE`：

- `CMD_INIT`（0）：校验配置、初始化进程参考时钟与后台质量评估运行时及观测工作线程；初始化后不允许在线修改配置，修改配置需重启进程。
- `CMD_ACTIVATE`（1）：启动快照发布线程并开放观测与 MCP 查询。
- `CMD_DEACTIVATE`（2）：终止全部已有流并暂停发布，保留运行时与各域会话身份历史。
- `CMD_SHUTDOWN`（3）：停止发布与工作线程、向 Atlas 上报 `TERMINATED` 并关闭服务。
