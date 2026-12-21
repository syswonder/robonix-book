---
title: 时间服务使用指南
---

# 时间服务使用指南

本页面向需要在部署中启用时间服务（Chronos）、接入外部设备时钟对齐，或在 Rust 与 Python 组件中直接使用进程内时钟库的开发者。前置条件是 Linux 运行环境以及可通过 `rbnx boot` 正常启动的 Atlas 实例。读完本页可以完成：在部署清单中启用或独立运行 `robonix-chronos`、通过 Atlas 与 MCP 验证服务就绪、编写并校验时钟域配置、在代码中调用 `robonix-chronos-clock`，以及排查常见启动与同步错误。

接口清单、能力约定（Contract）ID 与载荷定义都在[时间服务接口页](../interface-catalog/system/chronos.md)，这里不重复。

## 时间服务负责什么

Chronos 在 Robonix 中以两种形态存在：

- **进程内时钟库（`system/chronos/clock`）**：零守护进程依赖的 Rust 库（`robonix-chronos-clock`）及可选 Python 原生扩展（`robonix_chronos_clock`）。Atlas、Scribe、Liaison、Pilot 和 Vitals 等内置组件直接链接该库读取时间，避免与中心守护进程产生循环依赖。
- **可选系统守护进程（`robonix-chronos`，`system/chronos`）**：运行在 Linux 上的独立进程，负责维护设备时钟仿射拟合模型、周期性评估时钟质量、通过 gRPC 流发布快照与转换模型，并通过模型上下文协议（Model Context Protocol，MCP）向规划器暴露当前本地挂钟时间。

Chronos 将系统对时间的使用严格拆分为三类语义：

| 时钟类别 | 底层来源 | 典型用途 | 设计边界 |
|---|---|---|---|
| 参考时间（Reference Time） | Linux `CLOCK_REALTIME`（经双括号采样） | 设备时间对齐目标、对外发布的参考时间戳 | 不可用或读取失败时显式报错，绝不伪造 `0` |
| 单调时间（Steady Time） | Linux `CLOCK_MONOTONIC` | Atlas 心跳淘汰、Vitals 模块健康 TTL、网络与停机超时 | 永不回跳，不受宿主机挂钟跳变影响 |
| 挂钟时间（Wall Time） | 独立通道读取的 `CLOCK_REALTIME` | Scribe 日志、Pilot 对话归档、`get_wall_time` MCP 工具 | 与参考时间独立；质量降级时仍可供日志读取并向 `stderr` 输出单次告警 |

Chronos 是只读、无特权的组件：它不调用 `clock_settime` 修改宿主机系统时间，也不负责精确时间协议（Precision Time Protocol，PTP）硬件监督。不需要设备时钟建模、时钟质量流或 `get_wall_time` 工具的部署可以完全省略 `system.chronos`。

## 启动时间服务

### 通过 `rbnx boot` 启动

在机器人部署仓库的 `robonix_manifest.yaml` 中加入 `system.chronos` 块即可按需启用。`rbnx boot` 会将其作为内置 Rust 二进制，在 Atlas 之后立即启动：

```yaml
system:
  atlas:
    listen: 127.0.0.1:50051
  chronos:
    listen: 127.0.0.1:50094
    provider_id: chronos
    log: info
    core:
      reference:
        kind: linux_system
```

省略 `system.chronos` 时，`rbnx boot` 不会启动 Chronos。省略 `atlas_endpoint` 时，`rbnx` 自动将 `system.atlas.listen` 作为 `--atlas` 传入。

### 独立运行与命令行参数

在 Robonix 源码根目录先启动 Atlas，再独立运行 `robonix-chronos`：

```bash
cargo run -p robonix-chronos -- \
  --atlas 127.0.0.1:50051 \
  --listen 127.0.0.1:50094
```

支持的命令行参数与环境变量如下（优先级：`CLI / 环境变量 > --config-json > --config YAML > 默认值`）：

| 参数 / 环境变量 | 默认值 | 说明 |
|---|---|---|
| `--config <YAML_PATH>` | 无（默认仅 `linux_system`） | 读取包含 `chronos.core` 的 YAML 配置文件 |
| `--config-json <JSON>` | `{}` | 内联系统清单 JSON（由 `rbnx boot` 转发）；其中的 `core` 会覆盖 `--config` |
| `--atlas <ADDR>` / `ROBONIX_ATLAS` | `127.0.0.1:50051` | Atlas gRPC 地址 |
| `--listen <ADDR>` | `127.0.0.1:50094` | gRPC 与 MCP 共用的监听地址。绑定 `0.0.0.0` 或 `::` 时会向 Atlas 公告回环地址；跨主机访问需指定可达的主机 IP |
| `--provider-id <ID>` | `chronos` | 注册到 Atlas 的提供方 ID，必须非空且不含首尾空白 |
| `--log <LEVEL>` | 无 | 写入 Scribe 文件日志的级别 |
| `TZ`（环境变量） | 宿主机时区 | 覆盖 `get_wall_time` 返回的本地时区偏移 |

### 验证服务就绪

在部署目录运行以下命令确认能力注册、MCP 工具可见性与运行日志：

```bash
# 1. 查看完整能力输出，核对 chronos 为 ACTIVE，包含 5 条 Chronos 能力与共享 robonix/lifecycle/driver
rbnx caps -v

# 2. 核对 Pilot 可发现 get_wall_time 工具
rbnx tools | grep get_wall_time

# 3. 查看 info 级日志确认服务就绪，并单独检查 warn 及以上告警
rbnx logs -t chronos -l info
rbnx logs -t chronos -l warn
```

服务就绪后，`rbnx logs -t chronos -l info` 应输出 `Chronos ready on 127.0.0.1:50094 as 'chronos'`，且 `rbnx caps -v` 中 `chronos` 状态为 `ACTIVE`，同时列出 5 条 `robonix/system/chronos/*` 能力与共享 `robonix/lifecycle/driver`。

## 工作原理

```mermaid
flowchart TB
  OS["Linux POSIX 时钟<br/>CLOCK_REALTIME / BOOTTIME / MONOTONIC"] --> CLK["robonix-chronos-clock<br/>双括号采样 · 三时钟分离"]
  CLK --> CORE["ChronosCore + QualityRuntime<br/>仿射拟合 · 六态状态机 · 后台刷新"]
  RPC["gRPC ObserveDeviceTimestamp<br/>64 并发槽位 · 非阻塞 try_lock"] --> OBS["ObservationWorker<br/>SourceIdentity 会话守卫"]
  OBS --> CORE
  CORE --> PUB["PublicationWorker<br/>tokio::sync::watch 最新值合并"]
  PUB --> STREAMS["gRPC 快照流<br/>quality / reference_time / conversion_models"]
  CLK --> MCP["MCP /mcp<br/>robonix/system/chronos/get_wall_time"]
```

### 双括号采样与参考代际

进程内时钟库在读取 Linux `CLOCK_REALTIME` 时，会在前后嵌套读取 `CLOCK_MONOTONIC` 与 `CLOCK_BOOTTIME`，并在最后读取 `clock_getres` 与完成时刻的 `CLOCK_BOOTTIME`（全部只读调用成功前不修改任何状态）：

- **不确定度界定**：取 `max(boot_span, steady_span)` 的半宽向上取整并加上时钟分辨率，作为本次采样的不确定度上界。线程若在读时钟期间被操作系统调度抢占，不确定度会立刻反映出来，超过 `max_uncertainty_ns` 时标记 `available=false`。
- **抗休眠误报的代际检测**：系统通过比较相邻两次采样的 `CLOCK_REALTIME` 增量与 `CLOCK_BOOTTIME` 增量判断挂钟是否发生阶跃跳变。由于宿主机休眠期间 `CLOCK_BOOTTIME` 与 `CLOCK_REALTIME` 同步前进，正常休眠唤醒不会误触发 `generation` 递增；真正的挂钟回拨或大步跳变则会严格递增 `generation`。

### 设备时钟仿射模型与六态状态机

对于硬件上电计数（`device_uptime`）的传感器，`ChronosCore` 以窗口首样本为锚点，先用 `i128` 求出相对差值，再转为 `f64` 做居中最小二乘斜率拟合，最后舍入为版本化的整数仿射参数（锚点、`rate_adjust_ppb`、`residual_offset_ns`、不确定度上界、有效区间与回绕状态）；下游或核心执行时间戳换算时，再使用带溢出检查的 `i128` 整数算术。每个仿射域维护显式的六态同步状态机：

| 状态 | 编码 | 含义与典型触发条件 |
|---|---|---|
| `Initializing` | `0` | 时钟域注册后，已接受的观测数尚未达到 `minimum_observations`。重置后，观测数不足时仍保持 `Reset` |
| `Tracking` | `1` | 拟合完成且最新观测年龄不超过 `tracking_timeout_ns`，不确定度在阈值内 |
| `Holdover` | `2` | 超过 `tracking_timeout_ns` 未收到新观测，依托已有斜率继续推算；保持时长从 `tracking_timeout_ns` 到期后起算，不确定度按 `max_drift_ppm` 随保持时长线性增长 |
| `Reset` | `3` | 显式重置或设备时间戳因非回绕原因倒退时，Chronos 丢弃旧模型（`has_model=false`）。参考时钟的 `generation` 增加时，Chronos 保留旧模型的系数和代际信息，并将旧模型标记为 `Unsynced`，直到重新拟合 |
| `Unsynced` | `4` | 保持时长（从 `tracking_timeout_ns` 到期后起算）超过 `holdover_duration_ns`、滚大的不确定度超过 `max_uncertainty_ns`，或参考时钟当前不可用 |
| `Fault` | `5` | 拟合时发生算术溢出等内部故障，Chronos 回滚本次更新。显式重置、参考时钟的 `generation` 增加，或接受后续观测并成功更新模型，都能清除 `Fault` |

模型估计同时包含四项防护机制：

- **更新策略（`Step` / `Slew`）**：默认 `step` 立即应用新拟合参数；`slew` 按 `max_correction_ppm` 限速平滑拉偏，未收敛残差会叠加进 `uncertainty_ns`。
- **计数器回绕与观测间隔**：设置 `wrap_period_ns` 后，Chronos 根据回绕周期和最大漂移 `max_drift_ppm` 计算可区分回绕的时间上限。两次观测的接收间隔达到或超过上限时，Chronos 拒绝本次观测，需重置时钟域。在允许的间隔内，原始计数值倒退超过半个周期才算回绕，`wrap_offset_ns` 增加一个周期，代际不变。倒退量小于或等于半个周期时按设备时间戳倒退处理，开启新代际。
- **漂移容忍的离群值门限**：离群值判定会计入自上次接受观测以来的单调时间间隔与允许漂移量，确保合法频率变化与 `Holdover` 恢复样本可以更新模型，同时继续拦截大幅异常残差。
- **并发与会话守卫**：gRPC 观测入口使用读写锁（`RwLock`）支持多设备并发校验，并用 `try_lock()` 避免排队延迟污染参考采样；`ObservationWorker` 按域维护 64 条已退役 `session_id` 滑动窗口，拦截过时或乱序输入。

## 配置说明

### 清单与运行参数

部署清单的 `system.chronos` 块和 `--config-json` 使用严格解析（`deny_unknown_fields`），拼写错误的字段会在启动前直接报错。

| 字段 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `listen` | string | `127.0.0.1:50094` | gRPC 与 MCP 监听地址 |
| `atlas_endpoint` | string | `system.atlas.listen` 或 `127.0.0.1:50051` | Atlas 地址 |
| `provider_id` | string | `chronos` | Atlas 提供方 ID，必须非空且不含首尾空白 |
| `log` | string | 无 | Scribe 日志级别 |
| `core` | object | `reference.kind: linux_system` | 参考时钟、质量刷新周期与设备时钟域定义 |
| `reference_reader_command` | string[] | `[]` | 预留解析字段；当前固定基线仅支持 `linux_system` |
| `collect_observations` | bool | `false` | 预留解析字段；当前固定基线设为 `true` 会在激活时被拒绝 |
| `collect_ros_observations` | bool | `false` | 预留解析字段，配合 `collect_observations` 使用 |

### 时钟域配置（`core`）

下面是一份独立的 `--config` YAML 文件示例，展示参考时钟、质量刷新参数与一个 `affine_model` 设备时钟域的完整写法。将同一配置放进机器人部署清单（`robonix_manifest.yaml`）时，应将 `chronos` 置于 `system` 键下：

```yaml
chronos:
  core:
    reference:
      kind: linux_system
      max_uncertainty_ns: 1000000
      max_status_age_ns: 2000000000
      max_clock_step_ns: 100000000
    quality:
      refresh_interval_ns: 1000000000
      warning_interval_ns: 10000000000
    domains:
      front_camera_clock:
        capabilities:
          - provider_id: front_camera
            contract_id: robonix/primitive/camera/rgb
            transport: ros2
            timestamp_field: header.stamp
        timestamp:
          event: acquisition
          hardware: true
          time_scale: device_uptime
          resolution_ns: 1000
          uncertainty_ns: 1000000
        strategy:
          kind: affine_model
          observation:
            reference_at: host_receive_time
            sampling_interval_ns: 100000000
            fixed_delay_ns: 0
            uncertainty_ns: 2000000
          policy:
            minimum_observations: 3
            observation_window: 16
            max_drift_ppm: 500
            max_residual_ns: 5000000
            tracking_timeout_ns: 1000000000
            holdover_duration_ns: 3000000000
            max_uncertainty_ns: 10000000
            model_update:
              kind: step
```

启动前 `CoreConfig::validate()` 强制执行以下约束：

- `reference` 三个上限与 `quality` 两个周期均须大于 `0`。
- `domain_id` 长度为 1 至 128 字节且不含首尾空白；`(provider_id, contract_id, transport)` 在所有域之间全局唯一。
- `time_scale: device_uptime` 必须使用 `affine_model`，不能声明为 `direct`；`affine_model` 要求 `reference.kind` 为 `linux_system`。
- 可选采集身份三字段（`session_id_field`、`device_generation_field`、`sequence_id_field`）必须同时填写或同时省略，且字段路径必须是合法的点分 ASCII 标识符。
- 声明 `wrap_period_ns` 的 query 适配器域还须满足 `sampling_interval_ns + timeout_ns` 小于半圈歧义间隙，且 `timeout_ns <= 50_000_000`（50 毫秒）、`fixed_delay_ns == 0`。

## 在代码中使用进程内时钟库

只需要读取本地参考时间、单调时间或挂钟时间的组件，直接链接 `robonix-chronos-clock` 即可，无需启动 `robonix-chronos` 守护进程。

- **Rust**：在 `Cargo.toml` 中引入 `robonix-chronos-clock`。
- **Python**：使用 `uv` 从源码目录构建并安装带 `python` 特性的 ABI3 原生扩展（CPython 3.10+）。所有时间均为精确整数纳秒，且调用系统时钟前自动释放 GIL。在尚未创建 `.venv` 的 Robonix 源码根目录执行：

```bash
uv venv
uv pip install ./system/chronos/clock
.venv/bin/python -m unittest system/chronos/clock/tests/test_python.py
```

测试通过后会输出 `Ran 5 tests ... OK`。Rust 侧的 Python 特性单元测试可另外通过 `cargo test -p robonix-chronos-clock --features python` 运行。

常用进程内接口（Rust 与 Python 同名，时钟读失败分别返回 `io::Error` 与 `OSError`）：

| 函数 | 返回内容 | 说明 |
|---|---|---|
| `snapshot()` | `VirtualClockSnapshot` | 同一次采样返回的 `reference` 与 `steady` 组合快照 |
| `reference_time()` | `VirtualReferenceTime` | 当前参考时间戳、代际、不确定度与可用性 |
| `reference_timestamp_ns()` | 整数纳秒 | 参考时间不可用或为负时直接报错 |
| `steady_time()` | `VirtualSteadyTime` | 单调纳秒时间戳，不受参考配置或挂钟跳变影响 |
| `wall_time()` / `wall_timestamp_ns()` | `VirtualReferenceTime` / 整数纳秒 | 独立挂钟通道；质量降级时 `wall_timestamp_ns` 仍返回读数并向 `stderr` 告警 |
| `configure_reference(...)` / `update_reference_time(...)` | 无 | 仅 Linux；切换进程参考配置或注入外部参考读数 |

## 当前版本边界与兼容性

:::note[源码基线与能力边界]

本手册固定对应 Robonix 源码提交 `a9785926`（见仓库根目录 `ROBONIX_SOURCE_REVISION`）。在该修订上：

- **平台限制**：`robonix-chronos` 守护进程与 Linux 时钟读取仅支持 Linux；其他平台仅可运行不依赖 OS 时钟的确定性单元测试。
- **参考时间源**：激活时仅支持 `linux_system` 参考源。配置 `reference.kind: ros_time` 会在 `CMD_ACTIVATE` 阶段返回错误 `ROS reference input is not available in this version`。ROS 2 `/clock` 仿真参考支持已于后续 `dev` 分支提交 `028e44c8`（PR #341）合入。
- **设备观测采集**：配置解析器支持校验自动采集字段，但 `collect_observations: true` 在当前修订的激活阶段会被拒绝（`automatic collection is not available in this version; submit observations through gRPC`）。当前请通过 gRPC 接口 `robonix/system/chronos/observe_device_timestamp` 上报设备观测。
- **无特权约束**：不支持修改宿主机系统时间或管理 PTP 硬件时钟。

:::

## 定位常见问题

**启动或激活失败，日志提示 `ROS reference input is not available` 或 `automatic collection is not available`。** 将清单或配置中的 `core.reference.kind` 保持为 `linux_system`，并将 `collect_observations` 保持为 `false`，改用 gRPC 接口 `robonix/system/chronos/observe_device_timestamp` 上报设备观测。版本与能力边界见[当前版本边界与兼容性](#当前版本边界与兼容性)。

**Pilot 或 Executor 调用 `get_wall_time` 返回错误，或返回时区与预期不符。** 先执行 `rbnx caps -v` 确认 `chronos` 处于 `ACTIVE` 状态，再检查 `rbnx logs -t chronos -l warn` 是否存在宿主机时钟读取或质量告警。容器内默认可能使用 UTC，可在运行环境中设置 `TZ`（例如 `TZ=Asia/Shanghai`）指定本地时区。

**调用 `observe_device_timestamp` 返回 `RESOURCE_EXHAUSTED`、`FAILED_PRECONDITION` 或 `accepted=false`。** `RESOURCE_EXHAUSTED` 表示同时在途请求达到 64 条、队列满或时钟锁繁忙，调用方应等待下一采样周期重新采样并重试，不要复用旧时间戳；`FAILED_PRECONDITION` 通常由已退役 `session_id`、过时 `device_generation` 或重复/倒退 `sequence_id` 引起；当设备重启换用新 `session_id` 时，第一条跨界观测会触发域重置并返回 `accepted=false`，属预期行为，发送下一条新鲜观测即可重新开始拟合。

**设备时钟域长期停在 `Initializing` 或退化为 `Holdover` / `Unsynced`。** 订阅 `robonix/system/chronos/quality` 查看对应域的 `accepted_observations`、`rejected_observations`、`last_observation_age_ns` 与 `reason`：样本数未满 `minimum_observations` 会停在 `Initializing`；观测中断超过 `tracking_timeout_ns` 进入 `Holdover`，此后保持时长从跟踪超时起算，累计中断超过 `tracking_timeout_ns + holdover_duration_ns`（以上方配置为例，中断超过 1 秒进入 `Holdover`，超过 4 秒因时长超限进入 `Unsynced`）或不确定度提前增长超过 `max_uncertainty_ns` 时降级为 `Unsynced`；若 `rejected_observations` 持续增长，检查设备时间戳抖动是否超出 `max_residual_ns` 与 `max_drift_ppm` 配置。
