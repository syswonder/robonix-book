---
title: 安全策略
---
<span id="sentinel-robonixsystemsentinel"></span>
# 安全策略（Sentinel）

安全策略（Sentinel，`robonix-sentinel`）是 Robonix 的能力调用策略裁决组件，通过双向 gRPC 流响应 `Executor` 的调用前检查，并向 Keystone 管理员提供规则查询与原子替换接口。

能力约定 TOML 在 `capabilities/system/sentinel/`，IDL 文件在 `capabilities/lib/sentinel/`。部署配置、JSON 规则语法、评估语义与 Webots 演示见[安全策略使用指南](../../components/sentinel.md)，本页只列接口契约与行为边界。

## 接口

| 能力约定 ID | 模式 | 当前实现传输 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|---|
| `robonix/system/sentinel/check_call` | `rpc_bidirectional_stream` | gRPC | [`sentinel/CheckCall`](../../reference/idl.md#sentinel-srv-checkcall-srv) | `system/sentinel/check_call.v1.toml` |
| `robonix/system/sentinel/list_rules` | `rpc` | gRPC | [`sentinel/ListRules`](../../reference/idl.md#sentinel-srv-listrules-srv) | `system/sentinel/list_rules.v1.toml` |
| `robonix/system/sentinel/replace_rules` | `rpc` | gRPC | [`sentinel/ReplaceRules`](../../reference/idl.md#sentinel-srv-replacerules-srv) | `system/sentinel/replace_rules.v1.toml` |

上表全部 3 条契约的 `llm_callable` 均为 `false`。内置 `robonix-sentinel` 同时注册共享的 `robonix/lifecycle/driver`（gRPC）。

## 行为边界

### `check_call` 双向流

- Executor 发送 [`sentinel/CheckCallInput`](../../reference/idl.md#sentinel-msg-checkcallinput-msg)，Sentinel 返回 [`sentinel/CheckCallDecision`](../../reference/idl.md#sentinel-msg-checkcalldecision-msg)，二者通过 `execution_id` 与 `timing` 关联；终止状态由 [`sentinel/DispatchState`](../../reference/idl.md#sentinel-msg-dispatchstate-msg) 报告。
- 内置 JSON 策略服务仅在 `BEFORE` 阶段返回 `ALLOW` 或 `DENY` 后关闭流；自定义策略实现可按需请求 `WHILE` 和 `AFTER` 阶段持续监控。

### `list_rules` 与 `replace_rules`

- 两条管理接口均要求有效的 Keystone `admin` 会话。
- `replace_rules` 在应用前先执行完整语法与类型校验并写入持久化规则文件；校验失败时不修改当前生效规则。
