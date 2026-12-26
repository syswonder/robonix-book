---
title: 执行器
---
<span id="executor-robonixsystemexecutor"></span>
# 执行器（Executor）

执行器接收规划器产出的执行方案，按照 RTDL 的 `sequence`、`parallel` 和 `do` 结构调度，并以事件流返回执行结果。当前外部 `do` 调用只走MCP；目标为执行器自身时执行进程内置工具。gRPC 用于下表的方案控制面和技能的 `Driver(CMD_ACTIVATE)` 激活，执行器不直接读写 ROS 2 话题。安全监督器（Sentinel，`robonix-sentinel`）作为独立系统服务运行，通过双向 `CheckCall` 契约与执行器解耦协作；在部署清单中启用 `system.sentinel` 并配置 `system.executor.sentinel_provider_id`（或启动参数 `--sentinel-provider-id`）后，能力调用会经过策略校验与运行时监控，详见[系统组件](../../architecture/components.md)。

能力约定 TOML 在 `capabilities/system/executor/`，IDL 文件在 `capabilities/lib/executor/` 与 `capabilities/lib/module_health/`。

## 接口

| 能力约定 ID | 模式 | 当前实现传输 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|---|
| `robonix/system/executor/execute` | `rpc_server_stream` | gRPC | [`executor/Execute`](../../reference/idl.md#executor-srv-execute-srv)（`pilot/Plan` → 流 `executor/RtdlEvent`） | `system/executor/execute.v1.toml` |
| `robonix/system/executor/control_plan` | `rpc` | gRPC | [`executor/ControlPlan`](../../reference/idl.md#executor-srv-controlplan-srv) | `system/executor/control_plan.v1.toml` |
| `robonix/system/executor/cancel_all_plans` | `rpc` | gRPC | [`executor/CancelAll`](../../reference/idl.md#executor-srv-cancelall-srv) | `system/executor/cancel_all_plans.v1.toml` |
| `robonix/system/executor/list_active_plans` | `rpc` | gRPC | [`executor/ListActivePlans`](../../reference/idl.md#executor-srv-listactiveplans-srv) | `system/executor/list_active_plans.v1.toml` |
| `robonix/system/executor/get_health` | `rpc` | gRPC | [`module_health/GetModuleHealth`](../../reference/idl.md#module-health-srv-getmodulehealth-srv) | `system/executor/get_health.toml` |

上表 5 条标准约定由内置执行器以 gRPC 注册。它们与下面的运行时 MCP 内置工具不是同一接口面。

`Execute(plan: pilot/Plan)` 流回 `RtdlEvent`：`plan_started` 表示方案开始，`node_state` 携带节点状态与叶子调用结果，`plan_complete` 给出方案终态。

## 异步能力执行

Executor 用一组同属一个提供方的 MCP 能力约定管理导航、抓取等长时间任务：

| 能力约定 ID | 作用 |
|---|---|
| `<id>` | 启动任务 |
| `<id>/status` | 查询任务状态 |
| `<id>/cancel` | 请求取消任务 |

只有 `/status` 和 `/cancel` 同时注册时，Executor 才把 `<id>` 识别为异步能力；两者都不存在时按同步能力执行，只存在其中一条时在主调用前报配置错误。该自动识别目前只适用于 MCP 能力调用。

主调用成功后，Executor 从响应中读取可选的 `run_id`，每 2 秒轮询一次 `/status`。状态响应必须包含 `state`，其值可以是 `PENDING`、`RUNNING`、`PAUSED`、`SUCCEEDED`、`FAILED`、`CANCELED`、`CANCELLED` 或 `TIMEOUT`，并可通过 `detail` 补充说明。`SUCCEEDED`、`FAILED`、`CANCELED` / `CANCELLED` 和 `TIMEOUT` 是终态。

方案取消时，Executor 会对仍在运行的异步调用请求 `<id>/cancel`。稳定、非空的 `run_id` 是并发运行的必要条件；为兼容旧提供方，空 `run_id` 会使状态与取消请求使用 `{}`，此时提供方必须把空请求解释为当前或最近一次运行。普通 RTDL 只需要调用主能力，不应手工插入轮询或取消节点。提供方的完整实现要求和示例见[开发者指南 14.5](../../developer-guide.md#145-mcp-与-grpc)。

## 能力结果验证

部署清单可以通过 `system.executor.verification` 为成功结束的能力调用配置 verifier。`overlap` 默认为 `false`，节点等待验证后只发出最终 `SUCCEEDED` 或 `FAILED`；设为 `true` 后，节点先发出非终态 `VERIFYING`，再发出唯一最终状态。`plan_complete` 等待所有验证结束，验证失败计入 `any_failed`，但不会取消或回滚已经开始的其他节点。

验证不通过或 verifier 不可用时，节点按失败关闭（fail-closed）语义变为失败。配置、规则匹配、开发方式和取消边界见[使用和开发结果验证](../../integration-guide/result-verification.md)，公共请求和响应字段见[结果验证接口](../service/verifier.md)。

## 运行时内置工具

执行器仍会在 Atlas 中注册 10 条 `robonix/system/executor/builtin/*` MCP 能力：`read_file`、`write_file`、`patch_file`、`list_dir`、`run_command`、`cancel_plan`、`get_all_plans`、`get_plan_status`、`stop_plan_at` 和 `read_capability_doc`。它们在 Atlas 中声明为 MCP 传输，但目标提供方正是 Executor 自身时，分发器会改走进程内实现，不连接其 `internal://...` 记账端点。

其中 `cancel_plan`、`get_all_plans`、`get_plan_status` 和 `stop_plan_at` 是迁移中的旧方案控制实现，Pilot 会把它们从模型可见的能力目录中移除。新的规划流程通过根级方案控制操作表达取消或停止意图，再由 Pilot 调用 `control_plan`；活动方案及其操作状态来自 `list_active_plans`。业务 RTDL 不应再调用这四条旧内置能力。其余内置工具仍可按模型能力使用。内置能力没有标准 TOML，它们属于当前 Executor 的运行时实现。

文件与命令工具以 `ROBONIX_WORKSPACE` 为边界；未设置时使用执行器的当前工作目录。部署方应把该目录和执行器进程权限视为模型可操作的安全边界。

## 方案控制

`control_plan` 是执行器控制面，不会创建新的 RTDL 方案。请求字段如下：

| 字段 | 含义 |
|---|---|
| `action` | `cancel`、`cancel_all` 或 `stop_at` |
| `plan_id` | `cancel` 和 `stop_at` 的目标方案 ID |
| `op_id` | `stop_at` 的目标操作 ID |
| `when` | `on_enter` 表示执行该操作前停止；`on_complete` 表示该操作得到最终状态后停止。空值默认为 `on_complete` |
| `wait_ms` | `cancel` 或 `cancel_all` 等待方案退出的最长时间；`0` 使用默认值 5000 ms |

响应中的 `success` 表示请求是否合法并已被接受。对 `cancel` / `cancel_all`，`completed` 表示目标方案是否在等待期限内离开活动表；对 `stop_at`，实现会在成功设置停止点后直接返回 `completed=true`，并不表示目标方案已经结束。取消是尽力而为：尚未执行的顺序节点会被跳过，正在运行且定义了取消接口的异步调用会收到取消请求，同步调用可能自然返回后才结束。

已经进入 `VERIFYING` 的叶子不会被方案取消覆盖：verifier 继续运行，叶子最终仍为 `SUCCEEDED` 或 `FAILED`。取消可以使其祖先操作符或方案最终成为 `CANCELED`。在重叠模式下，`stop_at(when="on_complete")` 也等待该节点的最终验证状态，而不是在原能力调用刚结束时触发。

`cancel_all_plans` 是保留的无参数兼容接口，只返回是否成功；新控制路径应使用 `control_plan(action="cancel_all")`，以获得等待结果和说明文本。

## 查询活动方案

`list_active_plans` 返回 `plans_json`。其顶层结构为：

```json
{
  "count": 1,
  "plans": [
    {
      "plan_id": "...",
      "description": "...",
      "op_count": 2,
      "cancelled": false,
      "stop_points": 0,
      "ops": [
        {
          "op_id": "1",
          "kind": "do",
          "description": "...",
          "provider_id": "mapping",
          "contract_id": "robonix/service/map/save_map",
          "state": "running"
        }
      ]
    }
  ]
}
```

该快照来自执行器的活动方案表。`state` 可以是 `pending`、`running`、`verifying`、`succeeded`、`failed`、`canceled`、`timeout` 或 `paused`。方案进入终态后会从表中移除，不应把历史记录与活动方案混在一起解释。
