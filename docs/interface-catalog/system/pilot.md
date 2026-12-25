---
title: 规划器
---
<span id="pilot-robonixsystempilot"></span>
# 规划器（Pilot）

规划器是规划和决策核心：接收任务，结合记忆与大语言模型产出方案，再交给执行器执行。任务入口 `robonix/system/pilot`（`SubmitTask`）通常由[交互服务](liaison.md)转发用户任务；`get_health` 返回规划器模块自身的健康报告。

能力约定 TOML 在 `capabilities/system/pilot.v1.toml` 与 `capabilities/system/pilot/`，IDL 文件在 `capabilities/lib/pilot/` 与 `capabilities/lib/module_health/`。

## 接口

| 能力约定 ID | 模式 | 当前实现传输 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|---|
| `robonix/system/pilot` | `rpc_server_stream` | gRPC | [`pilot/SubmitTask`](../../reference/idl.md#pilot-srv-submittask-srv)（`pilot/Task` → 流 `pilot/PilotEvent`） | `system/pilot.v1.toml` |
| `robonix/system/pilot/get_health` | `rpc` | gRPC | [`module_health/GetModuleHealth`](../../reference/idl.md#module-health-srv-getmodulehealth-srv) | `system/pilot/get_health.toml` |

`SubmitTask(task: pilot/Task)` 返回一条 `PilotEvent` 流。事件类型包括自然语言增量、方案、批次结果、状态、最终回复、节点状态和任务状态；该接口不暴露模型的内部思维链。用户身份放在 `Task.context_json.user_id` 中。

**一个任务通常对应多个方案。** 规划器不是一次规划到底，而是产出一个方案、等 Executor 执行完、看结果再规划下一个，直到任务达成或失败。所以同一条任务的事件流里会反复出现规划与执行的交替，客户端界面上表现为多次「Planning the next step」，每个方案有自己的 `plan_id` 和轮次编号。排障时要按方案看，而不是把整条任务当成一次调用。

内置规划器将上表 2 条约定以 gRPC 注册。没有配置模型目录时，运行时必须给出 OpenAI 兼容视觉语言模型（Vision-Language Model，VLM）的 `upstream`、`api_key` 和 `model`；配置目录后可以不写 `upstream` 和 `model`，由 Pilot 按特性解析，也可以只写 `model` 选择目录条目。`api_format` 当前只支持 `openai`，配置细节见[模型目录与用量记录](../../architecture/llm-model-access.md)。启动时可选加载 Soma YAML；规划器刻意不把 URDF 注入提示，模型不需要推理链节几何。URDF 仍由 Soma 的 `get_urdf` 提供给 TF/RViz/运动规划等消费方。每轮规划前刷新 Soma `get_health`，并尝试经 Executor 调用 Scene `get_robot_context`。当前不会自动查询 Vitals。这些上下文和长期记忆均可降级；Executor 则是执行生成方案所需的运行依赖。

## 运行时模型切换、思考强度与上下文控制

当规划器在 Atlas 注册 `robonix/system/pilot` 时，会在能力描述中声明 `pilot_control_v1`。支持该协议的客户端可在不重启规划器的前提下，通过 `Task.context_json` 动态调整当前会话的模型与生成参数，并订阅结构化上下文和遥测快照；不传以下字段的旧客户端保持原有行为不变。

### `Task.context_json` 运行时字段

| 字段 | 类型 | 说明 |
|---|---|---|
| `model_id` | `string` | 切换到 `ROBONIX_LLM_CATALOG` 中的指定条目 ID；传空字符串时恢复启动默认模型 |
| `reasoning_effort` | `string` | 调整思考强度，支持 `auto`（恢复默认）、`none` 或 `off`（关闭推理）、`minimal`、`low`、`medium`、`high`、`max`；另兼容 `thinking: false` 等效于 `none`。启动默认值可在部署清单 `system.pilot.vlm.reasoning_effort` 或参数 `--vlm-reasoning-effort` 中指定 |
| `temperature` | `number \| null` | 显式覆盖采样温度；传 `null` 恢复默认 |
| `max_tokens` | `integer \| null` | 显式覆盖单次回复输出上限；传 `null` 恢复默认 |
| `pilot_telemetry` | `boolean` | 设为 `true` 时，在 `SessionStatusEvent.message` 中通过 `__robonix_pilot_meta__:` 前缀附带结构化运行时快照（激活模型、目录列表、上下文占用分布、压缩状态以及吞吐/首字延迟/缓存命中/恢复计数） |
| `pilot_control` | `string` | 会话级控制动作，不触发新一轮规划执行。支持 `inspect`（拉取当前目录、配置、上下文与遥测快照）、`set_config`（即时生效上述覆盖字段）和 `compact`（立即触发一次历史压缩） |

在 `pilot_control: "compact"` 或上下文接近预算自动触发历史压缩时，摘要调用会自动将 `reasoning_effort` 设为 `none`，以避免推理模型在摘要阶段消耗过长延迟；压缩完成后通过运行时快照回报压缩前后的 token 数、折叠消息数与状态。

## 模型调用容错与自动恢复

规划器在规划循环中对常见的模型接口异常执行分层恢复，避免因单次瞬态抖动或截断中断任务：

| 异常类型 | 恢复策略 |
|---|---|
| 输出被长度截断（`finish_reason: length`） | 自动尝试续写或降低思考强度后重试，不直接将半截 JSON 返回给用户 |
| 上下文窗口溢出 | 自动触发紧急历史压缩释放空间，然后重试当前规划轮次 |
| 瞬态网络与上游故障（HTTP 429、5xx、空响应、流提前断开） | 按退避策略自动重试，同时向客户端推送带等待秒数的实时心跳状态 |
| 可选生成参数不兼容 | 上游拒绝 `reasoning_effort`、`temperature` 或 `max_tokens` 时自动剥离对应参数重发，并记住该端点的兼容策略 |

仅在重试耗尽或遇到不可恢复错误（例如鉴权失败、配置缺失或额度耗尽）时，规划器才终止当前任务，并返回包含模型标识、错误分类与处理建议的诊断信息。
