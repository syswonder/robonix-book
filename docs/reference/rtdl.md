# RTDL 模型输出规范

本页定义规划器（Pilot）每一轮规划时，大模型必须返回的 JSON 对象格式，即机器人任务描述语言（Robot Task Description Language，RTDL）的回复格式。本页适用于两类场景：为 Pilot 接入新的模型后端，以及训练模型或生成训练数据。

本页依据的源码修订号见手册仓库根目录的 `ROBONIX_SOURCE_REVISION`。格式的权威实现是 Pilot 的流式解析器 `system/pilot/src/rtdl_stream.rs`、任务字段解析 `system/pilot/src/tasks.rs`，以及 Executor 的表达式求值 `system/executor/src/expression.rs`。本页与实现不一致时，以实现为准。

## 回复对象

模型每轮只返回一个 JSON 对象，前后不加任何文字。字段按下表顺序给出：

| 字段 | 类型 | 说明 |
|-|-|-|
| `content` | 字符串 | 展示给用户的文字，可以为空字符串。 |
| `message_updates` | 数组 | 把本轮新到达的用户消息归入任务，见[任务字段](#任务字段)。无需调整时为 `[]`。 |
| `rtdl_parent_task_id` | 字符串、整数或 `null` | `rtdl` 中的动作树所属的任务。本轮不下发动作树时为 `null`。 |
| `rtdl_description` | 字符串 | 动作树的简短说明。 |
| `rtdl` | 对象 | 一棵动作树，或一个方案控制操作，见[动作树节点](#动作树节点)和[方案控制操作](#方案控制操作)。 |
| `task_updates` | 数组 | 任务目标、完成标准和状态的更新。无变化时为 `[]`。 |

六个字段都必须出现，不允许出现其他字段，同一对象内的字段名不得重复。字段顺序有实际作用：Pilot 流式解析回复，读到 `message_updates` 和 `rtdl_parent_task_id` 之后才开始下发 `rtdl` 中已经完整的节点；`task_updates` 放在最后，因为它需要引用本轮下发的内容。

## 动作树节点

`rtdl` 为动作树时，根节点及其所有子节点都必须是下表六种之一：

| `op` | 必需字段 | 可选字段 | 含义 |
|-|-|-|-|
| `sequence` | `children` | — | 按顺序执行子节点，任一子节点失败后不再执行后面的子节点。 |
| `parallel` | `children` | — | 同时执行子节点。 |
| `do` | `cap`、`args` | `bind` | 调用一项能力。 |
| `if` | `condition`、`then` | `else` | 条件成立时执行 `then`，否则执行 `else`（未给出时跳过）。 |
| `repeat` | `count`、`body` | — | 执行 `body` 共 `count` 次，`count` 取 0 至 10000。 |
| `while` | `condition`、`max_iterations`、`body` | — | 条件成立时重复执行 `body`，最多 `max_iterations` 次，取 1 至 10000。执行满次数后条件仍成立时，该节点失败。 |

每个节点还必须带两个公共字段：

- `op_id`：固定写 `0`，Pilot 会分配实际编号。
- `description`：说明这一步做什么。

节点只能包含上表列出的字段和这两个公共字段，出现其他字段时整个回复被拒绝。`children`、`then`、`else` 和 `body` 中的值也必须是节点。

### 能力调用

`do` 节点的 `cap` 必须与当前能力目录中列出的名称完全一致。名称由提供方编号和能力约定编号组成，格式为 `PROVIDER_ID.AREA_LEAF`：

- `PROVIDER_ID`：部署中提供该能力的组件编号。
- `AREA_LEAF`：取能力约定编号的最后两段，用下划线连接。例如 `robonix/system/scene/find` 对应 `scene_find`。

同一项能力约定由不同提供方实现时，名称中的 `PROVIDER_ID` 不同。能力目录每轮随请求提供给模型，模型不得使用目录之外的名称。

`args` 是该能力约定请求类型的 JSON 表示，字段名与 ROS IDL 一致，见[能力约定参考](contracts.md)和 [ROS IDL 参考](idl.md)。参数中的任意位置都可以写变量引用，Executor 在调用前把引用替换为变量的值。

Executor 内置的 `run_python` 和 `run_command` 不使用 ROS IDL，参数以能力目录给出的 JSON Schema 为准：

- `run_python` 必须且只能给出 `code` 或 `path` 之一。同一会话内的多次调用共用 Python 变量，不同方案之间也保留。这些变量与下文 `bind` 保存的变量无关。
- `wait_seconds` 可选，取 1 至 120 的整数，默认 15。调用超过该秒数仍未结束时，Pilot 收到一次进度。调用继续执行，依赖它的节点继续等待。模型不应为了查看进度而重复调用。

### 变量与表达式

`do` 节点设置 `bind` 后，调用成功并通过验证时，其输出以该名称保存为变量。变量的规则如下：

- 变量名不能为空，首尾不能有空白字符。
- 变量只在同一个方案内有效，不同方案之间互不可见。
- 后面的顺序节点和循环的下一次迭代会覆盖同名变量。
- 只能引用已经完成的节点。并行的各分支不能写入同名变量，也不能引用其他分支写入的变量。

变量引用的格式为 `{"var":"NAME","path":["FIELD",0]}`。`NAME` 为变量名；`path` 可省略，其中字符串表示对象字段，非负整数表示数组下标。变量未定义或路径不存在时，该节点执行失败。

`if` 和 `while` 的 `condition` 可以是布尔值，也可以是以下形式的表达式：

```text
{"op": "OPERATOR", "args": [ARGUMENT, ...]}
```

| 运算符 | 参数个数 | 说明 |
|-|-|-|
| `eq`、`ne` | 2 | 判断两个 JSON 值相等或不等。 |
| `lt`、`le`、`gt`、`ge` | 2 | 比较大小，两个参数必须同为数字或同为字符串。 |
| `and`、`or` | 至少 1 | 逻辑与、逻辑或，按顺序求值并短路。 |
| `not` | 1 | 逻辑非。 |

参数可以是 JSON 常量、变量引用或嵌套的表达式，嵌套不超过 64 层。条件的求值结果必须是布尔值。

## 方案控制操作

`rtdl` 也可以是一个方案控制操作，用于取消正在运行的动作树。方案控制操作只能作为 `rtdl` 的整个值，不能嵌套在节点中：

| `op` | 必需字段 | 可选字段 | 含义 |
|-|-|-|-|
| `cancel_plan` | `plan_id` | `wait_ms` | 取消一个正在运行的方案。 |
| `cancel_all` | — | `wait_ms` | 取消所有正在运行的方案。 |

`plan_id` 必须取自请求中列出的运行中方案，可以写成字符串或整数。`wait_ms` 为等待取消完成的毫秒数，默认 5000，最大 30000。请求中没有列出运行中方案时，模型应返回空的 `sequence`，而不是方案控制操作。

## 任务字段

Pilot 为每个会话维护任务列表，并在每轮请求中给出任务状态和新消息的编号。用户消息编号形如 `m7`，任务编号形如 `T1`。三个任务字段的规则如下。

`message_updates` 把本轮新到达的消息归入任务：

```json
[{"message_id": "m7", "parent_task_id": "new"}]
```

`parent_task_id` 为 `"new"` 时新建任务，为某个进行中任务的编号时把消息移入该任务。只有自模型上一次回复以来新到达的消息可以调整归属。未调整的新消息归入最新的进行中任务；没有进行中的任务时，Pilot 自动新建一个。

`rtdl_parent_task_id` 指定本轮动作树所属的任务，取值为进行中任务的编号、`"new"` 或 `null`。一棵动作树只能包含一个任务的步骤；多个任务同时需要执行时，每轮下发其中一个任务的动作树。

`task_updates` 更新任务：

```json
[{"task_id": "T1", "goal": "GOAL", "success_criterion": "CRITERION", "status": "done", "status_reason": "REASON"}]
```

除 `task_id` 外的字段都可以省略。`status` 取 `in_progress`、`done`、`failed` 或 `superseded`。以下更新会被拒绝并反馈给模型，其余更新照常生效：

- 任务仍有动作树在运行时，把它更新为 `done` 或 `failed`，包括在下发该任务动作树的同一轮更新。
- 引用不存在或已关闭的任务。

任务需要用户补充信息时，可以在没有动作树运行的情况下保持 `in_progress`，并在 `content` 中向用户提问。

同一个回复中的所有 `"new"` 指同一个任务，即 `message_updates` 新建的那个任务。因此一个回复最多新建一个任务；没有消息归入 `"new"` 时，`rtdl_parent_task_id` 或 `task_updates` 中出现 `"new"` 会被拒绝。

### 一条消息涉及多个已有任务

假设 `T1` 是清点货架上的箱子，`T2` 是检查会议室的灯。两个任务都在进行中。用户发来一条消息 `m7`。

> 货架上只数蓝色的箱子。会议室那边，只检查靠窗的灯。

**当前行为**　每条消息只能归入一个父任务。若 `message_updates` 中多次出现同一个 `message_id`，Pilot 只处理第一项，忽略后续同编号的项。模型可以在同一轮分别更新两个任务的目标。下面的示例只列出回复中与这次调整有关的两个字段。

```json
{
  "message_updates": [
    {"message_id": "m7", "parent_task_id": "T1"}
  ],
  "task_updates": [
    {"task_id": "T1", "goal": "清点货架上的蓝色箱子"},
    {"task_id": "T2", "goal": "检查会议室靠窗的灯"}
  ]
}
```

两个任务的目标都会更新，但只有 `T1` 的消息列表中会出现 `m7`。如果两个任务都需要下发动作树，仍须分轮指定各自的 `rtdl_parent_task_id`。

**后续设计（尚未实现）**　计划让一条消息同时关联多个已有任务。上例中，Pilot 只保存一份 `m7` 原文，分别记录它与 `T1`、`T2` 的关联。查看任一任务时都能追溯到这条消息。两个任务各自保留目标、完成标准和执行状态，每棵动作树仍只属于一个任务。

## 校验与限制

Pilot 边接收边校验，回复尚未结束时就可能下发前面已经完整的节点。后面的内容出错时，Pilot 取消本次动作树，已经完成的动作不会撤销。取消成功后，Pilot 把错误反馈给模型并重新请求，最多连续 2 次；仍然出错或无法取消时，本轮以错误结束。

以下任一情况都会导致回复被拒绝：

- 回复不是单个 JSON 对象，或对象之后还有其他内容。
- 缺少必需字段、出现未知字段或重复字段。
- 节点的 `op` 不在六种之内，或节点包含不属于该 `op` 的字段。
- `repeat.count` 或 `while.max_iterations` 超出取值范围。
- 动作树超过 256 个节点或 32 层嵌套。
- 回复超过 1 MiB，或 JSON 嵌套超过 96 层。
- `cap` 不在当前能力目录中。

解析器对个别缺失字段较宽松，例如省略 `do.args` 时按 `{}` 处理，省略 `description` 时自动生成。模型输出和训练数据仍应按本页给出全部必需字段。

## 示例

以下示例中的 `scene` 和 `speech` 是提供方编号，实际名称以部署的能力目录为准。

### 查找物体后按结果播报

用户消息 `m1` 要求查找杯子并说出结果。模型新建任务，查找后按结果分支播报：

```json
{
  "content": "我先查一下场景里的杯子。",
  "message_updates": [{"message_id": "m1", "parent_task_id": "new"}],
  "rtdl_parent_task_id": "new",
  "rtdl_description": "查找杯子并播报结果",
  "rtdl": {
    "op": "sequence", "op_id": 0, "description": "查找杯子并播报结果",
    "children": [
      {"op": "do", "op_id": 0, "description": "查找杯子",
       "cap": "scene.scene_find", "args": {"label": "cup", "region": "", "relation": "", "anchor": ""},
       "bind": "found"},
      {"op": "if", "op_id": 0, "description": "按查找结果播报",
       "condition": {"op": "eq", "args": [{"var": "found", "path": ["detail"]}, ""]},
       "then": {"op": "do", "op_id": 0, "description": "播报找到杯子",
                "cap": "speech.speech_speak", "args": {"target": "", "text": "找到杯子了。"}},
       "else": {"op": "do", "op_id": 0, "description": "播报没有找到",
                "cap": "speech.speech_speak", "args": {"target": "", "text": "没有找到杯子。"}}}
    ]
  },
  "task_updates": [{"task_id": "new", "goal": "找到杯子并告知用户", "success_criterion": "已播报查找结果", "status": "in_progress"}]
}
```

### 执行结果足以回答时关闭任务

动作树已经结束，执行结果足以完成任务时，返回空的 `sequence` 并关闭任务：

```json
{
  "content": "已经找到杯子并告诉你了。",
  "message_updates": [],
  "rtdl_parent_task_id": null,
  "rtdl_description": "",
  "rtdl": {"op": "sequence", "op_id": 0, "description": "无新步骤", "children": []},
  "task_updates": [{"task_id": "T1", "status": "done", "status_reason": "已播报查找结果"}]
}
```

### 等待运行中的动作树

任务的动作树仍在运行、本轮没有新步骤时，返回空的 `sequence`，`task_updates` 为空：

```json
{
  "content": "",
  "message_updates": [],
  "rtdl_parent_task_id": null,
  "rtdl_description": "",
  "rtdl": {"op": "sequence", "op_id": 0, "description": "等待运行中的动作树", "children": []},
  "task_updates": []
}
```

### 用户要求停止正在执行的任务

机器人正在执行任务 T1“去厨房”，用户发来新消息“别去了，停下”。Pilot 在本轮请求中给出两项信息：

- 这条新消息的编号是 `m3`。
- T1 正在运行的动作树，方案编号（`plan_id`）是 `7`。每棵下发执行的动作树都有一个方案编号。

模型返回取消操作，让 Executor 停止这棵动作树：

```json
{
  "content": "好的，正在停下。",
  "message_updates": [{"message_id": "m3", "parent_task_id": "T1"}],
  "rtdl_parent_task_id": null,
  "rtdl_description": "停止前往厨房",
  "rtdl": {"op": "cancel_plan", "plan_id": "7"},
  "task_updates": []
}
```

各字段的含义如下：

- `message_updates`：消息 `m3` 说的是任务 T1。
- `rtdl`：取消方案 `7`。这里填写取消操作，不填写动作树。
- `rtdl_parent_task_id`：本轮没有下发新的动作树，因此为 `null`。
- `task_updates`：动作树此时还在运行，不能关闭 T1，因此为空。确认取消完成后，模型在下一轮把 T1 的状态更新为 `superseded`。

## JSON Schema

回复对象的 JSON Schema 见 [`rtdl-envelope.schema.json`](pathname:///rtdl/rtdl-envelope.schema.json)，内容与 Pilot 发送给模型后端的 `response_format.json_schema.schema` 一致，另外增加了 `$schema` 和 `title`。

请求中的 `strict` 为 `false`，因为 `do.args` 的字段随能力约定变化，无法预先列出。该 Schema 只描述回复的结构，不覆盖本页的全部规则，例如每种 `op` 允许哪些字段、任务字段之间的约束、`cap` 是否在能力目录中。生成训练数据时，样本应同时满足以下条件：

- 通过该 Schema 校验。
- 满足本页[校验与限制](#校验与限制)和[任务字段](#任务字段)中的规则。
- `cap` 与 `args` 取自该样本对应请求中的能力目录和能力约定。
