---
title: 安全策略（Sentinel）
---

# 安全策略（Sentinel）

Sentinel（`robonix-sentinel`，源码位于 `system/sentinel`）是 Robonix 的能力调用安全策略组件，用于在 `Executor` 分发能力调用前，依据 JSON 策略规则结合调用者身份、能力契约、时间窗口、调用参数与机器人状态做出放行或拒绝判定。

相关文档：
1. 全部 3 条 gRPC 能力约定见[安全策略接口目录](../interface-catalog/system/sentinel.md)
2. 管理员会话与用户角色来源见[身份认证（Keystone）](keystone.md)
3. 执行器拦截流程见[任务执行接口目录](../interface-catalog/system/executor.md)

## 启用与部署配置

`Sentinel` 采用显式声明、显式绑定机制：

1. 在 `robonix_manifest.yaml` 的 `system:` 下声明 `sentinel` 启动策略服务；
2. 在 `system.executor` 中设置 `sentinel_provider_id: sentinel` 开启调用前检查；
3. 如需按角色管控（如仅允许管理员调用技能），同时启用 `system.keystone` 并在 `system.executor` 中设置 `require_keystone: true`。

```yaml
system:
  atlas:
    listen: 127.0.0.1:50051
  keystone:
    listen: 127.0.0.1:50095
    database: ${HOME}/.robonix/data/keystone.db
    bootstrap_credentials_file: ${HOME}/.robonix/data/keystone-bootstrap-admin.txt
  sentinel:
    listen: 127.0.0.1:50062
    id: sentinel
    rules: ${HOME}/.robonix/data/sentinel-rules.json
    rules_seed: sentinel-rules.v1.json
    log: info
  executor:
    listen: 127.0.0.1:50061
    sentinel_provider_id: sentinel
    require_keystone: true
```

### `system.sentinel` 配置项与环境变量

| 配置字段 | 命令行 / 环境变量 | 默认值 | 说明 |
|---|---|---|---|
| `listen` | `--listen` / `ROBONIX_SENTINEL_LISTEN` | `127.0.0.1:50062` | 检查、规则管理与生命周期的本地回环监听地址 |
| `id` | `--id` | `sentinel` | 注册到 Atlas 的提供方 ID |
| `atlas` | `--atlas` / `ROBONIX_ATLAS_ENDPOINT` / `ROBONIX_ATLAS` | 继承 `system.atlas.listen` | Atlas 地址（默认 `127.0.0.1:50051`） |
| `rules` | `--rules` / `ROBONIX_SENTINEL_RULES` | `rbnx-boot/data/sentinel-rules.json` | 生效中的 JSON 规则文件（设了 `ROBONIX_DATA_DIR` 时落在该目录下） |
| `rules_seed` | `--rules-seed` / `ROBONIX_SENTINEL_RULES_SEED` | 空 | 仅当 `rules` 指向的生效文件不存在时，校验并复制该种子文件作为初始规则 |
| `log` | — | `info` | 日志级别（`debug` / `info` / `warn` / `warning` / `error`） |

若既无生效规则文件也未提供 `rules_seed`，Sentinel 以空规则集启动；若规则文件不可读或校验失败，Sentinel 会直接拒绝启动。如需恢复到种子策略，停掉服务并将旧 `sentinel-rules.json` 移走备份后重新启动即可。

## JSON 策略规则格式

规则文件为一个 JSON 数组，每条规则包含以下字段：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `id` | `string` | 是 | 非空且唯一的规则标识 |
| `effect` | `"allow"` \| `"deny"` | 是 | 命中后的判定结果 |
| `priority` | `integer` | 否（默认 `0`） | 优先级，数值越大越优先 |
| `conditions` | `object` | 否 | 匹配条件对象；**已配置的全部条件类别与谓词必须同时满足** |
| `reason` | `string` | 否 | 返回给调用方与日志的人类可读原因 |

### `conditions` 支持的 6 类条件

| 条件字段 | 语义 |
|---|---|
| `contract` | 能力约定 ID 模式，仅支持 `*` 通配符（如 `"robonix/skill/*"`）；留空匹配任意能力 |
| `users` | 精确匹配的 Keystone `user_id` 数组；为空匹配任意用户 |
| `roles` | 精确匹配的 Keystone 角色数组（如 `["admin"]`），调用者拥有其中任一角色即命中；为空匹配任意角色 |
| `time` | 本地时间窗口数组，每项含 `days`（ISO 周一 `1` 至周日 `7`）、`start`、`end`；命中任一窗口即满足 |
| `args` | 针对 Executor 调用参数的强类型谓词数组 |
| `context` | 针对 Sentinel 采集的受信任机器人状态快照的强类型谓词数组 |

`args` 与 `context` 中的每条谓词使用 RFC 6901 JSON Pointer（`path`）与显式数据类型（`kind`: `boolean` / `string` / `integer` / `float`，不做隐式类型转换）：
- 运算符 `operator` 支持 `eq`、`ne`、`lt`、`le`、`gt`、`ge`、`range`（其中 `boolean` 与 `string` 仅支持 `eq` / `ne`）；
- `range` 使用 `min`、`max` 以及可选的 `min_inclusive` / `max_inclusive`（均默认 `true`），其余运算符使用 `value`。

### 规则示例

下面示例来自 Webots 演示清单 `robots/pal-tiago/deploy/webots/sentinel-rules.v1.json`，允许管理员调用 `robonix/skill/*` 并拒绝其他用户调用技能：

```json
[
  {
    "id": "webots-demo-allow-admin-skills-v1",
    "effect": "allow",
    "priority": 100,
    "conditions": {
      "contract": "robonix/skill/*",
      "roles": ["admin"]
    },
    "reason": "Webots demo administrators may invoke registered skills"
  },
  {
    "id": "webots-demo-deny-non-admin-skills-v1",
    "effect": "deny",
    "priority": 10,
    "conditions": {
      "contract": "robonix/skill/*"
    },
    "reason": "Webots demo skills require the Keystone admin role"
  }
]
```

## 评估语义与安全边界

- **优先级裁决**：多条规则同时命中时，**`priority` 最高者生效**；优先级相同时按规则文件中的声明顺序取靠前者。
- **默认放行（Default-Allow）**：Sentinel 是叠加式策略层，**没有任何规则命中时默认放行**。需要兜底拦截某类能力时，必须显式编写低优先级的 `deny` 规则（如上例 `priority: 10`）。
- **缺省信息故障关闭（Fail-Closed）**：若某条候选规则依赖的身份、参数或上下文快照缺失而无法评估，Sentinel 返回 `indeterminate: true` 且 `allow: false`（拒绝执行）。
- **规则热更新**：管理员携带 Keystone `admin` 会话调用 `robonix/system/sentinel/list_rules` 查询当前规则，调用 `robonix/system/sentinel/replace_rules` 原子替换规则；Sentinel 会先完整校验新规则并持久化写入 `sentinel-rules.json`，再切换生效。
- **生命周期即刻阻断**：收到停用或关闭指令后，Sentinel 立即拒绝所有新检查与规则管理请求，直至再次确认激活。

:::warning[当前实现边界]

1. 内置 JSON 策略服务目前只执行 **`BEFORE`（分发前）** 阶段的 `ALLOW` / `DENY` 判定；`check_call` 双向流协议已预留 `WHILE` 与 `AFTER` 阶段供自定义策略提供方实现。
2. Sentinel 信任调用方（Executor）传入的用户 ID 与角色，且 gRPC 无 TLS，必须与 Executor、Keystone 一同部署在受信任主机或加密通道内。

:::

## 运行 Webots 演示与端到端测试

仓库提供现成的 Webots Sentinel 演示清单（`robots/pal-tiago/deploy/webots/robonix_manifest.sentinel-demo.yaml`）：

```bash
# 终端 1：启动 Webots 仿真
bash robots/pal-tiago/deploy/webots/sim/start.sh

# 终端 2：构建并启动演示栈（含 Atlas、Keystone、Sentinel、Executor）
rbnx build -f robots/pal-tiago/deploy/webots/robonix_manifest.sentinel-demo.yaml
rbnx boot -f robots/pal-tiago/deploy/webots/robonix_manifest.sentinel-demo.yaml

# 终端 3：使用首次生成的管理员凭据登录
rbnx login admin
```

不启动仿真时，也可直接运行策略单元测试和完整的 Keystone → Liaison/Pilot → Executor → Sentinel 端到端测试脚本：

```bash
cargo test -p robonix-sentinel
cargo build --workspace
bash scripts/test_sentinel_keystone.sh
```
