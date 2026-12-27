---
title: 身份认证（Keystone）
---

# 身份认证（Keystone）

Keystone（`robonix-keystone`，源码位于 `system/keystone`）是 Robonix 的本地用户身份与会话管理组件，负责在机器人端管理多用户账户、角色权限、登录会话以及声纹守卫绑定。它独立于 Robonix Hub 网站账号，按机器人部署单独运行。

相关文档：
1. 全部 17 条 gRPC 能力约定见[身份认证接口目录](../interface-catalog/system/keystone.md)
2. 基于 Keystone 角色拦截能力调用见[安全策略（Sentinel）](sentinel.md)
3. 命令行登录、注销与用户管理见 [`rbnx` 命令行工具](rbnx.md)

## 存储与安全机制

- **本地持久化**：账户、角色、声纹绑定和会话存于 SQLite 数据库（默认 `rbnx-boot/data/keystone.db`，若设置了 `ROBONIX_DATA_DIR` 则落在 `$ROBONIX_DATA_DIR/keystone.db`），Unix 下文件权限为仅属主可读写。
- **密码与会话**：密码最少 **8 位字符**，使用 **Argon2** 加盐哈希存储；登录签发不透明随机会话 token（默认有效期 **24 小时**），数据库仅保存 token 的 SHA-256 哈希。
- **角色模型**：当前内置两种角色——`user`（普通用户）和 `admin`（管理员）。每个账户始终具备 `user` 角色；管理员同时拥有 `admin` 和 `user`。

## 启用与部署配置

在机器人部署清单 `robonix_manifest.yaml` 的 `system:` 下声明 `keystone`，并在需要强制登录验签的入口组件上单独设置 `require_keystone: true`：

```yaml
system:
  atlas:
    listen: 127.0.0.1:50051
  keystone:
    listen: 127.0.0.1:50095
    provider_id: keystone
    database: ${HOME}/.robonix/data/keystone.db
    bootstrap_credentials_file: ${HOME}/.robonix/data/keystone-bootstrap-admin.txt
    bootstrap_admin_username: admin
    bootstrap_admin_display_name: Administrator
    voice_threshold: 0.25
    log: info
  executor:
    listen: 127.0.0.1:50061
    require_keystone: true
  pilot:
    listen: 127.0.0.1:50071
    require_keystone: true
  liaison:
    listen: 0.0.0.0:50081
    require_keystone: true
    keystone_endpoint: 127.0.0.1:50095
```

`Liaison`、`Pilot`、`Executor` 各自的 `require_keystone` 开关相互独立，按需启用。如果部署清单中未声明 `system.keystone`，`rbnx chat` / `rbnx ask` 会自动退回本地匿名身份 `local:<当前系统用户名>`，不需要登录。

### `system.keystone` 配置项

| 字段 | 默认值 | 说明 |
|---|---|---|
| `listen` | `127.0.0.1:50095` | Keystone gRPC 监听地址；仅在受信任网络需要远端账户客户端直连时才绑定非回环地址 |
| `atlas_endpoint` | `127.0.0.1:50051` | Atlas 地址；`rbnx boot` 默认继承 `system.atlas.listen`，命令行与环境变量优先 |
| `provider_id` | `keystone` | 注册到 Atlas 的提供方 ID |
| `database` | `rbnx-boot/data/keystone.db` | SQLite 数据库路径 |
| `bootstrap_credentials_file` | `rbnx-boot/data/keystone-bootstrap-admin.txt` | 数据库为空且未设环境变量初始密码时，写入一次性随机管理员凭据的文件路径 |
| `bootstrap_admin_username` | `admin` | 首个管理员用户名 |
| `bootstrap_admin_display_name` | `Administrator` | 首个管理员显示名 |
| `bootstrap_admin_email` | 空 | 首个管理员邮箱 |
| `voice_threshold` | `0.25` | 开启声纹守卫时接受语音验证的最低置信度（`0`–`1`） |
| `log` | `info` | 日志级别（`debug` / `info` / `warn` / `warning` / `error`） |

## 首个管理员与设置密码

Keystone **仅在数据库内没有任何用户时**创建首个管理员账号，提供两种初始化密码方式：

1. **自动生成一次性密码（默认）**：首次 `rbnx boot` 后，Keystone 自动生成随机密码并写入 `bootstrap_credentials_file`（默认 `rbnx-boot/data/keystone-bootstrap-admin.txt`，Unix 权限 `0600`）。
2. **启动前显式指定密码**：在首次启动前设置环境变量 `ROBONIX_KEYSTONE_BOOTSTRAP_ADMIN_PASSWORD`（该字段刻意不写入 YAML 清单，避免密码入库）。

随后在终端登录管理员账号：

```bash
rbnx login admin
```

- 通过一次性文件初始化的管理员首次登录后会触发**强制改密**；改密提交成功后，Keystone 会自动删除 `keystone-bootstrap-admin.txt` 明文文件。
- 后续任何已登录用户均可直接通过命令行修改密码（要求新密码不少于 8 个字符）：

```bash
rbnx user passwd
```

  改密成功后**保留当前会话并自动吊销该用户的其他全部会话**。
- 退出登录并吊销当前会话：

```bash
rbnx logout
```

## 创建多用户与权限管理

管理员和普通用户均可通过 `rbnx user` 子命令完成账户管理（默认通过 `localhost:50051` 或 `ROBONIX_ATLAS` 发现 Keystone，也可用 `--server` 指定 Atlas 地址，大部分查询与变更命令支持 `--json` 输出）：

### 管理员直接创建与维护用户（推荐）

全新数据库默认关闭公开自助注册（`signup_enabled: false`）。管理员无需开启公开注册，登录后即可直接创建、列举、调整权限、启停或删除账户：

```bash
# 创建普通用户（交互提示输入密码；脚本中可用 --password-stdin 从标准输入读取）
rbnx user create alice --display-name "Alice" --email "alice@example.com"

# 创建管理员，并要求其首次登录时修改密码
rbnx user create bob --role admin --require-password-change

# 查看全部账户（支持 --json）
rbnx user list

# 调整角色或声纹守卫开关（目标支持直接传用户名或 user_id）
rbnx user update alice --role admin
rbnx user update alice --role user --voice-guard true

# 停用或重新启用账户（停用会立即阻断登录并吊销其全部活跃会话）
rbnx user disable alice
rbnx user enable alice

# 删除账户（带交互确认，传 -y / --yes 跳过确认）
rbnx user delete alice
```

Keystone 内置防锁死保护：**不允许删除、禁用或降权最后一个处于启用状态的管理员**。

### 开放公开自助注册（可选）

如果希望团队成员自行注册普通账号（默认仅含 `user` 角色），可由管理员控制 `signup_enabled` 开关（持久化保存，重启后保留）：

```bash
# 查看当前公开注册状态
rbnx user signup

# 开启 / 关闭公开注册
rbnx user signup on
rbnx user signup off

# 开启后，新用户可自助注册（默认不覆盖当前 CLI 会话；传 --login 自动切换为新用户登录）
rbnx user register charlie --display-name "Charlie" --login
```

### 当前身份查看与自助资料维护

```bash
# 查看当前登录账户信息（支持 --json）
rbnx user whoami

# 更新自身显示名或邮箱（省略的字段保持原值不变）
rbnx user profile --display-name "Alice Chen" --email "alice@example.com"

# 修改自身密码
rbnx user passwd
```

上述命令底层均调用 Keystone 的标准 gRPC 能力约定，客户端或自定义服务也可直接按[身份认证接口目录](../interface-catalog/system/keystone.md)发起调用。

## 多用户数据与会话隔离

启用 Keystone 后，不同登录账户可同时连接并操作机器人，个人对话与长期记忆按 `user_id` 隔离；未启用 Keystone 时全部路径保持原有匿名行为不变：

- **Pilot 对话会话**：每个 `session_id` 绑定创建者 `user_id`（`owner.json`），跨账户续聊或控制会被直接拒绝。
- **长期记忆（`services/memory`）**：Executor 在下发 `remember` / `hybrid_search` 时自动注入经 Keystone 校验的 `user_id`（并剥离未认证调用伪造的 `user_id`），各账户的记忆读写与检索相互隔离。
- **Robonix Client**：检测到机器人启用 Keystone 后自动弹出登录窗口（支持首次引导密码强制改密、开启公开注册时自助注册与修改密码），本地对话历史按 `(Atlas 端点, user_id)` 分桶存储；登录会话保存在当前标签页的 `sessionStorage`，多个浏览器标签页可分别登录不同账号同时操作，退出登录立即清空当前视图。

## 声纹守卫联动（Voice Guard）

当 `Liaison` 启用 `require_keystone: true` 时：

- **文本对话**：每次请求均需携带有效 Keystone 会话。
- **未开启声纹守卫的账号**：已登录用户的语音输入直接放行，跳过声纹服务。
- **开启声纹守卫的账号**：每轮语音输入必须经 `voiceprint` 识别为**同一已登录用户**，且置信度不低于 `voice_threshold`（默认 `0.25`）。

管理员可通过 `rbnx user update <user> --voice-guard true|false` 开关账号的声纹守卫策略；声纹样本录入与预览需采集音频，通过客户端或 gRPC 接口完成。Keystone 通过 Atlas 通道调用声纹提供方（环境变量 `ROBONIX_VOICEPRINT_PROVIDER_ID`，默认 `voiceprint`，需与 Liaison 配置一致）完成样本录入与清理：
- 用户可通过 `replace_voiceprint` 替换样本、`get_voiceprint_preview` 读取预览样本、`unbind_voiceprint` 解除绑定；管理员可通过 `admin_reset_voiceprint` 重置他人声纹。
- 声纹解绑或账号删除在 Keystone 侧立即生效；若底层声纹服务暂时不可达，Keystone 会每 10 秒重试清理直至成功（重启后仍继续重试）。

## 运行边界与测试

- **单库单实例**：同一 SQLite 数据库只允许运行一个活跃的 Keystone 进程，以保证注册、改密与声纹恢复共享同一写锁。
- **传输安全**：Keystone gRPC 当前无 TLS，远端访问必须部署在受信任网络或加密隧道内，并限制对 Atlas 注册端口的访问。
- **验证测试**：在源码根目录可运行针对性单元测试：

```bash
cargo test -p robonix-keystone
```
