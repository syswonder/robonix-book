---
title: 身份认证（Keystone）
---

# 身份认证（Keystone）

Keystone（`robonix-keystone`，源码位于 `system/keystone`）是 Robonix 的本地用户身份与会话管理组件，负责在机器人端管理多用户账户、角色权限、登录会话以及声纹守卫绑定。它独立于 Robonix Hub 网站账号，按机器人部署单独运行。

相关文档：
1. 全部 16 条 gRPC 能力约定见[身份认证接口目录](../interface-catalog/system/keystone.md)
2. 基于 Keystone 角色拦截能力调用见[安全策略（Sentinel）](sentinel.md)
3. 命令行登录与注销见 [`rbnx` 命令行工具](rbnx.md)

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
- 后续任何用户修改密码可调用 `robonix/system/keystone/change_password`（要求新密码不少于 8 个字符）。改密成功后**保留当前会话并自动吊销该用户的其他全部会话**。
- 退出登录并吊销当前会话：

```bash
rbnx logout
```

## 创建多用户与权限管理

当前 `rbnx` 命令行仅提供 `rbnx login` 与 `rbnx logout`（尚未提供独立的用户增删改 CLI 子命令），多用户注册与管理通过 Keystone 的 gRPC 能力约定完成：

1. **开启用户注册**：全新数据库默认关闭公开注册（`signup_enabled: false`）。管理员携带有效 `admin` 会话 token 调用 `robonix/system/keystone/update_system_config`，将 `signup_enabled` 设为 `true`（该配置持久化保存，重启后保留）。
2. **创建新用户**：注册开启后，调用 `robonix/system/keystone/register` 传入用户名、显示名、邮箱与密码（≥ 8 位）创建新账户。新注册账户默认只拥有 `user` 角色。
3. **角色调整与启停管理**：管理员调用 `robonix/system/keystone/list_users` 查看全部账户，调用 `robonix/system/keystone/admin_update_user` 修改目标用户的角色列表（`["user"]` 或 `["user", "admin"]`）、启用/禁用状态与声纹策略，或调用 `robonix/system/keystone/admin_delete_user` 删除账户：
   - 禁用账户会立即阻断登录并吊销其所有活跃会话；
   - Keystone 内置防锁死保护：**不允许删除、禁用或降权最后一个处于启用状态的管理员**。
4. **自助资料维护**：已登录用户可通过 `get_profile` / `update_profile` 查看和更新自身可编辑资料。

## 声纹守卫联动（Voice Guard）

当 `Liaison` 启用 `require_keystone: true` 时：

- **文本对话**：每次请求均需携带有效 Keystone 会话。
- **未开启声纹守卫的账号**：已登录用户的语音输入直接放行，跳过声纹服务。
- **开启声纹守卫的账号**：每轮语音输入必须经 `voiceprint` 识别为**同一已登录用户**，且置信度不低于 `voice_threshold`（默认 `0.25`）。

Keystone 通过 Atlas 通道调用声纹提供方（环境变量 `ROBONIX_VOICEPRINT_PROVIDER_ID`，默认 `voiceprint`，需与 Liaison 配置一致）完成样本录入与清理：
- 用户可通过 `replace_voiceprint` 替换样本、`get_voiceprint_preview` 读取预览样本、`unbind_voiceprint` 解除绑定；管理员可通过 `admin_reset_voiceprint` 重置他人声纹。
- 声纹解绑或账号删除在 Keystone 侧立即生效；若底层声纹服务暂时不可达，Keystone 会每 10 秒重试清理直至成功（重启后仍继续重试）。

## 运行边界与测试

- **单库单实例**：同一 SQLite 数据库只允许运行一个活跃的 Keystone 进程，以保证注册、改密与声纹恢复共享同一写锁。
- **传输安全**：Keystone gRPC 当前无 TLS，远端访问必须部署在受信任网络或加密隧道内，并限制对 Atlas 注册端口的访问。
- **验证测试**：在源码根目录可运行针对性单元测试：

```bash
cargo test -p robonix-keystone
```
