---
title: 身份认证
---
<span id="keystone-robonixsystemkeystone"></span>
# 身份认证（Keystone）

身份认证（Keystone，`robonix-keystone`）是 Robonix 的本地用户身份与会话系统组件，负责管理账户、角色（`user` / `admin`）、密码、登录会话以及声纹守卫绑定。

能力约定 TOML 在 `capabilities/system/keystone/`，IDL 文件在 `capabilities/lib/keystone/`。部署配置、首次管理员初始化、多用户创建流程与安全边界见[身份认证使用指南](../../components/keystone.md)，本页只列接口契约与行为边界。

## 接口

| 能力约定 ID | 模式 | 当前实现传输 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|---|
| `robonix/system/keystone/login` | `rpc` | gRPC | [`keystone/Login`](../../reference/idl.md#keystone-srv-login-srv) | `system/keystone/login.v1.toml` |
| `robonix/system/keystone/logout` | `rpc` | gRPC | [`keystone/Logout`](../../reference/idl.md#keystone-srv-logout-srv) | `system/keystone/logout.v1.toml` |
| `robonix/system/keystone/register` | `rpc` | gRPC | [`keystone/Register`](../../reference/idl.md#keystone-srv-register-srv) | `system/keystone/register.v1.toml` |
| `robonix/system/keystone/change_password` | `rpc` | gRPC | [`keystone/ChangePassword`](../../reference/idl.md#keystone-srv-changepassword-srv) | `system/keystone/change_password.v1.toml` |
| `robonix/system/keystone/get_profile` | `rpc` | gRPC | [`keystone/GetProfile`](../../reference/idl.md#keystone-srv-getprofile-srv) | `system/keystone/get_profile.v1.toml` |
| `robonix/system/keystone/update_profile` | `rpc` | gRPC | [`keystone/UpdateProfile`](../../reference/idl.md#keystone-srv-updateprofile-srv) | `system/keystone/update_profile.v1.toml` |
| `robonix/system/keystone/get_system_config` | `rpc` | gRPC | [`keystone/GetSystemConfig`](../../reference/idl.md#keystone-srv-getsystemconfig-srv) | `system/keystone/get_system_config.v1.toml` |
| `robonix/system/keystone/update_system_config` | `rpc` | gRPC | [`keystone/UpdateSystemConfig`](../../reference/idl.md#keystone-srv-updatesystemconfig-srv) | `system/keystone/update_system_config.v1.toml` |
| `robonix/system/keystone/list_users` | `rpc` | gRPC | [`keystone/ListUsers`](../../reference/idl.md#keystone-srv-listusers-srv) | `system/keystone/list_users.v1.toml` |
| `robonix/system/keystone/admin_create_user` | `rpc` | gRPC | [`keystone/AdminCreateUser`](../../reference/idl.md#keystone-srv-admincreateuser-srv) | `system/keystone/admin_create_user.v1.toml` |
| `robonix/system/keystone/admin_update_user` | `rpc` | gRPC | [`keystone/AdminUpdateUser`](../../reference/idl.md#keystone-srv-adminupdateuser-srv) | `system/keystone/admin_update_user.v1.toml` |
| `robonix/system/keystone/admin_delete_user` | `rpc` | gRPC | [`keystone/AdminDeleteUser`](../../reference/idl.md#keystone-srv-admindeleteuser-srv) | `system/keystone/admin_delete_user.v1.toml` |
| `robonix/system/keystone/replace_voiceprint` | `rpc` | gRPC | [`keystone/ReplaceVoiceprint`](../../reference/idl.md#keystone-srv-replacevoiceprint-srv) | `system/keystone/replace_voiceprint.v1.toml` |
| `robonix/system/keystone/unbind_voiceprint` | `rpc` | gRPC | [`keystone/UnbindVoiceprint`](../../reference/idl.md#keystone-srv-unbindvoiceprint-srv) | `system/keystone/unbind_voiceprint.v1.toml` |
| `robonix/system/keystone/get_voiceprint_preview` | `rpc` | gRPC | [`keystone/GetVoiceprintPreview`](../../reference/idl.md#keystone-srv-getvoiceprintpreview-srv) | `system/keystone/get_voiceprint_preview.v1.toml` |
| `robonix/system/keystone/verify_voice` | `rpc` | gRPC | [`keystone/VerifyVoice`](../../reference/idl.md#keystone-srv-verifyvoice-srv) | `system/keystone/verify_voice.v1.toml` |
| `robonix/system/keystone/admin_reset_voiceprint` | `rpc` | gRPC | [`keystone/AdminResetVoiceprint`](../../reference/idl.md#keystone-srv-adminresetvoiceprint-srv) | `system/keystone/admin_reset_voiceprint.v1.toml` |

上表全部 17 条契约的 `llm_callable` 均为 `false`（不暴露给模型直接调用）。内置 `robonix-keystone` 同时注册共享的 `robonix/lifecycle/driver`（gRPC）。

## 权限与行为边界

- **匿名可调用**：`login`、`register`（仅当 `signup_enabled: true` 时允许注册）、`get_system_config`。
- **已登录用户可调用**：`logout`、`change_password`、`get_profile`、`update_profile`、`replace_voiceprint`、`unbind_voiceprint`、`get_voiceprint_preview`、`verify_voice`。
- **仅管理员（`admin`）可调用**：`update_system_config`、`list_users`、`admin_create_user`、`admin_update_user`、`admin_delete_user`、`admin_reset_voiceprint`。
- **公共结构体**：账户公开视图定义在 [`keystone/User`](../../reference/idl.md#keystone-msg-user-msg)，永不返回密码哈希或会话 token。
