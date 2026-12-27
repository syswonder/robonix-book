---
title: rbnx 命令行工具
---

# rbnx 命令行工具

`rbnx` 是 Robonix 的部署命令行工具，负责构建软件包、启动系统、查看运行时状态和对话交互。

相关文档：
1. 部署与启动的两层清单和阶段划分见[部署与启动](../architecture/deployment-and-startup.md)
2. `robonix_manifest.yaml` 字段的完整规格见[软件包与部署清单规范](../integration-guide/packaging-spec.md)
3. 构建与代码生成见[构建与代码生成](../integration-guide/build-and-codegen.md)

## 安装与登记 Robonix 源码位置

```bash
cd robonix && make install     # rbnx、codegen 及 9 个内置系统组件（atlas/chronos/executor/sentinel/keystone/soma/vitals/pilot/liaison）→ ~/.cargo/bin
```

`make install` 末尾会自动执行 `rbnx setup`，把当前克隆的绝对路径写进 `~/.robonix/config.yaml`。此后在磁盘任何位置调用 `rbnx path` 都能解析到源码树内的路径。

只有在 `make install` 报出 setup 警告时，或者要把登记指向另一个 clone 时，才需要手动跑：

```bash
rbnx setup /path/to/another/robonix
```

多数子命令需要它：代码生成要找 `capabilities/lib` 下的 IDL 树，构建要找 `system/atlas/proto`，Python 软件包要找 `pylib/robonix-api`。

## 命令速查

### 环境诊断与预编译镜像

| 命令 | 作用 |
|---|---|
| `rbnx doctor [--json] [--online]` | 检查本机源码树登记、工具链（Rust / Python / uv / ROS 2 / CMake）、Docker 与 GPU/JetPack、磁盘空间、LLM 配置与网络代理；加 `--online` 额外探测 GitHub、GHCR 镜像源、Rustup 与 PyPI 连通性 |
| `rbnx pull-images [--tag TAG] [--only LIST] [--mirrors LIST] [--namespace NS] [--force]` | 通过国内/GHCR 镜像源拉取 Robonix 预编译 Docker 镜像（自动按架构选 `dev-amd64` / `dev-arm64`，Jetson 上的 `mapping` 自动选 `dev-jetpack-arm64`）并打上本地标签，跳过 15–25 分钟冷构建 |

### 构建与代码生成

| 命令 | 作用 |
|---|---|
| `rbnx validate` | 只校验软件包清单，不构建 |
| `rbnx codegen [--mcp] [--ros2]` | 为软件包生成 proto、gRPC 桩和 MCP 类型。`--ros2` 额外生成 `ros2_idl/` |
| `rbnx build [-f MANIFEST \| -p PKG \| -g NAME]` | 不带参数时构建当前目录的整个部署；`-p` 构建单个软件包，含 ROS 工作空间 |
| `rbnx clean [--cache] [--sessions] [--llm-metrics]` | 清理构建和运行产物。对部署清理（`-f` 或当前目录的部署清单）生效时，`--cache` 清理 `rbnx-boot/cache/`，`--sessions` 清理 `rbnx-boot/sessions/`，`--llm-metrics` 清理 `rbnx-boot/llm-metrics/` |
| `rbnx update` | 把 `url:` 声明的远端软件包更新到上游最新提交 |

### 运行

| 命令 | 作用 |
|---|---|
| `rbnx boot [-f MANIFEST]` | 按部署清单拉起整栈，阻塞直到 Ctrl-C |
| `rbnx shutdown` | 停掉 `rbnx boot` 拉起的所有组件 |
| `rbnx start -p PKG` | 单独启动一个软件包，boot 内部也用它 |

### 查看运行时状态

| 命令 | 作用 |
|---|---|
| `rbnx caps [-v]` | 列出当前注册到 Atlas 的能力，一个提供方一行 |
| `rbnx contracts` | 列出 Atlas 已加载的能力约定注册表 |
| `rbnx channels` | 列出已打开的消费方到提供方通道 |
| `rbnx tools` | 列出智能体可见的全部 MCP 工具 |
| `rbnx describe [--provider P]` | 显示已注册提供方的 `CAPABILITY.md` |
| `rbnx inspect` | 把完整运行时状态导出为 JSON |
| `rbnx logs [-d DIR] [-t TAG] [-l LEVEL]` | 读取 Scribe 日志文件并按标签或级别渲染 |
| `rbnx llm-usage [-d DIR] [--boot ID] [--json]` | 汇总模型用量记录；默认读 `ROBONIX_LLM_METRICS_DIR`，未设置时读当前目录下的 `./rbnx-boot/llm-metrics/`；输出调用次数、token、延迟和状态 |

### 与智能体交互

| 命令 | 作用 |
|---|---|
| `rbnx chat` | 交互式 TUI，Esc 取消当前推理，Ctrl-C 退出 |
| `rbnx ask "..."` | 单轮任务，结果打到标准输出后退出 |

### 身份认证（Keystone）

账户初始化、改密、多用户与角色管理详见[身份认证（Keystone）](keystone.md)，调用权限规则见[安全策略（Sentinel）](sentinel.md)。

| 命令 | 作用 |
|---|---|
| `rbnx login [USERNAME] [--server SERVER]` | 使用用户名和密码登录 Keystone（默认经 `localhost:50051` 或 `ROBONIX_ATLAS` 发现 Keystone）；首次使用一次性引导密码登录时自动进入强制改密 |
| `rbnx logout [--server SERVER]` | 注销并吊销当前 Keystone 登录会话 |
| `rbnx user whoami [--json]` | 查看当前已登录用户信息（别名 `rbnx user me`） |
| `rbnx user passwd` | 修改当前已登录用户的密码并吊销其其他活跃会话（别名 `rbnx user change-password`） |
| `rbnx user profile [--display-name NAME] [--email EMAIL] [--json]` | 查看或更新当前已登录用户的显示名与邮箱 |
| `rbnx user create USER [--display-name NAME] [--email EMAIL] [--role ROLES] [--disabled] [--require-password-change] [--password-stdin] [--json]` | 管理员直接创建用户（无需开启公开注册，别名 `rbnx user add`） |
| `rbnx user register USER [--display-name NAME] [--email EMAIL] [--password-stdin] [--login] [--json]` | 公开注册开启时自助注册普通账户（`--login` 可直接保存新会话） |
| `rbnx user list [--json]` | 管理员列出全部用户及角色、启停与声纹状态（别名 `rbnx user ls`） |
| `rbnx user update TARGET [--role ROLES] [--enable\|--disable] [--voice-guard true\|false] [--json]` | 管理员修改目标用户（支持传用户名或 `user_id`）的角色、启停或声纹守卫策略（别名 `rbnx user edit`） |
| `rbnx user enable TARGET` / `rbnx user disable TARGET` | 管理员快速启用或禁用用户（禁用立即吊销其所有活跃会话） |
| `rbnx user delete TARGET [-y]` | 管理员删除用户（别名 `rbnx user rm`；内置防锁死保护，不能删除最后一个启用的管理员） |
| `rbnx user signup [on\|off] [--json]` | 管理员查看或开关公开自助注册（`signup_enabled`） |

### 其他

| 命令 | 作用 |
|---|---|
| `rbnx init NAME [--path PARENT]` | 初始化一个新的机器人部署目录 |
| `rbnx package-new NAME [-t primitive\|service\|skill]` | 在对应角色目录下创建一个新软件包 |
| `rbnx path KEY` | 解析源码树内的路径。KEY 取 `root`、`rust`、`capabilities`、`interfaces-lib`、`runtime-proto`、`robonix-api` |
| `rbnx docs` | 重新生成手册的能力约定与 ROS IDL 参考 |
| `rbnx config [-p PATH] [-s]` | 查看或设置软件包存储路径 |
| `rbnx version [--json]` | 输出当前 `rbnx` 版本与构建 commit；`--json` 同时输出 `rbnx path root` 解析到的源码目录 |

每个子命令的详细用法见 `rbnx <cmd> --help`。

## 常用流程

### 环境自检（`rbnx doctor`）

首次安装、更换网络环境或部署启动报错时，先运行环境诊断：

```bash
rbnx doctor              # 本地检查：源码登记、工具链、Docker/GPU/JetPack、磁盘、LLM 配置
rbnx doctor --online     # 追加在线探测 GitHub、GHCR 镜像源、Rustup 与 PyPI 连通性
rbnx doctor --json       # 输出机器可读 JSON 报告，便于脚本或排障附带
```

检查项按 `PASS` / `WARN` / `FAIL` 分级，并在存在缺失或异常时给出可直接执行的修复命令。

### 拉取预编译镜像（`rbnx pull-images`）

`mapping`、`nav2`、`explore`、`scene` 和 Webots 仿真依赖预构建 Docker 镜像。直接运行 `rbnx pull-images` 可从镜像源拉取并自动打上本地镜像标签，避免首次构建耗时过长：

```bash
rbnx pull-images                                    # 拉取当前平台适用的全部标准镜像（已存在自动跳过）
rbnx pull-images --only mapping,nav2,explore        # 只拉取指定服务子集
rbnx pull-images --force                            # 即使本地已有镜像也强制重新拉取
rbnx pull-images --mirrors ghcr.nju.edu.cn,ghcr.io  # 自定义镜像源优先级
```

当前支持的标准镜像短名（`--only` 可选值）：

| 短名 | 远端镜像名 | 本地标签 | 平台说明 |
|---|---|---|---|
| `webots-sim` | `robonix-webots-sim` | `robonix_tiago_sim-sim:latest` | 仅 x86_64 |
| `mapping` | `robonix-mapping` | `robonix-mapping:latest` | x86_64 / arm64；Jetson 默认拉 `dev-jetpack-arm64` |
| `nav2` | `robonix-nav2` | `robonix-nav2:latest` | x86_64 / arm64 |
| `explore` | `robonix-explore` | `robonix-explore:latest` | x86_64 / arm64 |
| `scene` | `robonix-scene` | `robonix-scene:latest` | x86_64 / arm64 |
| `scene-dualmap` | `robonix-scene-dualmap` | `robonix-scene-dualmap:latest` | 仅 x86_64 |

默认镜像源顺序为 `ghcr.nju.edu.cn,ghcr.m.daocloud.io,ghcr.io`，默认命名空间为 `robonix-os`；均可通过命令行参数或环境变量覆盖。详细安装流程见[安装指南](../getting-started/installation.md)与[Jetson 安装指南](../getting-started/jetson-install.md)。

### 启动 Robonix

```bash
cd DEPLOY_DIR       # 机器人部署仓库的根目录
rbnx build          # 构建清单里声明的全部软件包
rbnx boot           # 拉起整栈，阻塞
```

另开一个终端确认：

```bash
rbnx caps           # 每个提供方一行，看状态是不是 ACTIVE
rbnx tools          # 智能体能调用的工具
rbnx ask "go to the kitchen"
```

### 只启动一个 Robonix Package

```bash
rbnx build -p ./packages/my_primitive
rbnx start -p ./packages/my_primitive
```

单独启动时软件包用自己源码里的默认 ID，不是部署清单里的实例名。

### 关闭 Robonix

```bash
rbnx shutdown
```

它会按逆序停掉 `rbnx boot` 拉起的组件。`rbnx boot` 的终端里按 Ctrl-C 效果相同。

## 内置系统组件

`rbnx boot` 按依赖顺序启动清单里声明的内置组件：Atlas、Chronos、Executor、Sentinel、Keystone、Soma、Vitals、Pilot、Liaison。清单里没有的组件不会启动，只有一个例外：部署包含原语或技能时会自动补上 Soma。

`system.<name>` 的处理分两种情况。`atlas`、`chronos`、`executor`、`sentinel`、`keystone`、`pilot`、`liaison`、`soma`、`vitals` 是随 Robonix 发布的二进制。整个 `config` 块序列化成 JSON 由 `--config-json` 传入，其中若干字段另外翻译成独立的命令行参数。`scene` 不是二进制而是软件包，位于 `<robonix 源码>/system/scene/`，与普通软件包一样通过 `Driver(CMD_INIT)` 收配置，不经过命令行。例如：

```yaml
system:
  vitals:
    listen: 127.0.0.1:50093
    log: info
```

## 配置如何到达软件包

软件包的实例配置写在部署清单里嵌套的 `config:` 映射中。`rbnx boot` 把它序列化后通过 `Driver(CMD_INIT)` 发给能力提供方。

每个原语、服务、技能条目的 `name` 就是它在 Atlas 上的提供方 ID，在一次部署内必须唯一，这一点由 Atlas 在注册时强制。`rbnx boot` 把这个身份作为 `RBNX_INSTANCE_NAME` 传给软件包。启动只等待这个确切 ID 的一次新注册，因此并发注册的无关提供方拿不到这个实例的生命周期配置。如果该 ID 在启动前已存在于 Atlas，启动会失败，不接管已有提供方。

## 环境变量

| 变量 | 默认值 | 作用 |
|---|---|---|
| `ROBONIX_DRIVER_INIT_TIMEOUT_S` | `90` | `Driver(CMD_INIT)` 与 `Driver(CMD_ACTIVATE)` 共用的单次 RPC 超时 |
| `ROBONIX_LLM_CATALOG` | 未设置 | 模型目录路径，覆盖清单的 `model_catalog:` 和 `~/.robonix/models.yaml` |
| `ROBONIX_LLM_METRICS_DIR` | `rbnx boot` 默认设为 `<deploy>/rbnx-boot/llm-metrics/`，已有值优先 | 模型用量记录目录 |
| `ROBONIX_GHCR_MIRRORS` | `ghcr.nju.edu.cn,ghcr.m.daocloud.io,ghcr.io` | `rbnx pull-images` 使用的容器镜像源顺序（逗号分隔），低于 `--mirrors` |
| `ROBONIX_IMAGE_NAMESPACE` | `robonix-os` | `rbnx pull-images` 使用的远端镜像命名空间，低于 `--namespace` |

`ROBONIX_DRIVER_INIT_TIMEOUT_S` 是排障工具，不是常规配置。一个组件在 90 秒里初始化或激活不完，通常是被某个外部资源阻塞（例如上一次部署没有完全退出、端口仍被占用），调大它只会把问题推后。先用日志确认时间花在哪一步。

## 定位常见问题

**某个软件包启动失败，说 ID 已经在 Atlas 上存在。** 上一次部署没有完全退出。先 `rbnx shutdown`，再用 `rbnx caps` 确认那个 ID 不在了。

**`rbnx boot` 报某个组件 `[FAIL]` 但进程还在。** 生命周期激活超时了。到 `rbnx-boot/logs/<组件>.log` 里看最后几行，判断是模型加载慢还是被资源阻塞。

**远端软件包没有更新。** `url:` 声明的软件包有缓存。用 `rbnx update` 拉上游最新提交。注意 `rbnx clean --cache` 会清掉缓存目录，其中的本地改动会一并消失。

**找不到源码树。** 在一个不是 Robonix 克隆的目录里调用了需要源码的子命令。跑一次 `rbnx setup` 登记，或者用 `rbnx path root` 确认当前登记的是哪一个。
