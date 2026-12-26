---
title: AI 编程环境与 Agent 对接指南
sidebar_label: AI 编程环境与 Agent 对接
---

# AI 编程环境与 Agent 对接指南

Robonix 为开发者提供两套职责清晰、配置互通的AI 开发工具链，同时覆盖**真实机器人硬件（Jetson Orin / 工控机 / 局域网或 Tailscale 真机）**与**本地仿真环境**：

- **DeepSeek Harness (DSH) 插件**：[`syswonder/dsh-robonix-plugin`](https://github.com/syswonder/dsh-robonix-plugin) —— 同时支持**终端版 `dsh` CLI**（直接提供全部 6 组 Agent 工具）与 **DSH Desktop 桌面端**（额外提供开发 / 机器人 / 仿真 / 连接可视化侧栏）。
- **通用 AI Agent 工具链（MCP + Skills）**：[`syswonder/robonix-agent-kit`](https://github.com/syswonder/robonix-agent-kit) —— 面向 **Codex、Claude Code、Antigravity、Qoder、Trae、Cursor** 的零依赖标准 stdio MCP Server、Agent Skill 与一键接入 CLI。

两套工具共享 `~/.config/robonix-dsh/connection.json` 目标主机配置，在 DSH 中切换实验室真机或仿真环境后，其他 MCP Agent 也可直接同步生效。

---

<a id="dsh"></a>

## DeepSeek Harness (DSH) 插件

**环境要求**：Node.js 22+ 与 DeepSeek Harness Desktop `0.3.0-rc.4+`（已在 `0.3.0-rc.5` 实测通过）。

```bash
git clone https://github.com/syswonder/dsh-robonix-plugin.git
cd dsh-robonix-plugin
npm run build
dest=$(mktemp -d "$HOME/robonix-plugin-XXXXXXXX")
archive=$(npm pack --silent --pack-destination "$dest")
# 1) 终端版 dsh CLI（默认 profile，直接启用全部 6 组 Robonix Agent 工具）
dsh plugin add "$dest/$archive"

# 2) DeepSeek Harness Desktop 桌面端（同时启用可视化侧栏与 Agent 工具）
dsh plugin --profile desktop add "$dest/$archive"
# 若桌面端自带独立 dsh 二进制，可改用：
# "/Applications/DeepSeek Harness.app/Contents/Resources/runtime/cli/bin/dsh" plugin --profile desktop add "$dest/$archive"
```

重启 DeepSeek Harness Desktop 后，在右侧边栏打开 **Robonix** 面板，即可获得四个专注页签：

| 页签 | 核心能力 |
| --- | --- |
| **开发（Develop）** | 按 `skills/`、`services/`、`primitives/` 分组管理功能包，一键执行 `校验 / 生成代码 / 构建 / 测试（自动适配 unittest 与 pytest）/ 启动 / 停止 / 日志`；支持通过 `ROBONIX_ATLAS` 将本地新写的技能**热接入运行中的真机或仿真 Atlas**，无需重启整机；同时管理 `robonix_manifest.yaml` 整机部署与新包脚手架。 |
| **机器人（Robot）** | 输入任意真机 IP 或仿真 Atlas 地址（如 `192.168.1.50:50051`），实时检查在线节点生命周期（`ACTIVE / INACTIVE / ERROR`）与 `CAPABILITY.md`、Pilot 可见的 MCP 工具（`rbnx tools`）、活跃通道（`rbnx channels`）、已加载契约（`rbnx contracts`）、按 Tag / Level 过滤的 **Scribe 结构化日志**，以及通过 `rbnx ask` 或 Robonix Client 下发验证指令。 |
| **仿真（Sim）** | 由开源仿真器 [EmbodiedOSWorld](https://github.com/enkerewpo/EmbodiedOSWorld) 驱动的 **MuJoCo 物理引擎 + Google Filament GPU 实时渲染**仿真预览、开放资产与环境库，配套开箱即用的仿真原语与导航/建图/分割等基础服务，支持 2D 导航地图与 WASD/自由视角控制，启动后即可直接编写并封装 Skill 包，并无缝切换至真机主仓库的建图、决策与解算服务。 |
| **连接（Target）** | 管理多个**目标环境配置集**（如实验室真机、Jetson Orin、开发机仿真），支持 Local / SSH / WSL2 一键**自动检测（`env.probe`）**、Atlas 地址配置与写操作安全开关。 |

---

## 通用前置准备（`robonix-agent-kit`）

以下 6 款主流 AI 编程工具均通过 [`syswonder/robonix-agent-kit`](https://github.com/syswonder/robonix-agent-kit) 一键对接（仅需本机 Node.js 20+，无需 `npm install`）：

```bash
git clone https://github.com/syswonder/robonix-agent-kit.git
cd robonix-agent-kit
```

> 参数说明：
> - **对接真机 / 远程开发机**：使用 `--mode ssh --host <SSH别名或IP> --project ~/robonix --atlas <真机IP>:50051`
> - **本机 Linux 开发**：使用 `--mode local --project ~/robonix --atlas localhost:50051`
> - **仅预览配置不落盘**：追加 `--dry-run`，或执行 `node bin/robonix-agent.js print <agent>`
> - **允许智能体执行构建/测试/单包启动**：在可信环境追加 `--write`（默认只读诊断）

---

<a id="codex"></a>

## OpenAI Codex

自动写入 `~/.codex/config.toml`（`[mcp_servers.robonix]`）并安装 `~/.agents/skills/robonix-dev/SKILL.md`：

```bash
node bin/robonix-agent.js setup codex \
  --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
```

<a id="claude-code"></a>

## Claude Code

在目标项目写入 `.mcp.json` 并安装 `~/.claude/skills/robonix-dev/SKILL.md`：

```bash
node bin/robonix-agent.js setup claude \
  --workspace /path/to/robonix \
  --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
```

<a id="antigravity"></a>

## Google Antigravity

注册 `~/.gemini/antigravity/mcp_config.json` 并安装 `~/.agents/skills/robonix-dev/SKILL.md`：

```bash
node bin/robonix-agent.js setup antigravity \
  --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
```

<a id="qoder"></a>

## Qoder

在工作区生成 `.qoder/mcp.json`、`.qoder/rules/robonix.md` 并安装 `~/.agents/skills/robonix-dev/SKILL.md`：

```bash
node bin/robonix-agent.js setup qoder \
  --workspace /path/to/robonix \
  --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
```

<a id="trae"></a>

## Trae

在工作区生成 `.trae/mcp.json`、`.trae/rules/robonix.md` 并安装 `~/.agents/skills/robonix-dev/SKILL.md`：

```bash
node bin/robonix-agent.js setup trae \
  --workspace /path/to/robonix \
  --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
```

<a id="cursor"></a>

## Cursor

在工作区生成 `.cursor/mcp.json` 与 `.cursor/rules/robonix.mdc`：

```bash
node bin/robonix-agent.js setup cursor \
  --workspace /path/to/robonix \
  --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
```

---

## 典型开发与真机排障工作流

接入任意 Agent 后，你可以直接用自然语言让它完成以下任务：

1. **一键体检环境**：调用 `robonix_runtime (env.probe)` 与 `robonix_robot (robot.doctor)` 检查 `rbnx`、ROS 2、Docker、JetPack/GPU 与 Atlas 连通性。
2. **真机五步排障**：按 `robot.contracts` → `robot.inspect` → `robot.tools` → `robot.describe` / `robot.channels` → `robot.logs`（按 Tag 与 Level 过滤 Scribe 日志）快速定位“节点未激活”或“Pilot 看不到新技能”的问题。
3. **单包热接入真机验证**：使用 `project.new` / `project.validate` / `project.codegen` / `project.build` / `project.test` 迭代技能，然后通过 `project.start` 指定 `atlas: "<robot-ip>:50051"` 将本地技能热挂载到运行中的真机验证，无需重启整机。

> 主仓库 `syswonder/robonix` 根目录已原生内置 `.agents/skills/robonix-dev/SKILL.md`，克隆主仓库后即可自动生效。

## 默认安全模型

- **只读诊断默认放行**：`env.probe`、`robot.doctor`、`robot.inspect`、`robot.tools`、`robot.contracts`、`robot.describe`、`robot.channels`、`robot.logs`、`project.list`、`project.validate` 默认可用，可安全连接真机。
- **写操作与硬件指令显式授权**：构建、启停进程、修改文件与 `robot.ask` 默认受保护，仅在显式开启写权限开关（DSH 连接页或 MCP `--write` / `ROBONIX_AGENT_WRITE=1`）后开放。
- **零 Shell 拼接**：所有 Local / WSL2 / SSH 远程调用均以固定 Python Worker + Base64 JSON 经 stdin 传递。
