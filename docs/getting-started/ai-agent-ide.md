---
title: AI 编程环境与 Agent 工具链
sidebar_label: AI 编程环境与 Agent 工具链
---

# AI 编程环境与 Agent 工具链

Robonix 1.2 为开发者提供职责清晰的两套官方 AI 编程工具链，同时支持**真机机器人**与**仿真环境**：

- **DeepSeek Harness (DSH) 官方 IDE 插件**：[`syswonder/dsh-robonix-plugin`](https://github.com/syswonder/dsh-robonix-plugin) —— 面向 DSH Desktop 的可视化侧栏工作台（开发 / 机器人 / 仿真 / 连接）。
- **通用多 Agent 工具链**：[`syswonder/robonix-agent-kit`](https://github.com/syswonder/robonix-agent-kit) —— 面向 **Codex、Claude Code、Antigravity、Qoder、Trae、Cursor** 的标准 stdio MCP Server、Agent Skills 与一键接入 CLI。

两者共享 `~/.config/robonix-dsh/connection.json` 目标配置，切换真机或仿真环境无缝互通。

## 1. DeepSeek Harness (DSH) 官方 IDE 插件

环境要求：Node.js 22+ 与 DeepSeek Harness Desktop `0.3.0-rc.4+`（已在 `0.3.0-rc.5` 实测通过）。

```bash
git clone https://github.com/syswonder/dsh-robonix-plugin.git
cd dsh-robonix-plugin
npm run build
dest=$(mktemp -d "$HOME/robonix-plugin-XXXXXXXX")
archive=$(npm pack --silent --pack-destination "$dest")
DSH="/Applications/DeepSeek Harness.app/Contents/Resources/runtime/cli/bin/dsh"
"$DSH" plugin --profile desktop add "$dest/$archive"
```

重启 DeepSeek Harness Desktop，在右侧边栏打开 **Robonix** 面板即可使用四个专注页签：

| 页签 | 核心能力 |
| --- | --- |
| **开发（Develop）** | 按 `skills/`、`services/`、`primitives/` 分组管理功能包，一键执行 `校验 / 生成代码 / 构建 / 测试（自动适配 unittest 与 pytest）/ 启动 / 停止 / 日志`；支持通过 `ROBONIX_ATLAS` 将本地新写的技能**热接入运行中的真机或仿真 Atlas**，无需重启整机；同时管理 `robonix_manifest.yaml` 整机部署与新包脚手架。 |
| **机器人（Robot）** | 输入任意真机 IP 或仿真 Atlas 地址（如 `192.168.1.50:50051`），实时检查在线节点生命周期（`ACTIVE / INACTIVE / ERROR`）与 `CAPABILITY.md`、Pilot 可见的 MCP 工具（`rbnx tools`）、活跃通道（`rbnx channels`）、已加载契约（`rbnx contracts`）、按 Tag / Level 过滤的 **Scribe 结构化日志**，以及通过 `rbnx ask` 或 Robonix Client 下发验证指令。 |
| **仿真（Sim）** | 可选的 MuJoCo / EmbodiedOSWorld 实时相机预览、2D 导航地图、WASD/自由视角控制与场景库。 |
| **连接（Target）** | 管理多个**目标环境配置集**（如实验室真机、Jetson Orin、开发机仿真），支持 Local / SSH / WSL2 一键**自动检测（`env.probe`）**、Atlas 地址配置与写操作安全开关。 |

## 2. 接入日常 AI 编程工具（Codex / Claude Code / Antigravity / Qoder / Trae / Cursor）

使用独立维护的 [`syswonder/robonix-agent-kit`](https://github.com/syswonder/robonix-agent-kit) 一条命令完成 MCP Server 与 `robonix-dev` Skill 配置（需 Node.js 20+，无需 `npm install`）：

```bash
git clone https://github.com/syswonder/robonix-agent-kit.git
cd robonix-agent-kit

# 对接真机或远程开发机（本机 Linux 开发改为 --mode local 并省略 --host）
node bin/robonix-agent.js setup claude      --mode ssh --host <真机或开发机SSH别名> --project ~/robonix --atlas <真机IP>:50051
node bin/robonix-agent.js setup codex       --mode ssh --host <真机或开发机SSH别名> --project ~/robonix --atlas <真机IP>:50051
node bin/robonix-agent.js setup antigravity --mode ssh --host <真机或开发机SSH别名> --project ~/robonix --atlas <真机IP>:50051
node bin/robonix-agent.js setup qoder       --mode ssh --host <真机或开发机SSH别名> --project ~/robonix --atlas <真机IP>:50051
node bin/robonix-agent.js setup trae        --mode ssh --host <真机或开发机SSH别名> --project ~/robonix --atlas <真机IP>:50051
node bin/robonix-agent.js setup cursor      --mode ssh --host <真机或开发机SSH别名> --project ~/robonix --atlas <真机IP>:50051
```

只想预览配置片段而不写入本地文件，可运行 `node bin/robonix-agent.js print <agent>` 或加 `--dry-run`。

> **提示**：主仓库 `syswonder/robonix` 根目录已内置 `.agents/skills/robonix-dev/SKILL.md`，克隆主仓库后，主流 Agent 会自动加载 Robonix 1.2 的排障五步法与单包热接入真机工作流。

## 3. 默认安全策略

- **只读诊断默认开放**：`env.probe`、`robot.doctor`、`robot.inspect`、`robot.tools`、`robot.contracts`、`robot.describe`、`robot.channels`、`robot.logs`、`project.list`、`project.validate` 均默认可用，可放心连接真机排障。
- **写操作与任务下发显式授权**：构建、启动/停止进程、写入文件与 `robot.ask` 默认受保护，仅在显式开启 **允许智能体写操作**（或 MCP 传入 `--write` / `ROBONIX_AGENT_WRITE=1`）时开放。
