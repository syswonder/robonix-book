# 快速上手

在 Ubuntu（x86_64）上通过 4 步跑通 Webots 仿真、启动 Robonix 系统，并用电脑或手机客户端向机器人下发第一条任务。

<div class="procedure-meta">
  <div><strong>推荐环境</strong>Ubuntu 22.04 / 24.04（x86_64，含本地桌面或 NVIDIA GPU）</div>
  <div><strong>所需凭证</strong>任意兼容 OpenAI 接口的视觉语言模型（VLM）API Key</div>
  <div><strong>源码分支</strong>syswonder/robonix（<code>dev</code>）</div>
</div>

:::tip[使用 Jetson 真机或需要手动安装？]
本页仅保留 Ubuntu x86 仿真最短可跑通路径。若你在 **NVIDIA Jetson（Orin / NX / Nano / Xavier，JetPack 5.x / 6.x）** 上安装，请直接看[NVIDIA Jetson 安装与真机配置指南](./jetson-install.md)；Ubuntu 手动安装与镜像原理见[环境安装与镜像](./installation.md)。
:::

## 1. 一键安装与自检

安装脚本会自动配置国内镜像、Rust、`uv`、Docker 与预构建服务镜像，并安装 `rbnx`：

```bash
curl -fsSL https://robonix.cn/install.sh | bash -s -- --cn --configure-docker --pull-images
source ~/.config/robonix/env.sh
rbnx doctor --online
```

> 海外网络可将 `--cn` 改为 `--global`（不传参数也会自动探测）。若刚将当前用户加入 `docker` 组，请重新登录终端后再继续。

**预期结果：** `rbnx doctor --online` 无 `[FAIL]` 项，`rbnx path root` 指向 `~/robonix`。

## 2. 启动仿真与 Robonix

打开两个终端，分别启动 Webots TIAGo 仿真与 Robonix 系统：

```bash
# 终端 1：启动 Webots 仿真与 RViz2（保持运行）
cd ~/robonix/robots/pal-tiago/deploy/webots
bash sim/start.sh --world office.wbt
```

等待终端 1 输出 `[sim/start] live odom, RGB, and lidar data received` 并弹出仿真窗口后，在终端 2 配置你的模型凭证并启动系统（切勿将真实密钥提交到 Git）：

```bash
# 终端 2：配置视觉语言模型凭证，构建并启动 Robonix（保持运行）
source ~/.config/robonix/env.sh
export VLM_API_KEY="sk-..."
export VLM_BASE_URL="https://api.example.com/v1"
export VLM_MODEL="your-model-name"

cd ~/robonix/robots/pal-tiago/deploy/webots
rbnx build && rbnx boot
```

**预期结果：** 终端 2 启动摘要无 `failures`，系统组件显示监听地址，原语与服务为 `ACTIVE`，`explore` 技能待命（`INACTIVE`）。

> - **配置多模型目录**：若想在客户端随时切换多个模型，可配置 `~/.robonix/models.yaml` 或 `ROBONIX_LLM_CATALOG`，详见[模型目录与用量记录](../architecture/llm-model-access.md)与[环境变量优先级](./installation.md#配置视觉语言模型)。
> - **无桌面 / 换场景 / 无声卡**：浏览器推流（`ROBONIX_SIM_STREAM=1`）、切换 5 套仿真场景、或无声卡主机的 `null` 音频配置，均见[Webots 仿真进阶与排错](./webots-guide.md)。

## 3. 连接 Robonix Client（电脑、手机与 Android）

系统启动后，即可通过 **Robonix Client** 图形界面操作机器人（本机运行仿真时 `ROBOT_IP` 填 `127.0.0.1`，跨设备填仿真机局域网或 Tailscale IP）：

- **电脑端（Linux / macOS / Windows）**：安装并启动 Client，然后在浏览器打开 [http://127.0.0.1:7860/](http://127.0.0.1:7860/)：

```bash
uv tool install --python 3.11 git+https://github.com/syswonder/robonix-client.git
robonix-client --robot-host ROBOT_IP
```

- **手机 / 平板浏览器**：在电脑或机器人端启动 Client 时加上 `--host 0.0.0.0`（`robonix-client --host 0.0.0.0 --robot-host ROBOT_IP`），同一局域网下用手机浏览器直接访问 `http://<运行Client的机器IP>:7860/`。
- **Android 原生客户端**：Android 8.0 及以上可直接从 [Robonix Client Android 发布页](https://github.com/syswonder/robonix-client-android/releases/latest) 下载安装 APK，在 **设置（Settings）** 中填入 `Robot Host` 与 Atlas 端口（默认 `50051`），点击保存并连接。

核对顶栏 `Atlas` 地址并点击 **连接（Connect）**，右上角状态变为 **就绪（ready）** 即表示连接成功。

> 如只需在终端中快速测试文字对话，也可直接在部署目录运行 `rbnx chat`。

## 4. 认识客户端界面并发送第一条任务

![Robonix Client 主界面：左侧为功能导航与会话，中间为对话区与模型/思考强度控制栏，右侧为显示面板（RTDL 树 / 执行器 / 事件日志）。](/img/ui/cl-chat-panel.webp)

### 界面结构速览

| 区域 | 包含内容与用途 |
| --- | --- |
| **左侧导航** | **新对话**（文字/语音任务与历史会话）、**感知与控制**（实时相机、激光雷达、里程计与底盘遥控）、**健康（Vitals）**（机器人 3D 模型、硬件信号与模块状态）、**工作室（Studio）**（内嵌 Scene 三维语义地图等可视化页面）、**设置**（连接地址、音频设备路由与中英文切换）。 |
| **中间对话区与控制栏** | 支持 Markdown 表格/代码/提示卡片回复；输入框底部可直接**切换模型**（读取模型目录配置）、调节**思考强度（Thinking Level）**（`自动 / 关闭 / 极低 / 低 / 中 / 高 / 最高`）、点击**上下文进度环**查看 Token 占用并一键压缩、点击速率读数查看 `tok/s` 与首字延迟。任务执行期间「发送」会变为「引导（Steer）」，可随时追问纠偏或点击停止。 |
| **右侧显示面板（Display Panel）** | 点击对话右上角面板按钮展开，含三个标签页：**RTDL 树**（实时可视化 Pilot 生成的任务执行树与调用节点）、**执行器**（查看 Executor 当前与历史计划）、**事件日志**（按时间顺序回看规划、工具调用与报错事件）。 |

### 下发第一条任务并查看可视化

在 **新对话** 输入框依次发送下面三条指令，验证感知、自主探索与状态查询三条链路：

```text
What can you see in front of the robot?
Explore the current room and report what you find.
What tasks are currently running?
```

**预期结果：**
1. 对话区逐步返回识别到的物体与探索结果，右侧 **RTDL 树** 实时亮起 `explore` 等调用节点，Webots 中的 TIAGo 开始移动建图。
2. 切到左侧 **感知与控制 → 观察（Observe）**，即可实时查看前置相机画面、二维激光雷达与底盘里程计；切到 **工作室（Studio）** 可直接打开 Scene 三维语义地图（或访问 `http://127.0.0.1:50107/`）。

> 局域网分机端口、底盘速度档位与遥控、音频桥配置、自定义 Studio 页面与进阶排错，详见[图形客户端使用指南](./client.md)。

## 停止运行

先在运行 `rbnx boot` 的终端按 `Ctrl+C`（或在部署目录执行 `rbnx shutdown`），待组件有序退出后停止仿真容器：

```bash
cd ~/robonix/robots/pal-tiago/deploy/webots
bash sim/stop.sh
```

## 接下来看什么

- **[图形客户端使用指南](./client.md)**：跨机局域网部署、底盘速度与安全控制、电脑麦克风语音路由、自定义 Studio 面板与排错。
- **[NVIDIA Jetson 安装与真机配置指南](./jetson-install.md)**：JetPack 5/6 实机完整安装流程（一键与分步手动、NVMe 迁移、NVIDIA Docker、ROS 2 Humble + Zenoh、CAN/相机权限与排错）。
- **[环境安装与镜像](./installation.md)**：Ubuntu / Debian 分步手动安装、预构建 Docker 镜像机制、模型目录与维护命令。
- **[Webots 仿真进阶与排错](./webots-guide.md)**：切换 5 套内置仿真场景、无桌面浏览器推流、RViz2 交互、语音设备与常见报错排查。
- **[AI 编程助手开发](./ai-agent-ide.md)**：通过 DeepSeek Harness 插件或 MCP（Codex / Claude Code / Antigravity / Qoder / Trae / Cursor）编写与调试技能。
- **[接入真实机器人](../integration-guide/vendor-onboarding.md)**：将新本体接入 Robonix 并完成真机验收。
- **[开发者指南](../developer-guide.md)**：基于模板开发自己的原语、服务或技能。
