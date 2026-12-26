import Tabs from "@theme/Tabs";
import TabItem from "@theme/TabItem";

# 环境安装与镜像

本页汇总 Robonix 在 Ubuntu / Debian（x86_64 / arm64）与 NVIDIA Jetson JetPack 上的完整安装方式、预构建镜像工作原理、手动安装步骤以及视觉语言模型配置细节。如果你只想在 Ubuntu 桌面上最快跑通一次仿真，请先看[快速上手](./quickstart.md)。

<div class="procedure-meta">
  <div><strong>支持平台</strong>Ubuntu 22.04/24.04、Debian 12/13（x86_64 / arm64）与 NVIDIA Jetson JetPack（Orin / Xavier）</div>
  <div><strong>加速链路</strong>rsproxy.cn（Rust）、清华 PyPI（uv/pip）、多 GitHub 代理容错与 GHCR 国内镜像</div>
  <div><strong>源码仓库</strong>syswonder/robonix（<code>dev</code> 分支）</div>
</div>

## 一键安装脚本（Ubuntu 与 Jetson JetPack）

<Tabs groupId="install-platform">
<TabItem value="ubuntu" label="Ubuntu / Debian（x86_64 / arm64）" default>

一键脚本会自动安装基础依赖、Rust（`rsproxy.cn`）、`uv`（清华源）、克隆源码及子模块、编译安装 `rbnx`，并按需配置 Docker 国内加速与拉取预构建镜像：

```bash
curl -fsSL https://robonix.cn/install.sh | bash -s -- --cn --configure-docker --pull-images
source ~/.config/robonix/env.sh
rbnx doctor --online
```

- 海外网络或已配置代理时，可将 `--cn` 换为 `--global`（不传时脚本自动探测）。
- 如果已克隆仓库，可在仓库根目录直接执行 `bash scripts/install.sh --cn --pull-images`。

</TabItem>
<TabItem value="jetpack" label="NVIDIA Jetson JetPack（Orin / Xavier，arm64 真机）">

适用于刷好官方 **JetPack 5.x / 6.x（L4T R35 / R36）** 的 Jetson 开发板。脚本会自动识别 `/etc/nv_tegra_release`，保留 JetPack 预装的 `nvidia-container-runtime`，跳过仅限 x86 桌面的 Webots 仿真镜像，仅拉取 arm64 / JetPack 版服务镜像：

```bash
# 1. 确认 Docker 与 NVIDIA 容器运行时可用（首次刷机后执行一次）
sudo usermod -aG docker "$USER"
sudo nvidia-ctk runtime configure --runtime=docker --set-as-default 2>/dev/null || true
sudo systemctl restart docker

# 2. 一键安装 Robonix、配置国内镜像并拉取 Jetson / arm64 预构建镜像
curl -fsSL https://robonix.cn/install.sh | bash -s -- --cn --configure-docker --pull-images
source ~/.config/robonix/env.sh
rbnx doctor --online
```

:::note[Jetson 专项说明]
- `rbnx doctor` 会自动校验 JetPack 版本、NVIDIA Docker runtime、剩余磁盘空间（建议根分区 ≥ 25 GiB）与代理设置。
- 运行 `services/mapping` 或 `services/navigation` 时，预构建镜像默认使用 `dev-jetpack-arm64` / `dev-arm64`；如需在 Jetson 宿主机原生 ROS 2 上运行无容器版本，可使用对应包的 `package_manifest.jetson-native.yaml`。
- **完整 Jetson 手动安装与实机踩坑指南**（NVMe 迁 Docker `data-root`、RT 内核 `iptables: false`、宿主机原生 ROS 2 Humble + `rmw_zenoh_cpp`、CAN / udev 权限、Swap 与完整排错），见 **[NVIDIA Jetson 安装与真机配置指南](./jetson-install.md)**。
- 如需让 Jetson / AiBOX 运行系统层并与 PC 端 Webots 协同，参考 [x86 仿真 + Jetson 部署](./jetson-x86-webots/README.md)。
:::

</TabItem>
</Tabs>

### 常用维护命令

| 命令 | 作用 |
| --- | --- |
| `rbnx doctor --online` | 一键排查工具链、旧二进制遮蔽（`~/.cargo/bin` vs `target/release`）、Docker/GPU/JetPack、磁盘、大模型配置与镜像连通性 |
| `rbnx pull-images` | 按当前架构通过国内 GHCR 镜像批量拉取并标记预构建镜像 |
| `rbnx pull-images --only mapping,nav2,explore` | 仅拉取指定服务的预构建镜像 |
| `RBNX_BUILD_FROM_SOURCE=1 rbnx build` | 跳过预构建镜像，强制从本地 Dockerfile 重新构建 |

## 预构建镜像机制

Robonix 采用 **「重运行时环境打包进镜像，业务源码与生成桩挂载运行」** 的分层机制：

- **镜像只包含重量级底座**：ROS 2 Humble、Nav2、RTAB-Map / `slam_toolbox`、PyTorch / FastSAM / MobileCLIP / YOLO 权重、Rerun Web Viewer 与 Webots 仿真环境，统一由公开仓库 [`robonix-os/robonix-images`](https://github.com/robonix-os/robonix-images) 自动构建发布至 `ghcr.io/robonix-os/robonix-*`。
- **代码热挂载，改代码无需重打镜像**：`rbnx boot` 启动各容器时会将本地仓库目录与 `rbnx codegen` 生成的 proto / MCP 桩代码 bind-mount 到容器内。平时修改 Python、配置或契约只需 2 秒执行 `rbnx codegen`，无需重编镜像；只有改动 `Dockerfile` 或需定制底层依赖时，才设置 `RBNX_BUILD_FROM_SOURCE=1` 走本地构建。
- **自动按架构选 Tag 并走国内镜像链**：`rbnx pull-images` 与各包 `build.sh` / `sim/start.sh` 会自动探测本机架构（x86_64 → `dev-amd64`；通用 ARM64 → `dev-arm64`；Jetson JetPack 的建图服务 → `dev-jetpack-arm64`），依次通过 `ghcr.nju.edu.cn` → `ghcr.m.daocloud.io` → `ghcr.io` 匿名拉取并打上本地标签；拉取失败时自动平滑回退到本地 `docker build`。
- **多代理容错**：克隆仓库、初始化子模块、拉取 Webots 场景种子与权重时，默认按 `ROBONIX_GH_MIRRORS`（`gh-proxy.com` → `hk.gh-proxy.com` → `ghfast.top` → GitHub 直连）顺序回退。

| 镜像短名 | 预构建镜像（`ghcr.io/robonix-os/`） | 支持架构 / Tag | 对应本地标签 |
| --- | --- | --- | --- |
| `webots-sim` | `robonix-webots-sim` | `dev-amd64`（PC 仿真） | `robonix_tiago_sim-sim:latest` |
| `mapping` | `robonix-mapping` | `dev-amd64`、`dev-arm64`、`dev-jetpack-arm64` | `robonix-mapping:latest` |
| `nav2` | `robonix-nav2` | `dev-amd64`、`dev-arm64` | `robonix-nav2:latest` |
| `explore` | `robonix-explore` | `dev-amd64`、`dev-arm64` | `robonix-explore:latest` |
| `scene` | `robonix-scene` | `dev-amd64` | `robonix-scene:latest` |
| `scene-dualmap` | `robonix-scene-dualmap` | `dev-amd64`（含 DualMap 权重） | `robonix-scene-dualmap:latest` |

## 分步手动安装

如果不使用一键脚本，可按以下步骤手动准备主机依赖并安装 Robonix。命令行工具需要 Git、Make、Python 3.10+、Rust stable、`uv`、Docker Engine、Compose v2 与 Buildx。

### 1. 安装基础依赖与工具链

```bash
sudo apt update
sudo apt install -y \
  build-essential git curl ca-certificates \
  python3 python3-pip python3-grpc-tools alsa-utils ffmpeg
```

> `alsa-utils` 和 `ffmpeg` 供本机语音链路（`audio_driver`）及 `arecord` / `aplay` 音频验证使用。

安装 Rust stable 与 `uv`：

```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
source "$HOME/.cargo/env"

curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
```

安装 Docker Engine 与 Compose v2 请参考官方 [Ubuntu](https://docs.docker.com/engine/install/ubuntu/) 或 [Debian](https://docs.docker.com/engine/install/debian/) 文档，并将当前用户加入 `docker` 组后重新登录。若使用发行版自带 `docker.io`，还需补充安装 Buildx（`scene` 镜像依赖 BuildKit）：

```bash
sudo apt install -y docker-buildx
```

验证基础环境：

```bash
git --version
make --version | head -n 1
python3 --version
rustc --version
cargo --version
uv --version
docker version --format '{{.Server.Version}}'
docker compose version
docker buildx version
python3 -c 'import grpc_tools.protoc; print("grpc_tools: ok")'
```

**预期结果：** 以上命令均返回状态码 0；Python 版本不低于 3.10，`grpc_tools: ok` 可见，Docker 命令无需 `sudo`，`docker compose version` 显示 Compose v2。

### 2. 克隆源码并编译安装

```bash
git clone --branch dev --recurse-submodules https://github.com/syswonder/robonix.git
cd robonix
git submodule status --recursive
make install
```

`make install` 会把 `rbnx`、代码生成器以及 Atlas、Executor、Soma、Vitals、Pilot、Liaison 等系统可执行文件安装到 `~/.cargo/bin`，并把当前目录登记为源码根目录：

```bash
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
rbnx --version
rbnx path root
```

**预期结果：** `rbnx path root` 输出刚克隆的 Robonix 仓库绝对路径。

## 配置视觉语言模型

Pilot 需要兼容 OpenAI 接口的视觉语言模型（VLM）端点。默认示例通过以下三个环境变量填充 `system.pilot.vlm`，它们必须出现在执行 `rbnx boot` 的同一终端环境中：

```bash
export VLM_API_KEY='sk-...'
export VLM_BASE_URL='https://api.example.com/v1'
export VLM_MODEL='your-model-name'
```

不要把真实密钥写入 Git。Robonix 不会自动加载部署目录中的 `.env`；如果团队用 `.env` 管理本机变量，应将其加入 `.gitignore` 并在启动前显式加载：

```bash
set -a
source .env
set +a
```

检查变量是否生效（不打印密钥值）：

```bash
test -n "${VLM_API_KEY:-}" && echo 'VLM_API_KEY is set'
printf 'VLM_BASE_URL=%s\nVLM_MODEL=%s\n' "$VLM_BASE_URL" "$VLM_MODEL"
```

### 与模型目录（Model Catalog）的优先级关系

如果部署使用模型目录（清单中的 `model_catalog:`、`ROBONIX_LLM_CATALOG` 或 `~/.robonix/models.yaml`）：

- **三个变量全部设置**：Pilot 直接使用显式端点，不读取模型目录。
- **仅设置 `VLM_MODEL`**：Pilot 将其作为目录条目 ID 查找。
- **仅设置 `VLM_API_KEY`**：Pilot 用该值覆盖所选目录条目的密钥。
- 目录条目声明的 `api_key_env` 仍需要在当前环境中提供。完整配置写法见[模型目录与用量记录](../architecture/llm-model-access.md)。
