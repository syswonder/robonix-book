# NVIDIA Jetson 安装与真机配置指南

本页提供在 **NVIDIA Jetson（AGX Orin / Orin NX / Orin Nano / Xavier，JetPack 5.x / 6.x）** 上部署 Robonix 的完整流程，包括**一键安装**与**完整分步手动安装**（覆盖存储扩容、NVIDIA Docker 运行时、宿主机原生 ROS 2 Humble + Zenoh、外设权限、Rust/uv 工具链、ARM64 预构建镜像与真机自检）。以下全部步骤已在实机 NVIDIA Jetson AGX Orin（JetPack 6 / L4T R36.4.3 / Ubuntu 22.04.5 LTS）上核验。

<div class="procedure-meta">
  <div><strong>适用系统</strong>JetPack 6.x（Ubuntu 22.04 · L4T R36） / JetPack 5.x（L4T R35）</div>
  <div><strong>推荐存储</strong>根分区或外挂 NVMe SSD 剩余 ≥ 25 GiB</div>
  <div><strong>源码分支</strong>syswonder/robonix（<code>dev</code>）</div>
</div>

## 安装前核对硬件与系统

先在 Jetson 终端确认 L4T 版本、磁盘剩余空间与内存：

```bash
cat /etc/nv_tegra_release
lsb_release -a
df -h /
lsblk -o NAME,SIZE,FSTYPE,MOUNTPOINT
free -h
```

**预期结果：** 看到 `# R36 (release)` 或 `# R35 (release)`，架构为 `aarch64`。如果板载 eMMC 仅 64 GB 且已插 NVMe SSD（如 `/dev/nvme0n1p1` 挂载在 `/home/<user>` 或 `/data`），请务必在下方 Docker 步骤中把 `data-root` 迁到 SSD，避免镜像撑爆根分区。

## 方式 A：一键安装（推荐）

首次刷机后先将当前用户加入设备与 Docker 组并启用 NVIDIA 容器运行时，随后直接运行一键安装脚本（脚本自动识别 `/etc/nv_tegra_release`，跳过 x86 专用 Webots 镜像，仅拉取 ARM64 / JetPack 服务镜像）：

```bash
# 1. 配置用户组与 NVIDIA Docker 运行时（新刷机执行一次，执行后重新登录终端）
sudo usermod -aG docker,dialout,video,audio,plugdev,render,i2c,gpio "$USER"
sudo nvidia-ctk runtime configure --runtime=docker --set-as-default 2>/dev/null || true
sudo systemctl restart docker

# 2. 一键安装工具链、源码、rbnx 与 ARM64 / JetPack 预构建镜像
curl -fsSL https://robonix.cn/install.sh | bash -s -- --cn --configure-docker --pull-images
source ~/.config/robonix/env.sh
rbnx doctor --online
```

> 海外网络可将 `--cn` 改为 `--global`。若需要自定义磁盘目录、使用实时内核（RT Kernel）或手动逐项安装，请按下方「方式 B」执行。

## 方式 B：完整分步手动安装

### 1. 性能模式、Swap 与存储准备

编译 Rust 和运行视觉/建图服务时建议开启最大功耗模式；8 GB / 16 GB 内存板卡（如 Orin Nano / Orin NX）建议确认已有至少 8–16 GB Swap（JetPack 默认带 zram，也可追加交换文件）：

```bash
# 切换至 MAXN 性能模式（具体模式号可用 sudo nvpmodel -q --verbose 查看）
sudo nvpmodel -m 0
sudo jetson_clocks

# 可选：若内存 ≤ 16 GiB 且无足够 Swap，创建 16 GiB 交换文件（路径可改为 NVMe 盘）
sudo fallocate -l 16G /swapfile
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile
echo "/swapfile none swap sw 0 0" | sudo tee -a /etc/fstab
```

### 2. 基础系统依赖与外设权限（CAN / 串口 / 相机 / 音频）

```bash
sudo apt update
sudo apt install -y \
  build-essential git curl ca-certificates pkg-config libssl-dev \
  python3 python3-pip python3-venv python3-grpc-tools \
  alsa-utils ffmpeg can-utils

# 加入 Docker、串口、相机、音频、USB、GPU、I2C、GPIO 用户组（重新登录后生效）
sudo usermod -aG docker,dialout,video,audio,plugdev,render,i2c,gpio "$USER"
```

- **SocketCAN 底盘/机械臂（如 Ranger、Piper、Linker O6）**：接入 CAN 适配器后启用总线（波特率按硬件手册设为 `500000` 或 `1000000`）：

```bash
sudo ip link set can0 up type can bitrate 500000
ip -br link show type can
```

- **深度相机 udev 规则（Orbbec / RealSense）**：安装对应原语包（`primitives/camera/orbbec` 或 `primitives/camera/realsense`）时，按包内说明将 `99-obsensor-libusb.rules` / `99-realsense-libusb.rules` 复制到 `/etc/udev/rules.d/` 并重载：

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 3. 安装并配置 Docker 与 NVIDIA Container Runtime

JetPack 通常已预装 Docker 与 `nvidia-container-runtime`；若未安装，执行：

```bash
sudo apt update
sudo apt install -y docker.io docker-compose-v2 docker-buildx nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker --set-as-default
```

编辑 `/etc/docker/daemon.json`，配置 **NVIDIA 运行时**、**国内镜像加速**，并在根分区为小容量 eMMC 时把 `data-root` 迁到 NVMe SSD 目录（如 `/home/<USER>/docker`）：

```json
{
  "data-root": "/home/<USER>/docker",
  "default-runtime": "nvidia",
  "runtimes": {
    "nvidia": {
      "args": [],
      "path": "nvidia-container-runtime"
    }
  },
  "registry-mirrors": [
    "https://docker.nju.edu.cn",
    "https://docker.m.daocloud.io"
  ]
}
```

:::note[实时内核（PREEMPT_RT）或精简内核下的 Docker]
若 Jetson 刷了自定义 RT 内核且 `dockerd` 启动报 `iptables` / `nat` 链初始化失败，可在 `/etc/docker/daemon.json` 中追加 `"iptables": false`（Robonix 机器人服务容器默认采用 `--network host`，不受影响）。
:::

重启 Docker 并验证无需 `sudo` 且 NVIDIA 运行时就绪：

```bash
sudo systemctl enable --now docker
sudo systemctl restart docker

docker --version
docker compose version
docker buildx version
docker info --format '{{json .Runtimes}}'
```

### 4. 安装宿主机原生 ROS 2 Humble 与 `rmw_zenoh_cpp`（arm64）

真机上的底盘、机械臂、激光雷达与相机原语通常直接运行在 Jetson 宿主机原生 ROS 2 Humble 上，与容器内的建图/导航服务通过 `rmw_zenoh_cpp` 互通：

```bash
sudo apt update && sudo apt install -y locales software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

# 添加 ROS 2 apt 源（国内可将 packages.ros.org/ros2/ubuntu 换为 mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu）
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=arm64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-humble-ros-base ros-humble-rmw-zenoh-cpp python3-colcon-common-extensions
```

将常用环境变量写入 `~/.bashrc`：

```bash
cat >> ~/.bashrc <<'BASHRC'
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
BASHRC
source ~/.bashrc
```

### 5. 安装 Rust、uv 并编译安装 Robonix

配置国内镜像加速（海外网络可省略 `RUSTUP_*` 与 `UV_INDEX_URL`）：

```bash
export RUSTUP_DIST_SERVER="https://rsproxy.cn"
export RUSTUP_UPDATE_ROOT="https://rsproxy.cn/rustup"
curl --proto '=https' --tlsv1.2 -sSf https://rsproxy.cn/rustup-init.sh | sh -s -- -y
source "$HOME/.cargo/env"

mkdir -p ~/.cargo
cat > ~/.cargo/config.toml <<'CARGO'
[source.crates-io]
replace-with = "rsproxy-sparse"

[source.rsproxy-sparse]
registry = "sparse+https://rsproxy.cn/index/"
CARGO

curl -LsSf https://astral.sh/uv/install.sh | sh
export UV_INDEX_URL="https://pypi.tuna.tsinghua.edu.cn/simple"
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
```

克隆源码并编译安装 `rbnx` 与全部系统核心组件（若内存 ≤ 16 GiB，建议限制并发编译数 `CARGO_BUILD_JOBS=2`）：

```bash
git clone --branch dev --recurse-submodules https://github.com/syswonder/robonix.git ~/robonix
cd ~/robonix
CARGO_BUILD_JOBS=2 make install
rbnx --version
rbnx path root
```

> 若 GitHub 克隆不稳定，可给仓库地址加镜像前缀或参考[环境安装与镜像](./installation.md#预构建镜像机制)中的 `ROBONIX_GH_MIRRORS` 配置。

### 6. 拉取 ARM64 / JetPack 预构建服务镜像

```bash
rbnx pull-images
```

该命令会自动识别 Jetson 平台并依次通过 `ghcr.nju.edu.cn` → `ghcr.m.daocloud.io` → `ghcr.io` 拉取以下镜像（自动跳过仅限 x86 的 Webots 镜像）：

- `robonix-mapping:dev-jetpack-arm64` → 本地标签 `robonix-mapping:latest`
- `robonix-nav2:dev-arm64` → 本地标签 `robonix-nav2:latest`
- `robonix-explore:dev-arm64` → 本地标签 `robonix-explore:latest`

> **宿主机无容器原生运行**：若希望建图或导航完全跑在 Jetson 宿主机原生 ROS 2 上而非 Docker 容器内，可在机器人部署清单中引用对应包的 `package_manifest.jetson-native.yaml`。

### 7. 真机自检、启动与客户端连接

运行 `rbnx doctor --online` 校验整套环境：

```bash
rbnx doctor --online
```

实机 NVIDIA Jetson AGX Orin（JetPack 6 / L4T R36.4.3）上的正常输出如下：

```text
Robonix Doctor — linux/aarch64 (Jetson: NVIDIA Jetson AGX Orin Developer Kit)

[ OK ] robonix    source_root        /home/<user>/robonix (submodules initialized)
[ OK ] robonix    core_binaries      all 10 core binaries found and up to date on PATH
[ OK ] toolchain  rustc              rustc 1.91.1
[ OK ] toolchain  uv                 uv 0.11.28 (aarch64-unknown-linux-gnu)
[ OK ] docker     daemon             Docker Engine 28.4.0 (accessible without sudo)
[ OK ] docker     prebuilt_images    all 3 standard images cached locally (mapping, nav2, explore)
[ OK ] gpu        jetson_jetpack     NVIDIA Jetson AGX Orin Developer Kit | # R36 (release), REVISION: 4.3 | nvidia-docker=ready
```

通过自检后，进入你的机器人部署目录（例如 `robots/unitree-go2/`、`robots/agilex-ranger-piper/`、`robots/jaka-lumi-tg9801/` 等），配置视觉语言模型凭证并启动整机：

```bash
export VLM_API_KEY="sk-..."
export VLM_BASE_URL="https://api.example.com/v1"
export VLM_MODEL="your-model-name"

cd ~/robonix/robots/ROBOT_DEPLOYMENT
rbnx build && rbnx boot
```

启动后在局域网或 Tailscale 内的电脑/手机/Android 客户端连接 `<JETSON_IP>:50051` 即可控制机器人，详见[快速上手 §3](./quickstart.md#3-连接-robonix-client电脑手机与-android)与[图形客户端](./client.md)。如需用 Jetson 跑系统层、x86 PC 跑 Webots 仿真协同联调，请看[x86 仿真 + Jetson 部署](./jetson-x86-webots/README.md)。

## Jetson 常见问题排查

| 现象 | 原因与处理 |
| --- | --- |
| `rbnx doctor` 提示 `disk_root` 不足 25 GiB | 64 GB eMMC 空间紧张；按第 3 步把 Docker `data-root` 迁到 NVMe SSD，并将 `CARGO_TARGET_DIR` 指向 SSD 目录。 |
| `dockerd` 启动报 `iptables` 初始化失败 | 常见于定制 PREEMPT_RT 内核；在 `/etc/docker/daemon.json` 中添加 `"iptables": false` 后重启 Docker。 |
| 8 GB / 16 GB 板卡 `make install` 进程被杀（Killed） | 内存溢出（OOM）；按第 1 步开启 16 GiB Swap 并使用 `CARGO_BUILD_JOBS=2 make install`。 |
| 串口 `/dev/ttyUSB0`、相机或 `can0` 报权限不足 | 确认已执行 `usermod -aG dialout,video,audio,plugdev,docker "$USER"` 且**重新登录**；CAN 需确认 `ip -br link show type can` 为 `UP`。 |
| 宿主机原语与容器内建图/导航话题收不到数据 | 检查两端均设置 `RMW_IMPLEMENTATION=rmw_zenoh_cpp`，容器运行在 `--network host`，且已启动 `rmw_zenohd`（或由部署清单统一拉起）。 |
