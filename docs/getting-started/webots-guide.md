# Webots 仿真进阶与排错

本页补充[快速上手](./quickstart.md)中未展开的 Webots 仿真细节，包括切换多套仿真场景、RViz2 视图与控制工具、语音交互与音频设备配置、无本地桌面时的浏览器推流，以及常见报错排查。

:::note[图形环境说明]
当前完整 Webots 端到端验收基于 NVIDIA GPU、NVIDIA 驱动与 `nvidia-container-toolkit`。基础 Compose 同时映射了 `/dev/dri` 并在镜像内保留了 Xvfb 软件渲染，供非 NVIDIA 显卡或无桌面服务器作为兼容与排错路径。
:::

## 部署清单与组件构成

`robots/pal-tiago/deploy/webots/robonix_manifest.yaml` 默认组合以下模块：

- **系统组件**：Atlas、Soma、Vitals、Scene、Executor、Pilot、Liaison。
- **原语（Primitive）**：TIAGo 底盘、RGB-D 相机、二维激光雷达、`tiago_health`（模拟本体遥测）、ALSA 音频原语与客户端音频桥。
- **服务（Service）**：记忆（memsearch 与 `memgraph` 并行）、语音（默认本地 FunASR `paraformer-zh-streaming`，替换后端见[语音后端配置](../appendix/speech-backends.md)）、声纹、建图、导航、Client Gateway。
- **技能（Skill）**：`explore`（启动后处于 `INACTIVE`，首次被调用时由 Executor 按需激活）。

:::warning[检查 Client Gateway 访问范围]
示例中的 Client Gateway 默认监听 `0.0.0.0:7870`，且无需令牌即可访问，已启用仿真底盘控制。请在可信网络中运行；若仅本机使用，可按[图形客户端](./client.md#找到部署清单)将 `host` 设为 `127.0.0.1`。
:::

:::warning[重启后请新建会话]
Pilot 进程或主机重启后，继续使用旧会话可能触发未完成的动作。操作真实机器人时，请先禁用运动并新建会话；确认旧任务已停止且周围无人后再恢复运动。详见 [Pilot #408](https://github.com/syswonder/robonix/issues/408)。
:::

## 切换其他 Webots 场景

示例内置 5 个场景，默认为 `office.wbt`。首次运行其余四个场景前，需下载一次 Cyberbotics 离线资源包（之后复用持久化缓存）：

```bash
cd ~/robonix
ROBONIX_WEBOTS_DOWNLOAD_ALL_ASSETS=1 \
  bash robots/pal-tiago/deploy/webots/sim/start.sh --world apartment.wbt
```

资源就绪后，直接通过 `--world` 切换即可（仿真运行中执行会自动重建容器）：

```bash
bash robots/pal-tiago/deploy/webots/sim/start.sh --world complete_apartment.wbt
bash robots/pal-tiago/deploy/webots/sim/start.sh --world break_room.wbt
bash robots/pal-tiago/deploy/webots/sim/start.sh --world kitchen.wbt
```

|  |  |
|---|---|
| `office.wbt`<br />![Webots 办公室场景预览](/img/webots/office.jpg) | `apartment.wbt`<br />![Webots 公寓场景预览](/img/webots/apartment.jpg) |
| `complete_apartment.wbt`<br />![Webots 完整公寓场景预览](/img/webots/complete_apartment.jpg) | `break_room.wbt`<br />![Webots 休息室场景预览](/img/webots/break_room.jpg) |
| `kitchen.wbt`<br />![Webots 厨房场景预览](/img/webots/kitchen.jpg) |  |

仿真容器首次启动时会自动拉取带校验和的 [`webots-office-seed-v3`](https://github.com/syswonder/robonix-assets/releases/tag/webots-office-seed-v3) 并写入持久化卷。如需直连 GitHub 或覆盖下载地址，可设置 `ROBONIX_WEBOTS_SEED_MIRROR=""` 或 `ROBONIX_WEBOTS_SEED_URL`。

## RViz2 实时视图与控制工具

`sim/start.sh` 默认使用 ROS 2 中间件 `rmw_zenoh_cpp`（容器内自动拉起 `rmw_zenohd`，无需另起路由器），并按 `robots/pal-tiago/deploy/webots/sim/rviz2_default.rviz` 打开以下显示项（Fixed Frame 为 `map`）：

| Displays 面板中的名字 | 话题 | 用途 |
|---|---|---|
| `SlamMap` | `/map` | 建图服务输出的二维占据栅格 |
| `GlobalCostmap` | `/global_costmap/costmap` | 导航的全局代价地图 |
| `LocalCostmap` | `/local_costmap/costmap` | 导航的局部代价地图 |
| `LaserScan` | `/scanner_normalized` | 雷达点，用于确认是否与墙面重合 |
| `GlobalPlan` | `/plan` | 全局路径 |
| `LocalPlan` | `/local_plan` | 局部路径 |
| `Odometry` | `/odom` | 底盘里程计 |
| `GoalPose` | `/rviz_goal_pose` | 从 RViz 工具栏下发的目标点 |
| `TF` | — | 坐标树 |
| `Grid` | — | 参考网格 |

![RViz2 在 Webots 示例运行后的界面：左侧为 Displays 面板，中间为占据栅格、代价地图与雷达点，左下为 Navigation 2 状态面板。](/img/ui/rviz2-live.webp)

验收时重点核对三项：

1. **TF 是否连通**：展开 `TF → Tree`，应呈 `map → odom → base_link` 层级（命令行等价检查：`ros2 run tf2_ros tf2_echo map base_link`）。缺 `map` 说明建图服务尚未输出，缺 `odom → base_link` 说明底盘原语未发布里程计。
2. **雷达是否贴合**：机器人静止时 `LaserScan` 点云应贴合墙面，明显偏移表示定位异常。
3. **代价地图是否合理**：机器人周围不应出现大片致命代价，否则导航规划会失败。

### 通过 RViz2 直接控制机器人

| 工具或面板 | 位置 | 作用 |
|---|---|---|
| 2D Pose Estimate | 顶部工具栏 | 发布到 `/initialpose`，手工重设机器人初始位姿 |
| 2D Goal Pose | 顶部工具栏 | 发布到 `/rviz_goal_pose`，在地图上点击下发导航目标 |
| Navigation 2 面板 | 左下角 | 查看导航状态，并在需要急停时取消当前导航目标 |

> 启动脚本内置中继进程 `goal_pose_relay.py`，将 `/rviz_goal_pose` 转为 `navigate_to_pose` 动作发送给 Nav2，并将时间戳归零以对齐仿真时钟。完整本体验收清单见[本体接入指南 §7.4](../integration-guide/vendor-onboarding.md#74-使用-rviz2-验证地图定位与导航)。

## 语音交互与音频设备

### 在 `rbnx chat` 中选择麦克风与扬声器

在 `rbnx chat` 中按 `Ctrl+A` 打开音频设置页（依次为麦克风提供方、麦克风设备、扬声器提供方、扬声器设备）：

| 按键 | 作用 |
|---|---|
| `Tab` / `Shift+Tab` | 在四个区块间切换 |
| `↑` `↓` 或 `k` `j` | 移动选项 |
| `Enter` / `Space` | 选中当前项 |
| `r` | 重新从 Atlas 拉取设备列表 |
| `Esc` / `Ctrl+A` | 保存并关闭 |

本机运行仿真时，提供方均选择 `audio_driver`；设备项留空表示使用系统默认设备。按 `F2` 开始语音输入，停止说话后自动结束录音并完成识别、规划与语音播报。

### 无声卡主机的空设备配置

服务器或 CI 环境没有任何声卡时，`audio_driver` 会启动失败。在运行 `rbnx boot` 的同一终端中指定 ALSA 内置空 PCM 即可跳过语音链路：

```bash
export AUDIO_MIC_DEVICE='null'
export AUDIO_SPEAKER_DEVICE='null'
```

## 停止与清场机制

正常关闭请先在 `rbnx boot` 终端按 `Ctrl+C`（或执行 `rbnx shutdown`），让各组件完成生命周期清理，再运行 `bash sim/stop.sh`。

`sim/stop.sh` 是兜底全量清场脚本：它会按进程名终止 Robonix 系统进程与软件包进程、关闭 RViz2、删除 mapping / scene / explore 容器并执行 `docker compose -f compose.yaml down`，同时保留可复用的镜像、Webots 资源卷与构建缓存。

## 排错

### Webots 或 RViz2 窗口未出现

先确认 `DISPLAY` 与仿真容器状态：

```bash
printf 'DISPLAY=%s\n' "${DISPLAY:-<unset>}"
docker ps --filter name=robonix_tiago_sim
```

本地桌面通常为 `DISPLAY=:0`。若日志报 X11 权限错误，按 `start.sh` 打印的 `xhost` 命令授权本地 Docker 用户。

:::info[无本地桌面时使用浏览器推流]
设置 `ROBONIX_SIM_STREAM=1` 启动浏览器查看器（存在 `/dev/nvidia0` 时自动使用 NVIDIA Xorg，否则回退到 Xvfb 软件渲染）：

```bash
ROBONIX_SIM_STREAM=1 bash robots/pal-tiago/deploy/webots/sim/start.sh
```

本机访问 `http://127.0.0.1:8080/`（查看器连接优化 WebSocket 端口 `1235`，勿连原始端口 `1234`；可通过 `ROBONIX_SIM_VIEWER_PORT` 和 `ROBONIX_SIM_STREAM_PORT` 覆盖）。

远程服务器运行时，同时转发查看器与 WebSocket 端口：

```bash
ssh -N \
  -L 18080:127.0.0.1:8080 \
  -L 11235:127.0.0.1:1235 \
  user@server
```

然后在本地浏览器打开 `http://127.0.0.1:18080/?wsPort=11235`。
:::

### `audio_driver` 启动失败或语音识别异常

先确认 ALSA 硬件识别与本机录放音是否正常：

```bash
arecord -l
aplay -l
rbnx logs -t audio_driver -l warn

# 独立验证麦克风与扬声器（不经过 Robonix）
arecord -d 3 -f S16_LE -r 16000 -c 1 /tmp/mic-test.wav
aplay /tmp/mic-test.wav
```

有硬件但无法打开设备时，可在音频设置中显式指定 `hw:N,M` 或 `plughw:N,M`（启用 ALSA 重采样）；若完全无声卡，按上方说明退回 `null` 设备。

### 软件包启动失败或回复不符合预期

先在 `rbnx chat` 中区分是规划选错了能力还是提供方执行异常，再直接查看对应提供方日志（勿只看启动器日志末尾）：

```bash
ls -1 rbnx-boot/logs
provider_id=tiago_lidar
tail -n 120 "rbnx-boot/logs/${provider_id}.log"
```

### 远程软件包不是最新版本

`rbnx-boot/cache/` 会复用已克隆的上游仓库。确认无待保留的本地修改后显式更新：

```bash
rbnx update
```

## 参考

- Webots 论文：Michel O。[Cyberbotics Ltd. Webots: Professional Mobile Robot Simulation](https://doi.org/10.5772/5618)。*International Journal of Advanced Robotic Systems*, 2004。代码见 [cyberbotics/webots](https://github.com/cyberbotics/webots)。
- ROS 2 论文：Macenski S, Foote T, Gerkey B, Lalancette C, Woodall W。[Robot Operating System 2: Design, architecture, and uses in the wild](https://doi.org/10.1126/scirobotics.abm6074)。*Science Robotics*, 2022。
- Docker Engine 与 Buildx 安装以 [Docker 官方文档](https://docs.docker.com/engine/install/)为准。
- Robonix 源码：[syswonder/robonix](https://github.com/syswonder/robonix)。
