import Tabs from '@theme/Tabs';
import TabItem from '@theme/TabItem';

# 图形客户端

本教程在 Webots 中启动一台 TIAGo Lite，用 [Robonix Client](https://github.com/syswonder/robonix-client) 查看相机和地图，最后把自己写的网页接入 Studio。机器人端运行 Robonix 和 Client Gateway，操作者的电脑运行 Client 和浏览器。第一次尝试时可以把两端放在同一台 Linux 主机上。

<div class="procedure-meta">
  <div><strong>机器人端</strong>Robonix dev</div>
  <div><strong>操作端</strong>Client main</div>
  <div><strong>示例</strong>Webots TIAGo Lite</div>
</div>

初次连接与界面速览见[快速上手](./quickstart.md#3-连接-robonix-client电脑手机与-android)。本页深入介绍完整安装、跨机局域网与 Android/手机端连接、相机与底盘速度控制、自定义 Studio 页面、Gateway 安全配置以及按现象排错。

![Webots 办公室相机画面，右侧同时显示激光雷达和里程计](/img/ui/cl-observe.webp)

中间是 `tiago_camera` 的画面。右侧的两张卡片可独立切换，查看障碍物距离和底盘速度时不用离开相机视图。

## 1. 启动机器人端

按[快速上手](./quickstart.md)第 1～2 步安装 Robonix 并启动仿真和部署。示例已包含 Client Gateway，无需单独安装。保留运行仿真和部署的两个终端。

### 确认连接地址

| 从哪里访问 | 默认地址 | 用途 |
| --- | --- | --- |
| 浏览器 → 本机 Client | `http://127.0.0.1:7860` | 打开操作界面 |
| Client → 机器人 Atlas | `ROBOT_IP:50051` | 发现 Liaison、Executor 等提供方 |
| Client → 机器人 Gateway | `http://ROBOT_IP:7870` | 获取 Studio 页面列表、感知数据和控制器 |

同机运行时，`ROBOT_IP` 用 `127.0.0.1`。分机运行时，用 Client 所在电脑能访问的机器人地址。Client 还会直连 Atlas 公布的服务端点。聊天需要 Liaison，查看执行状态需要 Executor，查看健康状态需要 Soma 和 Vitals。跨机时，请检查这些服务的监听地址和防火墙规则。

:::warning[启动前检查网络]
[Gateway](https://github.com/syswonder/robonix/blob/dev/services/client_gateway/client_gateway/config.py) 默认监听 `0.0.0.0:7870`，默认不要求令牌。能访问该端口的人可以查看数据、修改共享链接，并操作已开放的控制器。只在可信网络开放所需端口。同机使用时可在[Gateway 配置](#找到部署清单)的 `config` 中设置 `host: 127.0.0.1`。不要向公网开放 Atlas、Gateway 或 Client。
:::

### 检查 Gateway

在 **Client 所在电脑** 新开终端。以下命令适用于同机、未启用令牌的示例。跨机时换成机器人的地址和实际端口。

```bash
curl -fsS http://127.0.0.1:7870/api/v1/health
```

先看 `atlas`。值为 `ok` 表示 Gateway 能发现提供方。`sources` 中出现 `idle` 很常见，打开对应视图后才会按需订阅。若 `atlas` 为 `unavailable`，先在机器人端检查 Atlas 和 Gateway 的连接。

> 使用 Webots 默认配置时，继续安装 Client 即可。自建部署请看[如何加入 Gateway](#自建部署如何加入-gateway)。

## 2. 安装 Client

需要 Python 3.11 或更高版本。

<Tabs groupId="client-platform">
<TabItem value="linux" label="Linux">

安装 PortAudio 和 Python 虚拟环境支持：

```bash
sudo apt update
sudo apt install -y libportaudio2 portaudio19-dev python3-venv
```

</TabItem>
<TabItem value="macos" label="macOS">

使用 Homebrew 安装 PortAudio：

```bash
brew install portaudio
```

</TabItem>
<TabItem value="windows" label="Windows">

`sounddevice` 自带 PortAudio DLL，通常不需要额外安装。

音频服务仍然找不到设备时，装一个自带 PortAudio 的 PyAudio 预编译轮子，[elibroftw/pyaudio_portaudio](https://github.com/elibroftw/pyaudio_portaudio/releases) 提供 Python 3.10–3.14 的 `win_amd64` 版本。

</TabItem>
</Tabs>

随后安装 Client：

```bash
git clone --branch main https://github.com/syswonder/robonix-client.git
cd robonix-client
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
pip install -e '.[audio]'
```

Windows PowerShell 中把 `python3 -m venv .venv` 换成 `py -3 -m venv .venv`，激活命令换成 `.\.venv\Scripts\Activate.ps1`。

## 3. 启动并连接

Client 与机器人分开运行时，跳到[两台电脑在同一局域网](#两台电脑在同一局域网)。

### 同机运行

在已激活虚拟环境的 `robonix-client` 目录中执行：

```bash
robonix-client --robot-host 127.0.0.1
```

打开 [本机 Client](http://127.0.0.1:7860/)，核对顶栏的 `Atlas` 地址。点击该地址，或从左下角 `Settings` → `Connection` 打开连接设置。修改后点击 `Save Settings`。`Liaison Endpoint` 通常留空，让 Client 从 Atlas 发现。

![Connection 页面中的 Robot Host、Atlas Port 和 Client Gateway URL](/img/ui/cl-settings.webp)

图中 `Robot Host` 为 `127.0.0.1`，因此默认 Gateway 地址是 `http://127.0.0.1:7870`。换到另一台电脑时，浏览器仍打开本机 `7860`，把 `Robot Host` 改为机器人地址。

### 两台电脑在同一局域网

假设 **A 运行 Webots 和 Robonix**，局域网地址为 `192.168.1.50`。**B 运行 Client 和浏览器**，地址为 `192.168.1.60`。请替换为自己的地址。**在可信局域网中使用默认配置，只需指定 A 的 IP，无需 Token 或 SSH 隧道。**

**第一步，在 A 上确认监听范围。** 在 Linux 终端运行 `ip -br -4 addr`，找到连接局域网的网卡地址。标准 Webots 部署已经允许远程访问 Atlas、Gateway、Liaison 和 Executor。若曾按同机示例将 Gateway 的 `host` 改为 `127.0.0.1`，请在 `robots/pal-tiago/deploy/webots/robonix_manifest.yaml` 中将 `client_gateway` 的 `config.host` 改为 A 的局域网地址，或删除该行以恢复默认监听。保留原有控制器和链接配置。

在 A 的防火墙中只允许 B 访问所需的 TCP 端口。以下是 Webots 示例的端口，其他部署请以实际清单为准。

| B 要使用的功能 | A 上需要可达的服务 | 示例端口 |
| --- | --- | --- |
| 发现机器人服务 | Atlas | `50051` |
| 查看相机、控制底盘、打开 Studio 代理页面 | Gateway | `7870` |
| 提交对话任务、查看执行状态 | Liaison、Executor | `50081`、`50061` |
| 查看模型和健康数据 | Soma、Vitals | `50091`、`50093` |

**需要 Vitals 页时**，还要修改 A 上同一份清单。Soma 默认只监听本机，Webots 也将 Vitals 绑定到本机。在已有 `system.soma` 下增加 `listen`，修改 `system.vitals.listen`。下面只展示要改的字段，请保留 `robot_yaml`、`runtime_reader_command` 等原有内容。

```yaml
system:
  soma:
    listen: 0.0.0.0:50091
  vitals:
    listen: 0.0.0.0:50093
```

修改清单后，保持仿真运行，在 A 原来的部署终端按 `Ctrl+C`，等待退出，再从 `robots/pal-tiago/deploy/webots` 目录运行 `rbnx boot`。只用相机和 Studio 时可跳过 Soma 和 Vitals 的修改。

**第二步，在 B 上验证连接。** 以下示例使用默认端口且未启用 Gateway 令牌。在已激活 Client 虚拟环境的终端执行：

```bash
python -c "import socket; socket.create_connection(('192.168.1.50', 50051), 3).close(); print('Atlas TCP OK')"
curl -fsS --connect-timeout 3 http://192.168.1.50:7870/api/v1/health
```

Windows PowerShell 中将 `curl` 写成 `curl.exe`。第一条命令只验证 Atlas 端口可达。第二条应返回包含 `"atlas":"ok"` 的 JSON。若连接超时，先检查 A 的实际 IP、监听范围和防火墙。两台设备连接同一个访客 Wi-Fi 时，网络也可能禁止设备互访。

**第三步，在 B 上启动 Client。**

```bash
robonix-client --robot-host 192.168.1.50
```

在 B 打开 [http://127.0.0.1:7860/](http://127.0.0.1:7860/)。顶栏应显示 `192.168.1.50:50051`。若保存过旧的 `Client Gateway URL`，清空并保存，同时移除 `--gateway-url` 和 `ROBONIX_CLIENT_GATEWAY_URL` 的覆盖值。Client 会自动连接 `http://192.168.1.50:7870`。

打开 `Perception & Control` → `Observe` 确认画面更新，再打开 `Studio` → `Scene`。跨机时先用 `Proxy`，由 A 上的 Gateway 访问机器人本机页面。若选择 `Direct`，B 的浏览器也必须能访问该页面。B 上的 `127.0.0.1` 只指向 B。

如果能访问 Gateway 的设备中有些不应获得控制权限，请先收紧防火墙规则。需要额外验证访问凭据时，再看[可选的鉴权配置](#可选token-与-ssh-隧道)。

### 手机浏览器与 Android 原生客户端

- **手机 / 平板浏览器访问**：在运行 Client 的电脑或机器人端使用 `robonix-client --host 0.0.0.0 --robot-host ROBOT_IP`，让 Web 界面监听局域网网卡，然后在同一局域网下的手机或平板浏览器直接打开 `http://<CLIENT_HOST_IP>:7860/`。
- **Android 原生 APK**：Android 8.0 及以上可从 [Robonix Client Android 发布页](https://github.com/syswonder/robonix-client-android/releases/latest) 下载安装 APK，在 `Settings` 中填写 `Robot Host` 与 `Atlas Port`（默认 `50051`）保存连接。

### 其他连接方式

| 场景 | 启动方式或设置 |
| --- | --- |
| 恢复跟随机器人地址 | 清空 `Client Gateway URL` 后保存，并移除启动参数和环境变量中的覆盖值 |
| 本次启动关闭 Gateway | `robonix-client --robot-host 127.0.0.1 --gateway-url ""` |

`--gateway-url` 优先于 `ROBONIX_CLIENT_GATEWAY_URL`，两者都优先于保存的地址。`--host` 控制本机网页监听地址，`--robot-host` 指向机器人。

## 4. 查看相机与地图

1. 打开 `Perception & Control`，选择 `Observe`。
2. 展开右上角的 `Views`，在 `Cameras` 中选择 `tiago_camera`。检查画面和采样时间是否更新。选择 `tiago_camera · snapshot` 时，点击 `Capture` 取一帧，也可选择自动采样频率。
3. 点击 `tiago_lidar · lidar` 和 `tiago_chassis` 旁的固定按钮，把雷达和里程计放在主画面右侧。点击卡片上的 `Swap to main` 可将其切到主视图。
4. 在 `Views` 中选择 `mapping · occupancy_grid`，查看建图服务发布的占据栅格。

![建图服务发布的占据栅格和固定在右侧的雷达、里程计](/img/ui/cl-grid.webp)

左下角的图例区分障碍物和空闲区域。要叠加多个数据源，选择 `Map`，在 `Layers` 中选择图层。若单独查看有数据，叠加后却少了一层，检查消息的坐标系、时间戳以及对应时刻到 `map` 的坐标变换。

可订阅的数据源支持 `Rendering`。更改显示类型后点 `Apply view`，Client 会用新样本检查配置。选 `Automatic` 可恢复 Gateway 的默认显示方式。

### 选择速度档位

先确认连接的是 Webots 仿真。切到 `Control` 后，在顶部选择控制器。只检查接入结果时，确认能看到 `tiago_chassis` 和摇杆即可，无需移动机器人。

![Control 模式顶部的底盘选择器、左下角摇杆和底部 Stop 按钮](/img/ui/cl-control.webp)

在 `Control` 中选择 `tiago_chassis`，打开 `Control options` → `Speed`。Webots 已配置底盘上限，切换档位无需修改清单或重启。以下是满幅输入时的上限。

| 档位 | 如何计算 | Webots 前后速度 | Webots 转向速度 |
| --- | --- | --- | --- |
| `Low speed` | 各轴上限的 30%，线速度最多 0.25 m/s、角速度最多 0.5 rad/s | 0.075 m/s | 0.15 rad/s |
| `Medium` | 各轴上限的 65% | 0.1625 m/s | 0.325 rad/s |
| `Fast` | 各轴上限的 100% | 0.25 m/s | 0.5 rad/s |

要指定速度，选 `Custom speed`，在 `Forward and reverse (m/s)` 填 `0.10`，在 `Turning (rad/s)` 填 `0.20`，点 `Apply`。数值不能超过 [Gateway 设置的上限](#设置速度步长和超时)。只有允许横移的底盘才显示 `Sideways`。

`Stop` 用于停止连续运动。切到 `tiago_chassis · move` 后，控制器按距离或角度执行单步动作，速度档位不可用，发出的动作不支持取消。真机测试前应清空周围区域、确认实体急停可用，并按设备能力设置低速限制。

## 5. 在 Studio 打开 Scene

选择 `Studio` → `Scene`，等待三维视图加载。顶部的标签由当前部署提供。Webots 示例还可以看到 `Console`，建图服务可用时可切到 `Mapping`。

![Studio 内嵌的 Scene 三维语义地图与右侧对象列表](/img/ui/cl-scene.webp)

在 `Scene` 中将右侧对象与三维地图上的标记对照。若标签存在但页面打不开，先检查右上角的 `Connection route`。

| 路径 | 谁需要能访问目标页面 | 适用情况 |
| --- | --- | --- |
| `Proxy`（默认） | Gateway | 页面只在机器人本机可达，Client 为代理页面分配独立端口 |
| `Direct` | 浏览器 | 浏览器可以直接访问页面发布的 URL |

切换路径会重新加载页面，原页面会话不会迁移。路径偏好保存在当前浏览器中。

![Studio 的 Manage links 中列出 Scene、Console 和 Mapping](/img/ui/cl-links.webp)

打开 `Manage links` 可以看到入口来源。Webots 的 Scene 和 Mapping 由软件包提供，Console 由部署清单指定。

## 6. 对话、健康状态与音频

### 在 Chat 发送任务

:::warning[重启后请新建会话]
Pilot 进程或主机重启后，继续使用原会话可能触发未完成的动作。操作真机时，请先禁用运动并新建会话。确认旧任务已停止、运动范围内无人后，再启用运动。详见 [Pilot #408](https://github.com/syswonder/robonix/issues/408)。
:::

输入“目前有哪些能力？”并点击 `Send`。执行中按钮变为 `Steer`，此时发送的内容用于调整当前任务。点击 `Stop task` 请求停止当前会话的任务。

![Chat 右上角打开的 Display Panel，含 RTDL Forest、Executor 和 Event Log](/img/ui/cl-chat-panel.webp)

点击右上角的 `Display Panel`。没有任务时，`RTDL Forest` 显示 `waiting for task`。任务运行后可在这里看执行树，切到 `Executor` 查看执行情况，用 `Event Log` 回看事件顺序。

### 切换模型、调整思考强度与查看上下文

当连接的 Pilot 声明支持 `pilot_control_v1` 时，`Chat` 输入框底部栏会自动显示运行时控制项与状态读数，可在对话过程中直接切换配置而无需重启部署：

| 控件 | 位置与操作 | 作用 |
| --- | --- | --- |
| 模型选择器 | 点击底部栏左侧的模型按钮 | 查看 `ROBONIX_LLM_CATALOG` 中的可用模型并随时切换；缺失对应 `api_key_env` 的条目会标明缺少的环境变量名并禁用选择 |
| 思考强度菜单 | 点击模型按钮旁的思考强度按钮 | 在 `自动`（`Auto`）、`关闭`（`Off`）、`极低`（`Minimal`）、`低`（`Low`）、`中`（`Medium`）、`高`（`High`）、`最高`（`Max`）之间切换当前会话的 `reasoning_effort` |
| 上下文用量环 | 点击右侧圆形进度环 | 展开当前会话的上下文窗口占用明细（系统提示词、工具定义、记忆、历史对话、工具输出、视觉图像等分类占比），并可点击 `立即压缩`（`Compact now`）手动折叠较早对话、实时查看压缩前后的 token 变化 |
| 遥测与生成参数 | 点击速率与状态读数（`tok/s` / 首字延迟） | 查看实时输出速率、首字延迟（TTFT）、往返耗时、缓存命中率以及自动重试/恢复计数，并按需覆盖当前会话的 `Temperature` 与 `Max Tokens`（清空即恢复默认） |

当模型调用遇到不可自动恢复的错误时，消息区会展示包含模型名、错误原因与建议的诊断条，并提供一键 `关闭思考并重试` 或 `切换模型` 快捷操作。

### 在 Vitals 定位异常

![Vitals 显示 TIAGo Lite 的部件树、机器人模型和软件模块状态](/img/ui/cl-vitals.webp)

从左侧 `Body` 选择部件，对照中间的模型和右侧的信号。硬件正常但任务不可用时，先查底部 `Modules` 中的 Pilot 和 Executor，再切到 `Providers` 检查所需提供方。

### 使用电脑的麦克风和扬声器

Webots 示例已包含 `audio_client_bridge`。自建部署需要在 `primitive` 列表中加入[客户端音频桥](https://github.com/syswonder/robonix/tree/dev/primitives/audio/client_bridge)。Client 从 Atlas 发现桥接端口。

1. 打开 `Settings` → `Audio`，点击 `Refresh`。
2. 在 `Session Route` 的 `Input Provider` 和 `Output Provider` 中选择 `audio_client_bridge`。若要用机器人本机设备，选择 `audio_driver`。
3. 在 `Primitive Devices` 核对输入和输出设备。音频桥尚未连接时点击 `Connect`。
4. 分别用 `Test Microphone` 和 `Test Speaker` 检查输入电平和播放效果。回到 `Chat` 后按 `F2` 开始录音，再按一次发送。

![Audio 页的会话路由、设备列表和音频桥未连接提示](/img/ui/cl-audio.webp)

图中 `Audio Device Server` 已上线，但音频桥提示 `provider reported no devices`。此时先检查系统麦克风权限和 PortAudio 设备枚举。若设备测试通过但语音任务失败，再检查 Speech 与 Liaison 日志。

## 7. 配置 Gateway 和底盘控制器

Webots 示例已经配置了相机、Studio 入口和 TIAGo 底盘的两种控制模式。**只想调整操作手感，先在 Client 中[切换速度档位](#选择速度档位)。要改变所有 Client 都必须遵守的上限，再修改机器人端的部署清单。**

### 找到部署清单

在 [robots/pal-tiago/deploy/webots/robonix_manifest.yaml](https://github.com/syswonder/robonix/blob/dev/robots/pal-tiago/deploy/webots/robonix_manifest.yaml) 的 `service` 列表中找到 `name: client_gateway`。下面是完整的服务条目。与示例原值相比，这里显式写出了监听地址、端口和指令超时，并把监听范围收窄到本机。

```yaml
service:
  - name: client_gateway
    path: ../../services/client_gateway
    manifest: package_manifest.webots.yaml
    config:
      host: 127.0.0.1
      port: 7870
      command_timeout_s: 0.5
      controllers:
        tiago_chassis:
          linear_x_max_mps: 0.25
          linear_y_max_mps: 0
          angular_z_max_rad_s: 0.5
      move_limits:
        tiago_chassis:
          forward_m: 0.1
          rotate_deg: 15
      fixed_links:
        - owner_id: console
          name: web
          title: Console
          kind: http
          upstream_url: http://127.0.0.1:4880/
```

只改已有条目的 `config`，保留其他服务和链接。`host` 和 `port` 决定 Gateway 在哪里监听。`fixed_links` 用于[接入自己的页面](#8-把自己的页面接入-studio)。

| 使用场景 | 机器人端配置 | Client 端设置 |
| --- | --- | --- |
| 同一台主机 | `host: 127.0.0.1` | `--robot-host 127.0.0.1` |
| 可信局域网 | 监听机器人可达的网卡地址，或沿用默认的 `0.0.0.0` | `--robot-host` 填机器人 IP，保留默认端口时无需另填 Gateway 地址 |
| 同机改用 `17870` | `host: 127.0.0.1` 和 `port: 17870` | 增加 `--gateway-url http://127.0.0.1:17870` |

`0.0.0.0` 表示在所有 IPv4 接口监听。Client 要填能访问机器人的具体地址。跨机还需要放通 Atlas 及其公布的服务端点。

### 不配速度能用吗

可以看相机、地图和 Studio。通过 Gateway 控制底盘时，**每个提供方的每种控制模式都要单独配置**。Webots 已填好 `tiago_chassis`，自建部署的两张表默认都为空。

| 你要做什么 | 必须配置 | 不配置时 |
| --- | --- | --- |
| 用键盘或摇杆连续移动、转向 | `controllers` 下对应的提供方 | 连续控制不可用 |
| 每次只走一段距离或转一个角度 | `move_limits` 下对应的提供方 | 定步控制不可用 |
| 只观察数据 | 两项都可省略 | 两种底盘控制都不可用 |

`tiago_chassis` 是本例的 `provider_id`。接入自己的底盘时，先[查看控制器目录](#检查控制器目录)，把它换成目录中实际的 `provider_id`。只填一种配置就只开放对应模式，提供方本身也必须支持该能力。

### 设置速度、步长和超时

| 字段 | Webots 示例 | 含义与取值 |
| --- | --- | --- |
| `linear_x_max_mps` | `0.25` | 前进和后退的最大线速度，单位 m/s，必须大于 0 |
| `linear_y_max_mps` | `0` | 横移最大线速度，单位 m/s，0 禁用横移 |
| `angular_z_max_rad_s` | `0.5` | 左右转向最大角速度，单位 rad/s，必须大于 0 |
| `forward_m` | `0.1` | 单次前进或后退的最大距离，单位 m，必须大于 0 |
| `rotate_deg` | `15` | 单次转向的最大角度，单位度，必须大于 0 |
| `command_timeout_s` | 默认 `0.5` | 连续控制超过该时间未收到后续指令时，Gateway 发送停止指令。允许 0.2～2 秒 |

例如，要把仿真的前后速度上限降到每秒 10 厘米，把 `linear_x_max_mps` 改为 `0.10`，其余两项保留。调小 `forward_m` 只会缩短每步距离。一次定步指令只能选择平移或旋转，已发出的动作不支持取消。

`controllers` 中每个条目必须填齐三个速度字段，`move_limits` 中每个条目必须填齐两个步长字段。缺字段或数值越界会导致配置校验失败。要关闭一种控制模式，移除该提供方在相应表中的条目。超出已配置上限的指令会被 Gateway 拒绝。

**使修改生效：** 保持 Webots 仿真运行。在原来运行 `rbnx boot` 的终端按 `Ctrl+C`，等待部署停止，在同一目录、同一环境重新运行 `rbnx boot`。等 `client_gateway` 进入 `ACTIVE` 后刷新 Client。

### 检查控制器目录

在 Client 所在电脑执行以下只读命令。这里沿用同机、默认端口、未开启令牌的示例。它不会向底盘发送动作。

```bash
curl -fsS http://127.0.0.1:7870/api/v1/catalog | python3 -c '
import json, sys
data = json.load(sys.stdin)
print("discovery_ok:", data["discovery_ok"])
for item in data["controllers"]:
    print(item["provider_id"], item["control_mode"], item["status"])
    print(item.get("limits") or item.get("steps") or item.get("reason"))
'
```

先确认 `discovery_ok` 为 `True`。再找 `tiago_chassis` 的两条记录：

- `twist` 的 `limits` 显示三项速度上限。按上面的降速示例修改后，`linear_x_max_mps` 应为 `0.1`。
- `move` 的 `steps` 显示距离和角度上限。只改速度时，这两项保持原值。
- 状态为 `unavailable` 且原因为 `Controller limits are not configured`，说明对应表中没有匹配的提供方。核对拼写和缩进。若完全没有该控制器，先检查 Atlas 发现结果、底盘提供方及其发布的能力。

### 自建部署如何加入 Gateway

自建 Linux 部署可使用通用服务包。假设清单位于 `examples/my_robot/robonix_manifest.yaml`，将下面的条目加入已有 `service` 列表。按部署清单所在目录调整 `path`。先在未开放底盘控制的情况下验证连接，再按需加入上面的控制限制。

```yaml
service:
  - name: client_gateway
    path: ../../services/client_gateway
    config:
      host: 127.0.0.1
      port: 7870
```

通用包使用部署自身的 ROS 2 环境，即使只接入 gRPC 能力也需要加载 ROS 2。若默认 `python3` 无法导入 ROS 2 模块，先把 `ROBONIX_GATEWAY_PYTHON` 指向能导入这些模块的解释器。保留部署原有环境变量，在 Robonix 仓库根目录构建并启动：

```bash
rbnx build -p services/client_gateway
rbnx boot -f examples/my_robot/robonix_manifest.yaml
```

启动后[检查 Gateway](#检查-gateway)。相机帧率、并发限制和媒体服务等可选字段见 [Gateway 配置定义](https://github.com/syswonder/robonix/blob/dev/services/client_gateway/config.spec)。

### 可选：Token 与 SSH 隧道

默认连接不需要这两项。按需选择：

- **Token（令牌）** 用于验证访问凭据。Gateway 启动时设置了 `ROBONIX_GATEWAY_TOKEN_FILE`，才会要求每个 HTTP 请求和 WebSocket 握手携带令牌。令牌不加密流量，也不区分只读用户和操作员。
- **SSH 隧道** 提供加密转发。让 Gateway 只监听 `127.0.0.1`，远程电脑就可以通过 SSH 访问，无需在局域网开放 `7870`。单独使用隧道也可以，不必启用 Gateway 令牌。

启用令牌后，Client 必须用 `--gateway-url` 或 `ROBONIX_CLIENT_GATEWAY_URL` 显式指定 HTTPS 地址或本机回环地址。它会拒绝通过 `http://192.168.1.50:7870` 发送令牌。已有 HTTPS 反向代理时可跳过 SSH，确保代理为 HTTP 和 WebSocket 转发 `Authorization` 头。

<details>
<summary>用 SSH 连接启用了 Token 的 Gateway（Linux / macOS 终端）</summary>

沿用第 3 节的两台电脑。A 运行 Webots，B 运行 Client。将 `robot@192.168.1.50` 换成你能从 B 登录 A 的 SSH 用户名和地址。下面演示同时使用两项。隧道只转发 Gateway，Atlas 等服务仍按[局域网配置](#两台电脑在同一局域网)连接。Client 网页保持本机访问。

**1. 在 A 上启用令牌。** 将 `client_gateway` 的 `config.host` 设为 `127.0.0.1`，保留 `port: 7870`。保持仿真运行，停止原来的部署，在 `robots/pal-tiago/deploy/webots` 目录执行：

```bash
mkdir -p "$HOME/.config/robonix"
(umask 077; set -C; openssl rand -hex 32 > "$HOME/.config/robonix/gateway.token")
docker cp "$HOME/.config/robonix/gateway.token" robonix_tiago_sim:/run/gateway.token
export ROBONIX_GATEWAY_TOKEN_FILE=/run/gateway.token
rbnx boot
```

令牌只需生成一次。Webots 的 Gateway 在容器中运行，容器重建后要重新复制文件。若 Gateway 直接运行在主机上，跳过 `docker cp`，把环境变量改为主机上的令牌文件绝对路径。

**2. 在 B 上复制令牌并建立隧道。** 保持这个终端运行。

```bash
mkdir -p "$HOME/.config/robonix"
scp robot@192.168.1.50:.config/robonix/gateway.token "$HOME/.config/robonix/gateway.token"
chmod 600 "$HOME/.config/robonix/gateway.token"
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:17870:127.0.0.1:7870 robot@192.168.1.50
```

**3. 在 B 上另开终端。** 激活 Client 虚拟环境，先检查隧道，再启动 Client。

```bash
curl -sS -o /dev/null -w '%{http_code}\n' http://127.0.0.1:17870/api/v1/health
export ROBONIX_GATEWAY_TOKEN_FILE="$HOME/.config/robonix/gateway.token"
robonix-client --robot-host 192.168.1.50 --gateway-url http://127.0.0.1:17870
```

上面的 `curl` 没有携带令牌，预期返回 `401`。若返回 `200`，请检查 A 上的 Gateway 是否已加载令牌。启动 Client 后打开 `Studio`，确认能看到页面列表。`--robot-host` 仍填 A 的地址，只有 `--gateway-url` 指向 B 的隧道入口。

结束时在 SSH 终端按 `Ctrl+C`。若切回默认直连，先在两端启动终端执行 `unset ROBONIX_GATEWAY_TOKEN_FILE`，恢复 Gateway 的局域网监听配置，并按第 3 节重启两端。更换令牌后，同步两端文件并重启 Gateway 和 Client。令牌不要写入清单或提交到仓库。

</details>

## 8. 把自己的页面接入 Studio

Studio 顶部的每个标签对应一个 Link。以 HTTP 页面为例，Link 告诉 Studio 标签叫什么、页面在哪里、由谁访问。**声明 Link 不会启动网页服务。** 先让页面独立运行，再把地址交给 Gateway。

| 你要做什么 | 改哪里 | 重启 Gateway 后 |
| --- | --- | --- |
| 临时查看一个已有的网页 | `Studio` → `Manage links` | 手动添加的入口消失 |
| 让这台机器人每次启动都有这个标签 | 部署清单 `robonix_manifest.yaml` 中 Gateway 的 `config.fixed_links` | 从部署清单恢复 |
| 让安装某个软件包的机器人都能看到它的页面 | 软件包清单 `package_manifest.yaml` 顶层的 `panels` | 随提供方上线而出现 |

下面在同一台 Linux 主机上运行 Webots、Client 和浏览器。先给部署加一个固定入口，再试一次手动添加。最后用 Scene 说明如何把入口随软件包一起发布。

### 8.1 启动一个能独立访问的页面

在运行 Webots 的主机上新开终端。用空目录存放测试页，避免把源码目录里的其他文件一起发布出去。

```bash
DEMO_DIR="$(mktemp -d)"
printf '%s\n' '<h1>Robot Status</h1><p>Link OK</p>' > "$DEMO_DIR/index.html"
python3 -m http.server 8099 --bind 127.0.0.1 --directory "$DEMO_DIR"
```

保持这个终端运行，在浏览器中打开 [测试页](http://127.0.0.1:8099/)。看到 `Robot Status` 和 `Link OK` 再继续。如果 `8099` 已被占用，选一个空闲端口，并同步替换下文所有 `8099`。

### 8.2 把入口写进 Webots 部署清单

打开 Robonix 仓库中的 `robots/pal-tiago/deploy/webots/robonix_manifest.yaml`，在 `service` 列表中找到 `name: client_gateway`。它的 `config` 下已有 `controllers`、`move_limits` 和 `fixed_links`。

将原来的 `fixed_links` 一段替换为下面的内容。复制时让 `fixed_links` 和 `controllers` 对齐。第一项保留原有 Console，第二项是新页面。若清单里还有其他入口，只追加第二项。

```yaml
fixed_links:
  - owner_id: console
    name: web
    title: Console
    kind: http
    upstream_url: http://127.0.0.1:4880/
  - owner_id: demo
    name: status
    title: Robot Status
    kind: http
    upstream_url: http://127.0.0.1:8099/
```

`owner_id` 和 `name` 合起来标识一条 Link，本例是 `demo/status`。给其他页面另取一组标识。`title` 是标签文字。`kind: http` 表示网页。`upstream_url` 是 **Gateway 所在环境**能访问的完整地址，包含协议、端口和路径。

Webots 默认使用主机网络，所以这里的 `127.0.0.1` 可以访问主机上的测试页。若 Gateway 在独立容器网络里，`127.0.0.1` 指向容器自身。应改用容器可达的上游地址，并让网页服务监听对应的受信任接口。

只改清单时，保持仿真和测试页运行。在原来执行 `rbnx boot` 的终端按 `Ctrl+C`，等待部署停止，再从原来的 `robots/pal-tiago/deploy/webots` 目录、用相同环境重新启动：

```bash
rbnx boot
```

### 8.3 确认 Gateway 收到配置

等 `client_gateway` 进入 `ACTIVE` 后，在另一终端检查目录和代理。以下命令用于未开启令牌的同机示例。

```bash
curl -fsS http://127.0.0.1:7870/api/v1/links | python3 -m json.tool
curl -fsS http://127.0.0.1:7870/panels/demo/status/ | grep -F 'Link OK'
```

**预期结果：** 第一条命令的 `links` 数组里有 `id` 为 `demo/status` 的记录，`source` 为 `deployment`，`enabled` 为 `true`。第二条命令能找到 `Link OK`。回到 Client，重新打开 `Studio` → `Robot Status`，确认标签内也显示这段文字。

- **目录里没有记录**：核对启动时读取的部署清单、`fixed_links` 的缩进，以及同一层是否写了两次 `fixed_links`。若设置了可选的 `provider_id`，还要确认该提供方已激活。
- **有记录但打不开**：从 Gateway 所在环境访问 `upstream_url`。先解决端口、路径或容器网络问题，再检查代理地址。目录里有记录只说明配置已被读取。
- **代理可用，浏览器直连失败**：切回 `Proxy`。若浏览器必须使用不同的主机名或对外端口，可在该固定入口中另设 `direct_url`，保留原来的 `upstream_url` 供代理使用。

### 8.4 临时添加一个入口

若只想试用一个已有页面，可以从第 8.1 节直接跳到这里，无需重启部署。

1. 在 `Studio` 中点 `Manage links`，找到 `Add link`。
2. 在 `Title` 中输入 `Status test`。
3. 浏览器能打开测试页时，选 `Direct`，在 `Direct URL` 中填 `http://127.0.0.1:8099/`。只有 Gateway 能访问测试页时，改选 `Proxy`，填入 `127.0.0.1:8099`。
4. 点击 `Save`，关闭对话框，打开 `Status test` 标签。

![Manage links 中填写的标题、Direct 路径和测试页地址](/img/ui/cl-link-form.webp)

图中 `Robot Status` 来自部署清单，正在添加的 `Status test` 指向同一个页面。保存后它会标为 `Added in Studio`。这里单独运行了 Gateway 和 Client 来演示链接，顶栏的 `offline` 表示未连接 Atlas。

同一 Gateway 的所有 Client 都能看到目录修改。手动入口可以编辑或删除，清单入口可以停用和恢复。手动添加的入口和启停状态只保留到 Gateway 进程退出。

**清理示例：** 在 `Manage links` 删除 `Status test`，从清单移除 `demo/status` 这一项并重启部署，最后在运行测试页的终端按 `Ctrl+C`。保留 Console 和其他原有入口。

### 8.5 随软件包发布页面

如果网页由软件包自己提供，直接在该包的清单里声明。以 [Scene 软件包清单](https://github.com/syswonder/robonix/blob/dev/system/scene/package_manifest.yaml) 为例，下面的 `panels` 与 `package`、`capabilities` 同级。Scene 已包含这段配置，无需再添加。

```yaml
panels:
  - name: scene
    title: Scene
    type: http
    port: 50107
    host_config: web_host
    port_config: web_port
    host_env: SCENE_WEB_HOST
    port_env: SCENE_WEB_PORT
```

给自己的包接入页面时，先确保包的启动脚本会启动网页服务，再按以下步骤配置：

1. 找到部署实际选用的软件包清单。若部署条目指定了 `manifest`，修改它指向的文件。已有 `panels` 时往列表追加一项。
2. 把 `name` 和 `title` 改成包内唯一的入口名和显示名称。网页用 `type: http`，把 `port` 改成服务实际监听的端口。页面在子路径时加上 `path: /dashboard/`，默认路径是 `/`。
3. 若地址和端口固定，可省略示例中的四行 `*_config`、`*_env`。若服务使用可配置端口，`port_config` 填部署条目中的配置键，`port_env` 填环境变量名。例如 Scene 优先读取 `web_port`，其次读取 `SCENE_WEB_PORT`，最后使用 `50107`。有效端口为 `0` 时会跳过这个入口。
4. 确认部署包含该包和 `client_gateway`。首次加入软件包时先在部署目录运行 `rbnx build`，再运行 `rbnx boot`。启动时 `rbnx` 将软件包名和入口名组合成 Link ID，并绑定到部署中的提供方。
5. 在 `/api/v1/links` 中查找 `source` 为 `package` 的记录。以 Scene 为例，ID 是 `com.robonix.system.scene/scene`。如果提供方尚未激活，先检查其启动日志。

旧版本清单可能使用 `visualization.links`。当前版本只在没有顶层 `panels` 时才读取该字段。即使写的是 `panels: []`，旧字段也不会生效。包清单用 `type` 和 `port`，部署固定入口用 `kind` 和 `upstream_url`，两段配置不能直接互换。

## 9. 按现象排错

| 现象 | 先检查 |
| --- | --- |
| 顶栏 Atlas 地址不对或持续离线 | 点击顶栏地址核对 `Robot Host` 和 `Atlas Port`。检查 Client 是否能连接 Atlas 公布的服务地址 |
| Chat 正常，Studio 和感知页同时不可用 | 在 Client 主机[检查 Gateway](#检查-gateway)。检查是否遗留了旧的 URL、空的启动参数或只监听回环的配置 |
| Gateway 返回 `401` | 核对两端令牌文件和显式 Gateway 地址，确认代理同时转发 HTTP 和 WebSocket 的鉴权头 |
| 只有一个 Studio 页面空白 | 切回 `Proxy`，检查 Gateway 能否访问上游页面、浏览器能否访问 Client 分配的面板端口 |
| 可以看相机，控制器却被锁定 | 核对提供方 ID 和对应的 `controllers` 或 `move_limits`。不要通过放宽速度限制排查网络问题 |
| `Chat` 底部未显示模型切换或部分模型不可选 | 确认机器人端运行支持 `pilot_control_v1` 的 Pilot 且配置了 `ROBONIX_LLM_CATALOG`；不可选条目旁会注明缺少的 `api_key_env` 环境变量名 |
| 推理模型回复耗时过长或频繁触发截断 | 在底部思考强度菜单将其调低或切为 `关闭`（`Off`），或在上下文弹窗点击 `立即压缩` 后重试 |
