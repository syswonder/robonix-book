# 主仓库内置包与软件包目录

## 1. 我应该往主仓库提 PR，还是往 Catalog 提 PR？

Robonix 采用清晰的**双层收录机制**：主仓库 [`syswonder/robonix`](https://github.com/syswonder/robonix) 托管核心内置包与官方参考本体，[`syswonder/robonix-package-catalog`](https://github.com/syswonder/robonix-package-catalog) 的 `catalog.yaml` 一方面通过 `sources:` **自动扫描主仓库**，另一方面登记托管在外部 GitHub 仓库里的社区与第三方包。

**核心原则：二选一，不要重复提交。** 只要合入主仓库，Robonix Hub 与 `packages.robonix.ai` 就会自动收录，无需再去 `catalog.yaml` 手工登记。

| 你开发的成果 | 应该提交到哪里？ | 在部署清单中的引用方式 | 适用前提与说明 |
| --- | --- | --- | --- |
| **通用硬件原语（Primitive）**<br/>相机、雷达、IMU、机械臂、夹爪、灵巧手、底盘等 | **优先向主仓库 `syswonder/robonix` 提 PR**<br/>目录：`primitives/<类别>/<包名>/` | `path: ${ROBONIX_SOURCE_PATH}/primitives/...` | 满足主仓准入原则（公开销售 + 公开 SDK/协议 + 可持续维护），合入后自动随多架构 CI 校验并上架 Hub；封闭 SDK 或厂商自维护驱动走下方外部仓库 |
| **通用基础服务（Service）**<br/>建图、导航、抓取规划、语音、验证器等跨本体服务 | **向主仓库 `syswonder/robonix` 提 PR**<br/>目录：`services/<包名>/` | `path: ${ROBONIX_SOURCE_PATH}/services/...` | 与标准能力契约同仓演进；实验性、垂类业务或独立迭代的服务走下方外部仓库 |
| **官方参考本体部署（Robot）** | **向主仓库 `syswonder/robonix` 提 PR**<br/>目录：`robots/<厂商-型号>/` | 主仓 `robots/` 目录模板 | 满足准入原则且面向社区公开复用；大型模型/三维网格通过 **Robonix Hub 资产库**托管，不提交进 Git |
| **社区/第三方技能（Skill）、场景应用、激励计划作品，或外部独立维护的原语/服务/本体** | **代码放自己的 GitHub 仓库，向 `robonix-package-catalog` 的 `catalog.yaml` 提 PR 登记** | `url: https://github.com/<org>/<repo>` + `branch:` | 只需在 `catalog.yaml` 的 `packages:` 或 `robots:` 下增加 `name` + `repo`；Hub 与目录站会自动读取你仓库里的清单、README 与契约展示 |

> **主仓库收录准入原则**：进入 `syswonder/robonix` 内置目录的硬件驱动与机器人部署必须满足「市面上公开销售 + 提供公开 SDK / 开放协议 + 易于加挂」；技术体系封闭、不提供公开 SDK 或依赖不可公开分发的设备不合入主仓内置目录，可作为外部仓库通过 `catalog.yaml` 登记，或作为私有适配案例维护。

**软件包命名规范**：软件包名采用**点分格式** `<org>.<layer>.<name...>`——第 1 段为机构/组织命名空间（外部机构直接以自己机构名开头，如 `acme`，**无需**以 `robonix` 开头；Robonix 官方及主仓库内置包使用 `robonix`，不要加 `com.` 前缀），第 2 段为类别 `primitive` / `service` / `skill` / `robot`，后续可自由填写包名及更多点分后缀（如 `acme.primitive.rover.chassis`、`acme.robot.rover`、`robonix.service.mapping`）。

## 2. 主仓库已收录的内置软件包

以下列表与 `syswonder/robonix` 主仓库当前目录结构一致；每个软件包的配置参数、默认值与约束详见对应目录的 `config.spec`（语法见[软件包与部署清单规范 — `config.spec`](./packaging-spec.md#21-configspec)）。

### 2.1 内置原语（`primitives/`）

| 分类 | 目录路径 | 软件包名 | 说明 |
| --- | --- | --- | --- |
| 机械臂 | `primitives/arm/agilex_nero` | `robonix.primitive.agilex.nero.arm` | AgileX Nero 机械臂原语 |
| 机械臂 | `primitives/arm/agilex_piper` | `robonix.primitive.agilex.piper.arm` | AgileX Piper 六自由度机械臂（支持 ROS 2 与直连 SDK 后端） |
| 机械臂 | `primitives/arm/aubo_arcs` | `robonix.primitive.aubo.arcs.arm` | AUBO ARCS 系列六自由度协作机械臂（C3 / i5H / i10H 统一驱动） |
| 机械臂 | `primitives/arm/beingbeyond_d1` | `robonix.primitive.beingbeyond.d1.arm` | BeingBeyond D1 六自由度机械臂（关节角与笛卡尔位姿控制） |
| 机械臂 | `primitives/arm/elite_ls65` | `robonix.primitive.elite.ls65.arm` | 艾利特 Elite LS65 六自由度机械臂原语 |
| 机械臂 | `primitives/arm/jaka_mini` | `robonix.primitive.jaka.mini.arm_gripper` | JAKA Mini 六自由度机械臂（jkrc TCP 接口及末端 RS-485 通道） |
| 机械臂 | `primitives/arm/qmzs_arm7aix` | `robonix.primitive.qmzs.arm7aix.arm` | ARM7AIX 七自由度机械臂（U2CAN 串口反馈与控制） |
| 音频 | `primitives/audio/alsa` | `robonix.primitive.audio.alsa` | ALSA 本地麦克风采集与扬声器播放 |
| 音频 | `primitives/audio/client_bridge` | `robonix.primitive.audio.client_bridge` | 对接 `robonix-client` 远程麦克风与扬声器的音频桥 |
| 相机 | `primitives/camera/hikrobot_mv` | `robonix.primitive.hikrobot.mv.camera` | 海康机器人 MV 系列工业相机（图像流与快照） |
| 相机 | `primitives/camera/orbbec` | `robonix.primitive.orbbec.camera` | 奥比中光 Orbbec RGB-D 统一相机原语（流、快照与标定采集） |
| 相机 | `primitives/camera/realsense` | `robonix.primitive.intel.realsense.camera` | Intel RealSense RGB-D 相机（ROS 2 封装及直连取图模式） |
| 相机 | `primitives/camera/rtsp` | `robonix.primitive.deep_robotics.lynx_s10.camera` | 通用 RTSP 网络视频拉流与按需快照相机 |
| 相机 | `primitives/camera/v4l2` | `robonix.primitive.v4l2` | 通用 V4L2 单目/双目单眼彩色相机快照原语 |
| 底盘 | `primitives/chassis/agilex_ranger_mini_v3` | `robonix.primitive.agilex.ranger.chassis` | 松灵 AgileX Ranger Mini V3 移动底盘（`ugv_sdk` + `ranger_ros2`） |
| 底盘 | `primitives/chassis/deep_robotics_lite3` | `robonix.primitive.deep_robotics.lite3.quadruped` | 云深处绝影 Lite3 四足底盘原语 |
| 底盘 | `primitives/chassis/deep_robotics_lynx_s10` | `robonix.primitive.deep_robotics.lynx_s10.chassis` / `robonix.primitive.lynx_chassis` | 云深处山猫 Lynx S10 轮足底盘原语（ROS 2 / UDP 变体） |
| 底盘 | `primitives/chassis/jaka_lumi` | `robonix.primitive.jaka.lumi.chassis` | 节卡 JAKA Lumi 差速移动底盘（TCP JSON 接口） |
| 模型描述 | `primitives/description/robot_description` | `robonix.primitive.robot_description` | 从 Soma 读取 URDF 并发布标准 ROS 2 `/robot_description` 与 TF 树 |
| 卫星定位 | `primitives/gnss/g70` | `robonix.primitive.g70.gnss` | G70 GNSS 定位原语（支持可选 NTRIP RTK 差分） |
| 夹爪 | `primitives/gripper/jodell_rg` | `robonix.primitive.jodell.rg.gripper` | 钧舵 Jodell RG 系列伺服平行夹爪（RS-485 Modbus） |
| 夹爪 | `primitives/gripper/tg9801` | `robonix.primitive.jaka.tg9801.gripper` | TG-9801 自适应夹爪（通过 JAKA 末端 RS-485 或扩展 IO 控制） |
| 灵巧手 | `primitives/hand/linker_o6` | `robonix.primitive.linkerbot.linker_hand_o6.hand` | LinkerHand O6 六自由度灵巧手统一驱动（CAN / RS-485 / JAKA 透传，兼容 D1） |
| 健康监测 | `primitives/health/linux_sysfs` | `robonix.primitive.health.linux` | Linux 计算节点只读 sysfs 健康遥测 |
| IMU | `primitives/imu/livox_mid360` | `robonix.primitive.livox.imu` | Livox MID-360 雷达内嵌 IMU 封装 |
| IMU | `primitives/imu/wit` | `robonix.primitive.wit.imu` | 维特 WIT 串口 IMU（含可选磁力计与气压计） |
| 激光雷达 | `primitives/lidar/livox_mid360` | `robonix.primitive.livox.lidar` | Livox MID-360 激光雷达（`Livox-SDK2` + `livox_ros_driver2`） |
| 激光雷达 | `primitives/lidar/lslidar_n10p` | `robonix.primitive.wheeltec.lslidar_n10p.lidar` | 镭神 LSLIDAR N10P 二维激光雷达 |
| 工业控制 | `primitives/plc/hdu_cass_plc` | `robonix.primitive.hdu.cass.plc` | HDU / CASS 工业控制柜多轴组 RPC 原语 |

### 2.2 内置服务（`services/`）

| 目录路径 | 软件包名 | 说明 |
| --- | --- | --- |
| `services/arm_manipulation` | `robonix.service.arm_manipulation` | 硬件无关的机械臂运动规划与实测验证执行 |
| `services/client_gateway` | `robonix.service.client_gateway` | Robonix Client 网关（Studio Links、感知画面与底盘遥操作转发） |
| `services/grasp_planning` | `robonix.service.grasp_planning` | 基于标定观测与工位配置的平面抓取候选与放置规划 |
| `services/localization_outdoor` | `robonix.service.localization.outdoor` | 基于 GNSS 与 IMU 原语契约的室外融合定位 |
| `services/mapping` | `robonix.service.mapping` | 室内 SLAM 建图与定位服务（支持 RTAB-Map / slam_toolbox，含 Web 地图编辑器） |
| `services/mapping_outdoor` | `robonix.service.map.outdoor` | 室外 GNSS 路网建图与足式步态标注服务 |
| `services/memory` | `robonix.service.memgraph` | Memgraph 因果知识图谱（CKG）长期记忆服务 |
| `services/navigation` | `robonix.service.navigation` | 基于 ROS 2 Nav2 的室内自主导航封装 |
| `services/navigation_outdoor` | `robonix.service.navigation.outdoor` | 基于参考路线与外部定位的室外 Nav2 导航与避障 |
| `services/speech` | `robonix.service.speech` | 语音交互服务（流式 ASR、TTS 与唤醒对话） |
| `services/verifier/scene_verifier` | `robonix.service.scene_verifier` | 基于 Scene 观测的平面导航结果验证器 |
| `services/verifier/vlm_verifier` | `robonix.service.vlm_verifier` | 基于 RGB 相机与视觉模型的通用任务结果验证器 |
| `services/voiceprint` | `robonix.service.voiceprint` | 基于 sherpa-onnx CAM++ 的声纹注册与说话人识别 |


### 2.3 内置技能（`skills/`）

| 目录路径 | 软件包名 | 说明 |
| --- | --- | --- |
| `skills/explore` | `robonix.skill.explore` | 基于前沿点（Frontier）的自主探索技能 |
| `skills/pick` | `robonix.skill.pick` | 硬件无关的检测—抓取—放置—回位编排技能 |

### 2.4 参考本体部署（`robots/`）

主仓库 `robots/` 收录各硬件平台与仿真环境的标准部署清单模板（含本体私有封装与 `deploy/` 变体）：

- **实体本体**：`agilex-piper-pick`、`agilex-ranger-piper`、`aubo-i5h`、`aubo-i10h-b0`、`beingbeyond-d1`、`beingbeyond-d1-edu`、`cyanroot-nianzhu-1y`、`deep-robotics-lite3`、`deep-robotics-lynx-s10`、`hdu-cartesian`、`jaka-lumi-tg9801`、`jaka-mini-o6`、`jaka-mini-tg9801`、`lbbbd-ltg1000-b6`、`linker-o6-standalone`、`qmzs-arm7aix-o6`、`unitree-go2`、`unitree-go2w`、`wowrobo-roboarm`
- **仿真部署**：`agilex-piper-o6/deploy/mujoco`、`pal-tiago/deploy/webots`、`syswonder-minecraft-bot`

## 3. 向软件包目录提交第三方包

对于托管在 `syswonder/robonix` 主仓库之外的**第三方或社区软件包 / 机器人部署仓库**，仍通过 [`syswonder/robonix-package-catalog`](https://github.com/syswonder/robonix-package-catalog) 根目录的 [`catalog.yaml`](https://github.com/syswonder/robonix-package-catalog/blob/main/catalog.yaml) 登记收录。向目录提交时只需编辑该文件。

第三方普通软件包写在 `packages:` 下：

```yaml
packages:
  - name: acme.primitive.rover.chassis
    repo: https://github.com/acme/primitive-acme-rover-chassis-rbnx
```

第三方整机部署仓库写在 `robots:` 下：

```yaml
robots:
  - name: acme.robot.rover
    repo: https://github.com/acme/robot-acme-rover
```

提交步骤：

1. 普通软件包仓库默认分支必须有根目录 `package_manifest.yaml`（推荐附带 `specVersion: 1` 的 `config.spec`）。
2. 机器人部署仓库默认分支必须有根目录 `robonix_manifest.yaml`。
3. 在 `syswonder/robonix-package-catalog` 提 PR，只向 `catalog.yaml` 增加一条 `name` + `repo`（单仓库放多个包时可额外加 `path:` 指定子目录）。
4. 目录 CI 通过 GitHub API 读取目标仓库默认分支元数据（同时扫描主仓库内置包），生成静态 API 与目录页面。

`catalog.yaml` 不重复写描述、标签、维护者、能力或部署依赖。普通软件包的这些信息来自 `package_manifest.yaml`；机器人部署仓库的这些信息来自 `robonix_manifest.yaml`。

## 4. 软件包元数据要求

普通软件包指原语、服务或技能。根目录必须有 `package_manifest.yaml`，提交到 `catalog.yaml` 时 `package.name` 必须与 `packages[].name` 完全一致。

```yaml
manifestVersion: 1

package:
  name: acme.primitive.rover.chassis
  version: 0.1.0
  description: ACME Rover differential-drive chassis driver wrapper.
  tags: [primitive, chassis, acme, rover]
  maintainers:
    - Alice <alice@acme.example>
  license: Apache-2.0

build: bash scripts/build.sh
start: bash scripts/start.sh
stop: bash scripts/stop.sh

capabilities:
  - name: robonix/primitive/chassis/move
    transport: [grpc, ros2]
  - name: robonix/primitive/chassis/odom
    transport: ros2
```

目录校验读取以下字段：

| 字段 | 必填 | 说明 |
| --- | --- | --- |
| `package.name` | 是 | 软件包发布名，必须与目录条目 `name` 一致 |
| `package.version` | 是 | 软件包版本 |
| `package.description` | 是 | 一句话说明这个软件包做什么 |
| `package.license` | 是 | SPDX 许可证标识 |
| `package.tags` | 是 | 字符串列表，用于页面显示和过滤 |
| `package.maintainers` | 是 | 字符串列表，每项必须是 `Name <email@domain>` |
| `capabilities[].name` | 是 | 软件包提供的 Robonix 能力约定 ID；至少有一个属于自身类别（`robonix/primitive/`、`robonix/service/` 或 `robonix/skill/`），`robonix/lifecycle/driver` 不计入 |
| `capabilities[].transport` | 是 | 传输方式：`mcp`、`grpc` 或 `ros2`；多种传输写成列表，例如 `[grpc, mcp]` |
| `capabilities[].path` | 否 | 软件包内本地能力约定 TOML 的相对路径 |

新软件包通常省略 Driver 条目，由框架自动提供共享的 `robonix/lifecycle/driver`；显式声明共享 Driver 仍有效。

:::warning[后向兼容：已有命名空间 Driver]
已有软件包可以暂时继续发布唯一的 `<provider-namespace>/driver` 及其本地 Driver TOML；目录校验不会要求立即迁移。该方式计划迁移到共享 Driver，一个清单不能同时声明两种 Driver。
:::

## 5. 机器人部署元数据

机器人部署清单 `robonix_manifest.yaml` 通过顶层 `catalog:` 块提供发布元数据，不再需要额外的 `package_manifest.yaml`：

```yaml
manifestVersion: 1
name: robonix-acme-rover

catalog:
  name: acme.robot.rover
  version: 0.1.0
  description: Robonix deploy manifest for the ACME Rover robot.
  license: Apache-2.0
  tags: [robot, deploy, acme, rover]
  maintainers:
    - Alice <alice@acme.example>

primitive:
  - name: chassis
    url: https://github.com/acme/primitive-acme-rover-chassis-rbnx
    branch: main

service:
  - name: nav2
    path: ${ROBONIX_SOURCE_PATH}/services/navigation
```

机器人的 `catalog` 块使用与普通软件包相同的六个字段：`name`、`version`、`description`、`license`、`tags` 和 `maintainers`。部署清单中的内置包通过 `path: ${ROBONIX_SOURCE_PATH}/...` 指向主仓库，第三方包通过 `url:` + `branch:` 指向外部仓库。

## 6. 第三方仓库命名建议

| 类型 | 仓库名格式 | 例子 |
| --- | --- | --- |
| 机器人部署仓库 | `robot-[company]-[model]` | `robot-acme-rover` |
| 原语软件包 | `primitive-[company]-[model]-[primitive_type]-rbnx` | `primitive-acme-rover-chassis-rbnx` |
| 服务软件包 | `service-[name]-rbnx` | `service-warehouse-inventory-rbnx` |
| 技能软件包 | `skill-[name]-rbnx` | `skill-shelf-audit-rbnx` |

`primitive_type` 对应 Robonix 原语接口族，例如 `camera`、`lidar`、`imu`、`chassis`、`arm`、`gripper`、`hand`、`audio`。硬件型号内部建议使用 `_`，避免与 `-` 分段产生歧义。

## 7. 网站与静态 JSON 接口

- 软件包目录页面：[Robonix Package Catalog](https://packages.robonix.ai/)（国内镜像：`https://packages.robonix.cn/`）
- Robonix Hub 发现页与在线配置器：`https://hub.robonix.cn/discover`

目录提供无需鉴权的只读静态 JSON 接口：

| 方法 | 路径 | 参数 | 返回 |
| --- | --- | --- | --- |
| `GET` | `/api/v1/packages` | 无 | 原语、服务和技能软件包列表（`packages[]`） |
| `GET` | `/api/v1/robots` | 无 | 机器人部署配置列表（`robots[]`） |
| `GET` | `/api/v1/catalog` | 无 | 全量目录（含普通软件包与机器人部署） |
| `GET` | `/api/v1/search` | 无 | 全量目录数组，供客户端本地搜索与过滤 |
| `GET` | `/api/v1/package/<name>` | URL 编码后的完整目录名称 | 单个软件包或机器人部署详情；不存在返回 `404` |
