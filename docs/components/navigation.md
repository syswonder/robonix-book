---
title: 导航服务使用指南
---

# 导航服务使用指南

本页面向要在一台机器人上把导航跑通并调到可用的工程师。阅读前需要机器人已经有可用的建图服务、底盘里程计和雷达，并且能用 `rbnx boot` 启动部署。读完本页可以独立完成四件事：绑定导航的三路输入、写出一份属于本机器人的 Nav2 参数文件、把速度上限与机器人真实能力对齐、在目标被反复取消时找到是哪一道守卫在动作。

接口清单与载荷定义在[导航接口页](../interface-catalog/service/navigation.md)，本页不重复。

导航服务已内置于 Robonix 主仓库 [`services/navigation`](https://github.com/syswonder/robonix/tree/dev/services/navigation)，全部配置字段与默认值见 [`config.spec`](https://github.com/syswonder/robonix/blob/dev/services/navigation/config.spec)。

## 服务负责什么

导航服务是系统安装的 ROS 2 Nav2 栈的包装层。它通过 Atlas 发现地图、里程计和雷达输入，把它们接到 Nav2 上，暴露 `robonix/service/navigation/*` 能力，并在 Nav2 的输出之后再加一道最终速度守卫。

本页的室内导航使用[建图服务](./mapping.md)提供的二维占据栅格。使用实测路网、卫星与惯性融合定位和室外参考路线时，参见 [Scene 室外建图、定位与导航](./scene.md#outdoor-navigation)。

**导航行为属于机器人部署，不属于这个软件包。** 每台机器人必须自带一份完整的 Nav2 参数 YAML，用 `params_file` 指过去。上游的 `config/nav2_params.example.yml` 是中性示例，不对应任何一台具体机器人。

## 最小配置

```yaml
service:
  - name: nav2
    path: ${ROBONIX_SOURCE_PATH}/services/navigation
    branch: main
    config:
      params_file: config/nav2_params.yaml
      provider_ids:
        map: mapping
        odom: chassis
        scan: lidar
      dynamic_speed:
        max_linear_speed_mps: 0.35
        default_percentage: 75
        step_percentage: 20
        min_percentage: 20
```

相对路径从 `robonix_manifest.yaml` 所在目录解析。

`provider_ids` 支持四个角色：`map`、`odom`、`scan`、`scan_cloud`。它给的是 Atlas 上的提供方 ID，不是 ROS 话题名。服务通过 `ConnectCapability` 获取端点后订阅。

### 三维雷达

没有原生 LaserScan 的机器人绑 `scan_cloud` 并显式声明投影适配器：

```yaml
      provider_ids:
        map: mapping
        odom: chassis
        scan_cloud: lidar3d
      scan_projection:
        enabled: true
        target_frame: base_link
        min_height_m: 0.10
        max_height_m: 1.50
        range_max_m: 12.0
```

高度窗口是逐机器人的物理量，不能照抄。轮式底盘上 `base_link` 通常在地面附近，取 `0.30` 到 `1.40` 一类的正区间；四足机器人的 `base_link` 在机身中心，Unitree Go2 的部署取的是 `-0.25` 到 `0.50`，因为矮障碍物在 `base_link` 之下。抄错方向的结果是把地面当障碍或者把矮障碍全部丢掉。

`self_filter_margin_m` 是在 Soma 的外接圆半径之外再留的余量。Go2 的部署把它压到 `0.02` 并写明了理由。Soma 给出的外接圆本来就偏保守，再加一圈大余量会在机器人周围造成一个近距离盲环。这比留不住几个自身回波更危险。

## 关键配置字段

| 字段 | 默认值 | 含义 |
|---|---|---|
| `params_file` | 必填 | 部署自有的完整 Nav2 参数 YAML |
| `provider_ids` | 必填 | 输入角色到 Atlas 提供方 ID 的映射 |
| `dynamic_speed` | 必填 | 运行时调速策略，见下一节 |
| `bt_xml_file` | 无 | 部署自有的行为树 XML |
| `action_wait_s` | `45.0` | `CMD_INIT` 等待 `navigate_to_pose` 动作服务器就绪的上限。超时就算初始化失败，已经拉起来的 Nav2 和守卫进程会被一并清理。真机部署普遍调到 `80` 到 `90` |
| `use_sim_time` | `false` | 用 ROS `/clock` |
| `velocity_output_topic` | `/cmd_vel` | 最终速度守卫的发布话题。接入实体机器人期间设成 `/robonix/nomotion/cmd_vel` 之类的空转汇聚点。空值、相对路径和畸形话题名会让启动直接失败 |
| `guard_terminal_xy_m` | `0.45` | 距全局路径终点多近时，原地旋转被当作终点对准并适用更严的限制 |
| `guard_terminal_timeout_s` | `15.0` | 终点对准阶段的总时限 |
| `guard_no_progress_s` | `3.0` | 终点旋转期间偏航误差没有实质减少的最长时间 |
| `guard_global_spin_timeout_s` | `25.0` | 路线上任意位置连续原地旋转的最长时间，包含规划器与控制器的恢复循环 |
| `guard_global_spin_limit_rad` | `6.783185307` | 连续原地旋转的累计角度上限，即 2π 再加 0.5 弧度的余量 |


## 调速策略要和机器人的真实能力对齐

`dynamic_speed.max_linear_speed_mps` 是部署给出的平面速度硬上限，单位 m/s，语义是 `sqrt(vx² + vy²)`。它必须等于所选控制器实际形成的平面上限，即同时考虑 `max_speed_xy` 和更严的逐轴 `max_vel_x` / `max_vel_y`。最终速度守卫会独立地再执行一次这个限制。

`default_percentage` 是这个上限的起始百分比，取值随部署而定。上面这份取自 Lite3 部署，`0.35 × 75% = 0.2625 m/s` 就是启动速度；Webots 仿真部署则是上限 `0.26` 配 `100`，启动即满速。`step_percentage` 是加减的百分点数，不是倍数。

角速度约束留在部署自有的 Nav2 YAML 里（例如 DWB 的 `max_vel_theta`）。Robonix 在这一层不提供独立的角速度策略；控制器在处理 Nav2 速度限制时可能按比例调整自己的内部运动学。

`adjust_speed` 接受 `faster`、`slower`、`normal`；`set_speed_limit` 给明确百分比；`get_speed_limit` 读当前值与配置值。默认情况下一次变更属于当前这一次导航运行，运行结束自动恢复会话限制；`persist=true` 才会跨运行改变提供方会话的限制。这三个操作都不会重启导航、取消目标或重新提交目标。

## Nav2 参数系统

这是配置导航时真正花时间的地方。下面讲的是 Nav2 自己的参数体系，以及 Robonix 在它之上加的两件事。

### 文件结构

Nav2 的参数 YAML 按<strong>节点名</strong>分节，每个节点下面是一个 `ros__parameters` 映射：

```yaml
controller_server:
  ros__parameters:
    controller_frequency: 20.0
    FollowPath:
      plugin: "dwb_core::DWBLocalPlanner"
      max_vel_x: 0.3
```

一份完整的机器人参数文件通常包含这些节点：`planner_server`、`controller_server`、`bt_navigator`、`behavior_server`、`velocity_smoother`、`collision_monitor`、`local_costmap`、`global_costmap`、`waypoint_follower`、`lifecycle_manager`。缺任何一个都会让对应能力不可用，而不是用默认值。

### 插件选择决定了哪些参数存在

Nav2 的大部分行为来自插件，而**插件的参数只在选了它之后才存在**。`FollowPath` 下写 `plugin: "dwb_core::DWBLocalPlanner"`，那一节里的 `max_vel_x`、`vx_samples`、`critics` 才有意义；换成别的控制器，这些键会被静默忽略。同理适用于规划器、目标检查器（goal checker）、进度检查器（progress checker）和代价地图的每一层。

调参前先确认自己改的那一节对应的插件确实被选中了。改了半天没反应，多数是改在了没启用的插件下面。

### Robonix 注入的六个占位符

参数文件里可以写占位符，服务在 `CMD_INIT` 时替换成运行时解析出来的真值。这样同一份文件不必硬编码话题名，也不必重复声明机器人尺寸。

| 占位符 | 替换成 |
|---|---|
| `__ROBONIX_MAP_TOPIC__` | 绑定的地图话题 |
| `__ROBONIX_ODOM_TOPIC__` | 绑定的里程计话题 |
| `__ROBONIX_SCAN_TOPIC__` | 绑定的 LaserScan 话题 |
| `__ROBONIX_SCAN_CLOUD_TOPIC__` | 绑定的点云话题 |
| `__ROBONIX_BT_XML__` | 解析后的行为树路径 |
| `__ROBONIX_FOOTPRINT__` | Soma 声明的足迹多边形 |

占位符出现在文件里但解析不出值时，启动直接失败，不会带着空字符串继续跑。

**足迹只写一次。** 两张代价地图都用 `footprint: "__ROBONIX_FOOTPRINT__"`，真值来自 Soma 的 `robonix/system/soma/footprint`。不要在 Nav2 文件里手写多边形：那样机器人尺寸就有了两个来源，而它们迟早会不一致。`footprint_padding` 仍然由部署自己决定。

### 实际需要调的几组

**速度与加速度**（`controller_server` 下控制器插件一节）。`max_vel_x`、`max_vel_theta`、`max_speed_xy` 是平面能力的来源，`dynamic_speed.max_linear_speed_mps` 必须和它们算出来的天花板一致。`velocity_smoother` 节点还有自己一套限制，比控制器更严时它才是真正生效的那个。

**目标容差**（目标检查器一节）。`xy_goal_tolerance` 和 `yaw_goal_tolerance` 直接决定“到了没有”。Benben 用的是 `0.30` 和 `0.52` rad（约 30 度）。容差给得比机器人实际能收敛的精度还小，目标会永远完不成。

**代价地图**（`local_costmap` / `global_costmap`）。`resolution` 通常与地图服务的 `Grid/CellSize` 一致，现有部署都是 `0.05`。`inflation_radius` 和 `cost_scaling_factor` 决定机器人离墙多远，Benben 用 `0.60` 和 `2.2`。`observation_sources` 必须与实际绑定的传感器对上，`expected_update_rate` 设成 `0.0` 表示不因传感器超时而清层。

**层的顺序**。全局代价地图通常是静态层、障碍层、膨胀层；局部代价地图没有静态层。膨胀层必须在最后。

**行为树**。`bt_xml_file` 指向部署自有的 XML，它决定失败时执行哪些恢复动作。Lite3 的部署刻意用了一棵保守的树：只做重规划、清代价地图和等待，从不在四足机器人上调用 Nav2 通用的 `Spin` 和 `BackUp`。恢复动作是否安全取决于机器人形态。

## 守卫会在什么时候取消目标

Nav2 之后还有一道最终速度守卫，`guard_*` 字段配置它。它解决的是机器人原地空转、或者在终点附近反复微调却永不结束的情况。

守卫分两套判据。机器人进入距全局路径终点 `guard_terminal_xy_m` 以内时切换到终点判据，此前一直用全局判据。`guard_terminal_xy_m` 本身只决定切换位置，不会触发取消。

真正会取消目标的条件有五条，日志里以 `ROTATION GUARD TRIPPED` 打印原因原文：

| 日志原因 | 触发条件 |
|---|---|
| `continuous stationary rotation timeout` | 任意位置连续原地旋转超过 `guard_global_spin_timeout_s` |
| `continuous stationary rotation limit` | 连续原地旋转累计超过 `guard_global_spin_limit_rad` |
| `terminal rotation timeout` | 终点阶段总时长超过 `guard_terminal_timeout_s` |
| `terminal cumulative rotation limit` | 终点阶段累计转角超过进入时偏航误差加 0.5 弧度，且不低于 0.5 弧度 |
| `terminal yaw made no progress` | 终点阶段 `guard_no_progress_s` 内偏航误差没有实质减少 |

**默认值是给理想底盘的。** Hantewin Benben 的部署把 `guard_no_progress_s` 调到 `8.0`、`guard_terminal_timeout_s` 调到 `25.0`，理由写在清单注释里而且是量出来的：这台滑移转向底盘在 `0.15 rad/s` 的终点旋转指令下只能实现约 `0.12 rad/s` 的有效转速，收掉最后约 `0.8 rad` 的偏航误差要 6 到 7 秒，而默认的 3 秒无进展窗口会把正在收敛的目标取消掉。

这是调这组参数的正确方法：先量出机器人在终点旋转指令下的<strong>实际</strong>角速度，再算出收掉典型偏航误差需要多久，然后把窗口设得比它宽。凭感觉往大调只会让真正卡住的情况也拖很久才被发现。

## 启动时序

`Driver(CMD_INIT)` 依次做六件事：

1. 解析选定的 Atlas 提供方；
2. 解析并实例化部署自有的 Nav2 YAML（替换占位符）；
3. 按需启动点云到 LaserScan 的适配器；
4. 启动 Nav2 并等待 `navigate_to_pose` 动作服务器；
5. 连上 Nav2 的 `speed_limit` 订阅端；
6. 暴露导航、状态、取消与调速能力。

必需的提供方缺失时返回 `deferred`；配置非法或者 Nav2 起不来返回 `error`，同时清理掉所有已经拉起的子进程。

## 定位常见问题

**启动时 `action_wait_s` 超时。** 真机上 45 秒常常不够，现有部署普遍用 80 到 90。但先确认不是 Nav2 自己起不来：日志里会有对应节点的报错，盲目调大只是推迟失败。

**目标在快到终点时被取消。** 看守卫日志判断是哪一道。多数是 `guard_no_progress_s` 对这台底盘太紧，按上面那段的方法量一遍再调。

**机器人贴着墙走或者离墙太远。** 调 `inflation_radius` 和 `cost_scaling_factor`，不要改足迹。足迹来自 Soma，改它会让系统里其他依赖机器人尺寸的部分跟着错。

**改了参数没有任何反应。** 确认那一节对应的插件确实被选中，以及改的是不是被 `velocity_smoother` 或最终速度守卫在更下游重新限制掉了。

**接入实体机器人时不想让它动。** 把 `velocity_output_topic` 指向 `/robonix/nomotion/cmd_vel`，整条链路照常跑，只是没有人订阅那个话题。


## 自然语言导航（VLN）与多命令源仲裁

本页前面的内容围绕目标式导航服务：消费方给出地图坐标系中的目标点，由 Nav2 规划并发布速度。另一类导航把自然语言指令直接变成底盘运动，这里称为视觉语言导航（Vision-Language Navigation，VLN）。社区将这项能力拆成两个独立维护的外部软件包：

| 软件包 | 仓库 | 类型 | 职责 |
| --- | --- | --- | --- |
| `robonix.skill.agilex.ranger_mini_v3.lightnav` | [`syswonder/skill-agilex-ranger-lightnav-rbnx`](https://github.com/syswonder/skill-agilex-ranger-lightnav-rbnx) | 技能（Skill） | 把一句自然语言指令交给远程 LightNav-0 策略，并输出经本地安全门控的底盘速度 |
| `robonix.service.chassis_arbiter` | [`syswonder/skill-chassis-arbiter-rbnx`](https://github.com/syswonder/skill-chassis-arbiter-rbnx) | 服务（Service） | 把多个命令源汇聚到唯一输出话题，按先到先得租约仲裁命令所有权 |

LightNav-0 模型本身不在技能仓库中，而是以 `lightnav-serve` 的形式运行在另一台算力主机上；模型服务的构建与启动步骤见技能仓库的 [`docs/MODEL_SERVER.md`](https://github.com/syswonder/skill-agilex-ranger-lightnav-rbnx/blob/main/docs/MODEL_SERVER.md)。两个仓库都是主仓库之外的外部软件包，部署清单中用 `url:` 与 `branch: main` 引用，登记规则见[主仓库内置包与软件包目录](../integration-guide/package-catalog.md)。

### 接入 LightNav 技能

前置条件：部署中已有底盘与 RGB-D 相机原语；机器人能接收 `/cmd_vel` 并已配置安全急停；`lightnav-serve` 已在算力主机上运行并可从机器人访问。

```yaml
skill:
  - name: lightnav_navigation
    url: https://github.com/syswonder/skill-agilex-ranger-lightnav-rbnx
    branch: main
    config:
      mode: dry-run
      source_pipeline: true
      rgb_topic: /camera/color/image_raw
      depth_topic: /camera/depth/image_raw
      server_url: ws://MODEL_HOST:8051
      safety_gate_enabled: true
      lidar_guard_enabled: false
```

`MODEL_HOST` 是运行 `lightnav-serve` 的算力主机地址；`rgb_topic` 与 `depth_topic` 要改成部署中相机原语实际发布的话题。技能完整字段见仓库的 [`config.spec`](https://github.com/syswonder/skill-agilex-ranger-lightnav-rbnx/blob/main/config.spec) 与 [`config/lightnav_navigation.yaml`](https://github.com/syswonder/skill-agilex-ranger-lightnav-rbnx/blob/main/config/lightnav_navigation.yaml)。

| 字段 | 默认值 | 含义 |
| --- | --- | --- |
| `mode` | `dry-run` | `dry-run` 不创建任何速度发布者，底盘守卫不启动，状态话题照常更新；确认链路与状态后再改为 `live` |
| `source_pipeline` | `true` | 必须为 `true`，运行技能仓库 `vendor/` 中的上游 `vln_client` 与 `vln_mpc` |
| `server_url` | `ws://127.0.0.1:8051` | 默认连接本机。远程部署时填写机器人可访问的 `ws://HOST:PORT` 或 `wss://HOST:PORT` 根地址，不带路径、凭据、查询参数或片段 |
| `require_instruction` | `true` | 启动后保持空闲：没有指令时不向模型发请求、底盘速度为零，状态为 `awaiting-instruction` |
| `safety_gate_enabled` | `true` | 深度近障碍门控开关；开启时 `depth_topic` 必须有效 |
| `safety_gate_stop_m` / `safety_gate_release_m` | `0.30` / `0.50` | 前方深度带内出现近于停止距离的表面即输出零速并报 `blocked`，清空到释放距离后恢复 |
| `lidar_guard_enabled` | `false` | 三维点云势场守卫：按斥力压低前进速度并修正航向，不会绕障 |
| `selected_source` | `vln` | 命令源互斥选择，可选 `vln` 或 `nav` |
| `selected_output_topic` / `guard_input_topic` / `guard_output_topic` | `/cmd_vel_nav` / `/cmd_vel_nav` / `/cmd_vel` | 命令源多路复用的输出、底盘守卫的输入与输出；`selected_output_topic` 必须与 `guard_input_topic` 保持一致 |
| `guard_max_vx_mps` / `guard_max_wz_rps` | `0.25` / `0.40` | 底盘守卫限速 |
| `guard_min_turn_radius_m` | `0.81` | Ranger Mini V3 最小转弯半径；低于该半径时底盘会丢弃 `linear.x`，守卫负责钳制转角 |

技能的调用入口是能力约定 `robonix/skill/lightnav/task`（MCP），用 `operation` 区分三种操作：

- `set` 与 `instruction`：替换当前指令并阻塞到任务结束（`finished` 或 `stopped`）或超过 `set_block_timeout_s`（默认 `900` 秒）。一个计划节点因此对应一次完整导航，不会在每次控制周期重复下发；
- `get`：只读当前 `running`、`status` 与 `detail`，不向模型发请求；
- `stop`：终止当前任务并清空计划；停止后再次 `set` 同一条指令会重新开始。

指令要写成带到达目标的任务句（例如 `Go to the chair and stop.`）。LightNav-0 按句子判断是否已经到达，没有终点的指令可能在任意一帧被判为完成。技能状态包括 `awaiting-instruction`、`running`、`finished`、`stopped` 与 `blocked`。指令通过 `robonix/skill/lightnav/task` 的 `set` 下发；ROS 话题调试脚本入口与状态话题见仓库的 [`docs/USAGE.md`](https://github.com/syswonder/skill-agilex-ranger-lightnav-rbnx/blob/main/docs/USAGE.md)。

三道安全门控都独立于模型，按配置生效：

- **深度近障碍门控**：默认启用 `safety_gate_require_depth: true`。此时深度帧缺失、过期或有效像素不足都按 `blocked` 停车，不会因为拿不到深度就继续前进；
- **雷达势场守卫**：只做减速与航向修正，不改变目标，也不提供路径规划或绕障；
- **底盘守卫**：`mode: live` 时始终启用，执行限速、限加速度、只前进、指令超时归零与转弯半径钳制。

已知限制：技能不做自主避障或路径规划，也不支持倒车；模型服务不可达时自动停车，连续失败达到 `fault_after_failures`（默认 `3`）后清空当前计划。

### 让 Nav2 与 VLN 共用底盘

两个导航源不能同时直接写 `/cmd_vel`。`chassis_arbiter` 作为唯一输出写入者，每个命令源只写自己的请求话题：

```yaml
service:
  - name: chassis_arbiter
    url: https://github.com/syswonder/skill-chassis-arbiter-rbnx
    branch: main
    config:
      output_topic: /cmd_vel
      sources:
        nav2: /chassis/request/nav2
        vln: /chassis/request/vln
      owner_timeout_s: 0.5
      publish_hz: 50.0
      zero_epsilon: 0.005
```

同时把两个命令源的速度输出改到各自的请求话题：

- 导航服务：在 `config` 中设置 `velocity_output_topic: /chassis/request/nav2`；
- LightNav 技能：把 `selected_output_topic` 与 `guard_input_topic` 设为同一个技能私有话题（例如 `/ranger/vln/selected_cmd_vel`，避开导航服务默认使用的 `/cmd_vel_nav`），并设置 `guard_output_topic: /chassis/request/vln`。

`sources` 可以写成上例的映射，也可以写成 `{name, topic}` 列表；留空时按 `request_prefix`（默认 `/chassis/request/`）自动发现话题，话题后缀即源名。配置了 `sources` 后只订阅列出的请求话题，前缀下的其他话题会被忽略。完整字段见仓库的 [`config.spec`](https://github.com/syswonder/skill-chassis-arbiter-rbnx/blob/main/config.spec)。

| 字段 | 默认值 | 含义 |
| --- | --- | --- |
| `output_topic` | `/cmd_vel` | 仲裁器唯一写入的输出话题 |
| `sources` | `{}`（自动发现） | 源名到请求话题的映射或列表；配置后仅订阅这些话题 |
| `request_prefix` | `/chassis/request/` | 仅 `sources` 为空时用于自动发现的话题前缀 |
| `owner_timeout_s` | `0.5` | 所有者无有效非零命令超过该时间后释放租约并归零 |
| `publish_hz` | `50.0` | 输出话题发布频率 |
| `zero_epsilon` | `0.005` | 当 `vx` 和 `wz` 的绝对值都不超过阈值时，命令不能取得或续订租约。仲裁器仍原样转发当前所有者的这两个分量，不会将微小速度自动归零 |
| `discovery_interval_s` | `1.0` | 自动发现模式下的重新扫描间隔 |

仲裁规则：

1. 空闲时，第一个发出有效运动命令的源获得所有权。两个分量都必须是有限值，且至少一个分量的绝对值超过 `zero_epsilon`；
2. 持有期间只转发所有者的命令，其他源的命令被丢弃且不排队；
3. 需要停车时，所有者应将 `vx` 和 `wz` 都设为 `0`。这条命令会被转发，但不会刷新租约；
4. 所有者超过 `owner_timeout_s` 没有发送有效运动命令时，仲裁器在下一次输出时释放租约并归零，之后首个有效运动命令取得控制权；
5. 非有限值（`NaN`、`inf`）始终丢弃。

仲裁器没有优先级或抢占机制，也不校验速度幅值，限速由各命令源或底盘守卫负责；它只转发 `geometry_msgs/Twist` 的 `linear.x` 与 `angular.z`，不转发 `linear.y`。通过能力约定 `robonix/service/chassis_arbiter/status`（MCP）可以读取当前 `owner`、`owner_nonzero_age_s`、`latest`、各源 `dropped` 与 `accepted` 计数、`transitions`、`last_release` 以及生效的 `config`，其中 `owner` 为 `null` 表示当前空闲并输出零速。使用说明见仓库的 [`docs/USAGE.md`](https://github.com/syswonder/skill-chassis-arbiter-rbnx/blob/main/docs/USAGE.md)。

## 参考

本页涉及的上游系统出处：

- Nav2 论文：Macenski S, Martín F, White R, Clavero J G。[The Marathon 2: A Navigation System](https://doi.org/10.1109/IROS45743.2020.9341207)。*IEEE/RSJ IROS*, 2020。
- Nav2 代码与文档：[ros-navigation/navigation2](https://github.com/ros-navigation/navigation2)，参数说明见 [docs.nav2.org](https://docs.nav2.org/)。
- 行为树引擎：[BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP)。
