---
title: 惯性测量单元
---
<span id="imu-robonixprimitiveimu"></span>
# 惯性测量单元（IMU）

IMU 原语反馈惯性测量（角速度、线加速度、姿态），`topic_out` 数据面可供三维建图和状态估计使用，例如支持 IMU 与点云融合的建图提供方。`topic_out` 只规定单向输出流，不保证具体建图实现已经接入，也不绑定 ROS 2 或 gRPC 传输。

能力约定 TOML 在 `capabilities/primitive/imu/`，IDL 文件在 `capabilities/lib/common_interfaces/sensor_msgs/`。

新软件包省略 Driver 条目，由框架自动注册共享的 `robonix/lifecycle/driver`；显式选择共享 Driver 的行为相同。未实现生命周期回调时，框架记录警告并执行空操作。

:::warning[后向兼容：惯性测量单元命名空间 Driver]
`robonix/primitive/imu/driver`、`lifecycle/Driver` 和 `primitive/imu/driver.v1.toml` 只用于仍由软件包自行维护 Driver TOML 的旧实现。目前仍可使用，但计划迁移到共享 Driver；两种 Driver 不能同时注册。详见[生命周期兼容流程](../../integration-guide/packaging-spec.md#42-已有命名空间-driver-的兼容流程)。
:::

## 接口

| 能力约定 ID | 模式 | 载荷（IDL） | 能力约定 TOML |
|---|---|---|---|
| `robonix/primitive/imu/imu` | `topic_out` | [`sensor_msgs/Imu`](../../reference/idl.md#common-interfaces-sensor-msgs-msg-imu-msg) | `primitive/imu/imu.v1.toml` |

消费方（如建图服务）应通过 Atlas 按 `robonix/primitive/imu/imu` 能力约定和所需传输方式发现 IMU 数据面，不硬编码 `/livox/imu` 之类的话题名。

当前 Webots Tiago Lite 部署没有 IMU，Robonix 源码树也没有内置 IMU 提供方。接入硬件时需要实现并注册该能力约定，同时确认目标建图提供方明确支持 IMU 输入。

## 九轴 IMU 航向 {/* #outdoor-heading */}

[指南针能力约定](https://github.com/syswonder/robonix/blob/6a35780a0e27ed6c66a880754131053bc7290d7a/capabilities/primitive/imu/compass.v1.toml) 为带指南针的 IMU 定义了独立的 `topic_out` 能力 `robonix/primitive/imu/compass`，使用 [`imu/msg/CompassHeading`](https://github.com/syswonder/robonix/blob/6a35780a0e27ed6c66a880754131053bc7290d7a/capabilities/lib/imu/msg/CompassHeading.msg)。原有 `robonix/primitive/imu/imu` 仍传输姿态、角速度和线加速度。

| 字段 | 读取规则 |
| --- | --- |
| `header.stamp`、`header.frame_id` | 采样时间与 IMU 机体坐标系。换算车辆朝向还需要安装旋转。 |
| `reference` | `REFERENCE_UNKNOWN` 表示未知，`REFERENCE_DEVICE` 使用设备零点，`REFERENCE_MAGNETIC_NORTH` 和 `REFERENCE_TRUE_NORTH` 分别以磁北和真北为零。 |
| `heading_rad` | 范围为 `[-π, π)`，俯视逆时针为正。以北为零时，西为 `+π/2`。 |
| `variance_rad2` | 航向方差，单位为弧度平方。航向或方差不可用时，相应字段为 `NaN`。 |

指南针消费方通过 Atlas 发现 `robonix/primitive/imu/compass`，并在使用读数前检查时间戳、参考类型和坐标系。Ranger 示例中的 WIT 原语向 `/wit_10axis/compass` 发布设备参考航向（`REFERENCE_DEVICE`），航向方差为 `NaN`。需要地理航向的消费方须先确定设备零点与北向的关系。[WIT 指南针发布实现](https://github.com/syswonder/primitive-wit-imu-rbnx/blob/1f86384306d250cb75883e82a4820b5707a031c1/vendor/wit_ros2_imu/node.py#L180-L187)

Ranger 示例使用 `legacy` 定位，`imu.course_heading` 关闭。定位服务通过 `robonix/primitive/imu/` 下的 `imu`、`angular_velocity` 和 `status` 取得输入，示例话题分别是 `/wit_10axis/data`、`/wit_10axis/angular_velocity` 和 `/wit_10axis/status`。其中 `angular_velocity` 和 `status` 由 [WIT 软件包清单](https://github.com/syswonder/primitive-wit-imu-rbnx/blob/1f86384306d250cb75883e82a4820b5707a031c1/package_manifest.namespace-driver.yaml)提供。车体地图航向的配置和核对步骤见 [IMU 指南针和地图航向](../../components/scene.md#outdoor-compass)。
