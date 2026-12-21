---
title: 全球导航卫星系统（GNSS）
---

# 全球导航卫星系统（GNSS）

本页对应 [Robonix 提交 `dd8a23bd`](https://github.com/syswonder/robonix/tree/dd8a23bd8d43386b12e7e2d0d62e5e67c3d88368/capabilities/primitive/gnss)。升级时，G70 原语、建图和定位服务须使用同一版中央消息定义，并重新生成绑定。下表的话题来自 Ranger 的定位运行配置，其他部署通过 Atlas 查找同一提供方的能力。

| 能力约定 ID（`topic_out`） | ROS 2 消息 | Ranger 话题 | 含义 |
| --- | --- | --- | --- |
| `robonix/primitive/gnss/fix` | `sensor_msgs/msg/NavSatFix` | `/gps/fix` | 天线在 WGS 84 坐标系中的位置。无解时状态为 `STATUS_NO_FIX`，坐标为 `NaN`。 |
| `robonix/primitive/gnss/velocity` | `geometry_msgs/msg/TwistStamped` | `/gps/velocity` | `gnss_enu` 中的水平地速，`twist.linear.x` 向东、`y` 向北，单位为米每秒。缺少新样本时速度未知，不能按零速处理。 |
| `robonix/primitive/gnss/rtk_status` | `gnss/msg/GnssStatus` | `/gps/rtk_status` | 接收机解状态、样本关联、差分流和链路状态。 |

## 判断定位数据是否可用

- `header.stamp` 是状态发布时间。定位数据的时效要分别检查 `fix_age_s` 和 `velocity_age_s`。接收机没有定位解时仍会发布状态。
- 以 [`GnssStatus.msg`](https://github.com/syswonder/robonix/blob/dd8a23bd8d43386b12e7e2d0d62e5e67c3d88368/capabilities/lib/gnss/msg/GnssStatus.msg) 的 `state` 判断解质量。实时动态差分定位（RTK）的固定解为 `STATE_RTK_FIXED`，浮点解为 `STATE_RTK_FLOAT`。`receiver_quality` 供诊断，两者的枚举值不同。
- 在 `fix_stamp_valid` 和 `velocity_stamp_valid` 为真时分别读取 `fix_stamp` 和 `velocity_stamp`。用 `velocity_matches_fix` 判断是否同一历元。`speed_accuracy_mps` 为接收机报告的水平测速精度，未知时为 `NaN`。
- `correction_age_s` 表示原语上次收到差分数据距今的秒数，`corrections_fresh` 表示差分流是否新鲜。`differential_age_s` 来自接收机报告，不能用来替代前者。

[室外建图](../../components/scene.md#outdoor-navigation)读取位置与状态。`base_link` 采集还需要定位服务的车体位姿。定位服务同时读取地速和 [IMU 数据](./imu.md#outdoor-heading)，将天线位置转换到车体参考点。
