# 原语

原语（Primitive）是低层设备抽象。一个原语软件包注册一个提供方，并把设备输入输出统一成 `robonix/primitive/*` 能力约定；同一个提供方可以管理多个系统设备句柄。原语只反馈设备自身的物理事实、接受低层控制或输入流，不承担导航、建图或场景理解等上层职责。

| 域 | 覆盖 | 能力约定数 |
|----|------|--------|
| [机械臂](arm.md) | 关节指令与反馈、笛卡尔目标和末端位姿 | 5 |
| [夹爪](gripper.md) | 能力边界查询、开口宽度定位、自适应夹紧、张开、停止与状态反馈 | 6 |
| [灵巧手](hand.md) | 手指级和轴级位置控制、状态以及速度与力矩上限 | 10 |
| [底盘](chassis.md) | 差速或全向底盘的速度控制与里程反馈 | 4 |
| [四足底盘](quadruped.md) | 有边界运动、连续速度输入、姿态和里程计 | 5 |
| [相机](camera.md) | RGB 与深度图像，流式与快照两种取图方式 | 7 |
| [激光雷达](lidar.md) | 2D 扫描与 3D 点云 | 4 |
| [惯性测量单元](imu.md) | 角速度、线加速度与姿态 | 2 |
| [音频](audio.md) | 麦克风采集、扬声器播放、设备选择与桥接发现 | 6 |
| [设备健康](health.md) | 设备健康快照与连续数据流 | 3 |
| [机器人描述](robot-description.md) | 机器人描述能力提供方的生命周期入口 | 1 |

表中 11 个域共有 53 条标准能力约定，不表示某个部署已经注册全部接口。字段和线协议结构以[自动生成的能力约定与 IDL 参考](../../reference/index.md)为准。

[室外定位使用的 GNSS](./gnss.md) 和 [九轴 IMU 航向](./imu.md#outdoor-heading) 单独列出，不计入上表的手册基线。

当前 Webots Tiago Lite 部署提供底盘、RGB-D 相机、2D 激光雷达和音频，不提供机械臂、IMU 或 3D 点云；机器人描述由模拟器已有的 `robot_state_publisher` 负责，健康原语由具体硬件部署提供。Webots 内置 primitive 位于 `robots/pal-tiago/deploy/webots/primitives/`。可跨机器人复用的共享原语统一沉淀在主仓库 `primitives/` 目录，例如 [ALSA 音频原语](https://github.com/syswonder/robonix/tree/dev/primitives/audio/alsa) 和 [客户端音频桥](https://github.com/syswonder/robonix/tree/dev/primitives/audio/client_bridge)。
