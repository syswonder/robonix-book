# 服务

服务（Service）是**场景级算法或能力**，包括建图、导航、语音、声纹和记忆等。Robonix 为每个服务域提供默认参考软件包，部署方可以整包替换或扩展。能力约定、软件包清单和实现注册是三层信息；具体传输和运行时状态以各服务页为准。

默认参考实现均已内置在 Robonix 主仓库的 `services/` 目录（部署清单通过 `path: ${ROBONIX_SOURCE_PATH}/services/<name>` 引入）；若部署方需使用自定义或外部仓库，仍可通过 `url:` 引入并用 [`rbnx update`](../../integration-guide/build-and-codegen.md#7-更新远端软件包) 同步。

| 域 | 覆盖 | 能力约定数 | 默认参考实现 | 维护者 | 文档参考 |
|----|------|--------|---------|------|---------|
| [空间地图](map.md) | 同步定位与建图（SLAM）输出、地图生命周期与持久化管理 | 15 | `services/mapping`（室外：`services/mapping_outdoor` / `localization_outdoor`） | `wheatfox` | [package_manifest](https://github.com/syswonder/robonix/blob/dev/services/mapping/package_manifest.yaml) · [实现注册](https://github.com/syswonder/robonix/blob/dev/services/mapping/src/mapping_rbnx/atlas_bridge.py) |
| [导航](navigation.md) | 目标式导航与动态限速：下发目标、查状态、取消、调速 | 8 | `services/navigation`（室外：`services/navigation_outdoor`） | `wheatfox` | [package_manifest](https://github.com/syswonder/robonix/blob/dev/services/navigation/package_manifest.yaml) · [实现注册](https://github.com/syswonder/robonix/blob/dev/services/navigation/nav2_wrapper/atlas_bridge.py) |
| [语音](speech.md) | 自动语音识别、语音合成、唤醒词；`dialog` 当前实现不可用 | 9 | `services/speech` | [@kaileliu](https://github.com/kaileliu) | [package_manifest](https://github.com/syswonder/robonix/blob/dev/services/speech/package_manifest.yaml) · [能力约定](https://github.com/syswonder/robonix/tree/dev/capabilities/service/speech) |
| [声纹](voiceprint.md) | 注册、识别、列举、删除与生命周期 | 5 | `services/voiceprint` | [@kaileliu](https://github.com/kaileliu) | [package_manifest](https://github.com/syswonder/robonix/blob/dev/services/voiceprint/package_manifest.yaml) · [能力约定](https://github.com/syswonder/robonix/tree/dev/capabilities/service/voiceprint) |
| [记忆](memory.md) | 长期记忆的检索、写入、压缩归纳与生命周期 | 7 | `services/memory` | [@ohhhHwH](https://github.com/ohhhHwH) | [package_manifest](https://github.com/syswonder/robonix/blob/dev/services/memory/package_manifest.yaml) · [能力约定](https://github.com/syswonder/robonix/tree/dev/capabilities/service/memory) |
| [结果验证](verifier.md) | 对已成功完成的能力调用执行独立结果检查 | 1 | `services/verifier/{scene_verifier,vlm_verifier}` | Robonix contributors | [能力约定](https://github.com/syswonder/robonix/blob/dev/capabilities/service/verifier/verify.v1.toml) · [IDL](https://github.com/syswonder/robonix/blob/dev/capabilities/lib/verifier/srv/Verify.srv) |

表中按命名空间统计[标准能力约定](../../reference/contracts.md)，包括兼容旧软件包的 Driver。某次部署实际提供的接口以 Atlas 注册信息为准。室外部署还可使用 `localization`（3 条）、`map_outdoor`（6 条）和 `navigation_outdoor`（12 条），见[服务能力约定](../../reference/contracts.md#service)。

> [场景理解](../system/scene.md) 属于系统组件，不在 `robonix/service/*` 能力域；默认实现位于 Robonix 仓库的 [`system/scene`](https://github.com/syswonder/robonix/tree/dev/system/scene)。

> 其他主仓库内置服务：`services/client_gateway`（图形客户端网关）、`services/arm_manipulation`（机械臂运动规划）、`services/grasp_planning`（抓取位姿规划）、`services/mapping_outdoor` / `services/localization_outdoor` / `services/navigation_outdoor`（室外 GNSS 路网建图定位与导航）。
