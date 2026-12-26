---
id: home
slug: /
title: Robonix 文档
---

# Robonix 文档

Robonix 是面向具身智能机器人的操作系统运行时。它把本体驱动、感知与导航服务、可复用技能和模型规划连接成一套可发现、可组合、可观测的系统，使同一套接口与能力能够部署到不同机器人上。

本文档覆盖首次上手、图形化管理、AI 编程助手技能开发、真实机器人接入与标准接口查询。第一次使用时，建议先从「快速上手」或「Robonix Console」开始。

## 从这里开始

<div class="task-grid">
  <a class="task-card" href="/getting-started/quickstart">
    <span class="task-card__eyebrow">第一次使用</span>
    <span class="task-card__title">快速上手</span>
    <span class="task-card__description">4 步一键安装 Robonix、启动仿真环境，并用电脑、手机或 Android 客户端下发第一条任务。</span>
  </a>
  <a class="task-card" href="/getting-started/hub-console">
    <span class="task-card__eyebrow">可视化运维</span>
    <span class="task-card__title">Robonix Console</span>
    <span class="task-card__description">通过浏览器完成整机配置、软件包安装、日志查看、版本对比回滚与配置备份。</span>
  </a>
  <a class="task-card" href="/getting-started/ai-agent-ide">
    <span class="task-card__eyebrow">AI 协同开发</span>
    <span class="task-card__title">AI 编程助手对接</span>
    <span class="task-card__description">在 DeepSeek Harness（CLI 与桌面端）及 Codex / Claude Code / Antigravity / Qoder / Trae / Cursor 中编写并调试机器人技能。</span>
  </a>
  <a class="task-card" href="/integration-guide/vendor-onboarding">
    <span class="task-card__eyebrow">机器人集成</span>
    <span class="task-card__title">接入新本体</span>
    <span class="task-card__description">创建机器人部署仓库（Robot Deployment），接入底盘、相机、雷达等原语，完成建图与导航验收。</span>
  </a>
  <a class="task-card" href="/developer-guide">
    <span class="task-card__eyebrow">能力开发</span>
    <span class="task-card__title">开发软件包</span>
    <span class="task-card__description">从可运行模板开始，开发原语、服务或技能，并通过能力约定（Contract）暴露标准接口。</span>
  </a>
  <a class="task-card" href="/interface-catalog">
    <span class="task-card__eyebrow">接口查询</span>
    <span class="task-card__title">查标准能力与数据结构</span>
    <span class="task-card__description">按原语、服务和系统查询能力约定、传输模式、ROS 接口定义语言（IDL）与运行时职责。</span>
  </a>
</div>

## 深入了解

- [环境安装与镜像](getting-started/installation.md)：Ubuntu 与 NVIDIA Jetson JetPack 配置、预构建镜像机制与手动安装步骤。
- [系统组件](architecture/components.md)：了解用户输入、模型规划、任务执行、本体状态和环境状态如何协作。
- [运行时通信](architecture/runtime-communication.md)：了解能力如何注册、发现，以及 ROS 2、gRPC 和模型上下文协议（MCP）各自承担什么通信任务。
- [软件包目录](integration-guide/package-catalog.md)：浏览或发布可复用的原语、服务、技能和机器人部署仓库。
- [参与维护](contributing/documentation.md)：在本地预览、检查并提交文档修改。
