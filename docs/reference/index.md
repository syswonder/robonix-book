---
title: 生成说明
---

# 参考

本章收录以下参考资料：

- [能力约定参考](contracts.md) 与 [ROS IDL 参考](idl.md)：由 `rbnx docs` 从 `capabilities/` **自动生成**。这两页是能力约定与数据结构的权威来源；[接口目录](../interface-catalog/index.md) 解释用途、调用方式和组合关系，原始结构以这里为准。本网站使用的 Robonix 源码修订号记录在手册仓库根目录的 `ROBONIX_SOURCE_REVISION`。
- [RTDL 模型输出规范](rtdl.md)：Pilot 要求大模型每轮返回的 JSON 对象格式，以及配套的 JSON Schema，人工维护。
- [代码 API](api.md)：各 Rust crate / Python 包的 rustdoc / Sphinx 入口。

> 自动生成的两页（[能力约定参考](contracts.md) / [ROS IDL 参考](idl.md)）请勿手改，它们由 `rbnx docs` 生成。
