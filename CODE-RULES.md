---
schema: 1
language: cpp
updated: 2026-11-29
---

# 代码约束规则

## 1. 总则

- 可读性优先于聪明的写法。
- 显式优于隐式：接口、单位、坐标系、所有权必须写清楚，不留猜测空间。
- 改动要小，一次只解决一个问题，提交信息说明做了什么。
- 每个模块先定抽象接口再写实现；接口变更必须同步更新调用方与单测。

## 2. 文件与目录

- R-001 · MUST · 新的源码文件放在 src/ 下，按模块分目录（camera / features / map / mapping / tracking / optimization / io / system / utils），不要堆在仓库根。
- R-002 · MUST · 测试文件放在 test/ 下。模块的主测试文件命名 test_<module>.cpp；单文件超 R-012 上限时按子主题拆成 test_<module>_<subtopic>.cpp（如 test_system_trajectory.cpp、test_local_mapper_failures.cpp），子主题名说明该文件测什么。多个测试文件共用的构造助手抽到 <module>_fixture.h，放 `sfc_slam::test` 命名空间，不产生目标文件。
- R-003 · MUST · 每个模块一个目录，头文件与实现文件同目录；模块对外只暴露抽象接口头文件，实现细节用内部命名空间或 pimpl 隔离。
- R-004 · MUST · 第三方依赖统一用 vcpkg manifest（vcpkg.json）声明，不向仓库提交 vendor 源码。
- R-005 · SHOULD · 顶层只保留 src / test / config / docs / tools 几类目录。`tools/` 放不进入任何库的独立可执行工具源码（如 `tools/evaluate_trajectory.cpp` → `sfc_evaluate`），它们不属于某个模块、也不该被模块反向依赖；新增其它平行目录要说明理由。

## 3. 命名

- R-006 · MUST · 类与结构体使用 PascalCase。
- R-007 · MUST · 函数与成员函数使用 camelCase。
- R-008 · MUST · 常量与枚举值使用 `k` 前缀加 PascalCase（如 `kDescriptorBytes`、`kVersion`、`kTracked`），与全仓库既有代码一致；宏沿用第三方约定（`CV_8U` 等不改造）。
- R-009 · MUST · 非静态成员变量以 m 前缀加 camelCase（如 mMapPoints），静态成员以 s 前缀。
- R-010 · MUST · 命名空间统一为 sfc_slam，子模块为 sfc_slam::camera、sfc_slam::features 等。
- R-011 · MUST · 头文件用 #pragma once 做包含保护。

## 4. 单文件规模上限

- R-012 · MUST · 单个源文件不超过 400 行，超出就按职责拆分。
- R-013 · MUST · 单个函数不超过 60 行，嵌套不超过 4 层。
- R-014 · SHOULD · 单个函数参数不超过 5 个，超出用结构体或配置对象封装。

## 5. 注释与文档

- R-015 · MUST · 对外公共接口（抽象类纯虚函数、模块头文件）写 Doxygen 风格注释，说明用途、参数与返回值。
- R-016 · SHOULD · 涉及数学公式或数值算法的代码（LM、BA、雅可比、SE3 运算）在旁注释推导来源或参考文献。
- R-017 · MAY · 复杂分支前写一行「为什么」，而不是复述代码做了什么。

## 6. 错误处理与日志

- R-018 · MUST · 统一用 spdlog 记录日志并按等级输出（trace/debug/info/warn/error），禁止直接 printf / std::cout 打印运行信息。
- R-019 · MUST · 不吞掉异常，捕获后至少记录一次，并保留原始错误上下文。
- R-020 · MUST · 对外函数失败时返回带原因的错误（错误码或 std::expected），不返回裸 bool 掩盖失败原因。

## 7. 并发与死锁

- R-021 · MUST · 共享状态（Map / KeyFrame / MapPoint）用 mutex 保护，持锁顺序固定为 Map → KeyFrame → MapPoint，禁止反向获取。
- R-022 · MUST · 用 std::lock_guard / std::unique_lock 管理锁生命周期，禁止手写 lock/unlock 配对。
- R-023 · MUST · 锁粒度尽量小，持锁期间不做耗时计算（特征提取、优化、IO）。

## 8. 自测与验证

- R-024 · MUST · 每个模块配套 GoogleTest 单测，提交前运行 ctest 并确保全部通过。
- R-025 · SHOULD · 新增行为先写一个会失败的测试，再让它通过。
- R-026 · MUST · 几何与数值模块（SE3/SO3、相机投影、优化求解）必须有数值对拍测试（对拍 Eigen 解析雅可比或已知真值）。
- R-027 · SHOULD · 端到端集成测试用 TUM RGB-D 数据集，记录 ATE 与 RPE 指标并写入结果文件。

## 9. 冻结清单

```yaml
frozen: []
```

## 变更记录

- 2026-11-29 v1 · 初始生成（探测到 cpp · 从零搭建 C++ VSLAM 项目骨架）
- 2026-11-29 v2 · R-001 改文本｜P7.1 新增 src/mapping 模块（三角化与局部建图），此前清单里没有它，按 R-001 的模块白名单补齐，否则新目录会被判为违规。
- 2026-11-29 v3 · R-005 改文本｜P8.2 新增 tools/evaluate_trajectory.cpp（评测工具，不属任何模块），把 tools/ 纳入白名单并定义其职责
- 2026-11-29 v4 · R-008 改文本｜R-008 原写「常量、枚举值与宏使用全大写加下划线」，但实测 src 内项目自有常量与枚举值 290 处全部是 k 前缀，47 处 UPPER_SNAKE 全是 OpenCV/Eigen 的宏；规则与实际相反，改规则向代码对齐。
- 2026-11-29 v5 · R-002 改文本｜P8.2 收尾按 R-012 拆出大量 test_<module>_<subtopic>.cpp 与 <module>_fixture.h，原 R-002 只允许 test_<module>.cpp，与实际结构冲突；把子主题拆分与 fixture 头的约定写进规则。
