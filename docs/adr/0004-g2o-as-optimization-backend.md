---
Status: accepted
---

# g2o 作为优化后端（LM），后期自研替换

位姿与地图点优化统一走 g2o 的 LM 求解器（PnP、motion-only BA、Local BA），通过优化器抽象接口隔离上层。选择 g2o 而非 Ceres 或直接自研，是因为 g2o 的图优化范式与 SLAM 位姿图天然契合、SLAM 边（SE3 顶点、重投影边）齐全，且社区大量 SLAM 先例可对拍。

**Considered Options**: Ceres（自动微分友好、API 现代，但 SLAM 位姿图边需自行组装、先例少于 g2o）、直接自研 LM（符合最终目标，但初期风险最高）、g2o（先例多、边齐全）。

**Consequences**: 依赖 g2o 的顶点/边模型；后期自研 LM 时只需实现 `Optimizer` 抽象接口的同一组方法（PnP / MotionOnlyBA / LocalBA / PoseGraph），不改上层调用。
