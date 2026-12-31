# 选题 9 · 视觉、惯性与深度融合的 6DoF 跟踪

本目录包含视觉和深度故障注入实验、公共运行器、评测脚本以及基线补充材料。请先阅读[环境与数据准备](SETUP.md)。以下路径均以本目录为起点。A 的正式基线、D 和 E 位于仓库根目录的 `experiments/` 下。

| 模块 | 实验入口 | 数据与说明 |
|---|---|---|
| A 基线 | [正式实验](../experiments/A_baselines/README.md) | [基线结果](../results/A/) · [B/C 组提供的补充材料](A_support.md) |
| B 视觉退化 | [视觉故障注入](experiments/B_visual_degradation/README.md) | [实验与评测说明](B_visual.md) · [结果](results/B/) |
| C 深度退化 | [深度故障注入](experiments/C_depth_degradation/README.md) | [实验与评测说明](C_depth.md) · [结果](results/C/) |
| D 惯性预测 | [短时位姿预测](../experiments/D_inertial_outage/README.md) | [结果](../results/D/) |
| E 降级恢复 | [质量监控和策略回放](../experiments/E_adaptive_recovery/README.md) | [联调结果](../results/E/a_d_offline/) |

B、C 共用 [运行脚本](scripts/)、[故障注入工具](experiments/corrupt_common.py) 和 [检查脚本](experiments/T7_audit/)。A 的正式基线与 B、C 的故障实验使用不同的序列和时间窗。比较误差与覆盖率时，请以各实验的组内对照为准。
