# Phase FA2：原生 NDT 支持与连续表面研究

2026-12-12，本轮在独立分支 `codex/fa2-ndt-surface` 上执行。生产源码、地图、默认参数和 ESKF 观测模型未改动。完整输入清单、源码、逐帧结果和图表在外置归档 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/`。

## 结论

- 原生 NDT overlay 对 7 个 E1/T8 冻结哨兵复现合格：E1 平移终点最大差 0.521 mm，T8 与历史 Match 完全一致。
- FA1 无符号 UDF 的地图网格相位确实带来厘米级终点敏感性。三个 T8 哨兵的最大相位间 XY 距离为 4.15–10.15 cm。相位可改变个别帧相对 NDT 的横向收益，但不足以解释全部跨窗结果。
- FA1 Gaussian Patch 当前全局最近面片残差的主要失败机制是几何支持不足：不少 Source 点没有近距离表面对应，被推向 1–4 m 外的 Patch。32 中心近似与全圆盘精确查询在审计查询中一致，未发现它是错误收敛原因。
- 固定 1 m Welsch 显著抑制远距离 Patch 点，但四个 E1 哨兵的配准结果混合，不能修复整体错误盆地。
- H1 在保留原生 DIRECT7 Gaussian 响应的前提下，用可靠、有限局部表面几何调制响应。解析梯度有限差分和合成检查通过；真实 7 帧筛选中 6 帧以 L-BFGS 线搜索异常结束，仅 1 帧达到优化器成功状态。虽然部分横向误差有改善，不满足有效收敛门，不进入全量或工程验证。
- 原生 NDT 负 Hessian 的尺度处理方向信息和空间删块重配准能补充 fitness 诊断；全秩曲率仍与 0.11–0.47 m XY 误差并存。这些量不是已标定位姿协方差，不能接入 ESKF R。

## 实验状态

| 项目 | 分类 | 决策 |
|---|---|---|
| UDF 相位敏感性 | `VALID_POSITIVE` | 敏感性成立；跨窗因果解释 `INSUFFICIENT_EVIDENCE` |
| Patch 支持与远距离贡献审计 | `VALID_POSITIVE` | 支持不足是有证据的失败机制 |
| Patch 最近 32 中心查询近似 | `VALID_NEGATIVE` | 不是已证实的失败来源 |
| Patch Welsch 消融 | `INSUFFICIENT_EVIDENCE` | 结果混合，不做参数扫描 |
| 原生 NDT 复现 | `VALID_POSITIVE` | overlay 可用于本轮诊断 |
| H1 连续表面调制 | `INSUFFICIENT_EVIDENCE` | 停止全量验证、CUDA 与 ESKF 集成 |
| NDT 方向曲率/空间删块敏感性 | `VALID_POSITIVE`（局部信息） | 协方差解释 `INSUFFICIENT_EVIDENCE` |
| 全 E1/T8、损伤条件及独立窗口 | `NOT_RUN` | H1 未通过 Gate 2 |

完整结果、假设、限制和复现命令见外置归档 [REPORT.md](/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/REPORT.md)。研究源码位于 `research/adaptive_ndt_20261210/fa2/`。
