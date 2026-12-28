# FA71 归档索引

- REPORT.md 为阶段结论及停止依据。
- THEORY_REVIEW.md 和 REFERENCE_DESIGN_REVIEW.md 为理论与参考源码。
- PRODUCTION_COVARIANCE_AUDIT.md 与 ESKF_COVARIANCE_AUDIT.md 为实际实现及分账。
- REPRO.md 为构建、回放、数值检查和验证命令。
- EQUALITY.csv、NUMERICAL_CHECKS.json、numeric_check.log、regression.log 为无扰动和数值回归。
- WINDOW_BUDGET.csv、SOURCE_BUDGET.csv、PROP_COMPONENT_SUMMARY.csv、NDT_REFERENCE_SUMMARY.csv、NEES_SUMMARY.csv 为窗口汇总。
- PARKING_COMPARISON.csv、START_STOP_COMPARISON.csv、FULL_COMPARISON.csv、AUTO_STOP_START.csv、WINDOW_LAG_COMPARISON.csv 继承 FA70 同一基线评分。
- ESKF_STATES.csv、ESKF_PROPAGATION_BUDGET.csv、ESKF_UPDATES.csv、PRODUCTION_EVENTS.csv、PROD_UPDATE_DETAILS.csv、NDT_DETAILS.csv 为逐事件账本。
- 各包 *_eskf.bin、*_prod.bin 为完整矩阵。*.cdr、*.ledger、*.npz 或解析输出用于回调与正式输出核验。
- COUNTERFACTUAL.csv、ENTRY_STATE_CHECK.csv、COUNTERFACTUAL_ENTRY.csv 为诊断性反事实。
- FA71_*.mcap、FA71_*.xml、plots/ 为可视化。带 _windows 的 MCAP 为重点窗口。
- VISUAL_VALIDATION.json、ROS_DECODE_CHECK.json 为文件检查。
- SHA256SUMS 为归档校验清单。

完整大文件位于 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA71_20261228`。本目录保留报告、汇总与离线复现工具。
