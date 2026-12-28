# FA74 交付索引

- [结论](REPORT.md)
- [物理假设](THEORY.md)
- [数学推导](MODEL_DERIVATION.md)
- [源码审计](SOURCE_AUDIT.md)
- [理论和源码参考](REFERENCE_REVIEW.md)
- [传感器能力](SENSOR_OBSERVABILITY.md)
- [模式交接](MODE_TRANSITION.md)
- [复现](REPRO.md)
- [清单](CHECKLIST.md)
- [构建及校验](BUILD_RECORD.md) · [数值核验](NUMERICAL.json) · [文件摘要](SHA256SUMS)
- [源码补丁](implementation.patch)

## 图与布局

![故障刹停起步](FA74_fault.png)

[正常全局](FA74_sim_closed_global.png) · [故障全局](FA74_fault_global.png) · [正常跨时刻](FA74_sim_closed_cross_time.png) · [故障跨时刻](FA74_fault_cross_time.png)

[正常布局](FA74_sim_closed.xml) · [正常平台布局](FA74_sim_closed_stop.xml) · [故障布局](FA74_fault.xml) · [故障停车布局](FA74_fault_stop.xml)

完整 MCAP、典型窗口 MCAP、全部 PNG、原始日志、录包和 SHA256 清单位于 /media/ltc/新加卷/autoeagle/eskf_data/experiments/FA74。

## 数据表

[停车](PARKING_COMPARISON.csv) · [跨时刻](CROSS_TIME_COMPARISON.csv) · [起步](START_STOP_COMPARISON.csv) · [高速](HIGH_SPEED_COMPARISON.csv) · [GT 资格](ORACLE_COMPARISON.csv) · [消融](ABLATION.csv) · [闭环](CLOSED_COMPARISON.csv) · [协方差](COVARIANCE.csv) · [事件分账](EVENT_BUDGET.csv) · [模式](MODE_TRANSITIONS.csv)
