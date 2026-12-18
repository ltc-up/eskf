# FA4: NDT局部表面配准资格修复

FA4 在独立分支 `codex/fa4-ndt-surface-qualification`、FA3 提交 `c7179bc` 上继续研究。生产源码、默认参数、原始 bag、地图文件和 ESKF 观测模型均未修改。完整计划、逐帧结果、优化轨迹、GT 配对诊断及散列归档位于：

[`phase_fa4_ndt_surface_2026-12-14`](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa4_ndt_surface_2026-12-14/REPORT.md>)。

## 结论

- FA3 H2 的历史失败被其代码中的支持硬门混杂：Seed 有支持的任一 Source 点丢失 DIRECT7 关联，就把整个完整代价改成 `inf`，尽管模型另有有限 outlier 代价。P0 复算显示，七帧的 NDT 终点和同 Header GT 终点全被这条硬门拒绝；沿 14 条 Seed→终点路径，首次支持丢失发生在 1%–20%。因此 FA3 H2-A 属于 `ENGINEERING_INVALID`，不能否定 H2 几何方向。
- H2-B 移除硬门后可接受并降低完整动态目标，但七帧最终均未满足收敛规则。H2-C 的有界 Geman–McClure 与 H2-D 的九档回溯也没有获得合法收敛；D 虽在五帧接受过小于 1 的回溯步长，最终仍有六帧外层目标不再下降，一帧触及外层刷新上限。H2-B/C/D 的精度证据仍为 `INSUFFICIENT_EVIDENCE`。
- 七帧门要求 7/7 合法收敛，实际为 0/7，故不扩展 E1 69 帧、T8 89 帧、独立连续弯或缺失数据。未运行的 G0/G1 普通 ICP 对照不能用于声称 Gaussian 软权重有独立收益。
- 预注册的两个动态梯度检查中，Seed 处冻结权重梯度与完整动态目标数值梯度方向余弦为 0.997 和 0.992，六个扰动轴关联身份均不变。当前结果不是 Seed 处 Jacobian 符号错误；后续外层停滞与动态权重/关联更新一致性有关。
- 同一物理 `yas_north_0911.pcd` 原始地图（manifest SHA-256 `7d34abe…e6d054`）与冻结地图确认一致。LocalMapManager 在全局图加载时应用 0.8 m PCL VoxelGrid，随后构造局部 ROI；NDT Gaussian 使用 1.5 m 体素。冻结 ROI 的同坐标原始密度高约 37.6–38.7 倍，可靠面片数也增加，但同时多层歧义增多。两个同图高密度 H2-D 对齐均到达刷新上限，所以地图表达确实丢失细节，但其精度收益尚未证明。
- H1 完整 `s·G` 保留表面极值的普遍主张仍被 FA3 的 8 cm 离面极值反例否定。FA4 未继续开发 H1。
- FA3 空间删块影响预测的符号复核通过。21 个删块重配准幅值的 Spearman 为 0.706，方向余弦中位数为 0.548。它是局部敏感性代理，不是经过噪声和跨窗标定的协方差。

## 逐帧与停止状态

完整 N0、N1、N2、H1-L、H1-T、H2-A/B/C/D 的逐帧对照、每轮目标、梯度、有效支持和回溯尝试由结构化结果生成，见外置归档 `candidate_comparison.csv` 和 `results/h2_ablation.json`。N2/H1-T 使用 BFGS 曲率近似，并非解析 Hessian 对照；原生 CPU NDT 的 More–Thuente 反复搜索循环受默认关闭的 `use_line_search` 开关控制。状态码不能与有效物理收敛混为一谈。

下一步若继续，只应先为声明的动态责任权重目标推导具单调下降保证的外层更新（含权重导数或合法 majorizer），并在现有七帧重新完成资格门。当前不得将未收敛终点计作精度收益；不开展 CUDA、生产接入或 ESKF R/P 修改。
