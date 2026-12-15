# Phase FA7-R：运动学契约、空间重复性与UDF局部方向

基于 FA7 commit `6129530`，研究分支 `codex/fa7r-motion-udf-audit`。本轮没有改生产定位、ESKF、NDT默认配置、地图或原始bag；SIM-1 motion A/B已用正确仿真杆臂复算。

## 结论

1. **FA7-M 杆臂错误已纠正。** SIM专用URDF链、原始bag `/tf_static`、SIM-1 YAML和运行日志共同确认 Kistler 相对 base_link 的位置为 `[3.157,0,0.497]m`。FA7-M 使用的1.557m来自生产赛车URDF，原开环M-A/M-B比较不再用于SIM-1运动因果判断。converter与raw输入的Header配对统计见 `motion_contract_audit.json`；公式 `Δv_y=1.6ω_z` 与积分终点 `2×1.6×|sin(Δyaw/2)|` 的最大数值差小于5μm。
2. **输入流差异很小，旧杆臂差才是明确问题。** 46423个共同Header上，converter/raw vx绝对差P95 `0.0502m/s`、RMSE `0.0247m/s`；vy P95 `0.0101m/s`、RMSE `0.0072m/s`；Bosch与converter wz完全一致。相同vx/yaw输入下，3.157m与1.557m端点XY差中位 `0.3468m`、P95 `2.9204m`；与解析式的最大差 `3.32733e-06m`。raw-vs-converter正确杆臂的配对端点差中位 `0.0296m`。这些是同初态开环误差，不足以裁决生产滤波器是否应该融合vy。严格同事件15D ESKF C/D/E、运动Seed→NDT均未运行。
3. **空间误差在重复路线上有强重复信号，但绝对偏差来源尚不能区分。** 粗空间桶配对的NDT横误差同号率为 `97.51%`，绝对差P50 `0.96cm`。按轨迹弧长估出的圈长约 `2965.9m`，并通过空间位置与航向筛选的跨圈phase配对数为 `3142`。118.6s与197.7s已核实为同一物理弯道的两次经过，不能算作两个独立弯；本轮没有把其余整圈曲线再分割成独立物理弯道。重复相位数据来自同一仿真轨迹和同源地图，能支持重复性，不能把地图偏差、运动误差和公共GT/参考误差作因果拆分。
4. **地图降采样的真实表面偏移证据不足。** 同源原始地图与0.8m ROI严格平面配对覆盖率仅 `0.855%`。少数通过的点显示厘米级ROI拟合面差异，但样本不足，最近点距离差不能替代真实表面位置判断。
5. **UDF“40/40下降”是GT方向Oracle结果，不是可用纠偏器。** `40`帧GT全六维方向以1cm等效步试探，UDF目标在 `40/40`帧下降，中位横向和纵向绝对误差分别改善 `+0.248cm`、`+0.305cm`。横向-only Oracle让 `38/40` 帧横向误差改善，但UDF目标只在 `11/40` 下降；纵向-only Oracle使 `23/40` 目标下降且纵向改善中位 `+1.000cm`。故全6D目标下降包含多个自由度贡献，不能解读成UDF定位方向正确。
6. **UDF估计值自身的梯度不支持局部横向纠偏。** U1全6D与U2横向-Yaw一步都在40/40降低UDF目标且无支持损失，但U1横向绝对误差仅13/40改善，中位变化 `-0.183cm`；U2仅12/40改善，中位 `-0.523cm`。U2虽改善Yaw绝对误差中位 `+0.00536°`，XY中位却恶化 `-0.114cm`。同一重复弯窗的两次经过中，U1/U2横向中位均为负（见`udf_direction_window_summary.csv`），因此停止局部UDF修正候选。
7. **Seed扰动表明稳定偏置与弱方向盆地并存。** 两次同一物理弯道经过中，NDT/UDF横向终点范围很小，但XY终点在部分扰动下变化；G1-B终点离散更大。这支持UDF/NDT可在局部稳定收敛到偏置终点，不能证明地图是唯一来源。重复弯不是两个独立验证场景。

## 判定

| 问题 | 分类 | 证据边界 |
|---|---|---|
| SIM-1运动外参 | `VALID_POSITIVE` | 仿真URDF、TF、YAML、运行日志一致；原FA7-M 1.557m结果作废 |
| NDT跨圈横向重复性 | `VALID_POSITIVE` | 同一仿真轨迹重复性，不等于绝对精度或跨场景泛化 |
| ROI真实表面偏移 | `INSUFFICIENT_EVIDENCE` | 严格可靠配对覆盖率很低，同源地图不是物理Oracle |
| UDF GT方向40/40 | `VALID_POSITIVE_DIAGNOSTIC` | 仅离线Oracle；多轴误差下降不能说明可部署梯度方向 |
| UDF自身局部横向方向 | `VALID_NEGATIVE` | 能降UDF目标，横向GT误差多数不改善，弯道方向不一致 |
| NDT+UDF joint /局部修正 | `NOT_RUN_NOT_ADMITTED` | 缺少非GT、在线可识别的互补选择量；先停止此候选 |

下一步优先级是获得可信的独立静态表面/地图误差证据，或在同进程同初态事件镜像中做真正的Kistler vy单变量ESKF对照。当前不继续叠加连续场权重，不调R/P，也不改生产运动模型。

## 可复现文件

- 输入资格：`motion_contract_audit.json`、`motion_raw_converter_pairs.csv`、`motion_model_summary.csv`、`correct_vs_historical_arm.csv`、`raw_vs_converter_correct_arm.csv`、`kinematic_state_endpoint_interpolation.csv`
- 全SIM-1逐帧误差：`sim1_ndt_header_scored.csv`、`lap_phase_repeatability.csv`
- 表面表达诊断：`signed_surface_residuals.csv`、`signed_surface_residuals_summary.json`
- UDF方向和局部步：`udf_direction_decomposition.csv`、`local_correction_results.csv`、`udf_direction_decomposition_summary.json`
- 逐帧Seed扰动：`repeat_bend_seed_perturbation.csv`
- 自动资格：`gate_results.json`；研究判断另列在 `negative_results.md`
