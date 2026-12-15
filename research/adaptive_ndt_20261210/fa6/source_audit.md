# FA6 源码资格审计

- FA5 `geometry/continuous_field.py`：G1以半径2 m精确KD-tree查询非零紧支撑项，结构依据组件中心、法向/线轴和阈值连通；旧实现通过传递并查集合并。G1-B新增受局部共支持不兼容对约束的确定性合并，G1-A保持默认和结果不变。
- FA5 `optimization/register.py`：使用SciPy L-BFGS-B、默认60步预算及变量尺度；梯度停止只表示数值优化状态，不能单独证明有效几何约束或定位资格。
- FA5 `finalize_fa5.py`：窗口来源以`event_id//10`推断，遇到事件ID从1起始的真实窗口会错位；总门直接`all(converged)`，阻断诊断扩筛。FA6按冻结capture Header窗口与GT exact join复算，并拆分数值、几何、工程和晋级状态。
- FA5高斯权重的动态完整梯度实现与FA6交叉评价源码保存在本仓库FA5/FA6运行器中；优化日志记录目标评估状态。SciPy接口不暴露内部线搜索向量/接受原因的完整实现细节，因此以函数/梯度评估序列及接受迭代路径定位首次差异，不伪称拥有全部内部状态。
- FA6 P0标准点面runner产生多数`line_search_no_decrease`，没有资格作为有效精度比较；G0是本轮可比较的鲁棒局部表面最近对应对照，但它与经典动态最近邻ICP实现并不完全同义。
- 七个历史哨兵在保存的G1-A终点复核局部共支持的几何不兼容组件对；G1-B在相同位姿下消除了检测到的桥接合并。逐点代价与梯度差保存在外置`results/real_bridge_audit.json`。这证明结构机制真实存在，不证明其造成实际误差或带来精度改善。
- 所有实际输入使用冻结ROI和Source哈希及真实Header GT；GT仅用于事后误差。高密度地图为同一原始yas_north地图在相同物理ROI裁切，非Oracle地图。
