# I8-P3 复现实验包

基线为 `ce2ad78`。此目录包含A/R1/R2候选配置、MCAP离线分析程序及完整结果报告。Loop10原始bag和地图通过只读路径引用，不复制。

## 完整Loop10闭环

先加载ROS2 Jazzy、正式AutoEagle overlay、I8-P2 ESKF Release overlay及NDT Release overlay。运行脚本会使用Domain 1、CycloneDDS、本机自动发现、原手动生产EKF初值、CUDA-NDT、Deskew和`use_sim_time`；默认不启动global_init。每个实验必须使用新的输出目录。

```bash
python3 research/i8p1/run_loop10_ros.py \
  --out /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p3_2026-12-04/A_350_1160 \
  --start 350 --duration 810 \
  --eskf-config research/i8p3/config/A_full_atomic.yaml \
  --ndt-config research/i8p3/config/ndt_atomic.yaml \
  --atomic-input
```

R1使用`R1_full_atomic.yaml`和独立输出目录。R2配置只作后续研究候选；I8-P3结果报告说明本轮为何未进行R2长回放。不要在同一ROS Domain中并行启动多个回放。

## 离线分析

```bash
python3 research/i8p3/analyze_i8p3.py \
  --bag /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p3_2026-12-04/A_350_1160/ros_outputs \
  --ndt-profile /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p3_2026-12-04/A_350_1160/ndt_profile \
  --reference-npz /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p1_production_2026-12-02/ekf_reference_350_1160/ros_output_arrays.npz \
  --out /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p3_2026-12-04/A_350_1160/analysis
```

完整结论、字段解释、事件窗口与限制见 [I8P3_RESULTS.md](I8P3_RESULTS.md)。
