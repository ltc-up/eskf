# FA79 归档索引
- REPORT.md 总结；LOOP44_STAGE.md 真实整包分账、有效范围。
- loop44_analysis/FA79_loop44_comparison.mcap、FA79.xml；sim_fault_analysis/FA79_sim_fault_comparison.mcap、FA79.xml；sim_normal_analysis/FA79_sim_normal_comparison.mcap、FA79.xml。
- 原始整包：loop44/run_full/bag、sim_fault/ros_full/bag、sim_normal/ros_full/bag。
- 各 *analysis/metrics.csv、coverage.csv、diagnostics.csv、topic_counts.json；Loop44另有GPS工程参考、相对LiDAR和部分分账。
- l7_frozen/metrics.csv、l7_{A,B}_pub[0..3].npz、对应日志、源历史输入符号链接。无T7闭环输出。
- observer_pairing.csv：唯一Header配对。analyze.py、observer_check.py、l7_frozen/score.py、run_all.sh、各runner与生效yaml用于复现。build.log、verify.log、test_fa79.log、launch_ready、各.exit为构建/运行证据。
- startup_failed/startup_superseded仅启动调试，不能纳入精度统计。
