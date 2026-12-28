# FA74B 可复现说明

源代码等效提交 b063983（后续 docs-only 提交不改变二进制）。研究仓 ~/flyagle/eskf_localizer，外置目录 /media/ltc/新加卷/autoeagle/eskf_data/experiments/FA74B_20261228。生产仓只读，不自动 push。

1. 查阅 AGENTS.md，核对提交、工作树、原始配置、外参与唯一构建路径。标准 Release 由 /media/ltc/新加卷/autoeagle/eskf_build/eskf-workspace build 生成；p1_build.log 记录完整安装路径及 ESKF_OVERLAY_OK。研究 CTest 外置 fa74b_release，先 source ROS Jazzy、外置消息 underlay、p1_build.log 中的 install/local_setup.bash；再 LD_LIBRARY_PATH 加入 fa74b_release，ctest --test-dir .../fa74b_release --output-on-failure。p1_ctest_overlay.log 为最终 214/214 测试。
2. P0 原始诊断 p0.sh、probe.py、probe.cpp、audit.py、decompose.py 保存在本实验；原历史源码 5300726 和原有产物必须保持。不要在已重构源代码上盲跑旧宏生成器。P0 已复算，不覆盖这些证据。
3. P1 原生 harness 由 restore_build.py 使用 p1_build.log 所指构建及 FA69/harness.cpp 重新编译。在正确 overlay 下运行 replay.sh fault REF / sim_closed REF / fault DIR / sim_closed DIR。REF 使用原 SoftNHC，DIR 显式 -p nhc.enabled:=false -p nhc.independent_gate:=false -p nhc.directional_contact:=true。每次使用新输出名称，不覆盖已录制结果。audit.py 核对 96 行档案和各流 Header/状态。
4. P2 python3 correlation.py；输入 FA73 原始 NDT 数组、FA70 已归档 GT，输出 NDT_RESIDUAL_CORRELATION.csv，仅作诊断。
5. P3 合成源码 synthetic_motion.cpp、slip_replay.cpp、synthetic_lever_oracle.cpp、synthetic_pair_oracle.cpp；用 probe.py 中的 compile() 和 canonical libeskf_core.a 重新编译，执行对应二进制。保留输出 CSV，合成反事实不能代表实车。
6. 完整原生闭环目录 closed_v3_sim_closed、closed_v3_fault；run_sim.py 从 FA74 只读复制，显式检查模型参数，实际节点用 p1_build.log 的 eskf_node，PAIR_NODE 指同 overlay 的 eskf_d_pair_gate，OBSERVER_NODE 指 FA69_ASTRA_REVIEW_20261228/causal_observer/paired_observer_causal；FA74_FAULT=0/1。隔离执行 unshare -Urn bash -ec 'ip link set lo up; exec /usr/bin/time -v python3 run_sim.py full'；必须新建结果目录、保持原包原地图和 TF、正确加载 overlay。两包原始实际录包保存在 ros_full/bag/bag_0.mcap。closed_exit_codes 为 0 0。
7. 闭环评分 python3 closed_eval.py；PlotJuggler 比较 python3 compare_visual.py（需要新文件名，已存在时不覆盖）。比较包 FA74B_sim_closed.mcap 与 FA74B_fault.mcap 及同名 XML；先载入 MCAP，再载入 Layout。包含历史 GT、原方式、重构后实际闭环 D/D_checked；Header 对齐，原包保留到达时间。GUI 人工验收未进行。
