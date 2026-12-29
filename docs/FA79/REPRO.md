# FA79 复现
唯一源码 ~/flyagle/eskf_localizer，源码393c68a（归档提交不改变算法），正式auto-eagle只读。遵循AGENTS.md外置eskf-workspace和verify；核对launch_ready、源码提交、ROS包前缀。禁止同时启动重复闭环。所有运行参数、地图/外参/输入路径在loop44、sim_fault、sim_normal、loop7 runner目录和各次run输出yaml中；按各场景参数，不跨仿真/实车复用。单独网络命名空间1×真实接收回放。
成功运行：bash run_all.sh loop44 run_full；bash run_all.sh sim_fault full；bash run_all.sh sim_normal full。当前三组已完成，不覆盖历史原始目录；重跑应使用唯一新输出目录。T7挂载后才运行 bash run_all.sh loop7 run_full。
分析：source /opt/ros/jazzy/setup.bash；source ~/flyagle/auto-eagle/install/local_setup.bash；source "$(sed -n 's/^install=//p' verify.log|head -1)/local_setup.bash"；分别 python3 analyze.py loop44、sim_fault、sim_normal；python3 observer_check.py；python3 l7_frozen/score.py。冻结原生Loop7通过 l7_frozen/run.sh，保留旧NDT和原始物理Header，不是新的闭环。GT只评分。R Radar仅Loop44。
