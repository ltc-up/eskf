# I10-P1 外部研究模块

G1直接复用auto-eagle ndt_test的GicpRegistration；G2为FAR CUDA固定先验地图适配；G3为独立点面信息/迭代核心。所有功能不影响auto-eagle原工作区，G0默认仍关闭GICP实验。

从外部仓库执行 `bash experimental/lidar/scripts/build_release.bash`。源码在本仓库，构建/安装/日志物理存储到新加卷；/tmp/i10p1_archive只是ASCII路径别名。固定参考代码与FAR工程补丁必须已准备，首次准备流程见docs/i10p1。合成测试不会启动节点、回放bag或读取真实PCD。

后续运行前 `source experimental/lidar/scripts/source_overlay.bash`，核对 `ros2 pkg prefix eskf_localizer` 和 `ros2 pkg prefix lidar_ndt` 都指向本轮外部安装目录。使用原auto-eagle传感器/Deskew/启动编排，ESKF必须运行外部包；禁止同时启动父仓库ESKF。G1/G2前端overlay复用原节点和topic，也只启动一个前端。此source脚本只设置环境，不启动运行。

GICP YAML文件是覆盖片段，先用compose_config.py与已核实Loop8完整配置合并到新运行目录，再给外部前端 `--ros-args -p config_file:=<完整配置>`；禁止编辑父工作区配置。G1/G2 ESKF共同固定R使用config/g1_g2_eskf_fixed_experimental.yaml；G0保留I9 A。source/target voxel=0表示保留既有预处理，不重复下采样；线程网格尚未验证最优值。G3没有生产SensorEvent分支，不能启用真实数据融合。

报告：docs/i10p1/SOURCE_AUDIT.md、ARCHITECTURE_AND_MATH.md、NEXT_DATA_PROTOCOL.md、RESULTS.md。无真实定位精度、收敛域改善、实时性或生产GO结论。
