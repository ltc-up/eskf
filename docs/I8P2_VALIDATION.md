# I8-P2 构建、单测与交付记录

## 结果与范围

基线 `81869bf`。正式 ESKF 包及 CUDA-enabled lidar_ndt 均完成 Release 构建。
ESKF 5/5 CTest 目标、95/95 GoogleTest 用例通过；NDT 4/4 现有合成测试通过。
新增23个 Eigen-only LiDAR管理测试和2个原子Adapter测试，共25例。
未运行 research replay 可执行文件、smoke ROS 脚本、bag/PCD读入、长时间ROS闭环或数据实验。
没有精度优越性结论，没有生产 GO 结论。

最终原始日志位于 `/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p2_2026-12-04/`：
`build_ascii.log`、`ctest.log`、`build_ndt_final.log`、`ctest_ndt_final.log`，
及各 build 子目录的 XML/LastTest.log。`reference` 为固定版本源码；`delivery` 为提交、补丁和源代码归档。
`/tmp/i8p2-volume` 仅是此卷目录的 ASCII 符号链接，构建产物实际位于新加卷；未复制原始数据。

| CTest | 用例数 | 最终结果 |
|---|---:|---|
| test_lidar_manager | 23 | PASS |
| test_core | 30 | PASS |
| test_adapters | 13 | PASS |
| test_periodic_candidate | 21 | PASS |
| test_converter_speed_filter | 8 | PASS |
| cuda_measurement_policy_test | 合成结果策略 | PASS，无GPU数据匹配 |
| cpu_measurement_policy_test | 合成结果策略 | PASS |
| cpu_target_lifecycle_test | 人工点集 | PASS |
| map_collection_equivalence_test | 人工10,007点、48次顺序/元数据对照及原有小基准 | PASS |

## 新增测试覆盖

- 配置正方差、finite、上下限、倍率、后端类型合法性；legacy精确R及原始单次Joseph兼容。
- 元数据缺失与显式无效、NaN/非有限位姿/非法旋转、不同后端、GOOD/DEGRADED/SUSPECT/INVALID。
- 原始输入协方差不被信任；非对称/非SPD/NaN更新R被Joseph拒绝。
- 方差上下限、90°位置方向旋转、质量/方向共享有限预算、旋转各向异性R降权不产生更紧的信息方向。
- 任意正交子空间、全部1..6维门、非法/零秩子空间、禁用方向不收缩P。
- 降权/删除异常分量无法绕过完整原始参考门；物理门先于有效更新；新模式隔离研究裁剪/虚拟R。
- GOOD大创新保持GOOD标签并请求恢复；中断/确认/恢复首观测有限权重、连续正常观测立即恢复基础R。
- 重复ID/重复Header、乱序历史重算等价、Header错配拒绝、reset清生命周期；关闭几何元数据时无副作用。
- 原子Adapter保留Header纳秒、ID和36项输入协方差；presence=false的零Fitness不成为好匹配；
  无效原子匹配可进入现代生命周期，legacy仍保留哨兵拒绝。

## 编译环境与复现

Ubuntu / ROS 2 Jazzy，GCC 13.3，C++17，`-DCMAKE_BUILD_TYPE=Release`；沿用父工作区已安装消息、PCL、CUDA-NDT依赖。
无需启动ROS节点。新消息使用原生IDL，与包内已有服务IDL一致。

```bash
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
# /tmp/i8p2-volume -> 已挂载新加卷的 phase_i8p2_2026-12-04
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon --log-base /tmp/i8p2-volume/log_ascii build \
  --base-paths /home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer \
  --build-base /tmp/i8p2-volume/build_ascii --install-base /tmp/i8p2-volume/install_ascii \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON --executor sequential
source /tmp/i8p2-volume/install_ascii/setup.bash
OMP_NUM_THREADS=2 ctest --test-dir /tmp/i8p2-volume/build_ascii/eskf_localizer \
  --output-on-failure --timeout 30
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon --log-base /tmp/i8p2-volume/log_ndt build \
  --base-paths /home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_ndt \
  --build-base /tmp/i8p2-volume/build_ndt --install-base /tmp/i8p2-volume/install_ndt \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DBUILD_NDT_TESTS=ON \
  --executor sequential
source /tmp/i8p2-volume/install_ndt/setup.bash
OMP_NUM_THREADS=2 ctest --test-dir /tmp/i8p2-volume/build_ndt/lidar_ndt \
  --output-on-failure --timeout 30
```

首次用 `.msg` 生成新接口时 ROS adapter 对 Unicode build路径处理失败；已改为正式原生 `.idl`，最终编译通过。
一次中途 CTest 未加载新 overlay、误连父工作区旧库而出现 symbol lookup error；最终先加载新 install，
不修改父工作区动态库，所有测试通过。旧失败/诊断日志保留供审计，最终结果以上述 final 文件为准。

NDT 旧地图测试首次在 lazy日志初始化处超时。GDB父进程栈证实：
`buildFromGlobalCloud → printColor → initLogger → g_logger_mgmt_mtx` 同线程重复加锁。
仅在独立测试 main 增加 `initLogger`（与原节点启动顺序一致），未修改生产日志/匹配代码。
此已有 lazy路径风险并未在生产实现中修复；没有正常先初始化logger的程序仍应另行处理。
ptrace直接附加受主机限制，最终用测试自己的GDB父进程定位；相关 map_* 日志保留在卷中。

提交导出只包含版本化文件。基线已跟踪少量 research runner源码、单测依赖的 Converter 头文件、研究文档和派生摘要；
这些随原提交导出，未额外打包忽略目录、bag、地图或点云。research可执行文件仅编译，未运行。
纯提交导出已独立完成Release构建与全部95例单测，证明不依赖工作区被忽略的额外研究文件。

## 修改清单

ESKF生产代码：

- `CMakeLists.txt`：新消息、管理器、单测；原研究目标仅编译。
- `msg/LidarMatch.idl`：单次匹配原子数据。
- `include/eskf_localizer/measurements/lidar_pose.hpp`：Header、ID、原R、optional质量/几何契约。
- `include/eskf_localizer/manager/lidar_observation_manager.hpp`、`src/manager/lidar_observation_manager.cpp`：Eigen-only策略/生命周期。
- `include/eskf_localizer/adapters/lidar_pose_adapter.hpp`、`src/adapters/lidar_pose_adapter.cpp`：原R和原子接口。
- `include/eskf_localizer/delayed_replay.hpp`、`src/delayed_replay.cpp`：快照状态、不可变配置、历史门控、新模式隔离。
- `include/eskf_localizer/kalman_filter/eskf_filter.hpp`、`src/kalman_filter/eskf_filter.cpp`：K/局部修正诊断，Joseph数值算法不变。
- `include/eskf_localizer/state_estimator.hpp`、`src/state_estimator.cpp`：生命周期查询、投影R摘要缺失语义。
- `include/eskf_localizer/eskf_node.hpp`、`src/eskf_node.cpp`：配置/入口互斥、逐帧诊断、参数冻结。
- `include/eskf_localizer/diagnostics.hpp`、`src/diagnostics.cpp`：局部生命周期/恢复请求摘要。
- `config/eskf_localizer.yaml`、`config/i8p2_{A,R1,R2,R3}.yaml`：正式默认与四组预留。
- `test/test_lidar_manager.cpp`、`test/test_adapters.cpp`：新增25例。
- `docs/I8P2_SOURCE_AUDIT.md`、本文件、`docs/integration/*`：审计、契约、验证与最小前端补丁。

正式前端最小增量（外部ESKF仓库以 `docs/integration/lidar_ndt_i8p2.patch` 同步）：

- `lidar_ndt/include/lidar_ndt/ndt_component_node.h`、`lidar_ndt/src/ndt_component_node.cpp`：可选原子publisher，同一个RegistrationResult，不重复匹配。
- `lidar_ndt/package.xml`：依赖新接口。
- `lidar_ndt/test/test_map_collection_equivalence.cpp`：独立测试日志初始化。

父工作区已有 `.gitignore`、启动脚本、AHRS/Observer/global_init/deskew/NDT配置及其它改动均保留；
未重写、暂存或提交其已有改动。NDT现有参数YAML未由本轮修改。

## 后续验收边界

源码和合成数学测试通过不等于适用于赛道的生产验证。
R1/R2阈值、恢复倍率、方向来源、ROS原子接线及运行开销尚待后续真实数据对照；本轮没有运行A/R1/R2/R3。
不得仅依据低Fitness、数帧一致或局部几何好就调用relocalize。
外部仓库提交、工作树干净检查和归档校验见新加卷 `delivery/COMMIT_AND_SYNC.txt`；未经确认未push。
