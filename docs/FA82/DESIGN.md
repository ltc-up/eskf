# FA82 维护与部署说明

最终运行源码 b519c3c，整包候选 b562c41134da07225d900472f9117a1b15e4e023。只适用于独立网络中的定位回放和代码评审。控制链未接入。生产 d88876e5 原有未提交改动保持原状。另一个 auto-eagle-main 为 13445a78，子模块索引异常，不作为构建根。FA81 分支保持在 9fb9aed，运行树与已验 b681018 对 src、include 无差异。历史消融和原测试以该分支为准。

## 工程量

用外置 scale.py、facts.py 同口径读取 src/include 与 test 中 C++ 文件。Lizard 1.26.2 统计 NLOC 和函数圈复杂度，函数数含内联函数。花括号层数含命名空间，分支是关键词匹配，成员行为头文件尾下划线声明匹配，时间行为其中 ns、stamp、time、deadline 后缀，缓存为 deque、map、set 及无序版本出现次数。文本计数是维护规模代理，不代表实例数或内存分配次数。生产列合计 ekf_localizer、ekf_converter、kalman_filter、base_observer，不计公共配准、地图和传感器驱动。ESKF 自含转换、配对门，外置隔离 Observer 不计入本包。生产 PNC 中 controller 与 planner_cvxopt 订阅 Observer ego_state，均未启动。

|指标|FA81|FA82|生产组合|
|---|---:|---:|---:|
|运行文件|80|70|43|
|运行 NLOC|13720|10413|3976|
|测试文件 / NLOC|12 / 7338|10 / 5992|13 / 764|
|类与结构 / 函数|137 / 447|115 / 367|22 / 201|
|分支关键词 / 最大层数|1603 / 8|1220 / 8|323 / 5|
|圈复杂度和 / 单函数最大|3762 / 327|2829 / 242|575 / 29|
|成员行 / 时间行 / 缓存|387 / 65 / 56|279 / 41 / 41|179 / 12 / 3|
|发布 / 订阅 / 服务 / 定时器创建点|24 / 18 / 4 / 4|16 / 18 / 4 / 4|23 / 24 / 2 / 5|
|非测试依赖去重 / config YAML|23 / 1|23 / 2|28 / 1|
|可识别字面量参数声明点，含配对门|185|63|35|

运行 NLOC 减约 24%，圈复杂度和减约 25%，主节点声明点 182→60，闭环配置叶子 89→49，最终等效模板实车 22、仿真 32。生产列参数不包含生成式参数库和启动文件。调试仍编入运行节点，包括按需 LiDAR 矩阵诊断、ROS 状态和回放跟踪。外置注入、采集与图表不计入运行代码。未减少包依赖。仍约为生产组合 NLOC 的 2.6 倍。主要负担是 15 维协方差、物理时间回滚和多源仲裁，还有历史库接口。DelayedReplay::step 242、StateMachine::status 136 仍是审查重点。

## 数据流与删减

- ROS 接收队列保存 Header、到达 ROS 时间和稳态时间。TF 优先，缺失时用显式外参。ImuInputManager 选单路传播。VelocityInputManager 暂存并按轴仲裁。StateEstimator 负责初始化、提交与重放结果修订。DelayedReplay 按物理时间恢复快照，重算运动证据、所有权、地图资格与后验。StateMachine 保存接收和接受历史。节点持锁生成同一发布周期结果。没有把 50 ms 换成更长的输出容忍期。
- 删除 stationary 检测器、静止传播、静止滤波更新、ZUPT、静止地图隔离与缩放、对应快照和诊断。保留 Global Init 扫描到重定位提交区间的独立静止确认。删除旧 NHC 和过程模型 ROS 选择器。核心库仍有 SoftNHC、历史 Radar 观测及非生产 LiDAR 管理器接口供原生回归，不能声称已彻底清空研究代码。
- 删除 CSV 轮询与 NDT stuck gate、元数据队列、未启用的自适应与降维 ROS 参数。保留 NDT 原始协方差检查、物理门、NIS 和方向投影。删除 FA49、连续权重、节点重复的 Radar 运动/轮速/光学缓存。四云平面拟合与重放内部复核仍有重复计算。
- CorrectionSmoother 只生成旁路 odom_smooth，未进入 D。删除它、Local/Control、MapOdom、B/C20 调试发布和额外插值循环。D 仍取内部 20 ms predictor 的速度并跟踪后轴。保留独立 Seed 以避免冷启动循环依赖。Raw 和 D 继续留作取证。旧 Wheel Twist 与兼容速度输出仍有历史集成接口，验收禁用旧轮速入口。不可用旧 converter 输出零替代原始四轮。
- 删除 test_stationary、test_fa52 及相关 SoftZupt、旧平滑、局部坐标、FA49、权重渐变用例，原因是实现移除。保留重定位确认、低速侧滑、蠕动、倒车、投影恢复、门控、重放和配对用例。test_fa74 新增速度单轴/双轴、迟到撤销和 IMU 冲突，test_adapters 明确验证拒绝旧参数与显式 GNSS 区域。删除的静止更新不要求替代数值实现。

## 资格与恢复

参考 [FAR-LIO](https://github.com/TUMFTM/FAR-LIO/tree/ef20510316ad1f8dbf2e428e4a193f700493eccd) 本地同版本 tam_state_estimation/submodules/state_machine.hpp 的 valid_map、backup_imu_active 与安全停机分离，结合[核心说明](https://tumftm.github.io/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation.html)和[节点说明](https://tumftm.github.io/FAR-LIO/ros_packages/tam_state_estimation_node.html)。其配置协方差恢复不能证明速度中断后的绝对位置。此处采用独立消费锁止，保留估计器运行。

|决策|证据与边界|失效及误判代价|
|---|---|---|
|双 IMU|单调有限、FIR、10 ms 近邻与至少 20 个标定对。主源 30 ms 超时，备用只向前补接。超过 50 ms 的未桥接传播缺口禁止跨越|未对齐的备用不强行接管。近邻陀螺差达到 0.5 rad/s 持续 100 ms 触发冲突，不能断定哪路坏。加速度差仅排除标定对，安装点不同且振动异步。小漂移、低动态固定值或共模错误可能漏检|
|纵速和横速|有效报文经过选择、创新门和重放修订才算接受。Wheel 仅补纵向。Kistler y 优先 100 ms。光学保护查询 accepted_stamps.upper_bound(t) 的前驱，不能由未来 Header 刷新|只看最新样本会误判乱序。状态字段和最近一次融合时间不能单独授予所有权。滚动先验需持续 250 ms 条件，约 20 Hz、有限标准差 0.02 m/s，不锁位置，缓慢侧滑仍有风险|
|Radar|四云同步 5 ms，慢速窗口内平面解与因果陀螺解偏差不超过 0.025 m/s，三次连续才增强。120 ms 是交接连续性，冲突不续期。状态报告还检查回放所有权。250 ms 是入口 ROS 年龄上限，另限后验落后 200 ms|300 ms 只记重复视野的强证据，依赖轮、IMU、扫描等联合条件。新坏拟合或光学接管可提前撤销。无云靠过期，保留短缺帧风险。无 Radar 不自动假定静止|
|NDT|方向证据决定 4D 去水平、5D 去一个水平分量或 6D。解除抑制后按累计距离与时间较快者连续恢复，避免倒车/蠕动永久失权|错误抑制会漏掉侧滑，提前恢复会放大重复配准。1 s 后位置陈旧降级，3 s 后 LOST。相干但错误的配准仍可能通过|
|D 健康|TRACKING、跟踪器有效且无锁止方可报 VALID。后验水平速度达到 25 m/s 后两光学轴均须在 100 ms 内实际接受，低于 20 m/s 退高速区。此 5 m/s 迟滞为工程选择，未做安全标定|失任一轴、持续 IMU 冲突、活动时 LOST 均要求新重定位代际。传感器回来、速度下降、重新激活都不解锁。短暂 DEGRADED 可随跟踪恢复。启动新进程没有跨进程故障记忆，须由上层管理代际|
|消费|原始 D 无可用协方差，禁止直接消费。D_health 错误时即使 D 持续也不可用。DPairGate 要求同 Header 的 Raw、D、VALID 健康，校验有限值、协方差和 ROS/墙钟期限。发布者 GID 切换锁止|只让独立 paired Observer 读取 checked 和 checked_health，并接收匹配 Raw。暂停、陈旧、重启或健康丢失应撤销使用。生产 single_odometry 不能直接接 D。下游仍需独立接收看门狗和重定位授权|

## 部署

config/eskf_localizer.yaml 为实车隔离模板，simulation.yaml 为仿真模板。话题前缀 /eskf_review 需与 NDT、Seed 和配对门一致，命名空间不会覆盖绝对话题。回放改为 /R 或 /B。未经系统级隔离不得直接在车上启动。内置实车默认值和仿真 YAML 的 extrinsics 是后轴车体系下平移 m 与 xyzw 四元数，须核对实际 TF 来源。topics 为部署接线，use_* 与 radar.enabled 为硬件/输入选择，短时掉线不改安装标志。Loop7 显式关闭 Radar，Loop44 用 EAV25 四字段桥，Loop7 原生 EAV26。仿真保留独立外参、VectorNav 话题和 Wheel 零区模型。GNSS 融合默认 0，实车 Header 延时 68 ms、SIM 0，时间标准差 7.1 ms。区域限制默认关闭，AUTO 未设区域时允许健康 GNSS，切换前需显式审查。imu、lidar、radar 和 output 的数值见 YAML，实车两包无算法差异。外部覆盖中未知键拒绝，缺省参数仍可走内置默认值，不具备自动识别错误车辆或错误 TF 的能力。

不将该模板作为即插即用生产启动栈。未单独启动配对门时没有 checked 输出。保持 /clock、TF、独立 NDT 和激活服务、同代际消费者、原始传感器来源及配对话题一致。诊断中的 stationary_ndt_scale_mode 等是沿用的统计字段名，不代表静止模型运行。

### 实际 TF 与冗余默认值

两包实车的七个 ExtrinsicsManager 查询均在启动时命中 TF。tf_check.py 沿父链合成 base_link 变换，Bosch、Kistler、VectorNav、天线和四 Radar 在浮点精度内相同。两包均有 Radar TF，不能据此推断是否配有可用数据流。Loop7 按无 Radar 回放能力声明。三颗 LiDAR 平移相同，前、左、右相对旋转分别为 0.006、0.010、0.023 rad。Loop44 右侧超过 0.01745 rad 冲突阈值，记录 ERROR 并用 TF。三颗 LiDAR 的外参在本节点仅启动检查，NDT 输入已经是车体位姿，点云前端需独立保证标定一致。

按每帧 200 ms 稳态时钟查 TF，成功后缓存，超时使用已校验的七元组。先验回退值即使 TF 正常也会先校验，启动后迟到 TF 不会替换缓存。两次 SIM 都只有 vectornav 未命中，实际采用仿真专用默认值。实车 YAML 不再抄写内置七组参数，仿真显式覆盖，避免无 TF 时误取实车值。生产部署仍应在激活前核对每帧实际来源，当前不强制 TF 齐全。
