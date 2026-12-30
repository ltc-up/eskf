# FA82 复验清单

本机外置证据根 /media/ltc/新加卷/autoeagle/eskf_data/experiments/FA82。从该目录读取，不覆盖已归档输出。FA81_RC 为独立只读对照。实际车端接线、控制及车载时间预算不在验证范围。

1. 研究仓唯一工作树无改动时切到 b562c41134da07225d900472f9117a1b15e4e023。检查 AGENTS、外置盘、T7、Jazzy、固定消息依赖和生产安装前缀。外置 eskf_build/eskf-workspace preflight。原始 DB3、T7 MCAP、SIM 原包、TF、地图、FA52/57/68/69/79/80/81 历史数据位置见 FA81/REPRO 与各工况 run 脚本。
2. 在 experiments 下建立空目录，解开 FA82/replay-tools.tar.gz，运行 prepare.sh。目录名任意，父目录必须与 FA82 相同。脚本只建立输入和日志链接，不创建源码副本。bash qualify.sh 在外置 release 构建并 verify，运行七个 test_*.cpp，随后查看 test_*.log。测试翻译单元 -O1，链接同一 Release 库。缓存命中如无 build= 行，使用对应提交相同构建模型的原始 build.log 中已核验的 scratch。用 python3 compare.py 检查冻结记录，另用 bash epoch_prior.sh 复测发布者换代。
3. 冻结 stress.cpp 记录每个回调，时间、事件、偏置和 225 个协方差元素格式同 FA81。reference 是正常 l44 前 630 s，stress 包含 Bosch 停发、NaN、错 Doppler、缺云与 182/606 s Kistler 中断。loss 读取 FA81_RC 原始 lateral.in，300 和 606 s 同时撤去两轴各 2 s。radar_drop 用 long.in 前 220 s，明确启用 Radar。冻结 NDT 不会随新种子改变，不能替代闭环。历史调试流中 long.result 为误用无 Radar 节点喂 Radar 回调导致的外置 harness 崩溃，不用于验收。只使用正确订阅并确认 radar 1 的 radar_drop。旧候选 old、old2 和 N 前缀结果不属于最终可执行版本。
4. 在已隔离主机执行 bash accept.sh，同期另终端 bash follow.sh。分组核 0–5/16–21 为 Loop7，6–11/22–27 为 Loop44，12–15/28–31 顺序两包 SIM。各工况 unshare -Urn，独立 lo，CycloneDDS LOCALHOST，use_sim_time=true，/clock 200 Hz，1×，独立配对门与 FA69 隔离 Observer，不启动控制。仅 SIM 故障用 status_relay.py 按物理时间覆盖 stst。检查每个 .log 的包前缀、参数查询、激活和 exit status，.status 不能为 failed。生产源码与 FA81 镜像不写入。load 子目录使用 SIM 结束后的三核及 SMT，Loop44 245 s，恢复播放后约 135 s 开始三个 90 s 单线程矩阵任务，检查 contention.log 起止。
5. 等待四个 .post 后运行 bash epoch.sh、bash finish82.sh、python3 verify_inputs.py、python3 tf_check.py 和 python3 facts.py。PYTHONPATH 指向外置 FA82/deps 时执行 scale.py（在研究仓工作目录）。各 *_analysis 内 comparison.mcap、comparison.xml 和 review.png 配套。PlotJuggler 先读 ROS2 MCAP，再加载布局，坐标单位 m，局部窗为相对入口 mm。validate.py 核对主题集合，presentation.py 遍历 CRC，未在桌面人工检查锁轴。中间历史文件名 FA80.xml 不作为交付。原始 bag 和统计数据保留在外置盘。
6. 时间年龄采用录制时上一条 /clock 减物理 Header，200 Hz 离散化会有毫秒级误差。用 timing.json 的 unique、最大间隔、尾段停发与 over50 一起判读。CPU 是 pidstat 每 2 s 抽样，100% 为一个逻辑核，RSS 包含共享页。质量脚本统计来源是诊断采样，不等于逐事件交接次数。check 文件用 sha256sum -c SHA256SUMS。回放顺序与 NDT 线程调度不可保证逐帧复现。

冻结采集器后续增加了空订阅检查，原验收源码保存为 stress_accepted.cpp。归档脚本默认用受保护的 stress.cpp。误配 Radar 负测退出 1，正确配置前 30 秒 pos.states 与 reference 前缀一致。此改动仅在外置工具，不改变候选节点。复刻原始编译可在新实验目录将 stress_accepted.cpp 复制为 stress.cpp。勿将未安装传感器的流送入原始采集器。

配置收尾提交 6f518b4 保留 b562c41 的全部 C++、包依赖及测试，去掉实车重复外参与两份 YAML 中的默认接线。外置 deploy 下单独构建。原验收二进制加载精简前后配置，dump.sh 在私有命名空间无数据启动，profiles 下两对 dump 字节一致。复验时先完成 b562c41 的闭环，再在使用 6f518b4 配置的工作目录执行 bash dump.sh 和 python3 verify_inputs.py。外置工具包包括精简前 profiles。未用配置整理后的提交重复回放。

末次诊断收敛 b519c3c 的验证在外置 final 目录，单独 bash build.sh 和 bash regress.sh。无整包重跑。复验此提交只需确认当前 SHA、构建器、二进制前缀和原生测试。最终部署使用 final/verify.log 中的安装前缀。历史 b562c41 的全链路结果不宣称为新诊断输出的逐帧验证。
