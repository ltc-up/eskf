### 可选 ESKF 同源模式

启动时指定 `single_odometry:=true`，随后按原有模式脚本选择 EKF 支路。默认关闭。
节点从同一帧 map / base_link Odometry 取得后轴位置、姿态、车体系线速度和角速度，
按现有 Observer 的后轴至质心定义 [1.332, 0, 0] m，以完整三维旋转换点。
位置加 R r，速度加 ω × r，保持角速度，ego_loc 和 ego_state 沿用同一整数纳秒时间。
不使用 twist_from_ins 横速。加速度仍为独立的 acc_lowpass 最新值，Odometry 不含加速度。
原兼容标准差字段仍沿用后轴消息的旧填充方式，未提供质心统计协方差。

仅接受有效、递增的 Header，重复帧不刷新计时。时钟回跳后等待新帧。
状态年龄和单调接收超时均沿用 EKF 的 0.5 秒上限。未就绪时仅发状态诊断，
可选的启动预览只作用于 TF。该模式用于离线和影子验证。

Loop44 归档 tf.json 的 base_link 到 front_wheel 为 3.115 m，后者到 Kistler 为 [−0.049,0,+0.189] m。故 Kistler 到质心为 [−1.734,0,−0.189] m，横速应加 +0.189ωx。质心 1.332 m 继承 Observer 状态定义，传感器 TF 没有独立质心标定。旧模式先写后轴再以引用读取，未重复扣水平项，保留原 Z 项。新支路完全绕开该转换。默认关闭，传感器兼容 Twist 本身仍发布。

新支路沿用 10 ms wall tick，状态有效期内允许重复发同一快照。失效后不重复发布旧位姿。启动阶段第一次 ROS 冒烟无有效对，定位为 use_sim_time 等参数更新触发旧来源清空逻辑。仅在同源模式忽略与来源无关的变更，修复后 60/60 对通过。使用 FA20 正式 A，从秒 1763206000 开始 60 帧，ROS_DOMAIN_ID 201、本机 Cyclone，人工按帧发布 /clock 和 Odometry，不送 Twist 或控制命令。仅核验数值与接口，未测控制闭环或实际端到端延迟。

测试工程执行 cmake --build build/base_observer -j3 和 ctest --test-dir build/base_observer -R test_snapshot。归档目录执行 bash run.sh FA20目录。observer.patch 对应原有工作区之上的增量，已通过 git apply --reverse --check，未提交测试工程。
