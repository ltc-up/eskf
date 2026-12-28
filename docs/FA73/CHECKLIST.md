# 验收记录

| 检查 | 证据与结果 |
|---|---|
| 工作树、分支、配置、overlay | 启动核对，外置 build.log 与 verify.log 均 ESKF_OVERLAY_OK |
| 默认关闭 | 7 组回归 204 项通过。OFF.csv 两包各 Raw、D、Seed、C20 的 Header 和解码值全部相等 |
| 候选线性化 | test_fa73.cpp 对 F 的 15 列、G 的 12 列、似然 H 的 15 列中心差分，容限 1e−7。非零三轴姿态、杆臂和转动。P 复算与后轴几何容限 1e−12 |
| 乱序、跨边界、复位 | 同一延迟轮速在两个停走区间有序/乱序回放均值及 P 差低于 1e−12，通过历史查询、长 IMU 断档拒绝、reset。原回归覆盖初始化与重定位，未跑静止中全局重定位 ROS 服务注入 |
| 数值 | test.log 两项通过。NUMERICAL.json 各包预测、Joseph 和右 reset 复算最大误差不超过 2e−15，step_max=0，最小相对特征值未见负值，未跳过探针。COVARIANCE.csv 记录重点窗发布 P 最小特征值，均为正。仅为数值验证 |
| 资格与失效 | QUALIFICATION.csv、COUNTEREXAMPLES.csv、stress.log。轮速卡零、双证据缺失、IMU 和轮速中断、延迟退出、强制误锁。部分为资格层注入，双丢失后前 5 个 10 ms tick 仍沿用新鲜数据 |
| 运动恢复 | 两 SIM 全包、Loop44 倒车与接管、Loop7 恢复，START_STOP_COMPARISON.csv。没有单独有真值的制动打滑包，不能证明所有滑移工况 |
| 闭环和消费 | NATIVE.json 与 consume.log，正常 SIM 104 秒，含制动、停稳与起步。无全包独立闭环验收 |
| 统计与精度 | 横向明显改善，纵向极慢运动明显欠覆盖。四轮全零注入导致原输入链路丢 D，Loop44 保留两个原生超时。不能签署全程有效 |
| 可视化 | VALIDATION.json，8 个 MCAP 校验 CRC、通道首帧 ROS 解码、排序和 8 个 XML 路径。仅尝试 offscreen 启动，未确认交互界面实际显示 |
| 交付边界 | 研究仓与外置 FA73，生产只读，无 push，无车控，不开启后续轮次 |
