# FA79 Observer消费语义补充审计
原归档中“未消费”应更准确地称为“未以独立时间戳重新发布”，不能等同于输入丢包。原始包中 D_checked 是上游DPairGate输出，隔离Observer的Join::commit成功计数来自其再次配对后的snapshot.accept，三包关停日志分别 ok 91496/40551/40551，rejected均0，等于D_checked唯一Header数。Join更新最新快照，LocFusionNode::step独立10 ms wall timer读取最新有效快照并重复/跳过时间戳；不是每个输入都触发输出。源依据：FA69_ASTRA_REVIEW_20261228/causal_observer/live.cpp、obs_impl.cpp及odometry_snapshot.hpp。输入计数与输出Header结果支持这一解释，但没有逐次snapshot.commit日志，不能宣称每个回调及快照过程逐帧已验证。DPairGate更早的部分配对失效机制不解释已发布D_checked与最终输出的这组差异。
对三个原始bag以CRC读取，0次clock回退、0次checked Header逆序、0次Observer Header逆序；按同一物理Header精确连接，不以共同Header精度替代覆盖统计。
|场景| checked独立Header | 未独立重发 | 相邻Observer物理Header最大间隔 | Observer录包接收最大间隔|
|---|---:|---:|---:|---:|
|Loop44整包|91496|7508|35.693ms|12.217ms|
|SIM故障|40551|0|19.359ms|11.210ms|
|SIM正常|40551|177|22.408ms|12.053ms|
Loop44 895–917.8s：2279个checked，249个未独立重发（10.93%），最多连续2个输入时刻未重发（917.082–917.091s），物理Header最大间隔35.693ms，接收最大10.817ms；900–909.32s：932/40，最长1个，最大Header间隔21.240ms。909.32–912s：267/67，最长1个，最大21.544ms。全包最长2个，最早出现719.420s附近。不存在由这组统计支持的长时间输出中断。此结果仍不足以证明实车生产Observer调度，D协方差和控制接管不因此晋级。
附windows.csv、loop44_xy_republication.png（只显示已录制的时间戳匹配及轨迹，实际EgoState无位置信息，其位置标记来自相同Header的D_checked，不伪造Observer pose）。
无需重新闭环或改门限。原归档保持不动；另一个研究任务使用共享仓库，补充审计仅外置目录。
