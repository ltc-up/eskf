# 参考与适用边界

- Daniel J. Simon, [Kalman Filtering with State Constraints](https://csuohio.elsevierpure.com/en/publications/kalman-filtering-with-state-constraints-a-survey-of-linear-and-no-2/)，IET 2010。约束投影与增广观测在特定线性条件下可等价。车辆横速并非严格恒零，因此采用有限扩散的过程先验。
- E. M. Nebot 等，[The aiding of a low-cost strapdown inertial measurement unit using vehicle model constraints](https://www-personal.acfr.usyd.edu.au/nebot/publications/gps_ins_constraints.pdf)。地面车可用非完整约束和轮速辅助 INS。赛车高速侧滑超出简单无侧滑约束范围。
- [OpenVINS ZUPT 推导](https://docs.openvins.com/update-zerovelocity.html) 与 [UpdaterZeroVelocity.cpp](https://github.com/rpng/open_vins/blob/master/ov_msckf/src/update/UpdaterZeroVelocity.cpp)。源码对零速先检测，再构造惯性观测。其视觉特征和静态假设不能直接替代赛车纵向速度证据。
- [ArduPilot EKF3 位置速度融合](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_NavEKF3/AP_NavEKF3_PosVelFusion.cpp)。源码根据来源与地面状态选择观测和方差。该工程依赖飞控传感器及地面状态，本轮没有移植其状态机。
- [OU 过程讲义](https://math.umd.edu/~mariakc/StochMetappl/LectureNotes/SDEs.pdf)。精确指数转移及噪声积分用于横向位置速度过程。坐标旋转采用中点近似。

未采用 IMM。当前仅需两个传播模型，且缺少可靠的模式转移概率与独立似然标定。把同一速度来源反复用于模式似然会引入相关性。所用资格为确定性条件近似，其误判风险需独立评估。
