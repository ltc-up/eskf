#ifndef SRC_ndt_process_H_
#define SRC_ndt_process_H_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "lidar_ndt/point_types.h"
#include "lidar_ndt/ndt_registration.h"
#ifdef LIDAR_GICP_EXPERIMENTS
#include "lidar_ndt/experimental_registration.h"
#endif

namespace a2rl_lidar_ndt
{

  /** Shared preprocessing, frame conversion, and backend orchestration.
   *
   * Inputs are base_link point clouds and ENU initial poses; outputs are ENU
   * registration poses. The selected backend is owned persistently. Calls are
   * serialized by the component matching thread; this class is not thread-safe.
   */
  class NDTProcess {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    NDTProcess();

    ~NDTProcess();

    bool initializeGlobalTarget(
      const pcl::PointCloud<LidarPointType>::ConstPtr & target);

    /**
     * @brief 预处理点云（裁剪、降采样、随机采样），不进行 NDT 匹配
     * @param [in] input 原始点云（车体坐标系 FUSION 点云）
     * @return 预处理后的点云；失败时返回空指针
     */
    pcl::PointCloud < LidarPointType > ::Ptr preprocessPointCloud(
      const pcl::PointCloud < LidarPointType > ::Ptr & input);

    /**
     * @brief 使用外部目标点云进行 NDT 匹配
     * @param [in] source 源点云（已预处理的车体坐标系点云）
     * @param [in] target 目标点云（来自离线地图快照的局部地图）
     * @param [in] pos 当前位置估计 (ENU 系)
     * @param [in] quat 当前姿态估计 (ENU 系)
     * @param [out] pose_estimate 匹配后的位姿估计 (ENU 系)
     * @return Return value reports backend success/convergence semantics. For CUDA,
     * false may still accompany candidate_valid=true (for example MAX_ITERATIONS).
     * Component-level measurement policy must inspect RegistrationResult directly.
     */
    bool ndtMatchWithTarget(
      const pcl::PointCloud < LidarPointType > ::Ptr & source,
      const pcl::PointCloud < LidarPointType > ::ConstPtr & target,
      uint64_t map_version,
      const RegistrationActiveRegion & active_region,
      uint64_t frame_id,
      const Eigen::Vector3f & pos, const Eigen::Quaternionf & quat,
      Eigen::Isometry3f & pose_estimate, bool update_debug_scan = false,
      int64_t sensor_stamp_ns = 0, const std::string & sensor_frame_id = "");

    /**
     * @brief 获得ndt 匹配相关数据
     * @param [out] ndt_fitness_score NDT 匹配的适应度分数
     * @param [out] ndt_transform_probability NDT 匹配的变换概率
     * @param [out] ndt_iteration NDT 匹配的迭代次数
     * @param [out] ndt_matching_time NDT 匹配的时间
     */
    void GetNDTMatchingData(
      float & ndt_fitness_score, float & ndt_transform_probability, int & ndt_iteration,
      double & ndt_matching_time);

    const RegistrationResult & getLastRegistrationResult() const
    {
      return last_registration_result_;
    }
    const char * getPreprocessError() const {return preprocess_error_;}
    double getPreprocessTime() const {return preprocess_time_;}
    bool usesExperimentalBackend() const {return experimental_selected_;}
    const std::string & selectedBackendName() const {return selected_backend_name_;}
    const char * failureBackendIdentity() const
    {
      if (experimental_selected_) {return selected_backend_name_.c_str();}
      return usesCudaBackend() ? "cuda_ndt" : "cpu_ndt_omp";
    }
    bool usesCudaBackend() const
    {
      return registration_backend_ && registration_backend_->backend() == NdtBackend::CUDA_NDT;
    }

    /**
     * @brief 获取ndt匹配的局部地图点云
     * @return 局部地图点云
     */
    pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::ConstPtr GetLocalPointCloudMap();

    /**
     * @brief 获取当前雷达点云
     * @return 当前雷达点云
     */
    pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr GetLocalPointCloudScan();

    /**
    * @brief 获取点云地图坐标系到 ENU 的变换（用于坐标转换）
    */
    const Eigen::Isometry3f & getTransformPCMtoENU() const {return transform_PCMtoN_;}

private:
    /**
     * @brief 取点云的圆柱形子点
     * @param[in] input 输入点云
     * @param[out] output 输出圆柱形点云
     * @param[in] center_x 圆柱形点云中心 x 坐标
     * @param[in] center_y 圆柱形点云中心 y 坐标
     * @param center_z
     * @param[in] high_z_limit 圆柱形点云的上半部分限制
     * @param[in] low_z_limit 圆柱形点云的下半部分限制
     * @param[in] radius 圆柱形点云半径
     */
    void CylinderParallel(
      const pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr & input,
      const pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr & output,
      const double & center_x,
      const double & center_y, const double & center_z, const double & high_z_limit,
      const double & low_z_limit, const double & radius);

    /**
     * @brief 取点云的矩形裁剪框
     * @note 两个矩形，一个大矩形，一个小矩形，裁剪中间的区域
     * @param[in] input 输入点云
     * @param[out] output 输出矩形形点云
     * @param[in] min_x 小矩形的x m
     * @param[in] max_x 大矩形的x m
     * @param[in] min_y 小矩形的y m
     * @param[in] max_y 大矩形的y m
     * @param[in] min_z 小矩形的z m
     * @param[in] max_z 大矩形的z m
     */
    void CropBoxParallel(
      const pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr & input,
      const pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr & output, const double & min_x,
      const double & max_x, const double & min_y, const double & max_y, const double & min_z,
      const double & max_z);

    /**
     * @brief 随机滤波
     * @param[in] input 输入点云
     * @param[in] target_num 随机滤波后点云的数量
     * @param[in] seed 随机数种子
     */
    pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr
    RandomSample(
      const pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr & input, size_t target_num,
      uint32_t seed = 42);

    /**
     * @brief 对点云进行等间隔下采样
     * @param[in] input_cloud 输入点云
     * @param[out] voxel_filter 体素网格滤波器
     * @param[in] num_segments 下采样段数
     * @return 下采样后的点云
     */
    pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr
    downsampleCloudBySegments(
      const pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr & input_cloud,
      pcl::VoxelGrid < a2rl_lidar_ndt::LidarPointType > & voxel_filter, int num_segments);

    /**
     * @brief 对点云进行位姿变换
     * @param [in, out] input 输入点云
     * @param [in] transform 位姿变换
     */
    static void TransformPointCloud(
      const pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr & input,
      const Eigen::Isometry3f & transform);

private:
    // ----------成员变量----------
    /// @brief 持久化 registration backend，仅由 Matching Thread 调用
    std::unique_ptr < NdtRegistration > registration_backend_;
    bool experimental_selected_ = false;
    std::string selected_backend_name_ = "unknown";
#ifdef LIDAR_GICP_EXPERIMENTS
    std::unique_ptr<ExperimentalRegistration> experimental_backend_;
#endif
    RegistrationResult last_registration_result_;
    std::string cuda_neighbor_mode_name_ = "DIRECT7";

    /// @brief 点云降采样滤波器
    pcl::VoxelGrid < a2rl_lidar_ndt::LidarPointType > voxel_filter_;

    /// @brief 局部点云地图降采样结果
    /// @details 实际用于 NDT 匹配的目标点云，为全局点云地图滤波结果裁剪后的结果
    pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::ConstPtr local_point_cloud_map_filtered_;

    /// @brief 局部当前激光雷达采集点云降采样结果
    /// @details 实际用于 NDT 匹配的输入点云
    pcl::PointCloud < a2rl_lidar_ndt::LidarPointType > ::Ptr local_point_cloud_scan_filtered_;

    /// @brief 点云裁减半径
    double clipping_radius_;

    /// @brief 当前扫描点云裁剪高度 最大值  用来限制高度
    double current_scan_clipping_height_;

    /// @brief 当前扫描点云裁剪高度 最小值  可以用来去除地面
    double current_scan_clipping_height_min_;

    /// @brief 点云降采样体素大小
    double leaf_size_;

    /// @brief NDT 体素结构的分辨率
    double resolution_;

    /// @brief 终止条件的最小转换差
    double epsilon_;

    /// @brief 最大迭代次数
    int max_iterations_;

    /// @brief 迭代步长
    double step_size_;

    /// @brief 是否使用GPU进行NDT匹配
    bool use_gpu_ndt_;

    /// @brief NDT 匹配时间
    double ndt_matching_time_;

    /// @brief NDT 匹配的分数
    double ndt_fitness_score_;

    const char * preprocess_error_ = nullptr;
    double preprocess_time_ = 0.0; // 预处理耗时（毫秒）

    /// @brief NDT 匹配结果的概率
    double ndt_transform_probability_;

    /// @brief NDT 匹配迭代次数
    int ndt_iteration_;

    /// @brief 从点云地图到导航坐标系的位姿变换，即点云地图在导航坐标系下的位姿
    /// @details a2rl 项目中 N 系是地图坐标系
    Eigen::Isometry3f transform_PCMtoN_;

    /// @brief 从点云地图到 UTM 的位姿变换
    Eigen::Isometry3f transform_PCMtoUTM_;

    /// @brief 随机降采样保留的点云数
    int downsample_keep_num_;

    /// @brief 是否使用cropbox 裁剪点云  true: 矩形裁剪; false: 圆形裁剪
    bool use_cropbox_;

    /// @brief cropbox 裁剪参数  车体坐标系下 x 前 y左 z 上
    double cropbox_min_x_;
    double cropbox_max_x_;
    double cropbox_min_y_;
    double cropbox_max_y_;
    double cropbox_min_z_;
    double cropbox_max_z_;
  };
} // namespace a2rl_lidar_ndt

#endif // SRC_ndt_process_H_
