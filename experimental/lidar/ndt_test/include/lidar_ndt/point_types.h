#ifndef LIDAR_NDT_POINT_TYPES_H_
#define LIDAR_NDT_POINT_TYPES_H_

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace a2rl_lidar_ndt {

using LidarPointType = pcl::PointXYZI;
using LidarPointCloud = pcl::PointCloud<LidarPointType>;
using LidarPointCloudPtr = LidarPointCloud::Ptr;
using LidarPointCloudConstPtr = LidarPointCloud::ConstPtr;

} // namespace a2rl_lidar_ndt

#endif // LIDAR_NDT_POINT_TYPES_H_
