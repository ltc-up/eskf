#pragma once

#include <Eigen/Eigen>
#include <GeographicLib/LocalCartesian.hpp>

class GnssProcess {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  double time;
  double time2;
  double latitude;
  double longitude;
  double altitude;
  double local_E;
  double local_N;
  double local_U;
  double local_E2;
  double local_N2;
  double local_U2;
  int status;
  int service;

  double origin_longitude;
  double origin_latitude;
  double origin_altitude;

  Eigen::Vector3d pose_cov;
  Eigen::Vector3d pose_cov2;

  GnssProcess();
  ~GnssProcess();

  void InitOriginPosition(double latitude, double longitude, double altitude);
  void UpdateXYZ(double latitude, double longitude, double altitude);
  void UpdateXYZ2(double latitude2, double longitude2, double altitude2);

  void Reverse(const double &local_E, const double &local_N, const double &local_U, double &lat, double &lon,
               double &alt);

  void set_extrinsic(const Eigen::Vector3d &trans1, const Eigen::Matrix3d &rot);
  void set_extrinsic(const Eigen::Vector3d &trans1);
  void set_extrinsic(const Eigen::Matrix<double, 4, 4> &T);

private:
  GeographicLib::LocalCartesian geo_converter;

  Eigen::Matrix3d Gnss_R_wrt_Lidar;
  Eigen::Vector3d Gnss_T_wrt_Lidar;
};

inline GnssProcess::GnssProcess() {
  time = 0.0;
  time2 = 0.0;
  local_E = 0.0;
  local_N = 0.0;
  local_U = 0.0;
  local_E2 = 0.0;
  local_N2 = 0.0;
  local_U2 = 0.0;
  status = 0;
  service = 0;

  origin_longitude = 0.0;
  origin_latitude = 0.0;
  origin_altitude = 0.0;
  pose_cov.setZero();
  pose_cov2.setZero();
  Gnss_R_wrt_Lidar.setIdentity();
  Gnss_T_wrt_Lidar.setZero();
}

inline GnssProcess::~GnssProcess() {}

inline void GnssProcess::InitOriginPosition(double latitude, double longitude, double altitude) {
  // geo_converter.Reset(latitude, longitude, altitude);
  geo_converter.Reset(24.4710399, 54.605548, 0.0);
  // RCLCPP_INFO(this->get_logger(), "GNSS INIT");
  origin_altitude = altitude;
  origin_longitude = longitude;
  origin_latitude = latitude;
}

inline void GnssProcess::UpdateXYZ(double latitude, double longitude, double altitude) {
  geo_converter.Forward(latitude, longitude, altitude, local_E, local_N, local_U);
}

inline void GnssProcess::UpdateXYZ2(double latitude, double longitude, double altitude) {
  geo_converter.Forward(latitude, longitude, altitude, local_E2, local_N2, local_U2);
}

inline void GnssProcess::Reverse(const double &local_E, const double &local_N, const double &local_U, double &lat, double &lon,
                          double &alt) {
  geo_converter.Reverse(local_E, local_N, local_U, lat, lon, alt);
}

inline void GnssProcess::set_extrinsic(const Eigen::Vector3d &trans1, const Eigen::Matrix3d &rot) {
  Gnss_T_wrt_Lidar = trans1;
  Gnss_R_wrt_Lidar = rot;
}

inline void GnssProcess::set_extrinsic(const Eigen::Vector3d &trans1) {
  Gnss_T_wrt_Lidar = trans1;
  Gnss_R_wrt_Lidar.setIdentity();
}

inline void GnssProcess::set_extrinsic(const Eigen::Matrix<double, 4, 4> &T) {
  Gnss_T_wrt_Lidar = T.block<3, 1>(0, 3);
  Gnss_R_wrt_Lidar = T.block<3, 3>(0, 0);
}
