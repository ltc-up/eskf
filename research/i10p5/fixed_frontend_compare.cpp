#include "lidar_ndt/common.h"
#include "lidar_ndt/ndt_process.h"

#include <Eigen/Geometry>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace {
std::vector<std::string> split(const std::string & line)
{
  std::vector<std::string> v;
  std::stringstream ss(line);
  std::string x;
  while (std::getline(ss, x, ',')) {
    if (!x.empty() && x.back() == '\r') {x.pop_back();}
    v.push_back(x);
  }
  return v;
}
double d(const std::unordered_map<std::string, std::string> & r, const char * key)
{
  return std::stod(r.at(key));
}
double optionalDouble(
  const std::unordered_map<std::string, std::string> & r, const char * key)
{
  const auto it = r.find(key);
  return it == r.end() || it->second.empty() ? 0.0 : std::stod(it->second);
}
std::string optionalString(
  const std::unordered_map<std::string, std::string> & r, const char * key)
{
  const auto it = r.find(key);
  return it == r.end() ? std::string{} : it->second;
}
std::unordered_map<std::string, std::string> mapRow(
  const std::vector<std::string> & keys, const std::vector<std::string> & vals)
{
  if (keys.size() != vals.size()) {throw std::runtime_error("CSV row width mismatch");}
  std::unordered_map<std::string, std::string> r;
  for (std::size_t i=0; i<keys.size(); ++i) {r.emplace(keys[i], vals[i]);}
  return r;
}
}

int main(int argc, char ** argv)
{
  if (argc != 4) {
    std::cerr << "usage: fixed_frontend_compare <inputs.csv> <backend_config.yaml> <output.csv>\n";
    return 2;
  }
  try {
    std::cerr << "stage: load config\n";
    a2rl_lidar_ndt::yaml_config = YAML::LoadFile(argv[2]);
    std::cerr << "loaded config " << argv[2] << " backend="
              << a2rl_lidar_ndt::yaml_config["registration_backend"].as<std::string>() << '\n';
    a2rl_lidar_ndt::log_open = false;
    a2rl_lidar_ndt::log_path = "/tmp/i10p5_fixed_frontend_compare.log";
    a2rl_lidar_ndt::debug_output = false;
    std::cerr << "stage: construct matcher\n";
    a2rl_lidar_ndt::NDTProcess process;
    std::cerr << "constructed NDTProcess backend=" << process.selectedBackendName() << '\n';
    // CUDA-NDT owns one persistent *global* target. The ROI PCD in each row is
    // only a snapshot for provenance/point-count checks; passing it to
    // initializeGlobalTarget() rebuilds the persistent CUDA map and is not the
    // online component's contract. Match the production initialization path:
    // load the configured global map, voxelize it once, then select each row's
    // active region through ndtMatchWithTarget().
    const std::string map_path = a2rl_lidar_ndt::yaml_config["pcd_path"].as<std::string>();
    const double leaf_size = a2rl_lidar_ndt::yaml_config["leaf_size"].as<double>();
    auto global_map = std::make_shared<a2rl_lidar_ndt::RegistrationPointCloud>();
    std::cerr << "stage: load global map " << map_path << '\n';
    if (pcl::io::loadPCDFile<a2rl_lidar_ndt::LidarPointType>(map_path, *global_map) < 0 ||
      global_map->empty())
    {
      throw std::runtime_error("failed to load configured global map");
    }
    std::cerr << "loaded global points=" << global_map->size() << '\n';
    if (leaf_size > 1e-6) {
      pcl::VoxelGrid<a2rl_lidar_ndt::LidarPointType> voxel_filter;
      voxel_filter.setLeafSize(leaf_size, leaf_size, leaf_size);
      voxel_filter.setInputCloud(global_map);
      auto downsampled = std::make_shared<a2rl_lidar_ndt::RegistrationPointCloud>();
      voxel_filter.filter(*downsampled);
      global_map = std::move(downsampled);
    }
    std::cerr << "global target points after production voxel filter=" << global_map->size() << '\n';
    if (!process.initializeGlobalTarget(global_map)) {
      throw std::runtime_error("failed to initialize persistent global target");
    }
    std::cerr << "initialized persistent global target once\n";
    std::ifstream in(argv[1]);
    std::string line;
    if (!std::getline(in, line)) {throw std::runtime_error("empty inputs CSV");}
    const auto keys = split(line);
    std::cerr << "stage: read input rows columns=" << keys.size() << '\n';
    std::ofstream out(argv[3]);
    out << std::setprecision(12);
    out << "backend,perturb_case,physical_frame_id,header_ns,source_raw_points,source_preprocessed_points,target_points,"
           "seed_x,seed_y,seed_z,seed_roll,seed_pitch,seed_yaw,matched_x,matched_y,matched_z,matched_qx,matched_qy,matched_qz,matched_qw,matched_roll,"
           "matched_pitch,matched_yaw,seed_dx_map,seed_dy_map,seed_dz,seed_dyaw_deg,position_delta_m,rotation_delta_deg,valid,converged,exit_reason,"
           "fitness,match_score,iterations,correspondences,elapsed_ms,preprocess_ms\n";
    while (std::getline(in, line)) {
      if (line.empty()) {continue;}
      auto r = mapRow(keys, split(line));
      std::cerr << "loading frame " << r.at("physical_frame_id") << '\n';
      auto raw = std::make_shared<a2rl_lidar_ndt::RegistrationPointCloud>();
      auto target = std::make_shared<a2rl_lidar_ndt::RegistrationPointCloud>();
      if (pcl::io::loadPCDFile<a2rl_lidar_ndt::LidarPointType>(r.at("scan_pcd"), *raw) < 0)
      {throw std::runtime_error("failed to load scan PCD for frame " + r.at("physical_frame_id"));}
      std::cerr << "loaded raw points=" << raw->size() << '\n';
      pcl::PointCloud<pcl::PointXYZ> target_xyz;
      if (pcl::io::loadPCDFile<pcl::PointXYZ>(r.at("target_pcd"), target_xyz) < 0)
      {throw std::runtime_error("failed to load target PCD for frame " + r.at("physical_frame_id"));}
      target->reserve(target_xyz.size());
      for (const auto & pt : target_xyz) {
        a2rl_lidar_ndt::LidarPointType p; p.x=pt.x; p.y=pt.y; p.z=pt.z; p.intensity=0.0F;
        target->push_back(p);
      }
      target->width=static_cast<std::uint32_t>(target->size()); target->height=1; target->is_dense=true;
      std::cerr << "loaded target points=" << target->size() << '\n';
      auto source = process.preprocessPointCloud(raw);
      std::cerr << "preprocessed points=" << (source ? source->size() : 0) << '\n';
      if (!source || source->empty()) {throw std::runtime_error("preprocessing failed for frame " + r.at("physical_frame_id"));}
      // The row target is the exact captured ROI and is passed for the same
      // minimum-size checks as production; CUDA matching itself uses the
      // persistent global target plus this row's active-region metadata.
      const float qx=d(r,"seed_qx"), qy=d(r,"seed_qy"), qz=d(r,"seed_qz"), qw=d(r,"seed_qw");
      Eigen::Quaternionf q(qw,qx,qy,qz);
      if (!q.coeffs().allFinite() || q.norm() < 1e-6F) {
        throw std::runtime_error("invalid seed quaternion");
      }
      q.normalize();  // CSV float roundoff must not violate rigid-transform checks.
      Eigen::Vector3f p(d(r,"seed_x"),d(r,"seed_y"),d(r,"seed_z"));
      const double seed_dx = optionalDouble(r, "seed_dx_map");
      const double seed_dy = optionalDouble(r, "seed_dy_map");
      const double seed_dz = optionalDouble(r, "seed_dz");
      const double seed_dyaw_deg = optionalDouble(r, "seed_dyaw_deg");
      p += Eigen::Vector3f(seed_dx, seed_dy, seed_dz);
      q = Eigen::Quaternionf(Eigen::AngleAxisf(
          static_cast<float>(seed_dyaw_deg * M_PI / 180.0), Eigen::Vector3f::UnitZ())) * q;
      const Eigen::Vector3f matched_p(d(r,"matched_x"),d(r,"matched_y"),d(r,"matched_z"));
      const Eigen::Quaternionf matched_q(d(r,"matched_qw"),d(r,"matched_qx"),d(r,"matched_qy"),d(r,"matched_qz"));
      a2rl_lidar_ndt::RegistrationActiveRegion region;
      region.enabled = true;
      region.shape = std::stoi(r.at("active_shape")) == 1 ?
        a2rl_lidar_ndt::RegistrationRegionShape::CYLINDER :
        a2rl_lidar_ndt::RegistrationRegionShape::BOX;
      region.center = Eigen::Vector3f(d(r,"map_center_x"),d(r,"map_center_y"),d(r,"map_center_z"));
      region.minimum = Eigen::Vector3f(d(r,"active_min_x"),d(r,"active_min_y"),d(r,"active_min_z"));
      region.maximum = Eigen::Vector3f(d(r,"active_max_x"),d(r,"active_max_y"),d(r,"active_max_z"));
      region.radius = d(r,"active_radius");
      region.generation = static_cast<std::uint64_t>(std::stoull(r.at("map_version")));
      Eigen::Isometry3f estimate = Eigen::Isometry3f::Identity();
      const auto stamp = static_cast<std::int64_t>(std::stoll(r.at("header_ns")));
      process.ndtMatchWithTarget(source,target,static_cast<std::uint64_t>(std::stoull(r.at("map_version"))),
        region,static_cast<std::uint64_t>(std::stoull(r.at("physical_frame_id"))),p,q,estimate,false,
        stamp,"base_link");
      const auto & result = process.getLastRegistrationResult();
      const double pos_delta=(estimate.translation()-matched_p).norm();
      const double rot_delta=Eigen::AngleAxisf(matched_q.conjugate()*Eigen::Quaternionf(estimate.rotation())).angle()*180.0/M_PI;
      const auto seed_rpy = q.toRotationMatrix().eulerAngles(0,1,2);
      const Eigen::Quaternionf out_q(estimate.rotation());
      const auto out_rpy = out_q.toRotationMatrix().eulerAngles(0,1,2);
      out << process.selectedBackendName() << ',' << optionalString(r, "perturb_case") << ','
          << r.at("physical_frame_id") << ',' << stamp << ','
          << raw->size() << ',' << source->size() << ',' << target->size() << ','
          << p.x() << ',' << p.y() << ',' << p.z() << ',' << seed_rpy.x() << ',' << seed_rpy.y() << ',' << seed_rpy.z() << ','
          << estimate.translation().x() << ',' << estimate.translation().y() << ',' << estimate.translation().z() << ','
          << out_q.x() << ',' << out_q.y() << ',' << out_q.z() << ',' << out_q.w() << ','
          << out_rpy.x() << ',' << out_rpy.y() << ',' << out_rpy.z() << ','
          << seed_dx << ',' << seed_dy << ',' << seed_dz << ',' << seed_dyaw_deg << ','
          << pos_delta << ',' << rot_delta << ','
          << (result.candidate_valid || result.success) << ',' << result.converged << ',' << result.exit_reason << ','
          << result.fitness_score << ',' << result.match_score << ',' << result.iterations << ','
          << result.correspondences << ',' << result.elapsed_ms << ',' << process.getPreprocessTime() << '\n';
      out.flush();
      std::cout << "frame " << r.at("physical_frame_id") << " backend=" << process.selectedBackendName()
                << " valid=" << (result.candidate_valid || result.success) << " converged=" << result.converged
                << " reason=" << result.exit_reason << " residual_to_g0_m=" << pos_delta << '\n';
    }
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
