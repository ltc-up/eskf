// Independent-window Source ablation. Production defaults are untouched.
#include <pclomp/ndt_omp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <vector>

using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;

std::vector<std::string> split(const std::string &s) {
  std::stringstream in(s); std::string value; std::vector<std::string> out;
  while (std::getline(in, value, ',')) out.push_back(value);
  return out;
}
std::map<std::string, std::string> row(const std::vector<std::string> &header,
                                       const std::string &line) {
  auto fields = split(line); std::map<std::string, std::string> out;
  for (size_t i = 0; i < header.size() && i < fields.size(); ++i) out[header[i]] = fields[i];
  return out;
}
Eigen::Matrix4f pose(const std::map<std::string, std::string> &r) {
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  Eigen::Quaternionf q(std::stof(r.at("seed_qw")), std::stof(r.at("seed_qx")),
                       std::stof(r.at("seed_qy")), std::stof(r.at("seed_qz")));
  q.normalize(); T.block<3,3>(0,0) = q.toRotationMatrix();
  T.block<3,1>(0,3) << std::stof(r.at("seed_x")), std::stof(r.at("seed_y")),
                        std::stof(r.at("seed_z"));
  return T;
}
double ms(std::chrono::steady_clock::time_point t) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-t).count();
}
Cloud::Ptr voxel(const Cloud::Ptr &input, float leaf) {
  Cloud::Ptr out(new Cloud); pcl::VoxelGrid<Point> filter;
  filter.setLeafSize(leaf, leaf, leaf); filter.setInputCloud(input); filter.filter(*out);
  return out;
}
Cloud::Ptr cap(const Cloud::Ptr &input, size_t limit, uint32_t seed) {
  if (input->size() <= limit) return Cloud::Ptr(new Cloud(*input));
  std::vector<int> indices(input->size()); std::iota(indices.begin(), indices.end(), 0);
  std::mt19937 rng(seed); std::shuffle(indices.begin(), indices.end(), rng);
  Cloud::Ptr out(new Cloud); out->reserve(limit);
  for (size_t i=0; i<limit; ++i) out->push_back((*input)[indices[i]]);
  out->width=static_cast<uint32_t>(out->size()); out->height=1; out->is_dense=true;
  return out;
}
uint64_t hashCloud(const Cloud &cloud) {
  uint64_t h = 1469598103934665603ULL; // Match the captured PCD point-payload FNV-1a contract.
  auto byte = [&h](uint8_t b) { h = (h ^ b) * 1099511628211ULL; };
  for (const auto &p : cloud) {
    for (float value : {p.x, p.y, p.z, p.intensity}) {
      uint8_t bytes[sizeof(float)]; std::memcpy(bytes, &value, sizeof(float));
      for (uint8_t b : bytes) byte(b);
    }
  }
  return h;
}
int main(int argc, char **argv) {
  if (argc != 3) { std::cerr << "usage: source_independent_align manifest.csv result.csv\n"; return 2; }
  std::ifstream in(argv[1]); std::ofstream out(argv[2]); std::string line;
  if (!std::getline(in,line)) return 3;
  const auto header=split(line);
  out << std::setprecision(12)
      << "frame,header_ns,arm,seed,raw_n,cropped_n,voxel_n,source_n,source_hash_fnv64,expected_source_hash_fnv64,"
         "crop_ms,voxel_ms,cap_ms,map_prepare_ms,align_ms,total_frontend_ms,converged,iterations,fitness,"
         "final_x,final_y,final_z,final_qx,final_qy,final_qz,final_qw\n";
  while (std::getline(in,line)) {
    if (line.empty()) continue;
    auto r=row(header,line); const int frame=std::stoi(r.at("physical_frame_id"));
    Cloud::Ptr raw(new Cloud), target(new Cloud);
    if (pcl::io::loadPCDFile<Point>(r.at("fused_pcd"),*raw)<0 ||
        pcl::io::loadPCDFile<Point>(r.at("map_file"),*target)<0) return 4;
    auto t=std::chrono::steady_clock::now(); Cloud::Ptr crop(new Cloud);
    crop->reserve(raw->size());
    for (const auto &p:*raw)
      if (p.x>=-100.f && p.x<=100.f && p.y>=-35.f && p.y<=35.f && p.z>=1.f && p.z<=15.f)
        crop->push_back(p);
    const double crop_ms=ms(t);
    const auto vox_t=std::chrono::steady_clock::now();
    auto v08=voxel(crop,.8f); auto v02=voxel(crop,.2f);
    const double voxel_ms=ms(vox_t);
    const size_t equal_n=std::min<size_t>(5000,v08->size());
    struct Arm { const char *name; Cloud::Ptr input; size_t cap_n; uint32_t seed; };
    std::vector<Arm> arms{{"source08_cap42",v08,5000,42},
                          {"source02_cap42",v02,5000,42},
                          {"source02_equal08_cap42",v02,equal_n,42},
                          {"source02_cap7",v02,5000,7},
                          {"source02_cap123",v02,5000,123}};
    for (const auto &arm : arms) {
      t=std::chrono::steady_clock::now(); Cloud::Ptr source=cap(arm.input,arm.cap_n,arm.seed);
      const double cap_ms=ms(t);
      pclomp::NormalDistributionsTransform<Point,Point> ndt;
      ndt.setNumThreads(4); ndt.setNeighborhoodSearchMethod(pclomp::DIRECT7);
      ndt.setResolution(1.5); ndt.setStepSize(.2); ndt.setTransformationEpsilon(.01);
      ndt.setMaximumIterations(35);
      t=std::chrono::steady_clock::now(); ndt.setInputTarget(target); const double map_ms=ms(t);
      ndt.setInputSource(source); Cloud aligned; t=std::chrono::steady_clock::now();
      ndt.align(aligned,pose(r)); const double align_ms=ms(t);
      const auto T=ndt.getFinalTransformation(); Eigen::Quaternionf q(T.block<3,3>(0,0));
      out << frame << ',' << r.at("header_ns") << ',' << arm.name << ',' << arm.seed << ','
          << raw->size() << ',' << crop->size() << ',' << arm.input->size() << ',' << source->size()
          << ',' << hashCloud(*source) << ',' << r.at("source_hash_fnv64") << ',' << crop_ms << ','
          << voxel_ms << ',' << cap_ms << ',' << map_ms << ',' << align_ms << ','
          << (crop_ms+voxel_ms+cap_ms+map_ms+align_ms) << ',' << ndt.hasConverged() << ','
          << ndt.getFinalNumIteration() << ',' << ndt.getFitnessScore() << ','
          << T(0,3) << ',' << T(1,3) << ',' << T(2,3) << ',' << q.x() << ',' << q.y() << ','
          << q.z() << ',' << q.w() << '\n';
      out.flush();
      std::cerr << frame << ' ' << arm.name << ' ' << source->size() << ' '
                << ndt.hasConverged() << ' ' << align_ms << "ms\n";
    }
  }
}
