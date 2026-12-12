// NM8 source-count qualification: frozen fused scans with production 5000-point cap.
#include <pclomp/ndt_omp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cstdint>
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
Cloud::Ptr productionCap(const Cloud::Ptr &input, uint32_t seed=42) {
  if (input->size() <= 5000) return Cloud::Ptr(new Cloud(*input));
  std::vector<int> indices(input->size()); std::iota(indices.begin(), indices.end(), 0);
  std::mt19937 rng(seed); std::shuffle(indices.begin(), indices.end(), rng);
  Cloud::Ptr out(new Cloud); out->reserve(5000);
  for (size_t i=0; i<5000; ++i) out->push_back((*input)[indices[i]]);
  out->width=static_cast<uint32_t>(out->size()); out->height=1; out->is_dense=true;
  return out;
}
int main(int argc, char **argv) {
  if (argc != 3) { std::cerr << "usage: source_cap_align manifest.csv result.csv\n"; return 2; }
  std::ifstream in(argv[1]); std::ofstream out(argv[2]); std::string line;
  if (!std::getline(in,line)) return 3;
  const auto header=split(line);
  out << std::setprecision(12)
      << "frame,arm,raw_n,cropped_n,voxel_n,source_n,crop_ms,voxel_ms,cap_ms,map_prepare_ms,align_ms,total_frontend_ms,converged,iterations,fitness,final_x,final_y,final_z,final_qx,final_qy,final_qz,final_qw,cap_seed\n";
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
    for (const std::string arm:{"source08","source04_cap","source02_cap"}) {
      const float leaf=arm=="source08"?.8f:(arm=="source04_cap"?.4f:.2f);
      t=std::chrono::steady_clock::now(); Cloud::Ptr down=voxel(crop,leaf); const double voxel_ms=ms(t);
      t=std::chrono::steady_clock::now(); Cloud::Ptr source=productionCap(down,42); const double cap_ms=ms(t);
      pclomp::NormalDistributionsTransform<Point,Point> ndt;
      ndt.setNumThreads(4); ndt.setNeighborhoodSearchMethod(pclomp::DIRECT7);
      ndt.setResolution(1.5); ndt.setStepSize(.2); ndt.setTransformationEpsilon(.01);
      ndt.setMaximumIterations(35);
      t=std::chrono::steady_clock::now(); ndt.setInputTarget(target); const double map_ms=ms(t);
      ndt.setInputSource(source); Cloud aligned; t=std::chrono::steady_clock::now();
      ndt.align(aligned,pose(r)); const double align_ms=ms(t);
      const auto T=ndt.getFinalTransformation(); Eigen::Quaternionf q(T.block<3,3>(0,0));
      out << frame << ',' << arm << ',' << raw->size() << ',' << crop->size() << ','
          << down->size() << ',' << source->size() << ',' << crop_ms << ',' << voxel_ms << ','
          << cap_ms << ',' << map_ms << ',' << align_ms << ','
          << (crop_ms+voxel_ms+cap_ms+map_ms+align_ms) << ',' << ndt.hasConverged() << ','
          << ndt.getFinalNumIteration() << ',' << ndt.getFitnessScore() << ','
          << T(0,3) << ',' << T(1,3) << ',' << T(2,3) << ',' << q.x() << ',' << q.y() << ','
          << q.z() << ',' << q.w() << ",42\n";
      out.flush(); std::cerr << frame << ' ' << arm << ' ' << source->size() << ' '
                             << ndt.hasConverged() << ' ' << align_ms << "ms\n";
    }
  }
}
