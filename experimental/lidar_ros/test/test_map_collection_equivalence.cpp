#include "lidar_ndt/local_map_manager.h"
#include "lidar_ndt/common.h"

#include <cstring>
#include <ctime>
#include <iostream>
#include <limits>
#include <pcl/io/pcd_io.h>
#include <stdexcept>

using namespace a2rl_lidar_ndt;

// Freeze the pre-optimization coarse-then-filter path as the reference.
LmmPointCloudPtr reference(const SparseGridMapStorage & storage, const BoxRegion & box)
{
  const auto coarse = storage.collectCloudFromCells(storage.queryIntersectedCells(box));
  LmmPointCloudPtr out(new LmmPointCloud());
  out->reserve(coarse->size());
  for (const auto & p : coarse->points) {
    if (p.x >= box.min_x && p.x <= box.max_x && p.y >= box.min_y && p.y <= box.max_y &&
      p.z >= box.min_z && p.z <= box.max_z) {out->push_back(p);}
  }
  return out;
}
LmmPointCloudPtr reference(const SparseGridMapStorage & storage, const CylinderRegion & c)
{
  const auto coarse = storage.collectCloudFromCells(storage.queryIntersectedCells(c));
  LmmPointCloudPtr out(new LmmPointCloud());
  out->reserve(coarse->size());
  for (const auto & p : coarse->points) {
    const float dx = p.x - c.center_x, dy = p.y - c.center_y, dz = p.z - c.center_z;
    if ((dx * dx + dy * dy) <= c.radius * c.radius && dz >= c.low_z_limit &&
      dz <= c.high_z_limit) {out->push_back(p);}
  }
  return out;
}
void identical(const LmmPointCloud & a, const LmmPointCloud & b)
{
  if (a.size() != b.size() || a.width != b.width || a.height != b.height ||
    a.is_dense != b.is_dense || a.header.seq != b.header.seq ||
    a.header.stamp != b.header.stamp || a.header.frame_id != b.header.frame_id ||
    a.sensor_origin_ != b.sensor_origin_ || a.sensor_orientation_.coeffs() != b.sensor_orientation_.coeffs())
  {throw std::runtime_error("cloud metadata/count differs");}
  for (std::size_t i = 0; i < a.size(); ++i) {
    const float av[] = {a[i].x, a[i].y, a[i].z, a[i].intensity};
    const float bv[] = {b[i].x, b[i].y, b[i].z, b[i].intensity};
    if (std::memcmp(av, bv, sizeof(av)) != 0) {
      throw std::runtime_error("ordered XYZI bits differ at " + std::to_string(i));
    }
  }
}
int main(int argc, char ** argv)
{
  // Match node startup: avoid the pre-existing lazy logger initialization lock.
  initLogger("map_collection_equivalence_test");
  LmmPointCloudPtr input(new LmmPointCloud());
  if (argc > 1) {
    if (pcl::io::loadPCDFile(argv[1], *input) != 0) {return 1;}
  } else {
    // Shuffled spatial order, negative cell boundaries, duplicates and exact crop boundaries.
    for (int i = 0; i < 10000; ++i) {
      LmmPointType p;
      p.x = ((i * 37) % 401 - 200) * 0.5f;
      p.y = ((i * 73) % 401 - 200) * 0.5f;
      p.z = (i % 41 - 20) * 0.5f; p.intensity = static_cast<float>(i);
      input->push_back(p);
    }
    for (const float x : {-20.0f, -10.0f, -0.0f, 0.0f, 10.0f, 20.0f}) {
      LmmPointType p; p.x = x; p.y = 0.0f; p.z = 0.0f;
      p.intensity = std::numeric_limits<float>::quiet_NaN(); input->push_back(p);
    }
    LmmPointType invalid; invalid.x = std::numeric_limits<float>::quiet_NaN();
    invalid.y = invalid.z = invalid.intensity = 0.0f; input->push_back(invalid);
  }
  SparseGridMapStorage storage(SparseGridConfig{20.0f});
  if (!storage.buildFromGlobalCloud(input)) {return 2;}
  const auto center = (*input)[input->size() / 2];
  std::size_t checks = 0;
  for (float offset : {-25.0f, 0.0f, 25.0f}) {
    for (float radius : {0.0f, 10.0f, 20.0f, 120.0f}) {
      const BoxRegion b{center.x + offset - radius, center.x + offset + radius,
        center.y - radius, center.y + radius, center.z - 10.0f, center.z + 30.0f};
      const CylinderRegion c{center.x + offset, center.y, center.z, radius, -10.0f, 30.0f};
      identical(*reference(storage, b), *storage.collectCloudInBox(b));
      identical(*reference(storage, c), *storage.collectCloudInCylinder(c));
      const auto box_keys = storage.queryIntersectedCells(b);
      const auto cylinder_keys = storage.queryIntersectedCells(c);
      identical(*reference(storage, b), *storage.collectCloudInBox(b, box_keys));
      identical(*reference(storage, c), *storage.collectCloudInCylinder(c, cylinder_keys));
      checks += 4;
    }
  }
  const CylinderRegion c{center.x, center.y, center.z, 120.0f, -10.0f, 30.0f};
  constexpr int repeats = 200;
  std::size_t consumed = 0;
  const auto time_path = [&](bool old_path) {
    const auto start = std::chrono::steady_clock::now();
    const auto cpu_start = std::clock();
    for (int i = 0; i < repeats; ++i) {
      const auto out = old_path ? reference(storage, c) : storage.collectCloudInCylinder(c);
      consumed += out->size();
    }
    const double wall_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count() / repeats;
    const double cpu_ms = 1000.0 * (std::clock() - cpu_start) / CLOCKS_PER_SEC / repeats;
    std::cout << (old_path ? "reference" : "production") << " wall_ms=" << wall_ms
              << " cpu_ms=" << cpu_ms << '\n';
  };
  time_path(true); time_path(false);
  std::cout << "PASS: " << checks << " ordered bit-exact cloud comparisons; input="
            << input->size() << " consumed=" << consumed << '\n';
}
