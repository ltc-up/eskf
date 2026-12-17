#!/usr/bin/env python3
"""Add an FA12-R3 scan-Header map gate to a copy of the qualified SIM-1 NDT overlay.

The production checkout and R2 overlay remain read-only. Both map managers are
loaded at startup; the matching thread selects one solely from the fused scan
Header. A high map-version bit prevents target-cache identity collisions.
"""
import argparse
import shutil
from pathlib import Path

def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"expected one insertion site, found {text.count(old)}: {old[:80]}")
    return text.replace(old, new)

def prepare(source, destination):
    if destination.exists(): raise FileExistsError(destination)
    shutil.copytree(source, destination)
    cpp = destination / 'src/ndt_component_node.cpp'
    header = destination / 'include/lidar_ndt/ndt_component_node.h'
    s = cpp.read_text()
    s = replace_once(s, '#include <ctime>\n', '#include <ctime>\n#include <cstdlib>\n#include <limits>\n')
    s = replace_once(s, '  offline_map_manager_->start();\n', '''  offline_map_manager_->start();
  const char * alternate = std::getenv("FA12R3_MAP_B_PATH");
  const char * switch_stamp = std::getenv("FA12R3_MAP_SWITCH_HEADER_NS");
  if ((alternate == nullptr) != (switch_stamp == nullptr)) {
    throw std::runtime_error("FA12R3 map path and scan-Header gate must be specified together");
  }
  if (alternate) {
    map_switch_header_ns_ = std::stoll(switch_stamp);
    if (map_switch_header_ns_ <= 0 || !*alternate) {
      throw std::runtime_error("FA12R3 map gate or map path is invalid");
    }
    map_config.global_map_pcd = alternate;
    alternate_map_manager_ = std::make_unique<LocalMapManager>(map_config);
    if (!alternate_map_manager_->initialize()) {
      throw std::runtime_error("FA12R3 Map-B initialization failed: " +
                               alternate_map_manager_->getLastInitializationError());
    }
    alternate_map_manager_->start();
    RCLCPP_INFO(get_logger(), "FA12R3_MAP_READY path=%s switch_header_ns=%ld",
                alternate, static_cast<long>(map_switch_header_ns_));
  }
''')
    s = replace_once(s, '  if (offline_map_manager_) {offline_map_manager_->requestStop();}\n',
                     '  if (offline_map_manager_) {offline_map_manager_->requestStop();}\n'
                     '  if (alternate_map_manager_) {alternate_map_manager_->requestStop();}\n')
    s = replace_once(s, '    offline_map_manager_->stop();\n  }\n  runtime_profiling_.stop();',
                     '    offline_map_manager_->stop();\n  }\n'
                     '  if (alternate_map_manager_) {alternate_map_manager_->stop();}\n'
                     '  runtime_profiling_.stop();')
    s = replace_once(s, '  offline_map_manager_->submitPose(ekf_map_pose);\n', '''  const bool use_b = alternate_map_manager_ &&
    context.stamp.nanoseconds() >= map_switch_header_ns_;
  auto * selected_map = use_b ? alternate_map_manager_.get() : offline_map_manager_.get();
  selected_map->submitPose(ekf_map_pose);
''')
    s = replace_once(s, '  auto snapshot = offline_map_manager_->getActiveSnapshot();\n',
                     '  auto snapshot = selected_map->getActiveSnapshot();\n')
    s = replace_once(s, '    snapshot = offline_map_manager_->waitForFirstSnapshot(std::chrono::milliseconds(200));\n',
                     '    snapshot = selected_map->waitForFirstSnapshot(std::chrono::milliseconds(200));\n')
    s = replace_once(s, '  context.snapshot = snapshot;\n',
                     '  context.snapshot = snapshot;\n  context.map_epoch = use_b ? 1 : 0;\n')
    s = replace_once(s, '  active_region.generation = snapshot->version;\n',
                     '  active_region.generation = snapshot->version | (context.map_epoch << 63);\n')
    s = replace_once(s, '    source, context.snapshot->cloud, context.snapshot->version, context.active_region,\n',
                     '    source, context.snapshot->cloud, context.active_region.generation, context.active_region,\n')
    s = replace_once(s, '  pose_msg.pose.covariance = output_covariance;\n', '''  pose_msg.pose.covariance = output_covariance;
  RCLCPP_INFO(get_logger(),
              "FA12R3_NDT_OUTPUT map_epoch=%lu header_ns=%ld map_version=%lu",
              static_cast<unsigned long>(context.map_epoch), static_cast<long>(header_ns),
              static_cast<unsigned long>(context.active_region.generation));
''')
    h = header.read_text()
    h = replace_once(h, '    LocalMapSnapshot::ConstPtr snapshot;\n',
                     '    LocalMapSnapshot::ConstPtr snapshot;\n    std::uint64_t map_epoch = 0;\n')
    h = replace_once(h, '  std::unique_ptr<LocalMapManager> offline_map_manager_;\n',
                     '  std::unique_ptr<LocalMapManager> offline_map_manager_;\n'
                     '  std::unique_ptr<LocalMapManager> alternate_map_manager_;\n'
                     '  std::int64_t map_switch_header_ns_ = std::numeric_limits<std::int64_t>::max();\n')
    h = replace_once(h, '#include <atomic>\n', '#include <atomic>\n#include <limits>\n')
    cpp.write_text(s); header.write_text(h)

if __name__ == '__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--source',type=Path,required=True)
    ap.add_argument('--destination',type=Path,required=True);a=ap.parse_args()
    prepare(a.source,a.destination)
