#pragma once

#include <cstddef>
#include <ios>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "eskf_localizer/estimation/ndt_stuck_gate.hpp"

namespace eskf_localizer {

/**
 * @brief Tail read-only NDT runtime profile CSV files and index rows by scan stamp.
 *
 * NDT finalizes/flushes the row before publishing `/ndt_pose`, but the file write
 * is asynchronous. Each call to poll() reads only complete new lines and never
 * blocks the caller. Rows are keyed by the exact integer `sensor_stamp_ns`.
 */
class NdtProfileMetadataReader
{
public:
  explicit NdtProfileMetadataReader(std::string directory,
                                    std::string filename_prefix = "lidar_ndt_runtime_profiling_",
                                    double retention_s = 30.0);
  void poll();
  std::optional<NdtScanMetadata> find(int64_t stamp_ns) const;
  void erase(int64_t stamp_ns);
  size_t indexedRows() const
  {
    return rows_.size();
  }
  size_t filesSeen() const
  {
    return files_.size();
  }
  uint64_t malformedRows() const
  {
    return malformed_rows_;
  }
  const std::string& lastError() const
  {
    return last_error_;
  }

private:
  struct FileState
  {
    std::streamoff offset = 0;
    std::string partial;
    bool header_parsed = false;
    std::vector<std::string> columns;
  };
  std::string directory_;
  std::string prefix_;
  int64_t retention_ns_ = 0;
  std::unordered_map<std::string, FileState> files_;
  std::map<int64_t, NdtScanMetadata> rows_;
  uint64_t malformed_rows_ = 0;
  std::string last_error_;

  void readFile(const std::string& path, FileState& state);
  bool parseRow(const FileState& state, const std::string& line, NdtScanMetadata& out);
  void prune();
};

/** @brief Split one CSV line, handling optional double quotes. */
std::vector<std::string> splitCsvLine(const std::string& line);

/** @brief Parse a complete profile row against its header column map. */
bool parseNdtProfileRow(const std::vector<std::string>& columns,
                        const std::string& line,
                        NdtScanMetadata& out);

} // namespace eskf_localizer
