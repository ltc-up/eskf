#include "eskf_localizer/estimation/ndt_profile_metadata_reader.hpp"

#include <algorithm>
#include <cmath>
#include <cerrno>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <utility>

namespace eskf_localizer {

namespace {

std::string trim(const std::string& text)
{
  size_t begin = 0;
  size_t end = text.size();
  while (begin < end && (text[begin] == ' ' || text[begin] == '\t' || text[begin] == '\r')) {
    ++begin;
  }
  while (end > begin &&
         (text[end - 1] == ' ' || text[end - 1] == '\t' || text[end - 1] == '\r')) {
    --end;
  }
  return text.substr(begin, end - begin);
}

bool parseDouble(const std::string& text, double& value)
{
  const std::string t = trim(text);
  if (t.empty()) {
    return false;
  }
  char* end = nullptr;
  value = std::strtod(t.c_str(), &end);
  return end != t.c_str() && *end == '\0';
}

bool parseInt64(const std::string& text, int64_t& value)
{
  const std::string t = trim(text);
  if (t.empty()) {
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const long long parsed = std::strtoll(t.c_str(), &end, 10);
  if (errno != 0 || end == t.c_str() || *end != '\0') {
    return false;
  }
  value = static_cast<int64_t>(parsed);
  return true;
}

bool parseBoolFlag(const std::string& text, bool& value)
{
  const std::string t = trim(text);
  if (t == "1" || t == "true" || t == "TRUE" || t == "True") {
    value = true;
    return true;
  }
  if (t == "0" || t == "false" || t == "FALSE" || t == "False") {
    value = false;
    return true;
  }
  double numeric = 0.0;
  if (parseDouble(t, numeric)) {
    value = numeric != 0.0;
    return true;
  }
  return false;
}

} // namespace

std::vector<std::string> splitCsvLine(const std::string& line)
{
  std::vector<std::string> fields;
  std::string current;
  bool quoted = false;
  for (size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (quoted) {
      if (c == '"') {
        if (i + 1 < line.size() && line[i + 1] == '"') {
          current.push_back('"');
          ++i;
        } else {
          quoted = false;
        }
      } else {
        current.push_back(c);
      }
    } else if (c == '"') {
      quoted = true;
    } else if (c == ',') {
      fields.push_back(current);
      current.clear();
    } else {
      current.push_back(c);
    }
  }
  fields.push_back(current);
  for (auto& field : fields) {
    field = trim(field);
  }
  return fields;
}

bool parseNdtProfileRow(const std::vector<std::string>& columns,
                        const std::string& line,
                        NdtScanMetadata& out)
{
  const auto fields = splitCsvLine(line);
  if (fields.size() != columns.size()) {
    return false;
  }
  auto find = [&](const char* name) -> int {
    for (size_t i = 0; i < columns.size(); ++i) {
      if (columns[i] == name) {
        return static_cast<int>(i);
      }
    }
    return -1;
  };
  const int i_stamp = find("sensor_stamp_ns");
  const int i_valid = find("measurement_valid");
  const int i_conv = find("converged");
  const int i_it = find("iterations");
  const int i_cx = find("corr_body_x");
  const int i_cy = find("corr_body_y");
  const int i_cz = find("corr_body_z");
  const int i_fit = find("fitness_score");
  const int i_seed = find("seed_dt_ms");
  const int i_match = find("matching_total_ms");
  if (i_stamp < 0 || i_valid < 0 || i_conv < 0 || i_it < 0 || i_cx < 0 || i_cy < 0 ||
      i_cz < 0 || i_fit < 0 || i_seed < 0) {
    return false;
  }
  NdtScanMetadata meta;
  if (!parseInt64(fields[i_stamp], meta.stamp_ns)) {
    return false;
  }
  if (!parseBoolFlag(fields[i_valid], meta.measurement_valid) ||
      !parseBoolFlag(fields[i_conv], meta.converged) ||
      !parseDouble(fields[i_it], meta.iterations) ||
      !parseDouble(fields[i_cx], meta.corr_body_x) ||
      !parseDouble(fields[i_cy], meta.corr_body_y) ||
      !parseDouble(fields[i_cz], meta.corr_body_z) ||
      !parseDouble(fields[i_fit], meta.fitness_score) ||
      !parseDouble(fields[i_seed], meta.seed_dt_ms)) {
    return false;
  }
  if (i_match >= 0) {
    if (!parseDouble(fields[i_match], meta.matching_total_ms)) {
      meta.matching_total_ms = std::numeric_limits<double>::quiet_NaN();
    }
  }
  if (!std::isfinite(meta.iterations) || !std::isfinite(meta.corr_body_x) ||
      !std::isfinite(meta.corr_body_y)) {
    return false;
  }
  out = meta;
  return true;
}

NdtProfileMetadataReader::NdtProfileMetadataReader(std::string directory,
                                                   std::string filename_prefix,
                                                   double retention_s)
  : directory_(std::move(directory)),
    prefix_(std::move(filename_prefix)),
    retention_ns_(static_cast<int64_t>(std::max(0.0, retention_s) * 1e9))
{
}

void NdtProfileMetadataReader::poll()
{
  namespace fs = std::filesystem;
  std::error_code ec;
  if (directory_.empty() || !fs::exists(directory_, ec) || ec || !fs::is_directory(directory_, ec)) {
    return;
  }
  std::vector<fs::path> paths;
  for (fs::directory_iterator it(directory_, fs::directory_options::skip_permission_denied, ec),
       end;
       !ec && it != end;
       it.increment(ec)) {
    if (!it->is_regular_file(ec)) {
      continue;
    }
    const std::string name = it->path().filename().string();
    if (name.rfind(prefix_, 0) == 0 && name.size() >= 4 &&
        name.substr(name.size() - 4) == ".csv") {
      paths.push_back(it->path());
    }
  }
  std::sort(paths.begin(), paths.end());
  for (const auto& path : paths) {
    const std::string key = path.string();
    auto it = files_.try_emplace(key).first;
    readFile(key, it->second);
  }
  prune();
}

void NdtProfileMetadataReader::readFile(const std::string& path, FileState& state)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    last_error_ = "cannot open " + path;
    return;
  }
  in.seekg(0, std::ios::end);
  const std::streamoff size = in.tellg();
  if (size < 0) {
    return;
  }
  if (size < state.offset) {
    state.offset = 0;
    state.partial.clear();
    state.header_parsed = false;
    state.columns.clear();
  }
  if (size == state.offset) {
    return;
  }
  in.seekg(state.offset, std::ios::beg);
  std::string chunk(static_cast<size_t>(size - state.offset), '\0');
  in.read(chunk.data(), static_cast<std::streamsize>(chunk.size()));
  const std::streamsize got = in.gcount();
  if (got <= 0) {
    return;
  }
  chunk.resize(static_cast<size_t>(got));
  state.offset += got;
  state.partial += chunk;

  size_t begin = 0;
  while (true) {
    const size_t newline = state.partial.find('\n', begin);
    if (newline == std::string::npos) {
      break;
    }
    std::string line = state.partial.substr(begin, newline - begin);
    begin = newline + 1;
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.empty()) {
      continue;
    }
    if (!state.header_parsed) {
      state.columns = splitCsvLine(line);
      if (!state.columns.empty() && state.columns.front().rfind("\xEF\xBB\xBF", 0) == 0) {
        state.columns.front().erase(0, 3);
      }
      state.header_parsed = true;
      continue;
    }
    NdtScanMetadata meta;
    if (parseNdtProfileRow(state.columns, line, meta)) {
      rows_[meta.stamp_ns] = meta;
    } else {
      ++malformed_rows_;
    }
  }
  state.partial.erase(0, begin);
}

bool NdtProfileMetadataReader::parseRow(const FileState& state,
                                        const std::string& line,
                                        NdtScanMetadata& out)
{
  return parseNdtProfileRow(state.columns, line, out);
}

void NdtProfileMetadataReader::prune()
{
  if (rows_.empty() || retention_ns_ <= 0) {
    return;
  }
  const int64_t newest = rows_.rbegin()->first;
  const int64_t cutoff = newest - retention_ns_;
  while (!rows_.empty() && rows_.begin()->first < cutoff) {
    rows_.erase(rows_.begin());
  }
}

std::optional<NdtScanMetadata> NdtProfileMetadataReader::find(int64_t stamp_ns) const
{
  const auto it = rows_.find(stamp_ns);
  if (it == rows_.end()) {
    return std::nullopt;
  }
  return it->second;
}

void NdtProfileMetadataReader::erase(int64_t stamp_ns)
{
  rows_.erase(stamp_ns);
}

} // namespace eskf_localizer
