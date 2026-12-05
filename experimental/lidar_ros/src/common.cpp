#ifndef SRC_COMMON_CPP_
#define SRC_COMMON_CPP_

#include "lidar_ndt/common.h"

namespace a2rl_lidar_ndt {

std::string yaml_path = "";

std::string source_path = "";

std::string env_log_path = "";

bool log_open = false;

std::string log_path = "";

bool debug_output = false;

int omp_num_threads = std::min(16, omp_get_max_threads());

namespace {
// 全局 logger（只在这个 .cpp 有一份）
std::shared_ptr<spdlog::logger> g_logger;
// 是否已经添加了文件 sink
bool g_file_sink_enabled = false;
// 管理 logger 创建/修改的互斥（避免并发修改 sinks）
std::mutex g_logger_mgmt_mtx;

std::mutex g_logger_mtx;

// 按 tag 记录上一次真正输出的时间（毫秒）
std::unordered_map<LogTag, double> g_throttle_last_time_by_tag;
// 保护上面这个 map 的互斥量
std::mutex g_throttle_mtx;

// 节流表最大允许的 tag 数量，超过就触发一次 GC
constexpr std::size_t MAX_THROTTLE_TAG_ENTRIES = 1024;

// 一条 tag 超过多久没再用，就认为可以被 GC 掉（毫秒）
constexpr double THROTTLE_TAG_TTL_MS = 10 * 60 * 1000.0; // 10 分钟

// 上一次对 tag 节流表做 GC 的时间（毫秒时间戳）
double g_throttle_last_gc_time_ms = 0.0;

void ensure_thread_pool() {
  if (spdlog::thread_pool()) {
    // 已有线程池，直接复用
    return;
  }
  std::size_t queue_size = 8192;
  std::size_t thread_count = 1;
  spdlog::init_thread_pool(queue_size, thread_count);
}

} // namespace

void initLogger(const std::string &logger_name) {
  std::lock_guard<std::mutex> lock(g_logger_mgmt_mtx);

  try {
    auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    // %^ %$ 之间是带颜色的 level
    console_sink->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] %v");

    std::vector<spdlog::sink_ptr> sinks;
    sinks.push_back(console_sink);

    g_file_sink_enabled = false;

    if (!log_path.empty()) {
      auto file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(log_path, true);
      file_sink->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%l] %v");
      sinks.push_back(file_sink);
      g_file_sink_enabled = true;
    }

    g_logger = std::make_shared<spdlog::logger>(logger_name, sinks.begin(), sinks.end());
    spdlog::register_logger(g_logger);

    if (debug_output) {
      g_logger->set_level(spdlog::level::debug);
    } else {
      g_logger->set_level(spdlog::level::info);
    }
    g_logger->flush_on(spdlog::level::info);

  } catch (const spdlog::spdlog_ex &ex) {
    std::cout << RED << getCurrentTimestamp() << " "
              << "spdlog init failed: " << ex.what() << RESET << std::endl;
  }
}

void initAsyncLogger(const std::string &logger_name) {
  std::lock_guard<std::mutex> lock(g_logger_mtx);

  //确保只初始化一次
  ensure_thread_pool();

  // auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
  // 强制开启颜色输出，避免在一些环境下（如 ros 组件中的多线程容器）颜色失效
  auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>(spdlog::color_mode::always);
  console_sink->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] [%n] %v");

  std::vector<spdlog::sink_ptr> sinks;
  sinks.push_back(console_sink);

  if (!log_path.empty()) {
    auto file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(log_path, true);
    file_sink->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%l] [%n] %v");
    sinks.push_back(file_sink);
  }

  auto logger = std::make_shared<spdlog::async_logger>(logger_name, sinks.begin(), sinks.end(), spdlog::thread_pool(),
                                                       spdlog::async_overflow_policy::block);
  logger->set_level(debug_output ? spdlog::level::debug : spdlog::level::info);
  logger->flush_on(spdlog::level::info);

  spdlog::register_logger(logger);
  g_logger = logger;
}

// 确保 logger 存在 & 按当前 log_path 配置好 file sink
static void ensureLoggerReady() {
  std::lock_guard<std::mutex> lock(g_logger_mgmt_mtx);

  if (!g_logger) {
    // 第一次创建，根据当前 log_path 决定是否带文件 sink
    initLogger("lidar");
    return;
  }

  // logger 已存在，但之前没文件 sink，且现在设置了 log_path -> 动态加一个文件 sink
  if (!g_file_sink_enabled && !log_path.empty()) {
    try {
      auto file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(log_path, true);
      file_sink->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%l] %v");
      g_logger->sinks().push_back(file_sink);
      g_file_sink_enabled = true;
    } catch (const spdlog::spdlog_ex &ex) {
      g_logger->error(std::string("Failed to add file sink: ") + ex.what());
    }
  }
}

std::string getCurrentTimestamp() {
  auto now = std::chrono::system_clock::now();
  auto now_time_t = std::chrono::system_clock::to_time_t(now);
  auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
  std::ostringstream oss;
  // oss << '[' << std::put_time(std::localtime(&now_time_t), "%Y-%m-%d %H:%M:%S") << ']';
  // 增加ms
  oss << '[' << std::put_time(std::localtime(&now_time_t), "%Y-%m-%d %H:%M:%S") << '.' << std::setw(3)
      << std::setfill('0') << now_ms.count() << ']';
  return oss.str();
}

double getCurrentTimestampInSeconds() {
  auto now_time_t =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch())
          .count() /
      1000.0;
  return now_time_t;
}

double getCurrentTimestampInMilliseconds() {
  auto now = std::chrono::system_clock::now();
  auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch());
  return now_ms.count();
}

std::string to_string(LogTag tag) {
  switch (tag) {
  case LogTag::HealthMonitor:
    return "HealthMonitor";
  case LogTag::LidarSync:
    return "LidarSync";
  case LogTag::NDT:
    return "NDT";
  case LogTag::LidarFrontRollBack:
    return "LidarFrontRollBack";
  case LogTag::LidarLeftRollBack:
    return "LidarLeftRollBack";
  case LogTag::LidarRightRollBack:
    return "LidarRightRollBack";
  case LogTag::AHRSRollBack:
    return "AHRSRollBack";
  case LogTag::KistlerRollBack:
    return "KistlerRollBack";
  case LogTag::VectorNavRollBack:
    return "VectorNavRollBack";
  case LogTag::BoschRollBack:
    return "BoschRollBack";
  case LogTag::Custom:
    return "Custom";
  default:
    return "Unknown";
  }
  return "ErrorSwitch";
}

void printColor(const std::string &color, const std::string &message, const std::string &call_log_path) {
  // 兼容旧逻辑：如果全局还没设置 log_path，而本次调用给了，就用本次的
  if (!call_log_path.empty() && log_path.empty()) {
    log_path = call_log_path;
  }

  // 确保 logger 准备好（根据当前 log_path 决定是否写文件）
  ensureLoggerReady();

  if (!g_logger) {
    // spdlog 完全失败时，退回原来的 stdout 行为
    if (color.empty()) {
      std::cout << getCurrentTimestamp() << " " << message << std::endl;
    } else {
      std::cout << color << getCurrentTimestamp() << " " << message << RESET << std::endl;
    }
    return;
  }

  if (color == RED || color == BOLD_RED) {
    g_logger->error(message);
    return;
  }

  if (color == YELLOW || color == BOLD_YELLOW) {
    g_logger->warn(message);
    return;
  }

  if (color == WHITE || color == BOLD_WHITE) {
    g_logger->info(message);
    return;
  }

  if (!color.empty()) {
    g_logger->info(std::string(color) + message + RESET);
  } else {
    g_logger->info(message);
  }
}

void printColorThrottle(const std::string &color, LogTag tag, const std::string &message, int throttle_ms,
                        const std::string &call_log_path) {
  if (!call_log_path.empty() && log_path.empty()) {
    log_path = call_log_path;
  }

  if (throttle_ms <= 0) {
    printColor(color, message, call_log_path);
    return;
  }

  double now_ms = getCurrentTimestampInMilliseconds();

  {
    std::lock_guard<std::mutex> lock(g_throttle_mtx);

    if (g_throttle_last_time_by_tag.size() > MAX_THROTTLE_TAG_ENTRIES &&
        (now_ms - g_throttle_last_gc_time_ms) > THROTTLE_TAG_TTL_MS) {
      for (auto it = g_throttle_last_time_by_tag.begin(); it != g_throttle_last_time_by_tag.end();) {
        if (now_ms - it->second > THROTTLE_TAG_TTL_MS) {
          it = g_throttle_last_time_by_tag.erase(it);
        } else {
          ++it;
        }
      }
      g_throttle_last_gc_time_ms = now_ms;
    }

    auto it = g_throttle_last_time_by_tag.find(tag);
    if (it != g_throttle_last_time_by_tag.end()) {
      double last_ms = it->second;
      if (now_ms - last_ms < static_cast<double>(throttle_ms)) {
        return;
      }
      it->second = now_ms;
    } else {
      g_throttle_last_time_by_tag.emplace(tag, now_ms);
    }
  }

  printColor(color, message, call_log_path);
}

void MappingRotation(double &rotation) {
  while (rotation > M_PI) {
    rotation -= 2 * M_PI;
  }
  while (rotation < -M_PI) {
    rotation += 2 * M_PI;
  }
}

void MappingRotation(float &rotation) {
  while (rotation > M_PI) {
    rotation -= 2 * M_PI;
  }
  while (rotation < -M_PI) {
    rotation += 2 * M_PI;
  }
}

} // namespace a2rl_lidar_ndt

#endif // SRC_COMMON_CPP_
