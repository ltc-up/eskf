#ifndef SRC_COMMON_H_
#define SRC_COMMON_H_

#include "find_param_path.h"
#include "lidar_ndt/point_types.h"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <omp.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <spdlog/async.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
#include <sstream>
#include <string>
#include <unordered_map>
#include <yaml-cpp/yaml.h>

namespace a2rl_lidar_ndt {
// 定义颜色代码
#define RESET "\033[0m"
#define BLACK "\033[30m"               /* Black */
#define RED "\033[31m"                 /* Red */
#define GREEN "\033[32m"               /* Green */
#define YELLOW "\033[33m"              /* Yellow */
#define BLUE "\033[34m"                /* Blue */
#define MAGENTA "\033[35m"             /* Magenta */
#define CYAN "\033[36m"                /* Cyan */
#define WHITE "\033[37m"               /* White */
#define BOLD_BLACK "\033[1m\033[30m"   /* Bold Black */
#define BOLD_RED "\033[1m\033[31m"     /* Bold Red */
#define BOLD_GREEN "\033[1m\033[32m"   /* Bold Green */
#define BOLD_YELLOW "\033[1m\033[33m"  /* Bold Yellow */
#define BOLD_BLUE "\033[1m\033[34m"    /* Bold Blue */
#define BOLD_MAGENTA "\033[1m\033[35m" /* Bold Magenta */
#define BOLD_CYAN "\033[1m\033[36m"    /* Bold Cyan */
#define BOLD_WHITE "\033[1m\033[37m"   /* Bold White */

#define ERROR_CODE_NO_ERROR ((uint8_t)0)                // cuda_utils.h 也有这个定义
#define ERROR_CODE_INERTIA_TIME_OLD (((uint8_t)1 << 0)) // cuda_utils.h 也有这个定义
#define ERROR_CODE_LIDAR_TIME_OLD (((uint8_t)1 << 1))   // cuda_utils.h 也有这个定义


constexpr double NANO_TO_SECOND = 1e-9;
constexpr double KMH_TO_MS = 1.0 / 3.6;
constexpr float GRAVITY = 9.80665;
// constexpr float GRAVITY = 9.78915; // 阿布扎比

constexpr double RTK_REF_POINT[3] = {24.4710399, 54.605548, 0.0};
/**
 * @brief 标识激光雷达位置的索引
 */
enum LidarIndex {
  LIDAR_FRONT = 0,
  LIDAR_LEFT = 1,
  LIDAR_RIGHT = 2,
  LIDAR_NUM = 3, // 如果不是 3 的话需要对应修改激光雷达同步订阅器参数
};

enum class LogTag {
  HealthMonitor = 0,
  LidarSync,
  NDT,
  NoNDT,
  LidarFrontRollBack,
  LidarLeftRollBack,
  LidarRightRollBack,
  AHRSRollBack,
  KistlerRollBack,
  VectorNavRollBack,
  BoschRollBack,
  Custom, // 保留一个自定义类型
};

/**
 * @brief 将 LogTag 转换为字符串（用于打印 / map key）
 */
std::string to_string(LogTag tag);

/// @brief yaml node
inline YAML::Node yaml_config;

/// @brief yaml_path
extern std::string yaml_path;

/// @brief source_path
extern std::string source_path;

/// @brief env_log_path  用于处理使用环境变量还是cmakelist 预编译变量
extern std::string env_log_path;

/// @brief 定位节点log是否打开
extern bool log_open;

/// @brief 定位节点log路径
extern std::string log_path;

/// @brief omp 最大线程数
extern int omp_num_threads;

/// @brief 调试输出是否打开
extern bool debug_output;

/*
 * @brief 获取当前时间戳
 * @return 当前时间戳字符串
 */
std::string getCurrentTimestamp();

/**
 * @brief 获取当前时间戳（秒级）
 * @return 当前时间戳（秒级）
 */
double getCurrentTimestampInSeconds();

/**
 * @brief 获取当前时间戳（毫秒级）
 * @return 当前时间戳（毫秒级）
 */
double getCurrentTimestampInMilliseconds();

/**
 * @brief 初始化 spdlog（控制台 + 可选文件）
 * @param logger_name logger 名字
 */
void initLogger(const std::string &logger_name = "lidar");

/**
 * @brief 初始化异步日志系统（console + file）
 */
void initAsyncLogger(const std::string &logger_name = "lidar");

/*
 * @brief 自定义颜色输出函数
 * @param [in] color 输出的颜色
 * @param [in] message 输出的消息
 * @param [in] log_path 日志文件路径
 */
void printColor(const std::string &color, const std::string &message, const std::string &log_path = "");

/**
 * @brief 按 tag 节流的彩色日志输出
 * @param color       [in] 颜色宏（RED/GREEN/MAGENTA 等）
 * @param tag         [in]  用于节流的标签（同一个 tag 在 throttle_ms 内只会真正输出一次）
 * @param message     [in]  日志内容
 * @param throttle_ms [in] 节流时间窗口，单位 ms；<=0 时不节流，相当于直接调用 printColor
 * @param log_path    [in] log_path 日志文件路径
 */
void printColorThrottle(const std::string &color, LogTag tag, const std::string &message, int throttle_ms,
                        const std::string &log_path = "");

/*
 * @brief 将角度限制在 -PI 到 PI 之间
 * @param [in,out] rotation 需要限制的角度
 */
void MappingRotation(double &rotation);

void MappingRotation(float &rotation);
} // namespace a2rl_lidar_ndt

#endif // SRC_COMMON_H_
