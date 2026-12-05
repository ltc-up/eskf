#pragma once

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <pthread.h>
#include <thread>

namespace a2rl_lidar_ndt
{
// Ownership-only handoff. Replaced messages never reach point-cloud conversion.
class LatestLidarMailbox
{
public:
  using Message = std::unique_ptr<sensor_msgs::msg::PointCloud2>;

  void put(Message message)
  {
    if (!message) {return;}
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopped_) {return;}
      if (latest_) {++drops_;}
      latest_.swap(message);
    }
    cv_.notify_one();
    // Destroy the replaced message outside the mailbox lock.
  }

  Message take(std::uint64_t & frame_id)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [this] {return stopped_ || latest_;});
    if (stopped_) {return nullptr;}
    frame_id = ++sequence_;
    return std::move(latest_);
  }

  void stop()
  {
    Message discarded;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
      discarded = std::move(latest_);
    }
    cv_.notify_all();
  }

  std::uint64_t drops() const noexcept {return drops_.load();}

private:
  std::mutex mutex_;
  std::condition_variable cv_;
  Message latest_;
  bool stopped_ = false;
  std::uint64_t sequence_ = 0;
  std::atomic<std::uint64_t> drops_{0};
};

// Synchronous from the dispatcher's perspective. Objects used by compute remain
// alive through join; exceptions are rethrown only after native-thread cleanup.
template<typename Compute>
void runJoinedFrameWorker(Compute compute)
{
  std::exception_ptr error;
  std::thread worker([&compute, &error] {
    pthread_setname_np(pthread_self(), "ndt_frame");
    try {
      compute();
    } catch (...) {
      error = std::current_exception();
    }
  });
  worker.join();
  if (error) {std::rethrow_exception(error);}
}
}  // namespace a2rl_lidar_ndt
