#pragma once
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstddef>
#include <deque>
#include <utility>

namespace eskf_localizer {
/** Bound asynchronous observations until both the physical clock and a committed
 * IMU sample cover their original Header. The payload is not yet a filter update.
 * Owner supplies the epoch/reset policy and performs sensor-specific validation
 * at release. No forward integration or timestamp modification is performed. */
template <class Payload> class CausalObservationQueue
{
public:
  using Clock = std::chrono::steady_clock;
  static constexpr size_t kCapacity = 16;
  static constexpr int64_t kWaitNs = 100000000;
  static constexpr int64_t kRosAgeNs = 250000000;
  static constexpr int64_t kImuAgeNs = 200000000;

  struct Entry
  {
    int64_t stamp_ns;
    Clock::time_point received;
    Payload payload;
  };
  enum class Decision
  {
    Wait,
    Ready,
    InvalidClock,
    Future,
    Expired,
    Duplicate,
    Capacity
  };

  static Decision
  classify(int64_t t, Clock::time_point received, int64_t ros, int64_t imu, Clock::time_point now)
  {
    if (t <= 0 || ros <= 0 || imu <= 0 || now < received) {
      return Decision::InvalidClock;
    }
    if (t - ros > kWaitNs || t - imu > kWaitNs) {
      return Decision::Future;
    }
    if (now - received >= std::chrono::nanoseconds(kWaitNs) || ros - t > kRosAgeNs ||
        imu - t > kImuAgeNs) {
      return Decision::Expired;
    }
    return t <= ros && t <= imu ? Decision::Ready : Decision::Wait;
  }

  Decision push(int64_t t,
                Clock::time_point received,
                Payload payload,
                int64_t ros,
                int64_t imu,
                Clock::time_point now)
  {
    const auto d = classify(t, received, ros, imu, now);
    if (d != Decision::Wait && d != Decision::Ready) {
      return d;
    }
    auto it =
        std::lower_bound(entries_.begin(), entries_.end(), t, [](const Entry& x, int64_t stamp) {
          return x.stamp_ns < stamp;
        });
    if (it != entries_.end() && it->stamp_ns == t) {
      return Decision::Duplicate;
    }
    if (entries_.size() >= kCapacity) {
      return Decision::Capacity;
    }
    entries_.insert(it, Entry{t, received, std::move(payload)});
    return d;
  }

  template <class Callback>
  void drain(int64_t ros, int64_t imu, Clock::time_point now, Callback callback)
  {
    size_t processed = 0;
    for (auto it = entries_.begin(); it != entries_.end() && processed < 2;) {
      const auto d = classify(it->stamp_ns, it->received, ros, imu, now);
      if (d == Decision::Wait) {
        ++it;
        continue;
      }
      auto entry = std::move(*it);
      it = entries_.erase(it);
      ++processed;
      callback(d, std::move(entry));
    }
  }

  void clear()
  {
    entries_.clear();
  }

  size_t size() const
  {
    return entries_.size();
  }

private:
  std::deque<Entry> entries_;
};
} // namespace eskf_localizer
