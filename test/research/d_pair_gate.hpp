#pragma once

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <chrono>
#include <charconv>
#include <cmath>
#include <map>
#include <set>
#include <limits>
#include <optional>
#include <string>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>

namespace eskf_localizer {
// Research consumer contract only. Raw is used for qualification, never as D
// covariance. D remains an unknown-covariance estimate; this does not authorize
// use by the production Observer or controller.
class DPairGate
{
public:
  using O = nav_msgs::msg::Odometry;
  using H = diagnostic_msgs::msg::DiagnosticArray;
  using Clock = std::chrono::steady_clock;
  static constexpr int64_t kDeadlineNs = 50000000;
  static constexpr size_t kCapacity = 32;

  struct Result
  {
    O::ConstSharedPtr sample;
    H::ConstSharedPtr health;
  };

  void tick(int64_t now, Clock::time_point wall)
  {
    if (now < clock_) {
      entries_.clear();
      expired_.clear();
      floor_ = retired_floor_ = 0;
      valid_ = false;
    }
    clock_ = now;
    expired_.erase(expired_.begin(), expired_.lower_bound(now - kDeadlineNs));
    for (auto it = entries_.begin(); it != entries_.end();) {
      if (it->first < now - kDeadlineNs ||
          wall - it->second.first > std::chrono::nanoseconds(kDeadlineNs)) {
        // Steady expiry is per Header. A future partial can expire before
        // an older, still fresh triple while ROS time is paused.
        if (it->first >= now - kDeadlineNs) {
          expired_.insert(it->first);
          if (expired_.size() > kCapacity) {
            retired_floor_ = std::max(retired_floor_, *expired_.begin());
            expired_.erase(expired_.begin());
          }
        }
        it = entries_.erase(it);
      } else {
        ++it;
      }
    }
    if (valid_ && (std::abs(now - floor_) > kDeadlineNs ||
                   wall - received_ > std::chrono::nanoseconds(kDeadlineNs))) {
      valid_ = false;
    }
  }

  bool valid() const
  {
    return valid_;
  }

  int64_t stamp() const
  {
    return floor_;
  }

  Clock::time_point firstReceipt() const
  {
    return received_;
  }

  size_t pending() const
  {
    return entries_.size();
  }

  void revoke()
  {
    valid_ = false;
    entries_.clear();
  }

  std::optional<Result> put(O::ConstSharedPtr raw,
                            O::ConstSharedPtr d,
                            H::ConstSharedPtr h,
                            int64_t now,
                            Clock::time_point wall)
  {
    tick(now, wall);
    if (int(bool(raw)) + int(bool(d)) + int(bool(h)) != 1) {
      return {};
    }
    const auto& head = raw ? raw->header : d ? d->header : h->header;
    const int64_t t = int64_t(head.stamp.sec) * 1000000000LL + head.stamp.nanosec;
    if (now <= 0 || t <= 0 || head.stamp.nanosec >= 1000000000U ||
        std::abs(t - now) > kDeadlineNs) {
      return {};
    }
    const bool valid_h = !h || (h->status.size() == 1 && h->status[0].name == "rear_tracker" &&
                                h->status[0].hardware_id == "research" && h->status[0].level == 0 &&
                                h->status[0].message == "VALID");
    if (!valid_h) {
      invalidate(t);
      return {};
    }
    if (expired_.count(t) || t <= std::max(floor_, retired_floor_)) {
      return {}; // expired or accepted Headers cannot restart pairing
    }
    auto [it, inserted] = entries_.try_emplace(t);
    if (inserted) {
      it->second.first = wall;
    }
    auto& i = it->second;
    if (raw && !i.raw) {
      i.raw = std::move(raw);
    }
    if (d && !i.d) {
      i.d = std::move(d);
    }
    if (h && !i.health) {
      i.health = std::move(h);
    }
    while (entries_.size() > kCapacity) {
      retired_floor_ = std::max(retired_floor_, entries_.begin()->first);
      entries_.erase(entries_.begin());
    }
    return takeReady(now, wall);
  }

  // A complete triple may lead the receiver's /clock. Retain it until the
  // physical Header is covered, then publish exactly once; never restamp it
  // or replace the last usable pair with a future state.
  std::optional<Result> takeReady(int64_t now, Clock::time_point wall)
  {
    tick(now, wall);
    auto it = entries_.begin();
    for (; it != entries_.end() && it->first <= now; ++it) {
      if (it->first > std::max(floor_, retired_floor_) && it->second.raw && it->second.d &&
          it->second.health) {
        break;
      }
    }
    if (it == entries_.end() || it->first > now) {
      return {};
    }
    const int64_t t = it->first;
    auto& i = it->second;
    auto field = [&](const std::string& key) {
      double x = std::numeric_limits<double>::quiet_NaN();
      int count = 0;
      for (const auto& kv : i.health->status[0].values) {
        if (kv.key == key) {
          ++count;
          auto end = kv.value.data() + kv.value.size();
          const auto r = std::from_chars(kv.value.data(), end, x);
          if (r.ec != std::errc{} || r.ptr != end) {
            return std::numeric_limits<double>::quiet_NaN();
          }
        }
      }
      return count == 1 ? x : std::numeric_limits<double>::quiet_NaN();
    };
    const auto& a = i.raw->pose.pose.position;
    const auto& b = i.d->pose.pose.position;
    const auto residual = std::hypot(a.x - b.x, a.y - b.y);
    if (!odomValid(*i.raw, false) || !odomValid(*i.d, true) ||
        i.raw->pose.covariance[0] * .225 >= 3. || field("valid") != 1. || field("status") != 0. ||
        field("covariance_available") != 0. || !std::isfinite(field("correction_x_m")) ||
        !std::isfinite(field("correction_y_m")) ||
        !(residual <= .30 && std::abs(residual - field("residual_m")) <= .00000051)) {
      invalidate(t);
      return {};
    }
    Result result{i.d, i.health};
    received_ = i.first;
    floor_ = t;
    valid_ = true;
    entries_.erase(entries_.begin(), entries_.upper_bound(t));
    return result;
  }

private:
  struct Item
  {
    O::ConstSharedPtr raw, d;
    H::ConstSharedPtr health;
    Clock::time_point first{};
  };

  std::map<int64_t, Item> entries_;
  std::set<int64_t> expired_;
  int64_t floor_ = 0, retired_floor_ = 0, clock_ = 0;
  Clock::time_point received_{};
  bool valid_ = false;

  void invalidate(int64_t t)
  {
    if (t < floor_) {
      return;
    }
    floor_ = t;
    valid_ = false;
    entries_.erase(entries_.begin(), entries_.upper_bound(t));
  }

  static bool covarianceValid(const std::array<double, 36>& values)
  {
    // Normalize each axis independently so mixed units and large variances
    // cannot hide an invalid small block. Permit singular PSD matrices.
    Eigen::Matrix<double, 6, 6> correlation;
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 6; ++j) {
        const double scale = std::sqrt(values[7 * i]) * std::sqrt(values[7 * j]);
        const double entry = values[6 * i + j];
        if (scale == 0. && entry != 0.) {
          return false;
        }
        correlation(i, j) = scale == 0. ? 0. : entry / scale;
      }
    }
    constexpr double tolerance = 1e-10;
    if (!correlation.allFinite() || correlation.cwiseAbs().maxCoeff() > 1. + tolerance ||
        (correlation - correlation.transpose()).cwiseAbs().maxCoeff() > tolerance) {
      return false;
    }
    Eigen::SelfAdjointEigenSolver<decltype(correlation)> solver(correlation,
                                                                Eigen::EigenvaluesOnly);
    return solver.info() == Eigen::Success && solver.eigenvalues().minCoeff() >= -tolerance;
  }

  static bool odomValid(const O& m, bool unknown)
  {
    if (m.header.frame_id != "map" || m.child_frame_id != "base_link") {
      return false;
    }
    const auto& p = m.pose.pose.position;
    const auto& q = m.pose.pose.orientation;
    const auto& v = m.twist.twist.linear;
    const auto& w = m.twist.twist.angular;
    for (double x : {p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z}) {
      if (!std::isfinite(x)) {
        return false;
      }
    }
    if (std::abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.) > 1e-3) {
      return false;
    }
    for (size_t i = 0; i < 36; ++i) {
      const auto a = m.pose.covariance[i], b = m.twist.covariance[i];
      if (unknown) {
        if (!(std::isnan(a) && std::isnan(b))) {
          return false;
        }
      } else if (!std::isfinite(a) || !std::isfinite(b) || (i % 7 == 0 && (a < 0 || b < 0))) {
        return false;
      }
    }
    return unknown || (covarianceValid(m.pose.covariance) && covarianceValid(m.twist.covariance));
  }
};
} // namespace eskf_localizer
