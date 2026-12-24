#include "eskf_localizer/adapters/radar_adapter.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <tf2/exceptions.h>

namespace eskf_localizer {
namespace {
int64_t stamp(const builtin_interfaces::msg::Time& t)
{
  return int64_t(t.sec) * 1000000000LL + t.nanosec;
}

bool finiteTransform(const geometry_msgs::msg::TransformStamped& t)
{
  Eigen::Quaterniond q(t.transform.rotation.w,
                       t.transform.rotation.x,
                       t.transform.rotation.y,
                       t.transform.rotation.z);
  Eigen::Vector3d l(
      t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
  return q.coeffs().allFinite() && std::abs(q.norm() - 1.) < 1e-3 && l.allFinite() &&
         l.norm() < 20.;
}
} // namespace

void RadarAdapter::staticTransforms(const tf2_msgs::msg::TFMessage& message)
{
  for (const auto& t : message.transforms) {
    if (!finiteTransform(t)) {
      continue;
    }
    auto it = static_transforms_.find(t.child_frame_id);
    if (it != static_transforms_.end()) {
      const auto& old = it->second;
      if (old.header.frame_id != t.header.frame_id || old.transform != t.transform) {
        // A changing static transform must not silently change the measurement model.
        static_conflict_ = true;
      }
      continue;
    }
    if (static_tf_.setTransform(t, "eskf_radar_tf_static", true)) {
      static_transforms_.emplace(t.child_frame_id, t);
    }
  }
}

void RadarAdapter::resetFrames()
{
  pending_ = {};
  last_stamp_ = {};
}

std::optional<RadarAdapter::Bundle>
RadarAdapter::ingest(size_t i, const Cloud::ConstSharedPtr& cloud, std::string& reason, int mask, bool fa24_r0, int64_t sync_ns)
{
  if (sync_ns < kSyncNs || sync_ns > 10000000 || (sync_ns != kSyncNs && !fa24_r0)) {
    reason = "SYNC_CONFIG";
    return {};
  }
  if (i >= 4 || mask < 1 || mask > 15 || !(mask & (1 << i)) || !cloud ||
      cloud->header.frame_id != frames[i]) {
    reason = "FRAME_INVALID";
    return {};
  }
  const auto t = stamp(cloud->header.stamp);
  if (t <= 0 || t <= last_stamp_[i]) {
    reason = "DUPLICATE_OR_OLD";
    return {};
  }
  last_stamp_[i] = t;
  pending_[i] = cloud;
  for (size_t j = 0; j < 4; ++j) {
    if ((mask & (1 << j)) && !pending_[j]) {
      reason = "SYNC_WAIT";
      return {};
    }
  }
  int64_t lo = t, hi = t;
  for (const auto& p : pending_) {
    if (p) {
      auto s = stamp(p->header.stamp);
      lo = std::min(lo, s);
      hi = std::max(hi, s);
    }
  }
  if (hi - lo > sync_ns) {
    for (auto& p : pending_) {
      if (p && stamp(p->header.stamp) < hi - sync_ns) {
        p.reset();
      }
    }
    reason = "SYNC_GAP";
    return {};
  }
  auto input = pending_;
  pending_ = {}; // never reuse a radar frame
  if (static_conflict_) {
    reason = "STATIC_TF_CONFLICT";
    return {};
  }
  Bundle result;
  result.stamp_ns = hi;
  for (size_t k = 0; k < 4; ++k) {
    if (!(mask & (1 << k))) {
      continue;
    }
    const auto& m = *input[k];
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = static_tf_.lookupTransform("base_link", frames[k], tf2::TimePointZero);
    } catch (const tf2::TransformException&) {
      reason = "STATIC_TF_MISSING";
      return {};
    }
    if (!finiteTransform(tf)) {
      reason = "STATIC_TF_INVALID";
      return {};
    }
    Eigen::Quaterniond q(tf.transform.rotation.w,
                         tf.transform.rotation.x,
                         tf.transform.rotation.y,
                         tf.transform.rotation.z);
    Eigen::Vector3d l(
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
    const Eigen::Matrix3d R = q.normalized().toRotationMatrix();
    if (m.is_bigendian || !m.point_step || uint64_t(m.width) * m.height > 8192U ||
        uint64_t(m.row_step) < uint64_t(m.width) * m.point_step ||
        uint64_t(m.data.size()) < uint64_t(m.row_step) * m.height) {
      reason = "CLOUD_LAYOUT";
      return {};
    }
    const std::array<const char*, 5> names{"x", "y", "z", "velocity", "velocity_interval"};
    std::array<size_t, 5> off{};
    for (size_t j = 0; j < names.size(); ++j) {
      auto f = std::find_if(
          m.fields.begin(), m.fields.end(), [&](const auto& a) { return a.name == names[j]; });
      if (f == m.fields.end() || f->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
          f->count != 1 || uint64_t(f->offset) + sizeof(float) > m.point_step) {
        reason = "CLOUD_FIELDS";
        return {};
      }
      off[j] = f->offset;
    }
    result.total[k] = size_t(m.width) * m.height;
    std::array<int, 3> extra{-1, -1, -1};
    const char* quality[] = {"snr", "rcs", "confidence"};
    for (const auto& field : m.fields) {
      for (int j = 0; j < 3; ++j) {
        if (field.name == quality[j] && field.count == 1 && field.datatype == field.FLOAT32 &&
            uint64_t(field.offset) + 4 <= m.point_step) {
          extra[j] = field.offset;
        }
      }
    }
    size_t count = 0;
    for (uint32_t row = 0; row < m.height; ++row) {
      for (uint32_t col = 0; col < m.width; ++col) {
        const uint8_t* p = m.data.data() + size_t(row) * m.row_step + size_t(col) * m.point_step;
        float z[5];
        for (size_t j = 0; j < 5; ++j) {
          std::memcpy(&z[j], p + off[j], sizeof(float));
        }
        if (!std::all_of(z, z + 5, [](float a) { return std::isfinite(a); })) {
          ++result.bad_quality[k];
          continue;
        }
        const Eigen::Vector3d raw(z[0], z[1], z[2]);
        if (raw.norm() <= .5) {
          ++result.bad_quality[k];
          continue;
        }
        if (!fa24_r0 && (z[4] < 20. || std::abs(z[3]) > z[4] * .50001)) {
          ++result.alias[k];
          continue;
        }
        Eigen::Vector3d u = R * raw.normalized();
        result.points.push_back({u, l.cross(u), -z[3], z[4], k});
        auto& point = result.points.back();
        point.origin = l;
        point.local_ray = raw.normalized();
        point.stamp_ns = stamp(m.header.stamp);
        float* fields[] = {&point.snr, &point.rcs, &point.confidence};
        for (int j = 0; j < 3; ++j) {
          if (extra[j] >= 0) {
            std::memcpy(fields[j], p + extra[j], 4);
          }
        }
        ++count;
      }
    }
    if (!fa24_r0 && count < 10) {
      reason = "RADAR_POINTS";
      return {};
    }
  }
  reason = "SYNC_COMPLETE";
  return result;
}

bool RadarAdapter::eligible(
    double wheel, const Eigen::Vector3d& predicted, double displacement, double dt, bool kistler)
{
  return !kistler && std::isfinite(wheel) && std::abs(wheel) <= .8 && predicted.allFinite() &&
         predicted.head<2>().norm() <= 1. && std::isfinite(displacement) && dt >= .15 &&
         dt <= .25 && displacement / dt <= 1.;
}

std::optional<RadarAdapter::Fit> RadarAdapter::estimate(const std::vector<Point>& points,
                                                        const Eigen::Vector3d& omega,
                                                        double wheel,
                                                        std::string& reason,
                                                        bool offline)
{
  if (points.size() < 30 || !omega.allFinite() || (!offline && omega.norm() > .5) ||
      !std::isfinite(wheel) || (!offline && std::abs(wheel) > .8)) {
    reason = "MOTION_OR_POINT_GATE";
    return {};
  }
  const double tau = .12 + .008726646259971648 * std::abs(wheel);
  Eigen::Vector3d x(wheel, 0., 0.);
  Eigen::Matrix3d sensitivity = Eigen::Matrix3d::Zero();
  auto linear = [&](bool trim) -> std::optional<Eigen::Vector3d> {
    Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    for (const auto& p : points) {
      if (!p.ray.allFinite() || !p.lever_cross_ray.allFinite() || !std::isfinite(p.radial) ||
          !std::isfinite(p.interval) || p.interval < 20. ||
          std::abs(p.radial) > p.interval * .50001 || p.radar >= 4) {
        return {};
      }
      // No ambiguity branch is inferred from ESKF or low/zero wheel. Only
      // unwrapped observations consistent with the independently bounded speed.
      const double y = p.radial - omega.dot(p.lever_cross_ray), e = p.ray.dot(x) - y;
      const double w =
          trim ? double(std::abs(e) <= 2 * tau) : std::min(1., tau / std::max(1e-12, std::abs(e)));
      if (trim) {
        sensitivity.noalias() += w * p.ray * p.lever_cross_ray.transpose();
      }
      M.noalias() += w * p.ray * p.ray.transpose();
      b.noalias() += w * p.ray * y;
    }
    Eigen::LDLT<Eigen::Matrix3d> ld(M);
    if (ld.info() != Eigen::Success || !ld.isPositive()) {
      return {};
    }
    if (trim) {
      sensitivity = ld.solve(sensitivity).eval();
    }
    Eigen::Vector3d z = ld.solve(b);
    if (!z.allFinite()) {
      return {};
    }
    return z;
  };
  for (int i = 0; i < 12; ++i) {
    auto nx = linear(false);
    if (!nx) {
      reason = "SINGULAR";
      return {};
    }
    double d = (*nx - x).norm();
    x = *nx;
    if (d < 1e-7) {
      break;
    }
  }
  auto polished = linear(true);
  if (!polished) {
    reason = "INLIER_SINGULAR";
    return {};
  }
  x = *polished;
  Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
  size_t n = 0;
  std::array<size_t, 4> cnt{}, inl{};
  for (const auto& p : points) {
    ++cnt[p.radar];
    if (std::abs(p.ray.dot(x) + omega.dot(p.lever_cross_ray) - p.radial) <= 2 * tau) {
      ++n;
      ++inl[p.radar];
      M.noalias() += p.ray * p.ray.transpose();
    }
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(M, Eigen::EigenvaluesOnly);
  const double cond = es.eigenvalues().minCoeff() > 0
                          ? std::sqrt(es.eigenvalues().maxCoeff() / es.eigenvalues().minCoeff())
                          : 1e9;
  if (n < 30 || double(n) / points.size() < .6 || !std::isfinite(cond) || cond >= 10. ||
      (!offline && (std::abs(x.x()) > .5 || std::abs(x.y()) > .5 || std::abs(x.z()) > .3))) {
    reason = "FIT_QUALITY_OR_SPEED";
    return {};
  }
  for (size_t k = 0; k < 4; ++k) {
    if (cnt[k] < 10 || inl[k] < 10 || double(inl[k]) / cnt[k] < .4) {
      reason = "PER_RADAR_INLIERS";
      return {};
    }
  }
  reason = "QUALIFIED";
  return Fit{x, double(n) / points.size(), cond, sensitivity};
}
} // namespace eskf_localizer
