#include "eskf_localizer/estimation/radar_motion.hpp"
#include <Eigen/SVD>
#include <random>

namespace eskf_localizer {
using namespace Eigen;

RadarMotion
fitRadarMotion(const std::vector<RadarPoint>& points, int mask, const RadarFitOptions& opt)
{
  RadarMotion out;
  out.mask = mask;
  auto fail = [&](const char* why) {
    out.reason = why;
    out.axes = 0;
    return out;
  };
  if (mask <= 0 || mask > 15 || !(opt.tolerance > 0 && opt.max_condition > 1 && opt.max_std > 0) ||
      !std::isfinite(opt.tolerance + opt.max_condition + opt.max_std)) {
    return fail("CONFIG");
  }
  const bool planar = mask & (mask - 1);
  // Solve for L*wz in m/s. L is a declared unit scale, not a vehicle dimension.
  constexpr double L = 1.0; // m
  MatrixXd A(points.size(), 3);
  VectorXd y(points.size());
  std::vector<size_t> source;
  int n = 0;
  int64_t lo = INT64_MAX, hi = 0;
  for (const auto& p : points) {
    if (p.radar >= 4) {
      return fail("SOURCE");
    }
    if (!(mask & (1 << p.radar))) {
      continue;
    }
    if (!p.ray.allFinite() || std::abs(p.ray.norm() - 1) > 1e-5 || !p.lever_cross_ray.allFinite() ||
        !std::isfinite(p.radial)) {
      return fail("POINT_QUALITY");
    }
    if (!std::isfinite(p.interval) || p.interval < 20 || std::abs(p.radial) > .50001 * p.interval) {
      return fail("ALIAS_RISK");
    }
    lo = std::min(lo, p.stamp_ns);
    hi = std::max(hi, p.stamp_ns);
    A.row(n) = p.ray.transpose();
    if (planar) {
      A(n, 2) = p.lever_cross_ray.z() / L;
    }
    y[n++] = p.radial;
    source.push_back(p.radar);
    ++out.support[p.radar].valid;
  }
  if (n < 30) {
    return out;
  }
  if (lo < 0 || hi - lo > 5000000) {
    return fail("SYNC_GAP");
  }
  for (int i = 0; i < 4; ++i) {
    if ((mask & (1 << i)) && out.support[i].valid < 10) {
      return fail("MISSING_SOURCE");
    }
  }
  A.conservativeResize(n, 3);
  y.conservativeResize(n);
  // Generate hypotheses in the actual row space, including exactly rank-deficient scenes.
  JacobiSVD<MatrixXd> geometry(A, ComputeThinV);
  int rank = geometry.rank();
  out.rank = rank;
  if (!rank) {
    return fail("GEOMETRY");
  }
  std::mt19937 rng(2601);
  std::vector<int> best;
  double cost = INFINITY;
  for (int k = 0; k < 96; ++k) {
    Matrix3d M = Matrix3d::Zero();
    Vector3d b = Vector3d::Zero();
    int used = 0;
    for (int j = 0; j < rank; ++j) {
      int i = rng() % n;
      used |= 1 << source[i];
      M.row(j) = A.row(i);
      b[j] = y[i];
    }
    if (planar && !(used & (used - 1))) {
      continue;
    }
    JacobiSVD<Matrix3d> svd(M, ComputeFullU | ComputeFullV);
    svd.setThreshold(1e-7);
    if (svd.rank() != rank) {
      continue;
    }
    Vector3d s = svd.solve(b);
    if (!s.allFinite()) {
      continue;
    }
    std::vector<int> in;
    double loss = 0;
    for (int i = 0; i < n; ++i) {
      double r = A.row(i).dot(s) - y[i];
      if (std::abs(r) <= opt.tolerance) {
        in.push_back(i);
        loss += r * r;
      }
    }
    if (in.size() > best.size() || (in.size() == best.size() && loss < cost)) {
      best.swap(in);
      cost = loss;
    }
  }
  int m = out.inliers = best.size();
  if (!m) {
    return fail("GEOMETRY");
  }
  MatrixXd B(m, 3);
  VectorXd d(m);
  for (int j = 0; j < m; ++j) {
    int i = best[j];
    B.row(j) = A.row(i);
    d[j] = y[i];
    auto& t = out.support[source[i]];
    ++t.inliers;
    Vector3d row = A.row(i).transpose();
    if (planar) {
      row.z() *= L;
    }
    t.information.noalias() += row * row.transpose();
  }
  if (m < 30 || m < .60 * n) {
    return fail("OUTLIER_CONSENSUS");
  }
  for (auto& t : out.support) {
    if (t.valid && (t.inliers < 10 || t.inliers < .4 * t.valid)) {
      return fail("SOURCE_DISAGREEMENT");
    }
  }
  JacobiSVD<MatrixXd> svd(B, ComputeThinU | ComputeFullV);
  rank = out.rank = svd.rank();
  if (rank == 0 || m <= rank) {
    return fail("GEOMETRY");
  }
  const auto& w = svd.singularValues();
  out.condition = w[0] / w[rank - 1];
  Vector3d x = svd.solve(d);
  VectorXd r = B * x - d;
  out.rms = r.norm() / std::sqrt(m);
  if (!x.allFinite() || !std::isfinite(out.rms) || out.rms > opt.tolerance) {
    return fail("RESIDUAL");
  }
  Matrix3d cov = Matrix3d::Zero();
  for (int i = 0; i < rank; ++i) {
    cov.noalias() += svd.matrixV().col(i) * svd.matrixV().col(i).transpose() / (w[i] * w[i]);
  }
  cov *= r.squaredNorm() / (m - rank);
  if (planar) {
    x.z() /= L;
    cov.row(2) /= L;
    cov.col(2) /= L;
  }
  if (!cov.allFinite()) {
    return fail("COVARIANCE");
  }
  out.motion = x;
  out.covariance = cov;
  for (int j = 0; j < 3; ++j) {
    // Never report minimum-norm values with any dependence on the null space.
    if (svd.matrixV().row(j).tail(3 - rank).norm() > 1e-9) {
      out.motion[j] = NAN;
      out.covariance.row(j).setConstant(NAN);
      out.covariance.col(j).setConstant(NAN);
      continue;
    }
    if (j == 2) {
      continue;
    }
    out.directional_rms[j] = (B.col(j).array() * r.array()).matrix().norm() / B.col(j).norm();
    double amplification =
        w[0] *
        std::sqrt((svd.matrixV().row(j).head(rank).transpose().array() / w.head(rank).array())
                      .square()
                      .sum());
    if (amplification <= opt.max_condition && cov(j, j) <= opt.max_std * opt.max_std) {
      out.axes |= 1 << j;
    }
  }
  if (!out.axes) {
    return fail("DIRECTION_GEOMETRY");
  }
  out.reason = out.axes == 3 ? "OK" : "PARTIAL";
  return out;
}
} // namespace eskf_localizer
