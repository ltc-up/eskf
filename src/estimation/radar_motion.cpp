#include "eskf_localizer/estimation/radar_motion.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

namespace eskf_localizer {
using namespace Eigen;

RadarMotion fitRadarFa24R0(const std::vector<RadarPoint>& points)
{
  RadarMotion out;
  auto fail = [&](const char* why) { out.reason = why; return out; };
  if (points.size() < 30) return fail("R0_POINTS");
  MatrixXd A(points.size(), 3);
  VectorXd b(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const auto& p = points[i];
    if (!p.ray.allFinite() || !p.lever_cross_ray.allFinite() || !std::isfinite(p.radial))
      return fail("R0_NONFINITE");
    A.row(i) << p.ray.x(), p.ray.y(), p.lever_cross_ray.z();
    b[i] = p.radial;
  }
  auto solve = [&](const VectorXd& w) -> Vector3d {
    Matrix3d M = A.transpose() * w.asDiagonal() * A;
    return M.ldlt().solve(A.transpose() * w.asDiagonal() * b);
  };
  Vector3d x = solve(VectorXd::Ones(b.size()));
  if (!x.allFinite()) return fail("R0_RANK");
  for (int i = 0; i < 12; ++i) {
    VectorXd e = A * x - b;
    VectorXd w = (0.05 / e.array().abs().max(1e-12)).min(1.0).matrix();
    Vector3d next = solve(w);
    if (!next.allFinite()) return fail("R0_RANK");
    double delta = (next - x).norm();
    x = next;
    if (delta < 1e-8) break;
  }
  VectorXd e = A * x - b;
  VectorXd w = (e.array().abs() <= 0.05).cast<double>();
  int n = int(w.sum());
  if (n < 30 || n < 0.6 * b.size()) return fail("R0_CONSENSUS");
  x = solve(w);
  Matrix3d M = A.transpose() * w.asDiagonal() * A;
  Matrix3d scale = Matrix3d::Identity(); scale(2,2) = 0.5;
  SelfAdjointEigenSolver<Matrix3d> eig(scale * M * scale, EigenvaluesOnly);
  if (!x.allFinite() || eig.info() != Success || eig.eigenvalues()[0] <= 0)
    return fail("R0_RANK");
  out.condition = std::sqrt(eig.eigenvalues()[2] / eig.eigenvalues()[0]);
  if (!std::isfinite(out.condition) || out.condition >= 10) return fail("R0_GEOMETRY");
  out.motion = x;
  out.inliers = n;
  out.rank = 3;
  out.axes = 3;
  out.rms = ((A*x-b).array().square() * w.array()).sum() > 0
      ? std::sqrt(((A*x-b).array().square() * w.array()).sum()/n) : 0.;
  out.reason = "R0_OK";
  return out;
}

RadarDirectionalDiagnostic
fitRadarFa24R0Gyro(const std::vector<RadarPoint>& points, double yaw_rate_rad_s)
{
  RadarDirectionalDiagnostic out;
  if (points.size() < 30 || !std::isfinite(yaw_rate_rad_s)) return out;
  auto solve = [&](const Eigen::Vector2d& prior, int stage, Eigen::Vector2d& x,
                   Eigen::Matrix2d& M, size_t& n) -> bool {
    M.setZero(); Eigen::Vector2d rhs = Eigen::Vector2d::Zero(); n = 0;
    for (const auto& q : points) {
      const Eigen::Vector2d a = q.ray.head<2>();
      const double b = q.radial - q.lever_cross_ray.z() * yaw_rate_rad_s;
      if (!a.allFinite() || !std::isfinite(b)) return false;
      double w = 1.;
      if (stage) {
        const double d = std::abs(a.dot(prior) - b);
        w = stage == 2 ? (d <= .05 ? 1. : 0.) : std::min(1., .05 / std::max(1e-12, d));
      }
      if (w > 0) { M.noalias() += w * a * a.transpose(); rhs.noalias() += w * a * b; ++n; }
    }
    if (n < 30) return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> e(M, Eigen::EigenvaluesOnly);
    if (e.info() != Eigen::Success || e.eigenvalues()[0] <= 1e-12 ||
        !e.eigenvalues().allFinite()) return false;
    x = M.ldlt().solve(rhs);
    return x.allFinite();
  };
  Eigen::Vector2d x = Eigen::Vector2d::Zero(), next; Eigen::Matrix2d M; size_t n = 0;
  if (!solve(x, 0, next, M, n)) return out;
  x = next;
  for (int j = 0; j < 12; ++j) {
    if (!solve(x, 1, next, M, n)) return out;
    const double delta = (next - x).norm(); x = next;
    if (delta < 1e-8) break;
  }
  if (!solve(x, 2, next, M, n) || n < .6 * points.size()) return out;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> e(M, Eigen::EigenvaluesOnly);
  if (e.info() != Eigen::Success || e.eigenvalues()[0] <= 1e-12) return out;
  out.velocity = next;
  out.condition = std::sqrt(e.eigenvalues()[1] / e.eigenvalues()[0]);
  out.inlier_fraction = double(n) / points.size();
  out.ok = std::isfinite(out.condition) && out.condition < 10.;
  return out;
}

} // namespace eskf_localizer
