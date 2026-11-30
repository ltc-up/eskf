#include "fusion_candidates.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include <Eigen/Cholesky>
#include "eskf_localizer/kalman_filter/covariance.hpp"

namespace i7f {
namespace {
using Clock = std::chrono::steady_clock;
uint64_t elapsed(Clock::time_point start)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count();
}
bool correctionValid(const Vector15& d)
{
  return d.allFinite() && d.segment<3>(6).norm() <= 0.15 &&
         d.segment<3>(9).norm() <= 0.03 && d.segment<3>(12).norm() <= 0.3;
}
} // namespace

CloneCandidate::CloneCandidate(Estimate initial, ImuNoise noise, Eigen::Vector3d lever,
                               Eigen::Vector3d optical_in_imu,
                               Eigen::Matrix3d R_imu_optical)
    : states_{initial.x}, P_(initial.P), noise_(noise), lidar_(lever),
      wheel_(lever), optical_(optical_in_imu, R_imu_optical)
{
  cost_.peak_covariance_bytes = sizeof(double) * 15 * 15;
}

int CloneCandidate::indexOf(int64_t stamp_ns) const
{
  for (size_t i = 0; i < states_.size(); ++i) {
    if (states_[i].stamp_ns == stamp_ns) return static_cast<int>(i);
  }
  return -1;
}

Estimate CloneCandidate::current() const
{
  Estimate out;
  out.x = states_.back();
  const Eigen::Index last = 15 * (states_.size() - 1);
  out.P = P_.block<15, 15>(last, last);
  return out;
}

bool CloneCandidate::at(int64_t t, Estimate& out) const
{
  int i = indexOf(t);
  if (i < 0) return false;
  out.x = states_[i];
  out.P = P_.block<15, 15>(15 * i, 15 * i);
  return true;
}

bool CloneCandidate::advance(const ImuSample& held, int64_t next_ns)
{
  const auto start = Clock::now();
  if (next_ns <= states_.back().stamp_ns ||
      next_ns - held.stamp_ns > static_cast<int64_t>(2e9 * noise_.max_interval_s)) return false;
  const double dt = (next_ns - states_.back().stamp_ns) * 1e-9;
  Estimate next = current();
  PropagationMatrices m;
  if (!propagate(next, held, dt, noise_, nullptr, &m) || next.x.stamp_ns != next_ns) return false;
  const Eigen::Index old_dim = P_.rows();
  Eigen::MatrixXd joined = Eigen::MatrixXd::Zero(old_dim + 15, old_dim + 15);
  joined.topLeftCorner(old_dim, old_dim) = P_;
  joined.bottomLeftCorner(15, old_dim) = m.F * P_.bottomRows(15);
  joined.topRightCorner(old_dim, 15) = joined.bottomLeftCorner(15, old_dim).transpose();
  joined.bottomRightCorner(15, 15) = next.P;
  P_.swap(joined);
  states_.push_back(next.x);
  cost_.peak_covariance_bytes = std::max(cost_.peak_covariance_bytes,
                                         static_cast<size_t>(P_.size() * sizeof(double)));
  cost_.peak_snapshot_bytes = std::max(cost_.peak_snapshot_bytes,
                                        states_.size() * sizeof(EskfState));
  const auto duration = elapsed(start);
  cost_.propagate_ns += duration;
  cost_.propagate_samples_ns.push_back(duration);
  ++cost_.operations;
  return true;
}

bool CloneCandidate::updateBlock(size_t index, const LinearizedObservation& o)
{
  const auto start = Clock::now();
  const Eigen::Index n = P_.rows(), m = o.residual.size();
  if (index >= states_.size() || m < 1 || o.H.rows() != m || o.H.cols() != 15 ||
      o.R.rows() != m || o.R.cols() != m || !o.residual.allFinite() ||
      !o.H.allFinite() || !o.R.allFinite() || o.R.llt().info() != Eigen::Success) return false;
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(m, n);
  H.block(0, 15 * index, m, 15) = o.H;
  Eigen::MatrixXd S = H * P_ * H.transpose() + o.R;
  Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
  if (ldlt.info() != Eigen::Success || (ldlt.vectorD().array() <= 0).any()) return false;
  Eigen::MatrixXd K = ldlt.solve(H * P_).transpose();
  Eigen::VectorXd d = K * o.residual;
  for (size_t i = 0; i < states_.size(); ++i) {
    if (!correctionValid(d.segment<15>(15 * i))) return false;
  }
  Eigen::MatrixXd I_KH = Eigen::MatrixXd::Identity(n, n) - K * H;
  Eigen::MatrixXd posterior = I_KH * P_ * I_KH.transpose() + K * o.R * K.transpose();
  Eigen::MatrixXd reset = Eigen::MatrixXd::Identity(n, n);
  for (size_t i = 0; i < states_.size(); ++i) {
    reset.block<15, 15>(15 * i, 15 * i) = resetJacobian(d.segment<15>(15 * i));
  }
  posterior = (reset * posterior * reset.transpose()).eval();
  posterior = (0.5 * (posterior + posterior.transpose())).eval();
  // The full clone joint is positive semidefinite: process noise has fewer
  // channels than the 15D state, so a newly copied clone can make it singular.
  // Requiring full LLT positivity here would reject a mathematically valid
  // augmented state. The current marginal and innovation must remain SPD.
  if (!posterior.allFinite() ||
      !validCovariance(posterior.bottomRightCorner<15, 15>())) return false;
  // All potentially failing work precedes mutation: the joint update is atomic.
  for (size_t i = 0; i < states_.size(); ++i) inject(states_[i], d.segment<15>(15 * i));
  P_.swap(posterior);
  const auto duration = elapsed(start);
  cost_.update_ns += duration;
  cost_.update_samples_ns.push_back(duration);
  ++cost_.operations;
  return true;
}

bool CloneCandidate::updateWheel(const ImuSample& imu, const WheelVelocityMeasurement& z)
{
  if (!wheel_.valid(states_.back(), imu.omega, z)) return false;
  return updateBlock(states_.size() - 1, wheel_.linearize(states_.back(), imu.omega, z));
}

bool CloneCandidate::updateOptical(const ImuSample& imu, const OpticalVelocityMeasurement& z)
{
  if (!optical_.valid(z)) return false;
  auto o = optical_.linearize(states_.back(), imu.omega, z);
  if (o.residual.cwiseAbs().maxCoeff() > 5.) return false;
  return updateBlock(states_.size() - 1, o);
}

bool CloneCandidate::schedule(const PoseFactor& f)
{
  if (f.shares < 1 || f.header_ns <= states_.front().stamp_ns ||
      factors_.count(f.id)) return false;
  for (const auto& [id, prior] : factors_) {
    (void)id;
    if (prior.header_ns == f.header_ns) return false;
  }
  int i = indexOf(f.header_ns);
  if (i < 0) return false;
  auto o = lidar_.linearize(states_[i], f.z);
  Estimate probe;
  at(f.header_ns, probe);
  if (!lidar_.physicalGate(probe.x, f.z)) return false;
  auto gate = josephUpdate(probe, o); // only the original full-R prior is gated
  if (!gate.accepted) return false;
  auto accepted = f;
  accepted.accepted = true;
  accepted.gate_nis = gate.nis;
  factors_.emplace(f.id, std::move(accepted));
  return true;
}

bool CloneCandidate::release(uint64_t id)
{
  auto it = factors_.find(id);
  if (it == factors_.end() || it->second.released >= it->second.shares) return false;
  int i = indexOf(it->second.header_ns);
  if (i < 0) return false;
  auto o = lidar_.linearize(states_[i], it->second.z);
  o.R *= it->second.shares;
  o.nis_limit = 0.; // the physical observation was gated exactly once
  if (!updateBlock(i, o)) return false;
  ++it->second.released;
  return true;
}

bool CloneCandidate::pruneBefore(int64_t t)
{
  int i = indexOf(t);
  if (i <= 0) return false;
  for (const auto& [id, f] : factors_) {
    (void)id;
    if (f.released < f.shares && f.header_ns < t) return false;
  }
  const Eigen::Index offset = 15 * i;
  P_ = P_.bottomRightCorner(P_.rows() - offset, P_.cols() - offset).eval();
  states_.erase(states_.begin(), states_.begin() + i);
  return true;
}

bool CloneCandidate::malformedShareRejectedForTest(uint64_t id)
{
  auto it = factors_.find(id);
  if (it == factors_.end()) return false;
  int index = indexOf(it->second.header_ns);
  if (index < 0) return false;
  const auto old = it->second;
  const auto before = current();
  const auto P_before = P_;
  it->second.z.p_base.x() = std::numeric_limits<double>::quiet_NaN();
  it->second.released = 0;
  const bool rejected = !release(id);
  it->second = old;
  return rejected && (P_ - P_before).cwiseAbs().maxCoeff() == 0. &&
         (current().x.p - before.x.p).norm() == 0.;
}

ReplayCandidate::ReplayCandidate(Estimate initial, ImuNoise noise, Eigen::Vector3d lever,
                                 Eigen::Vector3d optical_in_imu,
                                 Eigen::Matrix3d R_imu_optical, ImuSample held)
    : base_(initial), base_imu_(held), noise_(noise), lidar_(lever),
      wheel_(lever), optical_(optical_in_imu, R_imu_optical)
{
  cost_.peak_covariance_bytes = sizeof(Matrix15);
}

int ReplayCandidate::indexOf(int64_t t) const
{
  const auto it = std::lower_bound(ticks_.begin(), ticks_.end(), t,
      [](const Tick& tick, int64_t stamp) { return tick.stamp_ns < stamp; });
  return it != ticks_.end() && it->stamp_ns == t ? static_cast<int>(it - ticks_.begin()) : -1;
}

ImuSample ReplayCandidate::heldAt(size_t index) const
{
  ImuSample held = base_imu_;
  for (size_t i = 0; i <= index && i < ticks_.size(); ++i)
    if (ticks_[i].imu_update) held = ticks_[i].current;
  return held;
}

void ReplayCandidate::removeTick(size_t index)
{
  if (index >= ticks_.size()) return;
  ticks_.erase(ticks_.begin() + index);
  history_.erase(history_.begin() + index);
}

bool ReplayCandidate::ensureTick(int64_t stamp_ns, size_t& index, bool& inserted)
{
  inserted = false;
  if (stamp_ns <= base_.x.stamp_ns) return false;
  auto it = std::lower_bound(ticks_.begin(), ticks_.end(), stamp_ns,
      [](const Tick& tick, int64_t stamp) { return tick.stamp_ns < stamp; });
  index = static_cast<size_t>(it - ticks_.begin());
  if (it != ticks_.end() && it->stamp_ns == stamp_ns) return true;
  Tick tick;
  tick.stamp_ns = stamp_ns;
  tick.current = index == 0 ? base_imu_ : heldAt(index - 1);
  ticks_.insert(it, std::move(tick));
  history_.insert(history_.begin() + index, Estimate{});
  inserted = true;
  if (!rebuildFrom(index)) {
    removeTick(index);
    return false;
  }
  return true;
}

bool ReplayCandidate::at(int64_t t, Estimate& out) const
{
  int i = indexOf(t);
  if (i >= 0) {
    out = history_[i];
    return true;
  }
  if (t < base_.x.stamp_ns) return false;
  const auto it = std::lower_bound(ticks_.begin(), ticks_.end(), t,
      [](const Tick& tick, int64_t stamp) { return tick.stamp_ns < stamp; });
  const size_t before = static_cast<size_t>(it - ticks_.begin());
  out = before == 0 ? base_ : history_[before - 1];
  const ImuSample held = before == 0 ? base_imu_ : heldAt(before - 1);
  const double dt = (t - out.x.stamp_ns) * 1e-9;
  if (dt < 0. || (held.stamp_ns > 0 && t - held.stamp_ns >
      static_cast<int64_t>(2e9 * noise_.max_interval_s)) || !propagate(out, held, dt, noise_))
    return false;
  return true;
}

bool ReplayCandidate::advance(const ImuSample& held, const ImuSample& current_imu)
{
  const auto start = Clock::now();
  if (base_imu_.stamp_ns == 0) base_imu_ = held;
  if (current_imu.stamp_ns <= base_.x.stamp_ns) return false;
  auto it = std::lower_bound(ticks_.begin(), ticks_.end(), current_imu.stamp_ns,
      [](const Tick& tick, int64_t stamp) { return tick.stamp_ns < stamp; });
  const size_t index = static_cast<size_t>(it - ticks_.begin());
  const bool inserted = it == ticks_.end() || it->stamp_ns != current_imu.stamp_ns;
  if (inserted) {
    Tick tick;
    tick.stamp_ns = current_imu.stamp_ns;
    tick.imu_update = true;
    tick.current = current_imu;
    ticks_.insert(it, std::move(tick));
    history_.insert(history_.begin() + index, Estimate{});
  } else {
    ticks_[index].imu_update = true;
    ticks_[index].current = current_imu;
  }
  if (!rebuildFrom(index)) {
    if (inserted) removeTick(index);
    return false;
  }
  cost_.peak_snapshot_bytes = std::max(cost_.peak_snapshot_bytes,
                                        history_.size() * sizeof(Estimate));
  const auto duration = elapsed(start);
  cost_.propagate_ns += duration;
  cost_.propagate_samples_ns.push_back(duration);
  ++cost_.operations;
  return true;
}

bool ReplayCandidate::updateWheel(const WheelVelocityMeasurement& z)
{
  size_t index = 0;
  bool inserted = false;
  if (!ensureTick(z.stamp_ns, index, inserted)) return false;
  const ImuSample held = heldAt(index);
  Estimate probe = history_[index];
  if (!wheel_.valid(probe.x, held.omega, z) ||
      !josephUpdate(probe, wheel_.linearize(probe.x, held.omega, z)).accepted) {
    if (inserted) removeTick(index);
    return false;
  }
  ticks_[index].wheel.push_back(z);
  if (!rebuildFrom(index)) {
    ticks_[index].wheel.pop_back();
    if (inserted) removeTick(index);
    return false;
  }
  ++cost_.operations;
  return true;
}

bool ReplayCandidate::updateOptical(const OpticalVelocityMeasurement& z)
{
  size_t index = 0;
  bool inserted = false;
  if (!ensureTick(z.stamp_ns, index, inserted)) return false;
  const ImuSample held = heldAt(index);
  Estimate probe = history_[index];
  if (!optical_.valid(z)) {
    if (inserted) removeTick(index);
    return false;
  }
  auto observation = optical_.linearize(probe.x, held.omega, z);
  if (observation.residual.cwiseAbs().maxCoeff() > 5. ||
      !josephUpdate(probe, observation).accepted) {
    if (inserted) removeTick(index);
    return false;
  }
  ticks_[index].optical.push_back(z);
  if (!rebuildFrom(index)) {
    ticks_[index].optical.pop_back();
    if (inserted) removeTick(index);
    return false;
  }
  ++cost_.operations;
  return true;
}

bool ReplayCandidate::schedule(const PoseFactor& f)
{
  if (f.shares < 1 || f.header_ns <= base_.x.stamp_ns || factors_.count(f.id)) return false;
  for (const auto& [id, prior] : factors_) {
    (void)id;
    if (prior.header_ns == f.header_ns) return false;
  }
  size_t index = 0;
  bool inserted = false;
  if (!ensureTick(f.header_ns, index, inserted)) return false;
  Estimate probe = history_[index];
  if (!lidar_.physicalGate(probe.x, f.z)) {
    if (inserted) removeTick(index);
    return false;
  }
  auto gate = josephUpdate(probe, lidar_.linearize(probe.x, f.z));
  if (!gate.accepted) {
    if (inserted) removeTick(index);
    return false;
  }
  auto accepted = f;
  accepted.accepted = true;
  accepted.gate_nis = gate.nis;
  factors_.emplace(f.id, std::move(accepted));
  return true;
}

bool ReplayCandidate::rebuildFrom(size_t index, uint64_t* events)
{
  if (index >= ticks_.size() || history_.size() != ticks_.size()) return false;
  std::vector<Estimate> backup(history_.begin() + index, history_.end());
  Estimate estimate = index == 0 ? base_ : history_[index - 1];
  ImuSample held = base_imu_;
  for (size_t i = 0; i < index; ++i)
    if (ticks_[i].imu_update) held = ticks_[i].current;
  uint64_t count = 0;
  for (size_t i = index; i < ticks_.size(); ++i) {
    const auto& tick = ticks_[i];
    const double dt = (tick.stamp_ns - estimate.x.stamp_ns) * 1e-9;
    if (dt < 0. || (held.stamp_ns > 0 && tick.stamp_ns - held.stamp_ns >
        static_cast<int64_t>(2e9 * noise_.max_interval_s)) ||
        !propagate(estimate, held, dt, noise_)) {
      std::copy(backup.begin(), backup.end(), history_.begin() + index);
      return false;
    }
    if (tick.imu_update) held = tick.current;
    ++count;
    for (const auto& [id, factor] : factors_) {
      (void)id;
      if (factor.header_ns != tick.stamp_ns) continue;
      for (int share = 0; share < factor.released; ++share) {
        auto observation = lidar_.linearize(estimate.x, factor.z);
        observation.R *= factor.shares;
        observation.nis_limit = 0.;
        if (!josephUpdate(estimate, observation).accepted) {
          std::copy(backup.begin(), backup.end(), history_.begin() + index);
          return false;
        }
        ++count;
      }
    }
    for (const auto& z : tick.wheel) {
      if (!wheel_.valid(estimate.x, held.omega, z) ||
          !josephUpdate(estimate, wheel_.linearize(estimate.x, held.omega, z)).accepted) {
        std::copy(backup.begin(), backup.end(), history_.begin() + index);
        return false;
      }
      ++count;
    }
    for (const auto& z : tick.optical) {
      if (!optical_.valid(z)) {
        std::copy(backup.begin(), backup.end(), history_.begin() + index);
        return false;
      }
      auto observation = optical_.linearize(estimate.x, held.omega, z);
      if (observation.residual.cwiseAbs().maxCoeff() > 5. ||
          !josephUpdate(estimate, observation).accepted) {
        std::copy(backup.begin(), backup.end(), history_.begin() + index);
        return false;
      }
      ++count;
    }
    history_[i] = estimate;
  }
  if (events) *events = count;
  return true;
}

bool ReplayCandidate::rebuild(std::vector<Estimate>& output, uint64_t* events) const
{
  output.clear();
  output.push_back(base_);
  ImuSample held = base_imu_;
  uint64_t count = 0;
  for (const auto& tick : ticks_) {
    Estimate e = output.back();
    const double dt = (tick.stamp_ns - e.x.stamp_ns) * 1e-9;
    if (dt < 0. || (held.stamp_ns > 0 && tick.stamp_ns - held.stamp_ns >
        static_cast<int64_t>(2e9 * noise_.max_interval_s)) ||
        !propagate(e, held, dt, noise_)) return false;
    if (tick.imu_update) held = tick.current;
    ++count;
    // All released shares refer to the unchanged physical Header; none is
    // rewritten as a measurement of the later current state.
    for (const auto& [id, factor] : factors_) {
      (void)id;
      if (factor.header_ns != tick.stamp_ns) continue;
      for (int share = 0; share < factor.released; ++share) {
        auto o = lidar_.linearize(e.x, factor.z);
        o.R *= factor.shares;
        o.nis_limit = 0.;
        if (!josephUpdate(e, o).accepted) return false;
        ++count;
      }
    }
    for (const auto& z : tick.wheel) {
      if (!wheel_.valid(e.x, held.omega, z) ||
          !josephUpdate(e, wheel_.linearize(e.x, held.omega, z)).accepted) return false;
      ++count;
    }
    for (const auto& z : tick.optical) {
      if (!optical_.valid(z)) return false;
      auto o = optical_.linearize(e.x, held.omega, z);
      if (o.residual.cwiseAbs().maxCoeff() > 5. || !josephUpdate(e, o).accepted) return false;
      ++count;
    }
    output.push_back(e);
  }
  if (events) *events = count;
  return true;
}

bool ReplayCandidate::release(uint64_t id)
{
  auto it = factors_.find(id);
  if (it == factors_.end() || it->second.released >= it->second.shares) return false;
  const int index = indexOf(it->second.header_ns);
  if (index < 0) return false;
  ++it->second.released;
  const auto start = Clock::now();
  uint64_t events = 0;
  if (!rebuildFrom(static_cast<size_t>(index), &events)) {
    --it->second.released; // no checkpoint, progress or history was committed
    return false;
  }
  cost_.peak_snapshot_bytes = std::max(cost_.peak_snapshot_bytes,
                                        history_.size() * sizeof(Estimate));
  const auto duration = elapsed(start);
  cost_.replay_ns += duration;
  cost_.replay_samples_ns.push_back(duration);
  cost_.replay_events += events;
  ++cost_.operations;
  return true;
}

bool ReplayCandidate::pruneBefore(int64_t t)
{
  // `t` is a time cutoff, not necessarily an existing IMU/event tick. Prune
  // to the latest committed tick at or before it so arbitrary Header times do
  // not accidentally disable bounded-history cleanup for the whole run.
  const auto upper = std::upper_bound(
      ticks_.begin(), ticks_.end(), t,
      [](int64_t stamp, const Tick& tick) { return stamp < tick.stamp_ns; });
  const auto count = static_cast<size_t>(upper - ticks_.begin());
  const int i = count == 0 ? -1 : static_cast<int>(count - 1);
  if (i <= 0 || static_cast<size_t>(i + 1) >= ticks_.size()) return false;
  const int64_t checkpoint_ns = ticks_[static_cast<size_t>(i)].stamp_ns;
  for (const auto& [id, f] : factors_) {
    (void)id;
    if (f.released < f.shares && f.header_ns <= checkpoint_ns) return false;
  }
  base_ = history_[i];
  base_imu_ = heldAt(static_cast<size_t>(i));
  ticks_.erase(ticks_.begin(), ticks_.begin() + i + 1);
  history_.erase(history_.begin(), history_.begin() + i + 1);
  // The checkpoint now contains every released factor at or before t. Keep
  // only factors that can still be replayed; otherwise each subsequent suffix
  // rebuild scans the entire run's completed-factor map.
  for (auto it = factors_.begin(); it != factors_.end();) {
    if (it->second.header_ns <= checkpoint_ns &&
        it->second.released >= it->second.shares) {
      it = factors_.erase(it);
    } else {
      ++it;
    }
  }
  return true;
}

bool ReplayCandidate::malformedShareRejectedForTest(uint64_t id)
{
  auto it = factors_.find(id);
  if (it == factors_.end()) return false;
  const auto old = it->second;
  const auto prior = current();
  it->second.z.p_base.x() = std::numeric_limits<double>::quiet_NaN();
  it->second.released = 0;
  const bool rejected = !release(id);
  it->second = old;
  return rejected && (current().x.p - prior.x.p).norm() == 0. &&
         (current().P - prior.P).cwiseAbs().maxCoeff() == 0.;
}
} // namespace i7f
