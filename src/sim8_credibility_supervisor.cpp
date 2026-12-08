#include "eskf_localizer/sim8_credibility_supervisor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace eskf_localizer {
namespace {
using State = Sim8CredibilitySupervisor::State;
using Config = Sim8CredibilitySupervisor::Config;
using Credibility = Sim8CredibilitySupervisor::Credibility;
using TrustSource = Sim8CredibilitySupervisor::TrustSource;
using Phase = Sim8CredibilitySupervisor::Phase;
using VelocitySample = State::VelocitySample;

bool positive(double x) { return std::isfinite(x) && x > 0.; }
bool nonnegative(double x) { return std::isfinite(x) && x >= 0.; }

double yawOf(const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); }
constexpr double kOneDegree = 0.017453292519943295;

void setReason(State& s, const char* reason)
{
  s.reject_reason.fill('\0');
  const size_t n = std::strlen(reason);
  const size_t copy = std::min(n, s.reject_reason.size() - 1);
  std::memcpy(s.reject_reason.data(), reason, copy);
}

// ---------------------------------------------------------------------------
// Fixed-size ring helpers.
// ---------------------------------------------------------------------------

template <size_t N>
void pushVelocity(std::array<VelocitySample, N>& ring, uint32_t& head, uint32_t& count,
                  int64_t stamp_ns, double vx, double vy)
{
  if (stamp_ns <= 0 || !std::isfinite(vx) || !std::isfinite(vy)) return;
  if (count > 0) {
    const auto& last = ring[(head + N - 1) % N];
    // Dedup by physical sample time so a normal tap plus its shadow count once.
    if (stamp_ns <= last.stamp_ns) return;
  }
  ring[head % N] = VelocitySample{stamp_ns, vx, vy};
  head = (head + 1) % N;
  if (count < N) ++count;
}

template <size_t N>
const VelocitySample* newestVelocity(const std::array<VelocitySample, N>& ring,
                                     uint32_t count, uint32_t head)
{
  if (count == 0) return nullptr;
  return &ring[(head + N - 1) % N];
}

template <size_t N>
const VelocitySample& velocityAt(const std::array<VelocitySample, N>& ring, uint32_t count,
                                 uint32_t head, size_t k)
{
  return ring[(static_cast<size_t>(head) + N - static_cast<size_t>(count) + k) % N];
}

struct WindowMean {
  bool valid = false;
  double x = 0.0;
  double y = 0.0;
};

template <size_t N>
WindowMean meanInWindow(const std::array<VelocitySample, N>& ring, uint32_t count,
                        uint32_t head, int64_t t_ns, double window_s, bool has_y)
{
  if (count == 0) return {};
  const int64_t lo = t_ns - static_cast<int64_t>(window_s * 1e9);
  double sx = 0.0, sy = 0.0;
  int64_t n = 0;
  for (uint32_t k = 0; k < count; ++k) {
    const auto& smp = velocityAt(ring, count, head, k);
    if (smp.stamp_ns < lo || smp.stamp_ns > t_ns) continue;
    sx += smp.vx;
    sy += has_y ? smp.vy : 0.0;
    ++n;
  }
  if (n == 0) return {};
  return {true, sx / static_cast<double>(n), sy / static_cast<double>(n)};
}

/// Trapezoid integral of body velocity over [t0, t1], rotated into the map with
/// one nearest-yaw midpoint rotation. The velocity samples are not aligned with
/// the NDT frame stamps, so the integral is closed to both endpoints with the
/// neighbouring samples. Leaving the edges open biases the result by one sample
/// period times speed (up to ~0.5 m at 50 m/s), which is larger than the
/// attribution tolerance.
template <size_t N>
bool integrateRing(const std::array<VelocitySample, N>& ring, uint32_t count, uint32_t head,
                   bool has_y, int64_t t0, int64_t t1, double yaw, Eigen::Vector2d& out)
{
  std::array<const VelocitySample*, 256> pts{};
  size_t n = 0;
  const VelocitySample* pre = nullptr;
  const VelocitySample* post = nullptr;
  for (uint32_t k = 0; k < count && n < pts.size(); ++k) {
    const auto& smp = velocityAt(ring, count, head, k);
    if (smp.stamp_ns < t0) {
      pre = &smp;
      continue;
    }
    if (smp.stamp_ns > t1) {
      if (!post) post = &smp;
      continue;
    }
    pts[n++] = &smp;
  }
  if (n == 0) {
    if (!pre || !post) return false;
    const double dt = static_cast<double>(post->stamp_ns - pre->stamp_ns) * 1e-9;
    if (!(dt > 0.0)) return false;
    const double a = static_cast<double>(t0 - pre->stamp_ns) / 1e9;
    const double b = static_cast<double>(t1 - pre->stamp_ns) / 1e9;
    const double vx = pre->vx + (post->vx - pre->vx) * (0.5 * (a + b) / dt);
    const double vy = has_y ? pre->vy + (post->vy - pre->vy) * (0.5 * (a + b) / dt) : 0.0;
    const double c = std::cos(yaw), s = std::sin(yaw);
    out = Eigen::Vector2d(c * vx - s * vy, s * vx + c * vy) * (b - a);
    return true;
  }
  const auto valueAt = [&](const VelocitySample* a, const VelocitySample* b, int64_t t,
                           Eigen::Vector2d& v) {
    const double span = static_cast<double>(b->stamp_ns - a->stamp_ns) * 1e-9;
    if (!(span > 0.0)) return false;
    const double r = static_cast<double>(t - a->stamp_ns) / 1e9 / span;
    const double k = std::clamp(r, 0.0, 1.0);
    v = Eigen::Vector2d(a->vx + (b->vx - a->vx) * k,
                        has_y ? a->vy + (b->vy - a->vy) * k : 0.0);
    return true;
  };
  Eigen::Vector2d body = Eigen::Vector2d::Zero();
  for (size_t i = 1; i < n; ++i) {
    const double dt = static_cast<double>(pts[i]->stamp_ns - pts[i - 1]->stamp_ns) * 1e-9;
    if (!(dt > 0.0)) continue;
    const double vx = 0.5 * (pts[i]->vx + pts[i - 1]->vx);
    const double vy = has_y ? 0.5 * (pts[i]->vy + pts[i - 1]->vy) : 0.0;
    body += Eigen::Vector2d(vx, vy) * dt;
  }
  Eigen::Vector2d v_edge;
  if (pre && valueAt(pre, pts[0], t0, v_edge)) {
    const double dt = static_cast<double>(pts[0]->stamp_ns - t0) * 1e-9;
    if (dt > 0.0) body += 0.5 * (v_edge + Eigen::Vector2d(pts[0]->vx, has_y ? pts[0]->vy : 0.0)) * dt;
  }
  if (post && valueAt(pts[n - 1], post, t1, v_edge)) {
    const double dt = static_cast<double>(t1 - pts[n - 1]->stamp_ns) * 1e-9;
    if (dt > 0.0) body += 0.5 * (Eigen::Vector2d(pts[n - 1]->vx, has_y ? pts[n - 1]->vy : 0.0) + v_edge) * dt;
  } else {
    const double dt = static_cast<double>(t1 - pts[n - 1]->stamp_ns) * 1e-9;
    if (dt > 0.0) body += Eigen::Vector2d(pts[n - 1]->vx, has_y ? pts[n - 1]->vy : 0.0) * dt;
  }
  const double c = std::cos(yaw), s = std::sin(yaw);
  out = Eigen::Vector2d(c * body.x() - s * body.y(), s * body.x() + c * body.y());
  return true;
}

void pushRawPose(State& s, const LidarPoseMeasurement& z)
{
  State::RawPoseEntry e;
  e.stamp_ns = z.stamp_ns;
  e.p = {z.p_base.x(), z.p_base.y(), z.p_base.z()};
  e.yaw = yawOf(z.R_base);
  s.raw_ndt_ring[s.raw_ndt_head % 16] = e;
  s.raw_ndt_head = (s.raw_ndt_head + 1) % 16;
  if (s.raw_ndt_count < 16) ++s.raw_ndt_count;
}

void pushPose(State& s, int64_t stamp_ns, const Eigen::Vector3d& p, double yaw)
{
  State::PoseRingEntry e;
  e.stamp_ns = stamp_ns;
  e.p = {p.x(), p.y(), p.z()};
  e.yaw = yaw;
  s.pose_ring[s.pose_ring_head % 32] = e;
  s.pose_ring_head = (s.pose_ring_head + 1) % 32;
  if (s.pose_ring_count < 32) ++s.pose_ring_count;
}

/// Replace this frame's prior ring entry with the post-event position.
void replaceOrPushPose(State& s, int64_t stamp_ns, const Eigen::Vector3d& p, double yaw)
{
  if (s.pose_ring_count > 0) {
    auto& last = s.pose_ring[(s.pose_ring_head + 31) % 32];
    if (last.stamp_ns == stamp_ns) {
      last.p = {p.x(), p.y(), p.z()};
      last.yaw = yaw;
      return;
    }
  }
  pushPose(s, stamp_ns, p, yaw);
}

const State::RawPoseEntry* lastRawPose(const State& s)
{
  if (s.raw_ndt_count == 0) return nullptr;
  return &s.raw_ndt_ring[(s.raw_ndt_head + 15) % 16];
}

double nearestPoseYaw(const State& s, int64_t t_ns, double fallback)
{
  if (s.pose_ring_count == 0) return fallback;
  int64_t best = 0;
  double yaw = fallback;
  bool found = false;
  for (uint32_t k = 0; k < s.pose_ring_count; ++k) {
    const auto& e =
        s.pose_ring[(static_cast<size_t>(s.pose_ring_head) + 32 - s.pose_ring_count + k) % 32];
    const int64_t d = std::llabs(e.stamp_ns - t_ns);
    if (!found || d < best) {
      best = d;
      yaw = e.yaw;
      found = true;
    }
  }
  return yaw;
}

bool nearestRawAtOrBefore(const State& s, int64_t target_ns, State::RawPoseEntry& out)
{
  bool found = false;
  int64_t best = 0;
  for (uint32_t k = 0; k < s.raw_ndt_count; ++k) {
    const auto& e =
        s.raw_ndt_ring[(static_cast<size_t>(s.raw_ndt_head) + 16 - s.raw_ndt_count + k) % 16];
    if (e.stamp_ns <= target_ns && (!found || e.stamp_ns > best)) {
      best = e.stamp_ns;
      out = e;
      found = true;
    }
  }
  return found;
}

bool windowSpacingOk(const State& s, int64_t t_ref, int64_t t_now, double max_dt_s)
{
  std::array<int64_t, 18> stamps{};
  size_t n = 0;
  stamps[n++] = t_ref;
  for (uint32_t k = 0; k < s.raw_ndt_count && n < 17; ++k) {
    const auto& e =
        s.raw_ndt_ring[(static_cast<size_t>(s.raw_ndt_head) + 16 - s.raw_ndt_count + k) % 16];
    if (e.stamp_ns > t_ref && e.stamp_ns < t_now) stamps[n++] = e.stamp_ns;
  }
  stamps[n++] = t_now;
  std::sort(stamps.begin(), stamps.begin() + static_cast<std::ptrdiff_t>(n));
  for (size_t i = 1; i < n; ++i) {
    const double dt = static_cast<double>(stamps[i] - stamps[i - 1]) * 1e-9;
    if (!(dt > 0.0) || dt > max_dt_s) return false;
  }
  return true;
}

struct MotionConstants {
  double mean_x, mean_y, sigma_x, sigma_y;
};

MotionConstants motionConstants(double dt)
{
  // Calibrated short (<=0.15 s) and medium (0.15..0.35 s) tables (§4.3).
  if (dt <= 0.15) return {-0.00114, -0.02166, 0.06064, 0.06474};
  return {-0.00048, -0.04307, 0.06553, 0.12855};
}

bool motionOk(const Eigen::Vector2d& e, double dt, const Config::Motion& m)
{
  const auto c = motionConstants(dt);
  const double sx = std::max(c.sigma_x, m.sigma_floor_m);
  const double sy = std::max(c.sigma_y, m.sigma_floor_m);
  return std::abs(e.x()) <= m.k_sigma * sx && std::abs(e.y()) <= m.k_sigma * sy;
}

void appendBit(std::array<uint8_t, 16>& hist, uint32_t& head, bool value)
{
  hist[head % 16] = value ? 1u : 0u;
  head = (head + 1) % 16;
}

uint32_t recentCount(const std::array<uint8_t, 16>& hist, uint32_t head, uint32_t m)
{
  const uint32_t lim = std::min<uint32_t>(m, 16u);
  uint32_t n = 0;
  for (uint32_t i = 0; i < lim; ++i) {
    const uint32_t idx = (head + 16 - 1 - i) % 16;
    n += hist[idx] ? 1u : 0u;
  }
  return n;
}

void appendTrust(State& s, int64_t stamp_ns, TrustSource trust)
{
  State::TrustStampEntry e;
  e.stamp_ns = stamp_ns;
  e.trust = static_cast<uint8_t>(trust);
  s.trust_hist[s.trust_hist_head % 16] = e;
  s.trust_hist_head = (s.trust_hist_head + 1) % 16;
}

// ---------------------------------------------------------------------------
// Endpoint window and prediction-drift evidence (§4.3, §4.5).
// ---------------------------------------------------------------------------

struct EndpointWindow {
  bool valid = false;
  bool k_ok = false, w_ok = false, cons_ok = false;
  double e_k = 0.0, e_w = 0.0, e_cons = 0.0;
  int64_t ref_stamp_ns = 0;
  Eigen::Vector2d dpl = Eigen::Vector2d::Zero();
  double yaw = 0.0;
};

EndpointWindow endpointWindow(const Config& cfg, const State& s,
                              const LidarPoseMeasurement& z,
                              const Eigen::Vector3d& prior_base)
{
  EndpointWindow out;
  const int64_t t_now = z.stamp_ns;
  const int64_t target = t_now - static_cast<int64_t>(cfg.motion.window_s * 1e9);
  State::RawPoseEntry ref;
  if (!nearestRawAtOrBefore(s, target, ref)) return out;
  const int64_t max_gap_ns = static_cast<int64_t>(cfg.motion.max_dt_s * 1e9);
  if (target - ref.stamp_ns > max_gap_ns) return out;
  const double span = static_cast<double>(t_now - ref.stamp_ns) * 1e-9;
  if (std::abs(span - cfg.motion.window_s) > 0.05 + 1e-9) return out;
  if (!windowSpacingOk(s, ref.stamp_ns, t_now, cfg.motion.max_dt_s)) return out;
  const int64_t mid = (ref.stamp_ns + t_now) / 2;
  const double yaw = nearestPoseYaw(s, mid, yawOf(Eigen::Matrix3d::Identity()));
  const Eigen::Vector2d dpl(z.p_base.x() - ref.p[0], z.p_base.y() - ref.p[1]);
  out.dpl = dpl;
  out.yaw = yaw;
  Eigen::Vector2d dk, dw;
  const bool ok_k = integrateRing(s.optical_velocity, s.optical_velocity_count,
                                  s.optical_velocity_head, true, ref.stamp_ns, t_now, yaw, dk);
  const bool ok_w = integrateRing(s.wheel_velocity, s.wheel_velocity_count,
                                  s.wheel_velocity_head, false, ref.stamp_ns, t_now, yaw, dw);
  const auto c = motionConstants(span);
  const Eigen::Vector2d mean(c.mean_x, c.mean_y);
  const Eigen::Vector2d u(std::cos(yaw), std::sin(yaw));
  if (ok_k) {
    out.e_k = u.dot(dpl - dk - mean);
    out.k_ok = std::abs(out.e_k) <= cfg.motion.window_tol_m;
  }
  if (ok_w) {
    out.e_w = u.dot(dpl - dw - mean);
    out.w_ok = std::abs(out.e_w) <= cfg.motion.window_tol_m;
  }
  if (ok_k && ok_w) {
    out.e_cons = u.dot(dpl - 0.5 * (dk + dw) - mean);
    out.cons_ok = std::abs(out.e_cons) <= cfg.motion.window_tol_m;
  }
  out.valid = ok_k || ok_w;
  out.ref_stamp_ns = ref.stamp_ns;
  (void)prior_base;
  return out;
}

// Compute d_P_window using the ESKF prediction and the classified trusted
// source over the whole window. C1 stores it; C2 owns freezing/accumulation.
void computePredictionDrift(const Config& cfg, State& s, const Eigen::Vector3d& prior_base)
{
  s.d_P_candidate_valid = false;
  if (!s.trust_valid) return;
  const TrustSource trust = s.trust_source;
  if (trust != TrustSource::Agree && trust != TrustSource::OpticalFault &&
      trust != TrustSource::WheelFault) {
    return;
  }
  const int64_t t_now = s.frame_prior_stamp_ns;
  const int64_t target = t_now - static_cast<int64_t>(cfg.motion.window_s * 1e9);
  bool found = false;
  State::PoseRingEntry ref;
  int64_t best = 0;
  for (uint32_t k = 0; k < s.pose_ring_count; ++k) {
    const auto& e =
        s.pose_ring[(static_cast<size_t>(s.pose_ring_head) + 32 - s.pose_ring_count + k) % 32];
    if (e.stamp_ns <= target && (!found || e.stamp_ns > best)) {
      best = e.stamp_ns;
      ref = e;
      found = true;
    }
  }
  if (!found) return;
  const int64_t max_gap_ns = static_cast<int64_t>(cfg.motion.max_dt_s * 1e9);
  if (target - ref.stamp_ns > max_gap_ns) return;
  // Any non-None trust that differs across the window makes the reference flip
  // ambiguous, so the drift measure is invalid for this frame.
  for (uint32_t k = 0; k < 16; ++k) {
    const auto& h = s.trust_hist[k];
    if (h.stamp_ns < ref.stamp_ns || h.stamp_ns > t_now) continue;
    const auto ts = static_cast<TrustSource>(h.trust);
    if (ts != TrustSource::None && ts != trust) return;
  }
  const int64_t mid = (ref.stamp_ns + t_now) / 2;
  const double yaw = nearestPoseYaw(s, mid, s.frame_prior_yaw);
  Eigen::Vector2d dk, dw, dtrust;
  const bool ok_k = integrateRing(s.optical_velocity, s.optical_velocity_count,
                                  s.optical_velocity_head, true, ref.stamp_ns, t_now, yaw, dk);
  const bool ok_w = integrateRing(s.wheel_velocity, s.wheel_velocity_count,
                                  s.wheel_velocity_head, false, ref.stamp_ns, t_now, yaw, dw);
  if (trust == TrustSource::Agree) {
    if (!ok_k || !ok_w) return;
    dtrust = 0.5 * (dk + dw);
  } else if (trust == TrustSource::OpticalFault) {
    if (!ok_w) return;
    dtrust = dw;
  } else {
    if (!ok_k) return;
    dtrust = dk;
  }
  const Eigen::Vector2d dpe(prior_base.x() - ref.p[0], prior_base.y() - ref.p[1]);
  const Eigen::Vector2d d = dpe - dtrust;
  s.d_P_candidate = {d.x(), d.y()};
  s.d_P_candidate_valid = true;
  s.d_P_ref_stamp_ns = ref.stamp_ns;
}

// Refresh once-per-frame evidence. Raw rings are appended by the caller.
/// §6.3 suppression/fallback state. Runs on every NDT frame after attribution:
/// a fault vetoes the faulty source for at most suppress_max_s, AGREE releases
/// early, and a fault that outlasts the cap is no longer suppressed.
void applyVelocityVeto(const Config& cfg, State& s, Sim8CredibilitySupervisor::TrustSource trust,
                       int64_t stamp_ns)
{
  using TS = Sim8CredibilitySupervisor::TrustSource;
  using Source = Sim8CredibilitySupervisor::Source;
  if (cfg.diagnostics_only) {
    s.would_be_veto = trust == TS::OpticalFault || trust == TS::WheelFault;
    return;
  }
  s.would_be_veto = false;
  const int64_t suppress_ns = static_cast<int64_t>(cfg.recovery.suppress_s * 1e9);
  const int64_t cap_ns = static_cast<int64_t>(cfg.recovery.suppress_max_s * 1e9);
  const auto release = [&s]() {
    s.veto_source = Source::None;
    s.suppress_wheel = false;
    s.suppress_until_ns = 0;
    s.veto_since_ns = 0;
  };
  const bool optical_fault = trust == TS::OpticalFault;
  const bool wheel_fault = trust == TS::WheelFault;
  if (optical_fault || wheel_fault) {
    if (s.veto_capped) return;
    const Source want = optical_fault ? Source::Kistler : Source::Wheel;
    if (s.veto_source != want || s.veto_since_ns == 0) {
      s.veto_source = want;
      s.veto_since_ns = stamp_ns;
    }
    if (stamp_ns - s.veto_since_ns >= cap_ns) {
      release();
      s.veto_capped = true;
      s.phase = Sim8CredibilitySupervisor::Phase::Ambiguous;
      return;
    }
    s.suppress_until_ns = stamp_ns + suppress_ns;
    // OPTICAL_FAULT with fallback=false leaves pure IMU: Wheel is vetoed too.
    s.suppress_wheel = optical_fault && !cfg.velocity.fallback;
    return;
  }
  if (trust == TS::Agree) {
    release();
    s.veto_capped = false;
    if (s.phase == Sim8CredibilitySupervisor::Phase::Ambiguous)
      s.phase = Sim8CredibilitySupervisor::Phase::Tracking;
    return;
  }
  // Attribution unclear or single-source: a renewable window expires on its
  // own rather than flapping off and on.
  if (s.veto_source != Source::None && stamp_ns > s.suppress_until_ns) {
    release();
    s.veto_capped = false;
  }
}

void updateEvidence(const Config& cfg, const LidarPoseMeasurement& z,
                    const Sim8CredibilitySupervisor::LidarEvidence& ev, State& s)
{
  if (s.evidence_stamp_ns == z.stamp_ns) return;
  s.evidence_stamp_ns = z.stamp_ns;
  s.frame_prior_p = {ev.prior_base.x(), ev.prior_base.y(), ev.prior_base.z()};
  s.frame_prior_stamp_ns = z.stamp_ns;
  s.frame_prior_yaw = ev.prior_yaw;
  s.frame_prior_valid = true;
  s.frame_r_yaw = ev.r_yaw;
  s.frame_base_nis = ev.base_nis;
  s.frame_r_x = ev.r_xy.x();
  s.frame_r_y = ev.r_xy.y();
  s.frame_matcher_ok =
      !(z.matcher_valid && !*z.matcher_valid) && !(z.converged && !*z.converged);
  s.frame_cov_ok = true;  // calibrated R is always available after adaptation
  s.frame_motion_valid = false;
  s.frame_motion_k_ok = s.frame_motion_w_ok = false;
  s.frame_motion_cons_ok = s.frame_motion_trust_ok = false;
  s.short_cons_valid = false;
  s.short_cons_motion_ok = false;
  s.short_cons_residual_norm = 0.0;
  s.match_kistler = s.match_wheel = false;

  // --- Velocity window means and zero/stuck dwell (§4.4).
  const auto om = meanInWindow(s.optical_velocity, s.optical_velocity_count,
                               s.optical_velocity_head, z.stamp_ns, cfg.velocity.window_s, true);
  const auto wm = meanInWindow(s.wheel_velocity, s.wheel_velocity_count,
                               s.wheel_velocity_head, z.stamp_ns, cfg.velocity.window_s, false);
  s.optical_window_valid = om.valid;
  s.wheel_window_valid = wm.valid;
  s.vel_mu_valid = om.valid && wm.valid;
  s.vel_mu_x = s.vel_mu_valid ? om.x - wm.x : 0.0;

  const auto* olast = newestVelocity(s.optical_velocity, s.optical_velocity_count,
                                     s.optical_velocity_head);
  const auto* wlast = newestVelocity(s.wheel_velocity, s.wheel_velocity_count,
                                     s.wheel_velocity_head);
  const int64_t vel_lo = z.stamp_ns - static_cast<int64_t>(cfg.velocity.window_s * 1e9);
  bool o_stuck_cond = false, w_stuck_cond = false;
  if (olast && wlast && olast->stamp_ns >= vel_lo && wlast->stamp_ns >= vel_lo) {
    const double ospeed = std::hypot(olast->vx, olast->vy);
    const double wspeed = std::abs(wlast->vx);
    o_stuck_cond = ospeed < cfg.velocity.zero_eps_mps && wspeed > cfg.velocity.zero_other_mps;
    w_stuck_cond = wspeed < cfg.velocity.zero_eps_mps && ospeed > cfg.velocity.zero_other_mps;
  }
  const auto dwell = [&](int64_t& since, bool cond) {
    if (!cond) {
      since = 0;
      return false;
    }
    if (since == 0) {
      since = z.stamp_ns;
      return false;
    }
    return z.stamp_ns - since >= static_cast<int64_t>(cfg.velocity.zero_dwell_s * 1e9);
  };
  const bool o_stuck = dwell(s.optical_zero_since_ns, o_stuck_cond);
  const bool w_stuck = dwell(s.wheel_zero_since_ns, w_stuck_cond);

  // --- Short consecutive-frame NDT motion residual (§4.3).
  // motion.enable is the master switch for motion-dependent C1 evidence: when
  // it is off no admission or credibility claim may rest on motion_ok.
  const auto* prev = cfg.motion.enable ? lastRawPose(s) : nullptr;
  if (prev && z.stamp_ns > prev->stamp_ns) {
    const double dt = static_cast<double>(z.stamp_ns - prev->stamp_ns) * 1e-9;
    if (dt > 0.0 && dt <= cfg.motion.max_dt_s) {
      const int64_t mid = (prev->stamp_ns + z.stamp_ns) / 2;
      const double yaw = nearestPoseYaw(s, mid, s.frame_prior_yaw);
      Eigen::Vector2d dk, dw;
      const bool ok_k = integrateRing(s.optical_velocity, s.optical_velocity_count,
                                      s.optical_velocity_head, true, prev->stamp_ns,
                                      z.stamp_ns, yaw, dk);
      const bool ok_w = integrateRing(s.wheel_velocity, s.wheel_velocity_count,
                                      s.wheel_velocity_head, false, prev->stamp_ns,
                                      z.stamp_ns, yaw, dw);
      const Eigen::Vector2d dpl(z.p_base.x() - prev->p[0], z.p_base.y() - prev->p[1]);
      const auto c = motionConstants(dt);
      const Eigen::Vector2d mean(c.mean_x, c.mean_y);
      s.frame_motion_valid = ok_k || ok_w;
      if (ok_k) s.frame_motion_k_ok = motionOk(dpl - dk - mean, dt, cfg.motion);
      if (ok_w) s.frame_motion_w_ok = motionOk(dpl - dw - mean, dt, cfg.motion);
      if (ok_k && ok_w) {
        const Eigen::Vector2d ec = dpl - 0.5 * (dk + dw) - mean;
        s.frame_motion_cons_ok = motionOk(ec, dt, cfg.motion);
        s.short_cons_residual_norm = ec.norm();
        s.short_cons_valid = true;
        if (s.prev_prior_valid && s.prev_prior_stamp_ns == prev->stamp_ns) {
          const Eigen::Vector2d dpe(ev.prior_base.x() - s.prev_prior_p[0],
                                    ev.prior_base.y() - s.prev_prior_p[1]);
          s.short_cons_motion_ok = motionOk(dpe - 0.5 * (dk + dw) - mean, dt, cfg.motion);
        }
      }
    }
  }

  // --- 0.5 s endpoint window and source classification (§4.3, §4.4, §6.2).
  const EndpointWindow ew = endpointWindow(cfg, s, z, ev.prior_base);
  s.window_k_ok = ew.k_ok;
  s.window_w_ok = ew.w_ok;
  s.window_cons_ok = ew.cons_ok;
  s.window_k = ew.e_k;
  s.window_w = ew.e_w;
  s.window_cons = ew.e_cons;
  s.window_dpl_valid = ew.valid;
  s.window_dpl = {ew.dpl.x(), ew.dpl.y()};
  s.window_yaw = ew.yaw;

  TrustSource trust = TrustSource::None;
  if (om.valid && wm.valid) {
    const bool disagree = std::abs(s.vel_mu_x) > cfg.velocity.disagree_mps;
    appendBit(s.disagree_hist, s.disagree_hist_head, disagree);
    const bool persistent = recentCount(s.disagree_hist, s.disagree_hist_head, 4) >= 3;
    // A unique match requires the other source to actually fail its own
    // motion-consistency bound. Residual ordering alone is not fault evidence
    // when both sources are inside the noise tolerance.
    s.match_kistler = ew.k_ok && !ew.w_ok;
    s.match_wheel = ew.w_ok && !ew.k_ok;
    if (o_stuck) {
      trust = TrustSource::OpticalFault;
    } else if (w_stuck) {
      trust = TrustSource::WheelFault;
    } else if (disagree && persistent) {
      if (s.match_wheel && !s.match_kistler) trust = TrustSource::OpticalFault;
      else if (s.match_kistler && !s.match_wheel) trust = TrustSource::WheelFault;
      else trust = TrustSource::Ambiguous;
    } else {
      trust = TrustSource::Agree;
    }
  } else {
    appendBit(s.disagree_hist, s.disagree_hist_head, false);
    trust = (om.valid || wm.valid) ? TrustSource::SingleSource : TrustSource::None;
  }

  s.trust_source = trust;
  s.trust_valid = false;
  s.trust_vx = 0.0;
  s.trust_vy = 0.0;
  switch (trust) {
    case TrustSource::OpticalFault:
      if (wm.valid) {
        s.trust_valid = true;
        s.trust_vx = wm.x;
        s.trust_vy = 0.0;
      }
      break;
    case TrustSource::WheelFault:
      if (om.valid) {
        s.trust_valid = true;
        s.trust_vx = om.x;
        s.trust_vy = om.y;
      }
      break;
    case TrustSource::Agree:
      if (om.valid && wm.valid) {
        s.trust_valid = true;
        s.trust_vx = 0.5 * (om.x + wm.x);
        s.trust_vy = 0.5 * om.y;
      }
      break;
    default:
      break;
  }
  s.frame_motion_trust_ok =
      cfg.motion.enable && s.frame_motion_valid &&
      ((trust == TrustSource::Agree && s.frame_motion_cons_ok) ||
       (trust == TrustSource::OpticalFault && s.frame_motion_w_ok) ||
       (trust == TrustSource::WheelFault && s.frame_motion_k_ok));

  appendBit(s.motion_hist, s.motion_hist_head, s.frame_motion_trust_ok);
  s.motion_ok = cfg.motion.enable &&
                recentCount(s.motion_hist, s.motion_hist_head, cfg.motion.persistence_m) >=
                    cfg.motion.persistence_n;

  computePredictionDrift(cfg, s, ev.prior_base);

  // rho_p per §5.1: unique fault, or AGREE with NDT matching the consensus and
  // a prediction drift inside the suspect band.
  if (trust == TrustSource::OpticalFault || trust == TrustSource::WheelFault) {
    s.rho_p = Credibility::Suspect;
  } else if (trust == TrustSource::Agree) {
    bool suspect = false;
    if (s.d_P_candidate_valid && s.window_cons_ok) {
      const double n = std::hypot(s.d_P_candidate[0], s.d_P_candidate[1]);
      suspect = n >= cfg.motion.window_tol_m && n <= 2.0;
    }
    s.rho_p = suspect ? Credibility::Suspect : Credibility::Good;
  } else {
    s.rho_p = Credibility::Unknown;
  }

  appendTrust(s, z.stamp_ns, trust);
  applyVelocityVeto(cfg, s, trust, z.stamp_ns);
}

bool explanationOk(double residual_norm, const std::array<double, 2>& d_p, const Config& cfg)
{
  const double dn = std::hypot(d_p[0], d_p[1]);
  return std::abs(residual_norm - dn) <= cfg.residual_gate_tol_m &&
         residual_norm >= cfg.residual_gate_ratio * dn;
}

/// NDT-side credibility from the frame flags (§5.1, §7.6). Independent of
/// whether the manager eventually accepts the frame.
Credibility classifyRhoL(const State& s)
{
  const bool yaw_bad = std::abs(s.frame_r_yaw) > kOneDegree;
  const bool both_bad =
      s.frame_motion_valid && !s.frame_motion_k_ok && !s.frame_motion_w_ok;
  if (!s.frame_matcher_ok || !s.frame_cov_ok || yaw_bad || both_bad)
    return Credibility::Suspect;
  if (!s.frame_motion_valid) return Credibility::Unknown;
  return s.motion_ok ? Credibility::Good : Credibility::Unknown;
}

void resetToTracking(State& s)
{
  s.phase = Phase::Tracking;
  s.d_P_init = {};
  s.d_P_rem = {};
  s.corr_total = 0.0;
  s.watch_since_ns = 0;
  s.recovery_since_ns = 0;
  s.ambiguous_since_ns = 0;
  s.confirm_since_ns = 0;
  s.confirm_count = 0;
}

/// Per-frame bounded prior inflation (§4.6): choose the signed longitudinal
/// axis and the β that caps this step at c_max under the actual base R.
struct BetaStep {
  bool ok = false;
  Eigen::Vector2d u = Eigen::Vector2d::Zero();
  double beta = 0.0;
};

BetaStep betaForCap(const Config& cfg, const Estimate& estimate, const Eigen::Vector2d& rxy,
                    const Eigen::Vector2d& d_p, const Eigen::Vector2d& u_body,
                    const Eigen::Matrix<double, 6, 6>& base_R, double c_max)
{
  BetaStep out;
  if (!(c_max > 0.0) || !u_body.allFinite() || !rxy.allFinite() || !d_p.allFinite())
    return out;
  const double sign = d_p.dot(u_body) >= 0.0 ? 1.0 : -1.0;
  out.u = sign * u_body;
  const Eigen::Matrix2d P_pp = estimate.P.topLeftCorner<2, 2>();
  const double p_u = out.u.transpose() * P_pp * out.u;
  const double r_u = out.u.transpose() * base_R.topLeftCorner<2, 2>() * out.u;
  const double r_long_abs = std::abs(rxy.dot(out.u));
  if (!(r_long_abs > c_max) || !(r_u > 0.0) || !(p_u >= 0.0)) return out;
  double beta = c_max * r_u / (r_long_abs - c_max) - p_u;
  beta = std::clamp(beta, 0.0, cfg.recovery.beta_max_m2);
  if (!(beta > 0.0)) return out;
  out.beta = beta;
  out.ok = true;
  return out;
}

} // namespace

void Sim8CredibilitySupervisor::Config::validate() const
{
  const auto& m = motion;
  const auto& v = velocity;
  const auto& r = recovery;
  if (!positive(soft_nis) ||
      !positive(residual_gate_m) || !positive(residual_gate_ratio) ||
      !positive(residual_gate_tol_m) || !positive(residual_gate_jump_m) ||
      !positive(residual_gate_hold_max_s) ||
      (sentinel_policy != "reject" && sentinel_policy != "substitute_calibrated_r") ||
      !positive(m.k_sigma) || !nonnegative(m.wheel_sigma_scale) ||
      !nonnegative(m.sigma_floor_m) || !positive(m.max_dt_s) ||
      !positive(m.window_s) || !positive(m.window_tol_m) ||
      m.persistence_n == 0 || m.persistence_m < m.persistence_n ||
      !positive(v.window_s) || !positive(v.disagree_mps) ||
      !positive(v.severe_disagree_mps) ||
      v.severe_disagree_mps <= v.disagree_mps ||
      !positive(v.zero_eps_mps) || !positive(v.zero_other_mps) ||
      !positive(v.zero_dwell_s) ||
      !positive(r.min_dp_m) || !positive(r.max_dp_m) ||
      r.max_dp_m <= r.min_dp_m ||
      !(r.attribution_cos > 0. && r.attribution_cos < 1.) ||
      !positive(r.orth_tol_m) || !positive(r.magnitude_tol_m) ||
      !positive(r.lateral_tol_m) ||
      !(r.longitudinal_ratio > 0. && r.longitudinal_ratio <= 1.) ||
      !positive(r.cap_rate_mps) || !positive(r.cap_max_m) ||
      !nonnegative(r.beta_max_m2) || !positive(r.corr_max_m) ||
      !positive(r.max_recovery_s) || !positive(r.suppress_s) ||
      !positive(r.suppress_max_s) || r.suppress_max_s < r.suppress_s ||
      r.confirm_frames == 0) {
    throw std::invalid_argument("invalid sim8 configuration");
  }
}

Sim8CredibilitySupervisor::Sim8CredibilitySupervisor()
    : Sim8CredibilitySupervisor(Config{})
{
}

Sim8CredibilitySupervisor::Sim8CredibilitySupervisor(const Config& config)
    : config_(config)
{
  config_.validate();
}

void Sim8CredibilitySupervisor::onOptical(int64_t stamp_ns, double vx, double vy,
                                          State& state) const
{
  if (!config_.enable) return;
  pushVelocity(state.optical_velocity, state.optical_velocity_head,
               state.optical_velocity_count, stamp_ns, vx, vy);
}

void Sim8CredibilitySupervisor::onWheel(int64_t stamp_ns, double vx, State& state) const
{
  if (!config_.enable) return;
  pushVelocity(state.wheel_velocity, state.wheel_velocity_head,
               state.wheel_velocity_count, stamp_ns, vx, 0.0);
}

bool Sim8CredibilitySupervisor::residualHold(
    const Estimate& estimate, const LidarPoseMeasurement& z,
    const LidarObservationManager::Decision& decision, const LidarEvidence& evidence,
    const LidarObservationManager::State& lidar_state, State& state) const
{
  (void)estimate;
  (void)decision;
  (void)lidar_state;
  if (!config_.enable) return false;
  updateEvidence(config_, z, evidence, state);
  state.frame_bypass_monitor = false;
  state.frame_force_usable = false;
  state.frame_reject_sentinel_unverified = false;
  if (!config_.residual_gate || state.phase == Phase::Recovering ||
      state.phase == Phase::Confirming || state.phase == Phase::Ambiguous) {
    state.residual_hold = false;
    state.prev_residual_norm = evidence.residual_norm;
    state.prev_residual_valid = evidence.residual_valid;
    return false;
  }

  const double r = evidence.residual_norm;
  bool trigger_a = false, trigger_b = false;
  if (evidence.residual_valid && r > config_.residual_gate_m) {
    const bool unique_fault =
        state.trust_source == TrustSource::OpticalFault ||
        state.trust_source == TrustSource::WheelFault;
    if (unique_fault) {
      trigger_a = state.d_P_candidate_valid &&
                  !explanationOk(r, state.d_P_candidate, config_);
    }
    const bool jump = state.prev_residual_valid &&
                      std::abs(r - state.prev_residual_norm) > config_.residual_gate_jump_m;
    const bool consensus_clause =
        state.short_cons_valid && state.short_cons_residual_norm > config_.residual_gate_m &&
        state.short_cons_motion_ok;
    trigger_b = jump || consensus_clause;
  }
  if (!state.residual_watch && (trigger_a || trigger_b)) {
    state.residual_watch = true;
    state.residual_watch_since_ns = z.stamp_ns;
  }

  bool hold = false;
  if (state.residual_watch) {
    const double held_s =
        static_cast<double>(z.stamp_ns - state.residual_watch_since_ns) * 1e-9;
    if (held_s > config_.residual_gate_hold_max_s) {
      // Give up holding and enter the ambiguous recovery phase. C2 owns what
      // happens next; C1 simply stops suppressing the residual.
      state.residual_watch = false;
      state.phase = Phase::Ambiguous;
      state.residual_hold = false;
      setReason(state, "SIM8_RESIDUAL_WATCH_TIMEOUT");
      hold = false;
    } else if (r <= config_.residual_gate_m) {
      state.residual_watch = false;
      state.residual_hold = false;
    } else if (state.d_P_candidate_valid &&
               explanationOk(r, state.d_P_candidate, config_)) {
      state.residual_hold = false;
    } else {
      state.residual_hold = true;
      setReason(state, "SIM8_UNEXPLAINED_RESIDUAL");
      hold = true;
    }
  } else {
    state.residual_hold = false;
  }
  state.prev_residual_norm = r;
  state.prev_residual_valid = evidence.residual_valid;
  return hold;
}

void Sim8CredibilitySupervisor::onLidarPreview(
    const Estimate& estimate, const LidarPoseMeasurement& z,
    const LidarObservationManager::Decision& decision, const LidarEvidence& evidence,
    const LidarObservationManager::State& lidar_state, State& state) const
{
  if (!config_.enable) return;
  updateEvidence(config_, z, evidence, state);
  pushRawPose(state, z);
  pushPose(state, z.stamp_ns, evidence.prior_base, yawOf(estimate.x.R));
  state.frame_bypass_monitor = false;
  state.frame_force_usable = false;
  state.frame_reject_sentinel_unverified = false;

  // §7.2/§7.4 require the trusted-source motion residual to persist 2/3 frames.
  const bool motion_admit = state.motion_ok;
  const bool rho_known = state.rho_p != Credibility::Unknown;
  const bool yaw_ok = std::abs(evidence.r_yaw) <= kOneDegree;
  const bool pose_finite = evidence.residual_valid && z.p_base.allFinite();

  if (z.covariance_sentinel) {
    const bool admitted =
        pose_finite && state.frame_matcher_ok && motion_admit && yaw_ok && rho_known;
    if (admitted) {
      if (decision.quality == LidarObservationManager::Quality::Suspect &&
          decision.reason == "BACKEND_FITNESS_SUSPECT") {
        state.frame_force_usable = true;
      }
      setReason(state, "SIM8_SENTINEL_ADMITTED");
    } else {
      // §7.2: a sentinel that cannot be verified must not be fused, even though
      // the adapter already substituted the calibrated R.
      state.frame_reject_sentinel_unverified = true;
      setReason(state, "SIM8_SENTINEL_UNVERIFIED");
    }
  }

  if (lidar_state.monitor_faulted && std::isfinite(evidence.base_nis) &&
      evidence.base_nis <= 6.0 && motion_admit &&
      decision.quality != LidarObservationManager::Quality::Suspect) {
    state.frame_bypass_monitor = true;
  }

  if (decision.reason == "BACKEND_FITNESS_SUSPECT" && state.frame_matcher_ok &&
      pose_finite && motion_admit && yaw_ok && evidence.residual_norm <= 2.0 &&
      (state.rho_p == Credibility::Good || state.rho_p == Credibility::Suspect)) {
    state.frame_force_usable = true;
  }
}

void Sim8CredibilitySupervisor::onLidarApplied(const UpdateResult& update,
                                               const Estimate& post,
                                               const Eigen::Vector3d& post_base,
                                               State& state) const
{
  if (!config_.enable) return;
  if (update.accepted) {
    state.last_accepted_p = {post_base.x(), post_base.y(), post_base.z()};
    state.last_accepted_yaw = yawOf(post.x.R);
    state.last_accepted_stamp_ns = state.frame_prior_stamp_ns;
  }
  state.rho_l = classifyRhoL(state);
  // Confirming requires two accepted, motion-consistent frames with the
  // original base-NIS inside the SIM-8 soft gate (§5.3, §8.2 step 7).
  if (config_.recovery.enable && state.phase == Phase::Confirming) {
    const bool nis_ok =
        std::isfinite(update.base_nis) && update.base_nis <= config_.soft_nis;
    if (!update.accepted || !nis_ok || !state.frame_motion_trust_ok) {
      state.phase = Phase::Ambiguous;
      state.ambiguous_since_ns = state.frame_prior_stamp_ns;
      state.confirm_count = 0;
    } else if (++state.confirm_count >= config_.recovery.confirm_frames) {
      resetToTracking(state);
    }
  }
  if (state.d_P_candidate_valid) state.d_P_window = state.d_P_candidate;
  replaceOrPushPose(state, state.frame_prior_stamp_ns, post_base, yawOf(post.x.R));
  state.prev_prior_p = state.frame_prior_p;
  state.prev_prior_stamp_ns = state.frame_prior_stamp_ns;
  state.prev_prior_valid = true;
}

Sim8CredibilitySupervisor::RecoveryCommand Sim8CredibilitySupervisor::recoveryCommand(
    const Estimate& estimate, const LidarPoseMeasurement& z,
    const LidarObservationManager::Decision& decision, const LidarEvidence& evidence,
    const LidarObservationManager::State& lidar_state, State& state) const
{
  RecoveryCommand cmd;
  if (!config_.enable || !config_.recovery.enable || config_.diagnostics_only) return cmd;
  const auto& rc = config_.recovery;
  state.last_action = Action::None;
  state.rho_l = classifyRhoL(state);
  const int64_t t = z.stamp_ns;

  double dt = 0.1;
  if (state.prev_prior_valid && state.prev_prior_stamp_ns > 0 &&
      t > state.prev_prior_stamp_ns) {
    dt = static_cast<double>(t - state.prev_prior_stamp_ns) * 1e-9;
  }
  const double c_max = std::min(rc.cap_max_m, rc.cap_rate_mps * dt);

  if (state.phase == Phase::Ambiguous) {
    if (state.ambiguous_since_ns == 0) state.ambiguous_since_ns = t;
    const bool clean =
        state.rho_l == Credibility::Good && evidence.residual_valid &&
        evidence.residual_norm <= config_.residual_gate_m &&
        t - state.ambiguous_since_ns >= static_cast<int64_t>(5.0e9);
    if (clean) resetToTracking(state);
    return cmd;
  }

  const Eigen::Vector2d rxy(evidence.r_xy.x(), evidence.r_xy.y());
  const double r_norm = evidence.residual_norm;
  const double yaw = evidence.prior_yaw;
  const Eigen::Vector2d u_body(std::cos(yaw), std::sin(yaw));
  const Eigen::Vector2d e_y(-std::sin(yaw), std::cos(yaw));

  if (state.phase == Phase::Recovering) {
    const Eigen::Vector2d dpi(state.d_P_init[0], state.d_P_init[1]);
    const Eigen::Vector2d dpr(state.d_P_rem[0], state.d_P_rem[1]);
    const double dpi_norm = dpi.norm();
    const double rem_norm = dpr.norm();
    const double elapsed = state.recovery_since_ns > 0
        ? static_cast<double>(t - state.recovery_since_ns) * 1e-9 : 0.0;
    if (r_norm <= c_max || rem_norm <= c_max) {
      state.phase = Phase::Confirming;
      state.confirm_count = 0;
      state.confirm_since_ns = t;
      return cmd;
    }
    if (state.corr_total >= rc.corr_max_m || elapsed >= rc.max_recovery_s) {
      state.phase = Phase::Ambiguous;
      state.ambiguous_since_ns = t;
      setReason(state, "SIM8_RECOVERY_LIMIT");
      return cmd;
    }
    bool attribution = false;
    if (dpi_norm > 1e-9 && r_norm > 1e-9 && state.rho_l == Credibility::Good &&
        std::abs(evidence.r_yaw) <= kOneDegree) {
      const double cosang = rxy.dot(-dpi) / (r_norm * dpi_norm);
      const Eigen::Vector2d orth = rxy - rxy.dot(dpi) / (dpi_norm * dpi_norm) * dpi;
      attribution = cosang >= rc.attribution_cos &&
                    orth.norm() <= rc.orth_tol_m &&
                    std::abs(r_norm - rem_norm) <= rc.magnitude_tol_m &&
                    std::abs(dpr.dot(e_y)) <= rc.lateral_tol_m;
    }
    if (!attribution) {
      state.phase = Phase::Ambiguous;
      state.ambiguous_since_ns = t;
      setReason(state, "SIM8_RECOVERY_ATTRIBUTION_LOST");
      return cmd;
    }
    const BetaStep b = betaForCap(config_, estimate, rxy, dpi, u_body,
                                  decision.base_R, c_max);
    if (!b.ok) return cmd;
    state.last_beta = b.beta;
    state.last_c_max = c_max;
    cmd.active = true;
    cmd.u = b.u;
    cmd.beta = b.beta;
    cmd.c_max = c_max;
    return cmd;
  }

  if (state.phase == Phase::Confirming) return cmd;

  // Tracking / Watching (§5.3).
  const bool severe = state.vel_mu_valid &&
      std::abs(state.vel_mu_x) > config_.velocity.severe_disagree_mps;
  if (severe) {
    appendBit(state.recovery_hist, state.recovery_hist_head, false);
    if (state.phase == Phase::Watching) {
      state.phase = Phase::Ambiguous;
      state.ambiguous_since_ns = t;
      setReason(state, "SIM8_SEVERE_DISAGREEMENT");
    }
    return cmd;
  }
  if (state.phase == Phase::Tracking) {
    appendBit(state.recovery_hist, state.recovery_hist_head, false);
    if (state.rho_p == Credibility::Suspect) {
      state.phase = Phase::Watching;
      state.watch_since_ns = t;
    }
    return cmd;
  }
  // Watching.
  if (state.rho_p != Credibility::Suspect) {
    state.phase = Phase::Tracking;
    state.watch_since_ns = 0;
    appendBit(state.recovery_hist, state.recovery_hist_head, false);
    return cmd;
  }
  if (state.watch_since_ns > 0 &&
      t - state.watch_since_ns >= static_cast<int64_t>(3.0e9)) {
    state.phase = Phase::Tracking;
    state.watch_since_ns = 0;
    appendBit(state.recovery_hist, state.recovery_hist_head, false);
    return cmd;
  }

  const Eigen::Vector2d dp(state.d_P_candidate[0], state.d_P_candidate[1]);
  const double dp_norm = dp.norm();
  const bool entry_trust =
      state.trust_source == TrustSource::Agree ||
      state.trust_source == TrustSource::OpticalFault ||
      state.trust_source == TrustSource::WheelFault;
  bool base_usable = decision.usable;
  if (!base_usable &&
      (lidar_state.monitor_faulted ||
       decision.quality == LidarObservationManager::Quality::Suspect) &&
      std::isfinite(evidence.base_nis) && evidence.base_nis <= config_.soft_nis) {
    base_usable = true;
  }
  const bool band = state.d_P_candidate_valid && dp_norm >= rc.min_dp_m &&
      dp_norm <= rc.max_dp_m && r_norm <= rc.max_dp_m && base_usable;
  bool attribution = false;
  if (band && dp_norm > 1e-9 && r_norm > 1e-9) {
    const double cosang = rxy.dot(-dp) / (r_norm * dp_norm);
    const Eigen::Vector2d orth = rxy - rxy.dot(dp) / (dp_norm * dp_norm) * dp;
    attribution = cosang >= rc.attribution_cos &&
                  orth.norm() <= rc.orth_tol_m &&
                  std::abs(r_norm - dp_norm) <= rc.magnitude_tol_m &&
                  std::abs(dp.dot(e_y)) <= rc.lateral_tol_m &&
                  std::abs(dp.dot(u_body)) >= rc.longitudinal_ratio * dp_norm;
  }
  const bool guards = state.rho_l == Credibility::Good &&
      state.rho_p == Credibility::Suspect && entry_trust && band && attribution &&
      std::abs(evidence.r_yaw) <= kOneDegree;
  appendBit(state.recovery_hist, state.recovery_hist_head, guards);
  if (!guards) return cmd;
  if (recentCount(state.recovery_hist, state.recovery_hist_head, 3) < 2) return cmd;

  state.phase = Phase::Recovering;
  state.d_P_window = state.d_P_candidate;
  state.d_P_init = state.d_P_candidate;
  state.d_P_rem = state.d_P_candidate;
  state.corr_total = 0.0;
  state.recovery_since_ns = t;
  state.confirm_count = 0;
  const BetaStep b = betaForCap(config_, estimate, rxy, dp, u_body,
                                decision.base_R, c_max);
  if (!b.ok) return cmd;
  state.last_beta = b.beta;
  state.last_c_max = c_max;
  cmd.active = true;
  cmd.enter = true;
  cmd.u = b.u;
  cmd.beta = b.beta;
  cmd.c_max = c_max;
  return cmd;
}

void Sim8CredibilitySupervisor::onRecoveryAccepted(const Eigen::Vector2d& delta_p,
                                                   double c_max, double beta,
                                                   int64_t stamp_ns, State& state) const
{
  if (!config_.enable || !config_.recovery.enable) return;
  state.d_P_rem[0] += delta_p.x();
  state.d_P_rem[1] += delta_p.y();
  const double c_actual = delta_p.norm();
  state.corr_total += c_actual;
  state.last_action = Action::InflateStep;
  state.last_beta = beta;
  state.last_c_max = c_max;
  state.last_c_actual = c_actual;
  state.last_beta_sign_ok = true;
  const auto& rc = config_.recovery;
  const double rem = std::hypot(state.d_P_rem[0], state.d_P_rem[1]);
  const double elapsed = state.recovery_since_ns > 0
      ? static_cast<double>(stamp_ns - state.recovery_since_ns) * 1e-9 : 0.0;
  if (rem <= c_max) {
    state.phase = Phase::Confirming;
    state.confirm_count = 0;
    state.confirm_since_ns = stamp_ns;
  } else if (state.corr_total >= rc.corr_max_m || elapsed >= rc.max_recovery_s) {
    state.phase = Phase::Ambiguous;
    state.ambiguous_since_ns = stamp_ns;
  }
}

void Sim8CredibilitySupervisor::onLidarHeld(const LidarPoseMeasurement& z,
                                            const Estimate& propagated,
                                            const Eigen::Vector3d& propagated_base,
                                            double residual_norm, State& state) const
{
  if (!config_.enable) return;
  pushRawPose(state, z);
  pushPose(state, z.stamp_ns, propagated_base, yawOf(propagated.x.R));
  state.prev_prior_p = {propagated_base.x(), propagated_base.y(), propagated_base.z()};
  state.prev_prior_stamp_ns = z.stamp_ns;
  state.prev_prior_valid = true;
  state.prev_residual_norm = residual_norm;
  state.prev_residual_valid = true;
  setReason(state, "SIM8_UNEXPLAINED_RESIDUAL");
}

} // namespace eskf_localizer
