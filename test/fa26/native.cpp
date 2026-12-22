// FA25 frozen/native.cpp with FA26 modes, unchanged native input and state record layout.
#include <filesystem>
#include <deque>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <array>
#include <vector>
#include <algorithm>
#include <cmath>
#include <Eigen/Cholesky>
#include "eskf_localizer/estimation/delayed_replay.hpp"
using namespace eskf_localizer;
using namespace Eigen;
constexpr int64_t origin = 1763205419863639180LL;

int main(int argc, char** argv)
{
  if (argc != 4 && argc != 5) {
    return 1;
  }
  const std::string dir = argv[1], mode = argv[2];
  if (mode.size() != 1 || mode[0] < 'A' || mode[0] > 'F') {
    return 1;
  }
  int arm = mode[0] - 'A';
  RadarPolicy policy;
  policy.mode = mode;
  if (argc == 5) {
    std::ifstream config(argv[4]);
    if (!(config >> policy.axes >> policy.frames >> policy.enter >> policy.exit >> policy.max_x >>
          policy.max_y >> policy.max_rate >> policy.max_accel >> policy.fresh >> policy.sx >>
          policy.sy >> policy.rho >> policy.gyro_std >> policy.add_fit) ||
        !policy.valid()) {
      return 7;
    }
  }
  RadarGate gate;
  std::ifstream f("events.dat", std::ios::binary), init("init.dat", std::ios::binary);
  if (!f || !init || !std::filesystem::create_directory(dir)) {
    return 8;
  }
  const auto prefix = dir + "/A" + std::to_string(arm);
  std::ofstream out(prefix + ".dat", std::ios::binary), log(prefix + ".radar.csv"),
      trace(prefix + ".trace"), revisions(prefix + ".revisions");
  trace << std::setprecision(17);
  log << std::setprecision(15)
      << "t,available_t,accepted,reason,nis,vy_obs,header_dy_mm,frontier_xy_cm,prior_vy,posterior_vy,replayed,prior_vx,prior_speed,prior_displacement_speed\n";

  struct Rad
  {
    int64_t t, av;
    double vy = 0, wheel = 0;
    RadarMotion fit;
    Vector3d rate = Vector3d::Zero();
    Matrix<double, 2, 3> sensitivity = Matrix<double, 2, 3>::Zero();
  };

  std::vector<Rad> radar;
  if (arm) {
    std::ifstream rf(argv[3]);
    if (!rf) {
      return 9;
    }
    Rad s;
    while (rf >> s.t >> s.av) {
      auto& z = s.fit;
      if (arm == 1) {
        rf >> s.vy >> s.wheel;
      } else {
        rf >> z.axes >> s.wheel >> z.motion.x() >> z.motion.y() >> z.covariance(0, 0) >>
            z.covariance(0, 1) >> z.covariance(1, 0) >> z.covariance(1, 1) >> z.reason;
        std::string model;
        rf >> model;
        if (policy.add_fit && model.rfind("M0", 0) == 0) {
          return 14;
        }
        for (double& value : s.rate) {
          rf >> value;
        }
        for (int i = 0; i < 2; ++i) {
          for (int j = 0; j < 3; ++j) {
            rf >> s.sensitivity(i, j);
          }
        }
        s.vy = z.axes & 2 ? z.motion.y() : NAN;
      }
      if (!rf || (!radar.empty() && s.av < radar.back().av)) {
        return 10;
      }
      radar.push_back(s);
    }
    if (!rf.eof() || radar.empty()) {
      return 11;
    }
  }
  size_t ri = 0;
  int64_t last_ky = 0;
  std::deque<int64_t> optical;
  auto revised = [&](const ReplayResult& r) {
    for (const auto& u : r.revised_decisions) {
      revisions << u.id << ' ' << u.stamp_ns << ' ' << u.measurement_accepted << ' ' << u.reason
                << '\n';
    }
  };
  double b[252], v[24];
  if (!init.read((char*)b, sizeof b)) {
    return 12;
  }
  Estimate a;
  ImuSample u;
  auto& x = a.x;
  x.p = Map<Vector3d>(b);
  x.v = Map<Vector3d>(b + 3);
  x.R = Map<Matrix3d>(b + 6).transpose();
  x.bg = Map<Vector3d>(b + 15);
  x.ba = Map<Vector3d>(b + 18);
  a.P = Map<Matrix15>(b + 21).transpose();
  u.force = Map<Vector3d>(b + 246);
  u.omega = Map<Vector3d>(b + 249);
  Vector3d lever(1.465, .172, .0403);
  DelayedReplay R(
      a, u, {}, lever, {1.782, -.172, .5427}, {1.601, -.172, .1487}, Matrix3d::Identity());
  bool start = false;
  auto emit = [&](const auto& m) {
    for (int i = 0; i < m.rows(); ++i) {
      for (int j = 0; j < m.cols(); ++j) {
        double z = m(i, j);
        out.write((char*)&z, 8);
      }
    }
  };
  auto basep = [&](const EskfState& s) { return (s.p - s.R * lever).eval(); };
  auto basev = [&](const EskfState& s, const ImuSample& w) {
    return (s.R.transpose() * s.v - (w.omega - s.bg).cross(lever)).eval();
  };
  while (f.read((char*)v, sizeof v)) {
    double t = v[0];
    int k = v[2];
    int64_t ns = llround(t * 1e9) + origin;
    if (!start && k != 1) {
      continue;
    }
    SensorEvent e;
    e.stamp_ns = ns;
    e.id = v[1];
    if (k == 0) {
      e.data = ImuSample{ns, Map<Vector3d>(v + 6), Map<Vector3d>(v + 3)};
    }
    if (k == 1) {
      LidarPoseMeasurement z;
      z.p_base = Map<Vector3d>(v + 3);
      z.R_base = Quaterniond(v[9], v[6], v[7], v[8]).normalized().toRotationMatrix();
      z.stamp_ns = ns;
      e.data = z;
    }
    if (k == 2) {
      e.data = WheelVelocityMeasurement{v[3], .01, ns, true};
    }
    if (k >= 3) {
      OpticalVelocityMeasurement z;
      z.stamp_ns = ns;
      z.xy = Map<Vector2d>(v + 3);
      z.use_x = k != 4;
      z.use_y = k != 3;
      z.status_good = true;
      e.data = z;
    }
    UpdateResult res;
    if (!start) {
      start = true;
      a.x.stamp_ns = ns;
      u.stamp_ns = ns;
      // Start checkpoint exactly reproducing the first archived direct LIDAR step.
      const auto& z = std::get<LidarPoseMeasurement>(e.data);
      LidarPoseObservation lidar(lever);
      if (!lidar.physicalGate(a.x, z)) {
        std::cerr << "initial NDT physical gate";
        return 2;
      }
      res = josephUpdate(a, lidar.linearize(a.x, z));
      if (!res.accepted) {
        std::cerr << "initial NDT failure";
        return 3;
      }
      R.reset(a, u);
      while (ri < radar.size() && radar[ri].av < ns) {
        ++ri;
      }
    } else {
      // Original archive has frozen Header-order events, not actual full receipt timeline.
      // Feed Radar when its recorded complete-frame availability is reached.
      while (ri < radar.size() && radar[ri].av <= ns) {
        const auto s = radar[ri++];
        double tt = (s.t - origin) * 1e-9, av = (s.av - origin) * 1e-9;
        const auto current = R.current();
        Estimate prior, old;
        ImuSample held;
        const auto reject = [&](const char* why) {
          if (std::string(why) != "RADAR_AXIS_OR_WARMUP") {
            gate = {};
          }
          log << tt << ',' << av << ",0," << why << ",0," << s.vy << ",0,0,0,0,0,0,0,0\n";
        };
        if (s.av < s.t || s.t > current.x.stamp_ns || current.x.stamp_ns - s.t > 200000000LL) {
          reject("HEADER_STALE_OR_FUTURE");
          continue;
        }
        if (arm == 1 && last_ky >= s.t - 100000000LL) {
          reject("KISTLER_PRIORITY");
          continue;
        }
        if (!R.atAfterEvents(s.t, prior, &held) || !R.at(s.t - 200000000LL, old) ||
            held.stamp_ns > s.t || s.t - held.stamp_ns > 30000000LL) {
          reject("NO_CAUSAL_PRIOR");
          continue;
        }
        const auto pv = basev(prior.x, held);
        const double dis = (basep(prior.x) - basep(old.x)).head<2>().norm() / .2;
        if (arm == 1 && (pv.head<2>().norm() > 1. || dis > 1. || std::abs(s.wheel) > .8 ||
                         (held.omega - prior.x.bg).norm() > .5)) {
          reject("LOW_SPEED_GUARD");
          continue;
        }
        RadarLateralMeasurement z{s.vy, .01, s.t};
        if (arm > 1) {
          const bool k = std::any_of(optical.begin(), optical.end(), [&](int64_t h) {
            return h <= s.t && s.t - h <= 100000000LL;
          });
          std::string reason;
          auto fit = s.fit;
          const Vector3d rate = held.omega - prior.x.bg;
          fit.motion.head<2>() -= s.sensitivity * (rate - s.rate);
          z = gate.select(policy,
                          fit,
                          s.t,
                          (s.av - s.t) * 1e-9,
                          s.wheel,
                          pv,
                          dis,
                          held.omega - prior.x.bg,
                          (prior.x.R * (held.force - prior.x.ba) + Vector3d(0, 0, -9.80665)).norm(),
                          k,
                          reason);
          if (!z.research) {
            reject(reason.c_str());
            continue;
          }
          auto update = std::make_shared<RadarUpdate>(*z.research);
          update->reference_rate = rate;
          for (int j = 0; j < 2; ++j) {
            if (update->axes & (1 << j)) {
              update->sensitivity.row(j) = s.sensitivity.row(j);
            }
          }
          z.research = update;
        }
        ObservationUpdateTrace tr;
        auto rr = R.ingest({s.t, 1000000000ULL + ri, z}, &tr);
        const auto c = R.current();
        const double frontier = (basep(c.x) - basep(current.x)).head<2>().norm() * 100;
        revised(rr);
        if (tr.available) {
          const auto& o = tr.observation;
          trace << 1000000000ULL + ri << ' ' << s.t << ' ' << tr.held_imu_stamp_ns << ' '
                << (z.research ? z.research->axes : 2) << ' ' << rr.update.accepted << ' '
                << rr.update.nis << ' ' << o.nis_limit;
          auto dump = [&](const auto& M) {
            for (int i = 0; i < M.rows(); ++i) {
              for (int j = 0; j < M.cols(); ++j) {
                trace << ' ' << M(i, j);
              }
            }
          };
          dump(o.residual);
          dump(o.R);
          dump(o.H);
          MatrixXd K = MatrixXd::Zero(15, o.H.rows());
          if (rr.update.accepted) {
            K = rr.update.kalman_gain;
          }
          dump(K);
          dump(K * o.residual.asDiagonal());
          dump(tr.before.P);
          dump(tr.after.P);
          dump(tr.before.x.bg);
          dump(tr.after.x.bg);
          dump(c.P);
          trace << '\n';
        }
        double dy = 0., after = 0.;
        if (tr.available) {
          dy = 1000 * (tr.before.x.R.transpose() * (basep(tr.after.x) - basep(tr.before.x))).y();
          after = basev(tr.after.x, held).y();
        }
        if (c.P.llt().info() != Success) {
          std::cerr << "radar covariance";
          return 4;
        }
        log << tt << ',' << av << ',' << rr.update.accepted << ',' << rr.reason << ','
            << rr.update.nis << ',' << s.vy << ',' << dy << ',' << frontier << ',' << pv.y() << ','
            << after << ',' << rr.replayed << ',' << pv.x() << ',' << pv.head<2>().norm() << ','
            << dis << '\n';
      }
      auto rr = R.ingest(e);
      if (!rr.accepted) {
        std::cerr << "normal event " << t << " k=" << k << " " << rr.reason << "\n";
        return 5;
      }
      revised(rr);
      res = rr.update;
      if (k >= 3) {
        optical.push_back(ns);
        if (optical.size() > 256) {
          optical.pop_front();
        }
      }
      if (res.accepted && (k == 4 || k == 5)) {
        last_ky = ns;
      }
    }
    const auto state = R.current();
    const auto held = R.currentImu();
    const auto& y = state.x;
    const auto& P = state.P;
    if (!P.allFinite() || P.llt().info() != Success) {
      return 6;
    }
    double fields[] = {t, double(k), double(res.accepted), 0., res.nis};
    out.write((char*)fields, sizeof fields);
    emit(y.p);
    emit(y.v);
    emit(y.R);
    emit(y.bg);
    emit(y.ba);
    emit(P.diagonal());
    emit(P.col(13));
    emit(P.block<2, 2>(0, 0));
    emit(held.force);
    emit(held.omega);
  }
  if (!start || !out || !trace || !log || !revisions || f.gcount() != 0) {
    return 13;
  }
  std::cerr << "radar considered " << ri << "/" << radar.size()
            << " (remaining after last native event: " << radar.size() - ri << ")\n";
}
