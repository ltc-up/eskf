// Offline only. Read extract.py's little-endian stream and reuse the ROS decoder.
#include "eskf_localizer/adapters/radar_adapter.hpp"
#include "eskf_localizer/adapters/velocity_adapter.hpp"
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <fstream>
#include <filesystem>
#include "eskf_localizer/kalman_filter/eskf_state.hpp"
#include <iostream>
#include <iomanip>
using namespace eskf_localizer;
using namespace Eigen;
using namespace std;

template <typename T> void readValue(T& x)
{
  if (!cin.read(reinterpret_cast<char*>(&x), sizeof x)) {
    throw runtime_error("truncated stream");
  }
}

template <typename T> auto decode(rclcpp::SerializedMessage& packet)
{
  auto result = make_shared<T>();
  rclcpp::Serialization<T>().deserialize_message(&packet, result.get());
  return result;
}

int main(int argc, char** argv)
{
  if (argc != 3 && argc != 6) {
    return 1;
  }
  int mask = stoi(argv[1]);
  if (mask < 1 || mask > 15) {
    return 1;
  }
  RadarFitOptions options;
  if (argc == 6) {
    options = {stod(argv[3]), stod(argv[4]), stod(argv[5])};
  }
  if (filesystem::exists(argv[2])) {
    return 5;
  }
  const string candidate = getenv("RADAR_CANDIDATE") ? getenv("RADAR_CANDIDATE") : "M2";
  if (candidate != "M2" && candidate != "M0_free" && candidate != "M0_wheel" &&
      candidate != "M1_gyro") {
    return 6;
  }
  if ((candidate == "M1_gyro") != !(mask & (mask - 1)) ||
      (candidate.rfind("M0", 0) == 0 && mask != 15)) {
    return 7;
  }
  ofstream events(argv[2]);
  events << setprecision(17);
  RadarAdapter decoder;
  array<array<double, 5>, 4> contexts{};
  array<int64_t, 4> stamps{};
  cout
      << setprecision(17)
      << "stamp,arrival,model,mask,frame,origin,axes,x,y,third,reason,n,rank,condition,rms,rx,ry,dx,dy,wheel,maxwheel,wx,wy,wz";
  for (int i = 0; i < 9; ++i) {
    cout << ",cov" << i;
  }
  for (int i = 0; i < 4; ++i) {
    for (auto key : {"t", "total", "quality", "alias", "valid", "inlier", "frac", "outliers"}) {
      cout << "," << key << i;
    }
    for (int j = 0; j < 9; ++j) {
      cout << ",info" << i << "_" << j;
    }
  }
  cout << '\n';
  while (cin.peek() != EOF) {
    int32_t index;
    int64_t rec;
    uint32_t bytes;
    array<double, 5> c;
    readValue(index);
    readValue(rec);
    readValue(bytes);
    readValue(c);
    if (!bytes || bytes > 16000000 || index >= 4 || index < -1) {
      return 2;
    }
    rclcpp::SerializedMessage packet(bytes);
    auto& buf = packet.get_rcl_serialized_message();
    buf.buffer_length = bytes;
    if (!cin.read(reinterpret_cast<char*>(buf.buffer), bytes)) {
      return 3;
    }
    if (index < 0) {
      decoder.staticTransforms(*decode<tf2_msgs::msg::TFMessage>(packet));
      continue;
    }
    if (!(mask & (1 << index))) {
      continue;
    }
    auto m = decode<RadarAdapter::Cloud>(packet);
    auto t = int64_t(m->header.stamp.sec) * 1000000000 + m->header.stamp.nanosec;
    if (t > stamps[index]) {
      contexts[index] = c;
      stamps[index] = t;
    }
    string why;
    auto b = decoder.ingest(index, m, why, mask);
    if (!b) {
      if (why != "SYNC_WAIT") {
        cerr << t << ' ' << index << ' ' << why << '\n';
      }
      continue;
    }
    int latest = max_element(stamps.begin(), stamps.end()) - stamps.begin();
    c = contexts[latest];
    t = b->stamp_ns;
    double wheel = c[0] * kWheelRadiusM, guard = c[1] * kWheelRadiusM;
    Vector3d omega(c[2], c[3], c[4]);
    auto fit = fitRadarMotion(b->points, mask, options);
    RadarMotion chosen = fit;
    Matrix3d sensitivity = Matrix3d::Zero();
    auto write = [&](string label, const RadarMotion& z, string origin) {
      if (label == candidate) {
        chosen = z;
      }
      cout << t << ',' << rec << ',' << label << ',' << z.mask << ",base_link," << origin << ','
           << z.axes;
      for (double a : z.motion) {
        cout << ',' << a;
      }
      cout << ',' << z.reason << ',' << z.inliers << ',' << z.rank << ',' << z.condition << ','
           << z.rms << ',' << z.directional_rms.x() << ',' << z.directional_rms.y() << ','
           << z.motion.x() - fit.motion.x() << ',' << z.motion.y() - fit.motion.y() << ',' << wheel
           << ',' << guard;
      for (double a : omega) {
        cout << ',' << a;
      }
      for (int j = 0; j < 9; ++j) {
        cout << ',' << z.covariance.data()[j];
      }
      for (int i = 0; i < 4; ++i) {
        auto& s = z.support[i];
        cout << ',' << stamps[i] << ',' << b->total[i] << ',' << b->bad_quality[i] << ','
             << b->alias[i] << ',' << s.valid << ',' << s.inliers << ','
             << (s.valid ? double(s.inliers) / s.valid : NAN) << ',' << s.valid - s.inliers;
        for (int j = 0; j < 9; ++j) {
          cout << ',' << s.information.data()[j];
        }
      }
      cout << '\n';
    };
    if (mask & (mask - 1)) {
      write("M2", fit, "base_link");
    }
    for (int i = 0; i < 4; ++i) {
      if (mask & (1 << i)) {
        auto single = fitRadarMotion(b->points, 1 << i, options);
        write("M1", single, RadarAdapter::frames[i]);
        if (single.axes && omega.allFinite()) {
          auto point = find_if(
              b->points.begin(), b->points.end(), [i](auto& p) { return p.radar == size_t(i); });
          single.motion -= omega.cross(point->origin);
          if (candidate == "M1_gyro") {
            sensitivity = -skew(point->origin);
          }
          write("M1_gyro", single, "base_link");
        } else if (candidate == "M1_gyro") {
          chosen.axes = 0;
          chosen.reason = single.axes ? "NO_GYRO" : single.reason;
        }
        if (mask == 15) {
          write("M2_loo", fitRadarMotion(b->points, 15 ^ (1 << i), options), "base_link");
        }
      }
    }
    if (mask == 15) {
      for (bool seeded : {true, false}) {
        auto estimate = RadarAdapter::estimate(b->points, omega, seeded ? wheel : 0., why, true);
        RadarMotion z;
        z.mask = 15;
        z.reason = why;
        if (estimate) {
          if (candidate == (seeded ? "M0_wheel" : "M0_free")) {
            sensitivity = estimate->dz_dbg;
          }
          z.axes = 3;
          z.motion = estimate->velocity;
          z.condition = estimate->condition;
          z.rank = 3;
          const double limit = 2 * (.12 + .008726646259971648 * std::abs(seeded ? wheel : 0.));
          double ss = 0;
          Vector2d directional = Vector2d::Zero(), weight = Vector2d::Zero();
          for (const auto& point : b->points) {
            auto& src = z.support[point.radar];
            ++src.valid;
            double residual =
                point.ray.dot(z.motion) + omega.dot(point.lever_cross_ray) - point.radial;
            if (std::abs(residual) > limit) {
              continue;
            }
            ++src.inliers;
            ++z.inliers;
            src.information += point.ray * point.ray.transpose();
            ss += residual * residual;
            weight.array() += point.ray.head<2>().array().square();
            directional.array() += (point.ray.head<2>() * residual).array().square();
          }
          z.rms = sqrt(ss / z.inliers);
          z.directional_rms = (directional.array() / weight.array()).sqrt();
        }
        write(seeded ? "M0_wheel" : "M0_free", z, "base_link");
      }
    }
    // Missing axes use finite placeholders ONLY in the compact file, always qualified by axes.
    events << t << ' ' << rec << ' ' << chosen.axes << ' ' << (isfinite(guard) ? guard : 99.);
    for (int i = 0; i < 2; ++i) {
      events << ' ' << ((chosen.axes & (1 << i)) ? chosen.motion[i] : 0.);
    }
    for (int i = 0; i < 2; ++i) {
      for (int j = 0; j < 2; ++j) {
        events << ' '
               << ((chosen.axes & (1 << i)) && (chosen.axes & (1 << j))
                       ? isfinite(chosen.covariance(i, j)) ? chosen.covariance(i, j) : 0.
                       : 0.);
      }
    }
    events << ' ' << chosen.reason << ' ' << candidate;
    for (double w : omega) {
      events << ' ' << (isfinite(w) ? w : 0.);
    }
    for (int i = 0; i < 2; ++i) {
      for (int j = 0; j < 3; ++j) {
        events << ' ' << sensitivity(i, j);
      }
    }
    events << '\n';
  }
  return events && cout ? 0 : 4;
}
