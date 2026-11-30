#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>
#include "param_management_cpp/base.hpp"
#include "state_estimation_constants/EKF_3D.hpp"
#include "tam_state_estimation/state_estimation.hpp"
#include "tum_helpers_cpp/delay_compensation.hpp"

using Config = tam::core::state::EKF_3D;
using Estimator = tam::core::state::StateEstimation<Config, tam::core::state::VehicleModel::Kinematic>;
using Odom = tam::types::control::Odometry;
using Status = tam::types::ErrorLvl;

static std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> cells;
  std::size_t from = 0;
  for (std::size_t i = 0; i <= line.size(); ++i) {
    if (i == line.size() || line[i] == ',') {
      cells.emplace_back(line.substr(from, i - from));
      if (!cells.back().empty() && cells.back().back() == '\r') cells.back().pop_back();
      from = i + 1;
    }
  }
  return cells;
}

struct Table {
  std::unordered_map<std::string, std::size_t> columns;
  explicit Table(const std::string& header) {
    const auto names = split(header);
    for (std::size_t i = 0; i < names.size(); ++i) columns.emplace(names[i], i);
  }
  std::string get(const std::vector<std::string>& row, const std::string& name) const {
    return row.at(columns.at(name));
  }
  double number(const std::vector<std::string>& row, const std::string& name) const {
    return std::stod(get(row, name));
  }
  int64_t stamp(const std::vector<std::string>& row, const std::string& name) const {
    return std::stoll(get(row, name));
  }
};

static tam::types::common::Vector3D<double> rpy(const Eigen::Quaterniond& q) {
  const Eigen::Matrix3d m=q.normalized().toRotationMatrix();
  const double roll=std::atan2(m(2,1),m(2,2));
  const double pitch=std::asin(std::clamp(-m(2,0),-1.0,1.0));
  const double yaw=std::atan2(m(1,0),m(0,0));
  return {roll,pitch,yaw};
}

static Odom lidar(const Table& t, const std::vector<std::string>& row,
                  const std::array<double,4>* measured_covariance) {
  Odom out{};
  out.position_m = {t.number(row, "payload0"), t.number(row, "payload1"), t.number(row, "payload2")};
  const Eigen::Quaterniond q(t.number(row, "payload6"), t.number(row, "payload3"),
                             t.number(row, "payload4"), t.number(row, "payload5"));
  out.orientation_rad = rpy(q);
  // The I7-G NDT telemetry contains x/y/z/yaw diagonal covariance.  Roll and
  // pitch covariance and cross terms were not archived; use reference minima.
  out.pose_covariance[0] = measured_covariance?(*measured_covariance)[0]:0.05;
  out.pose_covariance[7] = measured_covariance?(*measured_covariance)[1]:0.05;
  out.pose_covariance[14] = measured_covariance?(*measured_covariance)[2]:0.07;
  out.pose_covariance[21] = 0.3;
  out.pose_covariance[28] = 0.3;
  out.pose_covariance[35] = measured_covariance?(*measured_covariance)[3]:0.0002;
  return out;
}

static void set_params(Estimator& estimator) {
  auto p = std::static_pointer_cast<tam::pmg::MgmtInterface>(estimator.get_param_handler());
  p->set_value("state_machine.min_valid_imus", 1);
  p->set_value("enable.initialize_from_measurements", true);
  p->set_value("enable.measurement_covariance_adaptation", true);
  p->set_value("enable.mahalanobis_outlier_rejection", true);
  p->set_value("enable.reference_angle_measurement", true);
  p->set_value("reference_angles.v_dot_filter_coefficients", std::vector<double>{0.0044,0.0212,0.0617,0.1186,0.1732,0.1965,0.1732,0.1186,0.0617,0.0212,0.0044});
  p->set_value("kalman_filter.Q", std::vector<double>{0.00035,0.0003,0.003,1.0,2.4,4.0});
  p->set_value("kalman_filter.covariance_adaption.limit", 0.60);
  p->set_value("kalman_filter.covariance_adaption.decay", 0.00150);
  std::vector<double> R(Config::MEASUREMENT_VECTOR_SIZE, 1e9);
  std::vector<double> bounds(Config::MEASUREMENT_VECTOR_SIZE, 1e9);
  for (int i = 0; i < 3; ++i) {
    R[i] = std::vector<double>{0.05,0.05,0.07}[i];
    bounds[i] = std::vector<double>{5.0,1.0,4.0}[i];
    R[Config::MEASUREMENT_VECTOR_OFFSET_ORIENTATION+i] = std::vector<double>{0.3,0.3,0.0002}[i];
    bounds[Config::MEASUREMENT_VECTOR_OFFSET_ORIENTATION+i] = 0.3;
    R[Config::MEASUREMENT_VECTOR_OFFSET_VEL+i] = std::vector<double>{0.6,1.0,1e9}[i];
    bounds[Config::MEASUREMENT_VECTOR_OFFSET_VEL+i] = std::vector<double>{2.0,1.0,2.0}[i];
  }
  p->set_value("kalman_filter.R_init", R);
  p->set_value("kalman_filter.outlier_bounds", bounds);
}

int main(int argc, char** argv) {
  if (argc != 5 && argc != 7) {
    std::cerr << "usage: i7i_far_lio_replay TRACE.csv SEED.csv NDT_COV.csv OUTPUT.csv [--max-seconds N]\n";
    return 2;
  }
  try {
    double max_seconds=std::numeric_limits<double>::infinity();
    if (argc==7) {
      if (std::string(argv[5])!="--max-seconds") throw std::runtime_error("expected --max-seconds");
      max_seconds=std::stod(argv[6]);
      if (!std::isfinite(max_seconds) || max_seconds<=0) throw std::runtime_error("max seconds must be positive and finite");
    }
    std::ifstream trace(argv[1]), seed_file(argv[2]), cov_file(argv[3]);
    std::ofstream output(argv[4]);
    if (!trace || !seed_file || !cov_file || !output) throw std::runtime_error("cannot open input or output");
    std::string line;
    std::getline(cov_file,line);
    Table cov_table(line);
    std::unordered_map<int64_t,std::array<double,4>> ndt_covariances;
    while (std::getline(cov_file,line)) {
      const auto row=split(line);
      ndt_covariances[cov_table.stamp(row,"stamp_ns")]={cov_table.number(row,"x"),cov_table.number(row,"y"),
                                                        cov_table.number(row,"z"),cov_table.number(row,"yaw")};
    }
    std::getline(seed_file, line);
    Table seed_table(line);
    std::getline(seed_file, line);
    const auto seed = split(line);
    std::getline(trace, line);
    Table table(line);
    Estimator estimator;
    set_params(estimator);
    estimator.set_input_config({{{tam::types::state::measurements::POS,0},"NDT"},
                                {{tam::types::state::measurements::ORIENTATION,0},"NDT"},
                                {{tam::types::state::measurements::VEL,0},"SPEED"}});
    auto debug_logger=std::make_shared<tam::tsl::ValueLogger>();
    estimator.set_input_imu_status(Status::OK, 0);
    Odom initial{};
    const Eigen::Vector3d p_imu(seed_table.number(seed,"px"),seed_table.number(seed,"py"),seed_table.number(seed,"pz"));
    const Eigen::Quaterniond q(seed_table.number(seed,"qw"),seed_table.number(seed,"qx"),
                               seed_table.number(seed,"qy"),seed_table.number(seed,"qz"));
    initial.orientation_rad = rpy(q);
    const Eigen::Vector3d lever(1.465,0.172,0.0403);
    const Eigen::Vector3d p_base=p_imu-q.normalized()*lever;
    initial.position_m = {p_base.x(),p_base.y(),p_base.z()};
    const Eigen::Vector3d v_map(seed_table.number(seed,"vx"),seed_table.number(seed,"vy"),seed_table.number(seed,"vz"));
    const Eigen::Vector3d v_body=q.normalized().conjugate()*v_map;
    initial.velocity_mps = {v_body.x(),v_body.y(),v_body.z()};
    estimator.set_input_position_status(Status::OK,0);
    estimator.set_input_orientation_status(Status::OK,0);
    estimator.set_input_linear_velocity_status(Status::OK,0);
    estimator.set_input_position(initial,0);
    estimator.set_input_orientation(initial,0,true,true,true);
    estimator.set_input_linear_velocity(initial,0);
    if (!estimator.set_initial_state()) throw std::runtime_error("FAR-LIO set_initial_state failed");
    tam::helpers::DelayCompensation compensator(100,0.01);
    struct Cached { Odom value{}; int64_t stamp=0; uint64_t uses=0; } ndt, vel;
    Eigen::Vector3d latest_omega=Eigen::Vector3d::Zero();
    int64_t tick = seed_table.stamp(seed,"stamp_ns");
    const int64_t first = tick;
    uint64_t rows=0, ticks=0, ndt_uses=0, vel_uses=0, ndt_changes=0, vel_changes=0, cov_matched=0;
    double max_age=0, sum_step_us=0;
    output << "stamp_ns,px,py,pz,roll,pitch,yaw,vx,vy,vz,wx,wy,wz,p_xx,p_yy,p_zz,status,ndt_stamp_ns,ndt_age_s,ndt_uses,vel_stamp_ns,vel_uses,step_us,R_x,R_y,R_z,R_yaw,res_d\n";
    auto step = [&](int64_t at) {
      auto sensor_input = [&](Cached& cache, bool position) {
        if (!cache.stamp) return;
        Odom value=cache.value;
        const double age=std::max(0.0,double(at-cache.stamp)*1e-9);
        if (!compensator.compensate(value,age)) {
          if (position) { estimator.set_input_position_status(Status::ERROR,0); estimator.set_input_orientation_status(Status::ERROR,0); }
          else estimator.set_input_linear_velocity_status(Status::ERROR,0);
          return;
        }
        const double scale=1.0+10.0*age;
        for (auto& c:value.pose_covariance) c*=scale;
        if (position) {
          estimator.set_input_position_status(Status::OK,0);
          estimator.set_input_orientation_status(Status::OK,0);
          estimator.set_input_position(value,0);
          estimator.set_input_orientation(value,0,true,true,true);
          ++ndt_uses;
        } else {
          estimator.set_input_linear_velocity_status(Status::OK,0);
          estimator.set_input_linear_velocity(value,0);
          ++vel_uses;
        }
        ++cache.uses;
      };
      sensor_input(ndt,true);
      sensor_input(vel,false);
      const auto start=std::chrono::steady_clock::now();
      estimator.step();
      const double step_us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
      sum_step_us+=step_us;
      const Odom o=estimator.get_odometry();
      compensator.update_vehicle_odometry(o);
      estimator.get_kalman_filter_debug_output(debug_logger);
      const auto& dbg=debug_logger->get_data();
      auto field=[&](const char* name) {
        const auto it=dbg.find(name);
        if (it==dbg.end()) return std::numeric_limits<double>::quiet_NaN();
        const auto value=std::get_if<double>(&it->second);
        return value?*value:std::numeric_limits<double>::quiet_NaN();
      };
      const double age=ndt.stamp?double(at-ndt.stamp)*1e-9:0.0;
      max_age=std::max(max_age,age);
      output << at << ',' << o.position_m.x << ',' << o.position_m.y << ',' << o.position_m.z << ','
             << o.orientation_rad.x << ',' << o.orientation_rad.y << ',' << o.orientation_rad.z << ','
             << o.velocity_mps.x << ',' << o.velocity_mps.y << ',' << o.velocity_mps.z << ','
             << o.angular_velocity_radps.x << ',' << o.angular_velocity_radps.y << ',' << o.angular_velocity_radps.z << ','
             << o.pose_covariance[0] << ',' << o.pose_covariance[7] << ',' << o.pose_covariance[14] << ','
             << static_cast<int>(estimator.get_status()) << ',' << ndt.stamp << ',' << age << ',' << ndt.uses << ','
             << vel.stamp << ',' << vel.uses << ',' << step_us << ','
             << field("kalman_filter/NDT/R_x_m") << ',' << field("kalman_filter/NDT/R_y_m") << ','
             << field("kalman_filter/NDT/R_z_m") << ',' << field("kalman_filter/NDT/R_psi_rad") << ','
             << field("kalman_filter/NDT/res_d_m") << '\n';
      ++ticks;
    };
    output << std::setprecision(17);
    while (std::getline(trace,line)) {
      const auto row=split(line);
      const int64_t stamp=table.stamp(row,"event_stamp_ns");
      const int64_t arrival=std::max(stamp,table.stamp(row,"frontier_before_ns"));
      if (double(arrival-first)*1e-9 > max_seconds) break;
      while (tick+10'000'000 <= arrival) { tick+=10'000'000; step(tick); }
      const auto source=table.get(row,"source");
      if (source=="IMU" && table.get(row,"accepted")=="1") {
        tam::types::control::AccelerationwithCovariances acc{};
        Odom angular{};
        angular.angular_velocity_radps={table.number(row,"payload0"),table.number(row,"payload1"),table.number(row,"payload2")};
        latest_omega={angular.angular_velocity_radps.x,angular.angular_velocity_radps.y,angular.angular_velocity_radps.z};
        acc.acceleration_mps2={table.number(row,"payload3"),table.number(row,"payload4"),table.number(row,"payload5")};
        acc.acceleration_covariance[0]=acc.acceleration_covariance[7]=acc.acceleration_covariance[14]=0.01;
        angular.velocity_covariance[21]=angular.velocity_covariance[28]=angular.velocity_covariance[35]=0.0001;
        estimator.set_input_imu_status(Status::OK,0);
        estimator.set_input_acceleration(acc,0);
        estimator.set_input_angular_velocity(angular,0);
      } else if (source=="LIDAR" && table.get(row,"accepted")=="1") {
        const auto it=ndt_covariances.find(stamp);
        ndt.value=lidar(table,row,it==ndt_covariances.end()?nullptr:&it->second);
        cov_matched+=it!=ndt_covariances.end();
        ndt.stamp=stamp; ndt.uses=0; ++ndt_changes;
      } else if ((source=="KISTLER" || source=="WHEEL") && table.get(row,"fused")=="1") {
        // Trace payload flags select mutually exclusive vx and measured Kistler vy.
        // This is an ESKF-selected input comparison; raw-channel selection needs MCAP extraction.
        const bool use_x=(source=="WHEEL") || table.number(row,"payload4")>0.5;
        const bool use_y=(source=="KISTLER") && table.number(row,"payload5")>0.5;
        if (source=="KISTLER") {
          const Eigen::Vector3d sensor_velocity(table.number(row,"payload0"),table.number(row,"payload1"),0.0);
          const Eigen::Vector3d base_velocity=sensor_velocity-latest_omega.cross(Eigen::Vector3d(3.066,0.0,0.189));
          if (use_x) vel.value.velocity_mps.x=base_velocity.x();
          if (use_y) vel.value.velocity_mps.y=base_velocity.y();
        } else if (use_x) vel.value.velocity_mps.x=table.number(row,"payload0");
        if (use_x || use_y) {
          vel.value.velocity_mps.z=0;
          vel.value.velocity_covariance[0]=source=="WHEEL"?table.number(row,"payload1")+0.25:table.number(row,"payload2");
          vel.value.velocity_covariance[7]=use_y?table.number(row,"payload2"):1e9;
          vel.value.velocity_covariance[14]=1e9;
          vel.stamp=stamp; vel.uses=0; ++vel_changes;
        }
      }
      ++rows;
    }
    std::cerr << "rows=" << rows << " ticks=" << ticks << " ndt_physical=" << ndt_changes
              << " ndt_cov_matched=" << cov_matched
              << " ndt_submissions=" << ndt_uses << " velocity_physical=" << vel_changes
              << " velocity_submissions=" << vel_uses << " step_mean_us=" << (ticks?sum_step_us/ticks:0)
              << " max_ndt_age_s=" << max_age << " duration_s=" << double(tick-first)*1e-9 << '\n';
  } catch (const std::exception& e) {
    std::cerr << "i7i replay failed: " << e.what() << '\n'; return 1;
  }
}
