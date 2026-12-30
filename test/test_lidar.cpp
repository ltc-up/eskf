#include <gtest/gtest.h>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <cmath>
#include "eskf_localizer/estimation/delayed_replay.hpp"
using namespace eskf_localizer;

namespace {
LidarPoseMeasurement good(int64_t t = 1000000000)
{
  LidarPoseMeasurement z;
  z.stamp_ns = t;
  return z;
}

Estimate estimate(int64_t t = 1000000000)
{
  Estimate e;
  e.x.stamp_ns = t;
  e.P = Matrix15::Identity() * .01;
  return e;
}
} // namespace

TEST(LidarPose, JosephRejectsInvalidFullCovariance)
{
  auto e = estimate();
  auto o = LidarPoseObservation(Eigen::Vector3d::Zero()).linearize(e.x, good());
  o.R(0, 0) = -1.;
  EXPECT_FALSE(josephUpdate(e, o).accepted);
  o.R(0, 0) = NAN;
  EXPECT_FALSE(josephUpdate(e, o).accepted);
  o.R(0, 0) = 1.;
  o.R(1, 0) = 10.;
  EXPECT_FALSE(josephUpdate(e, o).accepted);
}

TEST(LidarPose, NativeReplayDeterminismAndDuplicate)
{
  auto initial = estimate();
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  held.force.z() = 9.81;
  auto make = [&] {
    return DelayedReplay(initial,
                         held,
                         ImuNoise{},
                         Eigen::Vector3d::Zero(),
                         Eigen::Vector3d::Zero(),
                         Eigen::Vector3d::Zero(),
                         Eigen::Matrix3d::Identity());
  };
  auto a = make(), b = make();
  auto z1 = good(initial.x.stamp_ns + 10000000);
  auto z2 = good(initial.x.stamp_ns + 20000000);
  z2.p_base.x() = .1;
  SensorEvent e1{z1.stamp_ns, 1, z1}, e2{z2.stamp_ns, 2, z2};
  EXPECT_TRUE(a.ingest(e1).accepted);
  auto ra = a.ingest(e2);
  EXPECT_TRUE(b.ingest(e2).accepted);
  auto rb = b.ingest(e1);
  EXPECT_TRUE(rb.accepted);
  EXPECT_TRUE(ra.update.accepted);
  EXPECT_TRUE(a.current().P.isApprox(b.current().P, 1e-12));
  EXPECT_TRUE(a.current().x.p.isApprox(b.current().x.p, 1e-12));
  EXPECT_FALSE(a.ingest(e2).accepted);
  e2.id = 3;
  EXPECT_FALSE(a.ingest(e2).accepted);
}

TEST(LidarPose, NativeResetClearReplayDecision)
{
  auto initial = estimate();
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  DelayedReplay replay(initial,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  auto z = good(initial.x.stamp_ns + 10000000);
  EXPECT_TRUE(replay.ingest({z.stamp_ns, 2, z}).accepted);
  ASSERT_TRUE(replay.finalDecision(2));
  replay.reset(initial, held);
  EXPECT_FALSE(replay.finalDecision(2));
  EXPECT_TRUE(replay.ingest({z.stamp_ns, 2, z}).accepted);
}

TEST(LidarPose, LateObservationRevisesEarlierReportedAcceptance)
{
  auto initial = estimate();
  initial.P = Matrix15::Identity() * 10.;
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  held.force.z() = 9.80665;
  DelayedReplay replay(initial,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  for (int i = 1; i <= 2; ++i) {
    auto imu = held;
    imu.stamp_ns += i * 10000000LL;
    ASSERT_TRUE(replay.ingest({imu.stamp_ns, static_cast<uint64_t>(i), imu}).accepted);
  }
  auto later = good(initial.x.stamp_ns + 20000000LL);
  later.p_base.x() = -1.;
  const auto first = replay.ingest({later.stamp_ns, 10, later});
  ASSERT_TRUE(first.accepted);
  ASSERT_TRUE(first.update.accepted);
  ASSERT_TRUE(replay.finalDecision(10));
  EXPECT_TRUE(replay.finalDecision(10)->measurement_accepted);

  auto earlier = good(initial.x.stamp_ns + 10000000LL);
  earlier.p_base.x() = 4.9;
  const auto inserted = replay.ingest({earlier.stamp_ns, 11, earlier});
  ASSERT_TRUE(inserted.accepted);
  ASSERT_TRUE(inserted.update.accepted) << inserted.reason;
  ASSERT_TRUE(replay.finalDecision(10));
  EXPECT_FALSE(replay.finalDecision(10)->measurement_accepted);
  EXPECT_EQ(replay.finalDecision(10)->reason, "LIDAR_PHYSICAL_GATE");
  ASSERT_EQ(inserted.revised_decisions.size(), 1u);
  EXPECT_EQ(inserted.revised_decisions[0].id, 10u);
  EXPECT_FALSE(inserted.revised_decisions[0].measurement_accepted);
}

TEST(LidarPose, LateObservationCanFlipEarlierRejectionToAcceptance)
{
  auto initial = estimate();
  initial.P = Matrix15::Identity() * 10.;
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  held.force.z() = 9.80665;
  DelayedReplay replay(initial,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  for (int i = 1; i <= 2; ++i) {
    auto imu = held;
    imu.stamp_ns += i * 10000000LL;
    ASSERT_TRUE(replay.ingest({imu.stamp_ns, static_cast<uint64_t>(i), imu}).accepted);
  }
  auto later = good(initial.x.stamp_ns + 20000000LL);
  later.p_base.x() = 5.9;
  const auto first = replay.ingest({later.stamp_ns, 20, later});
  ASSERT_TRUE(first.accepted) << first.reason;
  ASSERT_FALSE(first.update.accepted);
  ASSERT_EQ(first.reason, "LIDAR_PHYSICAL_GATE");
  ASSERT_TRUE(replay.finalDecision(20));
  EXPECT_FALSE(replay.finalDecision(20)->measurement_accepted);

  auto earlier = good(initial.x.stamp_ns + 10000000LL);
  earlier.p_base.x() = 4.9;
  const auto inserted = replay.ingest({earlier.stamp_ns, 21, earlier});
  ASSERT_TRUE(inserted.accepted) << inserted.reason;
  ASSERT_TRUE(inserted.update.accepted) << inserted.reason;
  ASSERT_TRUE(replay.finalDecision(20));
  EXPECT_TRUE(replay.finalDecision(20)->measurement_accepted);
  EXPECT_EQ(replay.finalDecision(20)->reason, "LIDAR:ACCEPT");
  ASSERT_EQ(inserted.revised_decisions.size(), 1u);
  EXPECT_EQ(inserted.revised_decisions[0].id, 20u);
  EXPECT_TRUE(inserted.revised_decisions[0].measurement_accepted);
}

TEST(LidarPose, LegacyReplayMatchesOriginalSingleJoseph)
{
  auto initial = estimate();
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  held.force.z() = 9.81;
  DelayedReplay replay(initial,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  auto z = good(initial.x.stamp_ns + 10000000);
  z.p_base.x() = .1;
  Estimate expected = initial;
  propagate(expected, held, .01, ImuNoise{});
  const auto u = josephUpdate(
      expected, LidarPoseObservation(Eigen::Vector3d::Zero()).linearize(expected.x, z));
  ASSERT_TRUE(u.accepted);
  auto result = replay.ingest({z.stamp_ns, 1, z});
  ASSERT_TRUE(result.update.accepted);
  EXPECT_TRUE(replay.current().P.isApprox(expected.P, 1e-14));
  EXPECT_TRUE(replay.current().x.p.isApprox(expected.x.p, 1e-14));
}

TEST(LidarPose, LegacyPhysicalRejectionStillReportsUnmodifiedInnovation)
{
  auto initial = estimate();
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  held.force.z() = 9.81;
  DelayedReplay replay(initial,
                       held,
                       ImuNoise{},
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(),
                       Eigen::Matrix3d::Identity());
  auto z = good(initial.x.stamp_ns + 10000000);
  z.p_base.x() = 6.;
  auto result = replay.ingest({z.stamp_ns, 1, z});
  EXPECT_EQ(result.reason, "LIDAR_PHYSICAL_GATE");
  EXPECT_FALSE(result.update.accepted);
  ASSERT_EQ(result.update.raw_innovation.size(), 6);
  EXPECT_DOUBLE_EQ(result.update.raw_innovation[0], 6.);
  EXPECT_TRUE(std::isfinite(result.update.nis));
  EXPECT_DOUBLE_EQ(result.update.measurement_covariance(0, 0), .25);
  EXPECT_DOUBLE_EQ(replay.current().x.p.x(), 0.);
}

TEST(LidarPose, NativeSixAxisReplayDeterministicOutOfOrderAndNis)
{
  auto initial = estimate();
  initial.x.R = so3Exp(Eigen::Vector3d(.13, -.21, .42));
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  held.force.z() = 9.81;
  const auto zero = Eigen::Vector3d::Zero();
  auto make = [&] {
    return DelayedReplay(initial, held, ImuNoise{}, zero, zero, zero,
                         Eigen::Matrix3d::Identity());
  };
  auto a = make(), b = make();
  const int64_t t1 = initial.x.stamp_ns + 10000000LL;
  const int64_t t2 = initial.x.stamp_ns + 20000000LL;
  auto z1 = good(t1);
  z1.p_base = Eigen::Vector3d(.05, .02, 0.);
  z1.R_base = initial.x.R * so3Exp(Eigen::Vector3d(.02, 0., .02));
  auto z2 = good(t2);
  z2.p_base = Eigen::Vector3d(.12, -.01, 0.);
  z2.R_base = initial.x.R * so3Exp(Eigen::Vector3d(.015, 0., .04));

  const auto later_first = a.ingest({t2, 2, z2});
  ASSERT_TRUE(later_first.accepted) << later_first.reason;
  ASSERT_TRUE(later_first.update.accepted) << later_first.reason;
  const auto earlier_late = a.ingest({t1, 1, z1});
  ASSERT_TRUE(earlier_late.accepted) << earlier_late.reason;
  ASSERT_TRUE(earlier_late.update.accepted) << earlier_late.reason;
  ASSERT_TRUE(b.ingest({t1, 1, z1}).accepted);
  const auto b_later = b.ingest({t2, 2, z2});
  ASSERT_TRUE(b_later.accepted);
  ASSERT_TRUE(b_later.update.accepted);
  EXPECT_TRUE(a.current().x.p.isApprox(b.current().x.p, 1e-12));
  EXPECT_TRUE(a.current().x.R.isApprox(b.current().x.R, 1e-12));
  EXPECT_TRUE(a.current().P.isApprox(b.current().P, 1e-12));
  ASSERT_TRUE(a.finalDecision(1));
  ASSERT_TRUE(a.finalDecision(2));
  EXPECT_TRUE(a.finalDecision(1)->measurement_accepted);
  EXPECT_TRUE(a.finalDecision(2)->measurement_accepted);

  const auto& u = earlier_late.update;
  EXPECT_EQ(u.observation_dimension, 6);
  ASSERT_EQ(u.measurement_covariance.rows(), 6);
  EXPECT_DOUBLE_EQ(u.measurement_covariance(0, 0), .25);
  EXPECT_DOUBLE_EQ(u.measurement_covariance(5, 5), std::pow(M_PI / 180., 2));
  EXPECT_TRUE(u.reliable_projection.isApprox(
      Eigen::Matrix<double, 6, 6>::Identity(), 0.));
  EXPECT_NEAR(u.nis_limit, 22.457744, 1e-12);
  EXPECT_EQ(u.raw_innovation.size(), 6);

  auto nis_replay = make();
  auto z_nis = good(t1);
  z_nis.p_base.x() = 2.5;
  z_nis.R_base = initial.x.R;
  const auto nis_result = nis_replay.ingest({t1, 5, z_nis});
  ASSERT_TRUE(nis_result.accepted);
  EXPECT_FALSE(nis_result.update.accepted);
  EXPECT_EQ(nis_result.reason, "LIDAR:NIS_GATE");
  EXPECT_GT(nis_result.update.nis, 22.457744);
  EXPECT_NEAR(nis_result.update.nis_limit, 22.457744, 1e-12);
  EXPECT_EQ(nis_result.update.observation_dimension, 6);

  // Default xyz_rpy remains the exact historical 6D behavior.
  auto legacy = make();
  auto z6 = good(t1);
  z6.p_base.x() = .1;
  z6.R_base = initial.x.R;
  const auto legacy_result = legacy.ingest({t1, 4, z6});
  ASSERT_TRUE(legacy_result.accepted);
  ASSERT_TRUE(legacy_result.update.accepted);
  EXPECT_EQ(legacy_result.update.observation_dimension, 6);
  ASSERT_EQ(legacy_result.update.measurement_covariance.rows(), 6);
  EXPECT_TRUE(legacy_result.update.reliable_projection.isApprox(
      Eigen::Matrix<double, 6, 6>::Identity(), 0.));
  EXPECT_NEAR(legacy_result.update.nis_limit, 22.457744, 1e-12);
  EXPECT_DOUBLE_EQ(legacy_result.update.measurement_covariance(0, 0), .25);
  EXPECT_DOUBLE_EQ(legacy_result.update.measurement_covariance(5, 5), std::pow(M_PI / 180., 2));
  EXPECT_EQ(legacy_result.update.raw_innovation.size(), 6);
}

TEST(LidarPose, InputCovarianceDoesNotChangeFixedModel)
{
  auto z = good();
  const auto e = estimate();
  LidarPoseObservation model(Eigen::Vector3d::Zero());
  const auto base = model.linearize(e.x, z);
  z.input_covariance = Eigen::Matrix<double, 6, 6>::Constant(NAN);
  EXPECT_TRUE(model.linearize(e.x, z).R.isApprox(base.R, 0.));
  z.input_covariance = -Eigen::Matrix<double, 6, 6>::Identity();
  EXPECT_TRUE(model.linearize(e.x, z).R.isApprox(base.R, 0.));
  EXPECT_DOUBLE_EQ(base.R(0, 0), .25);
}

TEST(LidarPose, ProjectedJosephPreservesUnobservedAxis)
{
  auto e = estimate();
  const auto prior = e.P;
  auto z = good();
  z.p_base.x() = .1;
  z.p_base.y() = .2;
  auto o = LidarPoseObservation(Eigen::Vector3d::Zero()).linearize(e.x, z);
  Eigen::Matrix<double, 1, 6> A = Eigen::Matrix<double, 1, 6>::Zero();
  A(0, 0) = 1.;
  o.residual = (A * o.residual).eval();
  o.H = (A * o.H).eval();
  o.R = (A * o.R * A.transpose()).eval();
  o.nis_limit = 10.827566;
  o.capture_update_matrices = true;
  const auto u = josephUpdate(e, o);
  ASSERT_TRUE(u.accepted);
  EXPECT_EQ(u.measurement_covariance.rows(), 1);
  EXPECT_EQ(u.kalman_gain.cols(), 1);
  EXPECT_NEAR(e.P(1, 1), prior(1, 1), 1e-15);
  EXPECT_DOUBLE_EQ(e.x.p.y(), 0.);
  EXPECT_LT(e.P(0, 0), prior(0, 0));
}

TEST(LidarPose, AttitudeOnlyJosephPreservesUncorrelatedPosition)
{
  auto e = estimate();
  const auto prior = e.P;
  auto z = good();
  z.p_base.x() = .2;
  z.p_base.y() = .1;
  auto o = LidarPoseObservation(Eigen::Vector3d::Zero()).linearize(e.x, z);
  Eigen::Matrix<double, 3, 6> A = Eigen::Matrix<double, 3, 6>::Zero();
  A.rightCols<3>().setIdentity();
  o.residual = (A * o.residual).eval();
  o.H = (A * o.H).eval();
  o.R = (A * o.R * A.transpose()).eval();
  o.capture_update_matrices = true;
  const auto u = josephUpdate(e, o);
  ASSERT_TRUE(u.accepted);
  EXPECT_TRUE(e.x.p.isApprox(Eigen::Vector3d::Zero(), 1e-15));
  EXPECT_TRUE((e.P.topLeftCorner<3, 3>().isApprox(prior.topLeftCorner<3, 3>(), 1e-15)));
  EXPECT_EQ(u.kalman_gain.cols(), 3);
}

TEST(LidarPose, OptionalPriorJacobianAndInnovationCovarianceCaptureIsExact)
{
  auto e = estimate();
  const auto prior = e;
  auto o = LidarPoseObservation(Eigen::Vector3d::Zero()).linearize(e.x, good());
  o.capture_update_matrices = true;
  const auto u = josephUpdate(e, o);
  ASSERT_TRUE(u.accepted);
  ASSERT_EQ(u.prior_state_covariance.rows(), 15);
  ASSERT_EQ(u.prior_state_covariance.cols(), 15);
  ASSERT_EQ(u.observation_jacobian.rows(), 6);
  ASSERT_EQ(u.observation_jacobian.cols(), 15);
  EXPECT_TRUE(u.prior_state_covariance.isApprox(prior.P, 0.));
  EXPECT_TRUE(u.innovation_covariance.isApprox(u.observation_jacobian * prior.P *
      u.observation_jacobian.transpose() + u.measurement_covariance, 1e-12));
  o.capture_update_matrices = false;
  auto default_e = prior;
  const auto default_u = josephUpdate(default_e, o);
  ASSERT_TRUE(default_u.accepted);
  EXPECT_EQ(default_u.prior_state_covariance.size(), 0);
  EXPECT_EQ(default_u.observation_jacobian.size(), 0);
  EXPECT_EQ(default_u.innovation_covariance.size(), 0);
  EXPECT_EQ(default_u.kalman_gain.size(), 0);
  EXPECT_TRUE(default_e.P.isApprox(e.P, 0.));
  EXPECT_TRUE(default_e.x.p.isApprox(e.x.p, 0.));
}

TEST(LidarPose, FullPhysicalGateBounds)
{
  const auto e = estimate();
  LidarPoseObservation model(Eigen::Vector3d::Zero());
  auto z = good();
  z.p_base.x() = 4.99;
  z.R_base = so3Exp(Eigen::Vector3d(4.9 * M_PI / 180., 0., 0.));
  EXPECT_TRUE(model.physicalGate(model.linearize(e.x, z).residual));
  z.p_base.x() = 5.01;
  EXPECT_FALSE(model.physicalGate(model.linearize(e.x, z).residual));
  z.p_base.x() = 0.;
  z.R_base = so3Exp(Eigen::Vector3d(5.1 * M_PI / 180., 0., 0.));
  EXPECT_FALSE(model.physicalGate(model.linearize(e.x, z).residual));
}
