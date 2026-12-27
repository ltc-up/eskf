#include <gtest/gtest.h>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <cmath>
#include "eskf_localizer/estimation/delayed_replay.hpp"
using namespace eskf_localizer;

namespace {
using Manager = LidarObservationManager;

Manager::Config config()
{
  Manager::Config c;
  c.mode = Manager::Mode::QualityAdaptive;
  c.fitness_backend = "cpu_ndt_omp";
  return c;
}

Manager::Config legacyXyzYawConfig()
{
  Manager::Config c;
  c.pose_observation = Manager::PoseObservation::XyzYaw;
  return c;
}

LidarPoseMeasurement good(int64_t t = 1000000000)
{
  LidarPoseMeasurement z;
  z.stamp_ns = t;
  z.backend = "cpu_ndt_omp";
  z.matcher_valid = true;
  z.converged = true;
  z.fitness = 1.;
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

TEST(LidarManager, ParameterValidity)
{
  auto c = config();
  c.position_variance.x() = 0.;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = config();
  c.maximum_scale = 2.;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = config();
  c.position_floor = 26.;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = config();
  c.attitude_variance.x() = NAN;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = config();
  c.fitness_backend = "any";
  EXPECT_THROW(Manager{c}, std::invalid_argument);
}

TEST(LidarManager, LegacyExactRAndIgnoresQuality)
{
  Manager m;
  auto z = good();
  z.matcher_valid = false;
  z.fitness = NAN;
  auto d = m.evaluate(estimate().x, z);
  auto o = LidarPoseObservation(Eigen::Vector3d::Zero()).linearize(estimate().x, z);
  EXPECT_TRUE(d.usable);
  EXPECT_TRUE(d.R.isApprox(o.R, 0.));
}

TEST(LidarManager, MissingAndBackendSpecificQuality)
{
  Manager m(config());
  auto z = good();
  z.fitness.reset();
  EXPECT_EQ(m.evaluate(estimate().x, z).quality, Manager::Quality::Degraded);
  z = good();
  z.backend = "cuda_ndt";
  EXPECT_EQ(m.evaluate(estimate().x, z).quality, Manager::Quality::Degraded);
  auto c = config();
  c.fitness_backend = "gicp_mse";
  z.backend = "gicp_mse";
  EXPECT_EQ(Manager(c).evaluate(estimate().x, z).quality, Manager::Quality::Good);
}

TEST(LidarManager, RecordedNdtOmpBackendCanUseItsOwnFitnessContract)
{
  auto c = config();
  c.fitness_backend = "ndt_omp";
  Manager m(c);
  auto z = good();
  z.backend = "ndt_omp";
  z.fitness = .2;
  EXPECT_EQ(m.evaluate(estimate().x, z).quality, Manager::Quality::Good);
  z.fitness = 12.;
  const auto rejected = m.evaluate(estimate().x, z);
  EXPECT_EQ(rejected.quality, Manager::Quality::Suspect);
  EXPECT_FALSE(rejected.usable);
  z.backend = "cpu_ndt_omp";
  EXPECT_EQ(m.evaluate(estimate().x, z).quality, Manager::Quality::Degraded);
}

TEST(LidarManager, QualityTiers)
{
  Manager m(config());
  auto z = good();
  EXPECT_EQ(m.evaluate(estimate().x, z).quality, Manager::Quality::Good);
  z.fitness = 5.;
  auto d = m.evaluate(estimate().x, z);
  EXPECT_EQ(d.quality, Manager::Quality::Degraded);
  EXPECT_DOUBLE_EQ(d.R(0, 0), .75);
  z.fitness = 10.;
  EXPECT_FALSE(m.evaluate(estimate().x, z).usable);
  z = good();
  z.matcher_valid = false;
  EXPECT_EQ(m.evaluate(estimate().x, z).quality, Manager::Quality::Invalid);
}

TEST(LidarManager, InvalidMatcherNeverCorrectsState)
{
  auto c = config();
  c.mode = Manager::Mode::CalibratedFixed;
  Manager m(c);
  auto z = good();
  z.matcher_valid = false;
  z.p_base.x() = .5;
  auto e = estimate();
  const auto prior = e;
  Manager::State s;
  const auto u = m.update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), s);
  EXPECT_FALSE(u.accepted);
  EXPECT_EQ(u.reason, "INVALID_MATCH_OR_METADATA");
  EXPECT_EQ(u.observation_dimension, 0);
  EXPECT_DOUBLE_EQ(e.x.p.x(), prior.x.p.x());
  EXPECT_TRUE(e.P.isApprox(prior.P, 0.));
}

TEST(LidarManager, NonfiniteMetadataAndPose)
{
  Manager m(config());
  auto z = good();
  z.fitness = NAN;
  EXPECT_FALSE(m.evaluate(estimate().x, z).usable);
  z = good();
  z.p_base.x() = INFINITY;
  EXPECT_FALSE(m.evaluate(estimate().x, z).usable);
  z = good();
  z.R_base.setZero();
  EXPECT_FALSE(m.evaluate(estimate().x, z).usable);
  z = good();
  z.inlier_ratio = 1.1;
  EXPECT_FALSE(m.evaluate(estimate().x, z).usable);
}

TEST(LidarManager, InputCovarianceNeverTrusted)
{
  Manager m(config());
  auto z = good();
  z.input_covariance = Eigen::Matrix<double, 6, 6>::Constant(NAN);
  EXPECT_TRUE(m.evaluate(estimate().x, z).usable);
  z.input_covariance = -Eigen::Matrix<double, 6, 6>::Identity();
  EXPECT_DOUBLE_EQ(m.evaluate(estimate().x, z).R(0, 0), .25);
}

TEST(LidarManager, BoundsAndBodyRotation)
{
  auto c = config();
  c.position_variance << .05, .25, .25;
  c.position_in_body = true;
  auto x = estimate().x;
  x.R = so3Exp(Eigen::Vector3d(0, 0, M_PI / 2.));
  auto d = Manager(c).evaluate(x, good());
  EXPECT_NEAR(d.R(0, 0), .25, 1e-12);
  EXPECT_NEAR(d.R(1, 1), .05, 1e-12);
  c.position_variance.setConstant(1e-9);
  d = Manager(c).evaluate(x, good());
  EXPECT_NEAR(d.R(0, 0), c.position_floor, 1e-12);
  c.position_variance.setConstant(1000.);
  d = Manager(c).evaluate(x, good());
  EXPECT_NEAR(d.R(0, 0), c.position_ceiling, 1e-12);
  c = config();
  c.enable_direction_weights = true;
  auto z = good();
  z.fitness = 5.;
  z.direction_inflation = Eigen::Matrix<double, 6, 1>::Constant(5.);
  d = Manager(c).evaluate(x, z);
  EXPECT_LE(d.R(0, 0), 1.25 + 1e-12);
}

TEST(LidarManager, ProjectionDoesNotCreateInformationInDisabledDirection)
{
  auto c = config();
  c.enable_subspace = true;
  Manager m(c);
  auto z = good();
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(1, 6);
  A(0, 0) = 1.;
  z.reliable_projection = A;
  z.p_base.x() = .1;
  z.p_base.y() = .2;
  auto e = estimate();
  const auto prior = e.P;
  Manager::State s;
  auto u = m.update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), s);
  ASSERT_TRUE(u.accepted);
  EXPECT_EQ(u.observation_dimension, 1);
  EXPECT_EQ(u.measurement_covariance.rows(), 1);
  EXPECT_NEAR(e.P(1, 1), prior(1, 1), 1e-15);
  EXPECT_DOUBLE_EQ(e.x.p.y(), 0.);
  EXPECT_LT(e.P(0, 0), prior(0, 0));
  EXPECT_NEAR(u.nis_limit, 10.827566, 1e-6);
}

TEST(LidarManager, AttitudeOnlyStaticAblationPreservesPositionInformation)
{
  auto c = config();
  c.enable_subspace = true;
  Manager m(c);
  auto z = good();
  Eigen::Matrix<double, 3, 6> attitude = Eigen::Matrix<double, 3, 6>::Zero();
  attitude.rightCols<3>().setIdentity();
  z.reliable_projection = attitude;
  z.p_base.x() = .2;
  z.p_base.y() = .1;
  auto e = estimate();
  const auto prior = e.P;
  Manager::State state;
  const auto u = m.update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), state);
  ASSERT_TRUE(u.accepted);
  EXPECT_EQ(u.observation_dimension, 3);
  EXPECT_TRUE(e.x.p.isApprox(Eigen::Vector3d::Zero(), 1e-15));
  EXPECT_TRUE((e.P.topLeftCorner<3, 3>().isApprox(prior.topLeftCorner<3, 3>(), 1e-15)));
  EXPECT_EQ(u.kalman_gain.cols(), 3);
}

TEST(LidarManager, ExactMapYawJacobianAndProjectedGateAtNonzeroTilt)
{
  auto c = config();
  c.mode = Manager::Mode::CalibratedFixed;
  c.enable_subspace = true;
  auto z = good();
  z.horizontal_yaw_only = true;
  z.reliable_projection = Eigen::MatrixXd::Zero(4, 6);
  (*z.reliable_projection)(0, 0) = (*z.reliable_projection)(1, 1) = (*z.reliable_projection)(2, 2) =
      1.;
  (*z.reliable_projection)(3, 5) = 1.;
  auto e = estimate();
  e.x.R = so3Exp(Eigen::Vector3d(.13, -.21, .42));
  const auto model = LidarPoseObservation(Eigen::Vector3d(.3, -.1, .2));
  const auto lin = model.linearize(e.x, z);
  constexpr double eps = 1e-6;
  auto yaw = [](const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); };
  for (int j = 0; j < 3; ++j) {
    Eigen::Vector3d d = Eigen::Vector3d::Zero();
    d[j] = eps;
    const double fd = std::atan2(std::sin(yaw(e.x.R * so3Exp(d)) - yaw(e.x.R * so3Exp(-d))),
                                 std::cos(yaw(e.x.R * so3Exp(d)) - yaw(e.x.R * so3Exp(-d)))) /
                      (2. * eps);
    EXPECT_NEAR(lin.H(5, 6 + j), fd, 1e-7);
  }
  // Large excluded tilt must not veto retained position/yaw when their own gates pass.
  z.R_base = e.x.R * so3Exp(Eigen::Vector3d(0., 0., .01));
  z.p_base.x() = .1;
  auto tilt_excess = z;
  tilt_excess.R_base = e.x.R * so3Exp(Eigen::Vector3d(.2, 0., .01));
  auto projected = model.linearize(e.x, tilt_excess);
  ASSERT_GT(projected.residual.head<3>().norm(), 0.);
  EXPECT_TRUE(model.physicalGate(e.x, tilt_excess, *tilt_excess.reliable_projection));
  EXPECT_FALSE(model.physicalGate(e.x, tilt_excess));
  Manager::State state;
  auto u = Manager(c).update(e, tilt_excess, model, state);
  EXPECT_TRUE(u.accepted);
  EXPECT_EQ(u.observation_dimension, 4);
  EXPECT_EQ(u.measurement_covariance.rows(), 4);
  EXPECT_TRUE(std::isfinite(u.full_reference_nis));
  EXPECT_FALSE(u.full_physical_gate_pass);
}

TEST(LidarManager, ArbitraryOrthonormalProjection)
{
  auto c = config();
  c.enable_subspace = true;
  auto z = good();
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(2, 6);
  A(0, 0) = A(0, 1) = std::sqrt(.5);
  A(1, 5) = 1.;
  z.reliable_projection = A;
  auto e = estimate();
  Manager::State s;
  auto u = Manager(c).update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), s);
  EXPECT_TRUE(u.accepted);
  EXPECT_EQ(u.observation_dimension, 2);
  A.row(1) = A.row(0);
  z.reliable_projection = A;
  EXPECT_FALSE(Manager(c).evaluate(e.x, z).usable);
  z.reliable_projection = Eigen::MatrixXd::Zero(0, 6);
  EXPECT_FALSE(Manager(c).evaluate(e.x, z).usable);
}

TEST(LidarManager, ProjectedObservationUsesItsOwnReferenceAndPhysicalGate)
{
  auto c = config();
  c.enable_subspace = true;
  Manager m(c);
  auto z = good();
  z.p_base.x() = 3.;
  z.fitness = 5.;
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(1, 6);
  A(0, 0) = 1.;
  z.reliable_projection = A;
  auto e = estimate();
  const auto before = e;
  Manager::State s;
  auto u = m.update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), s);
  EXPECT_FALSE(u.accepted);
  EXPECT_EQ(u.reason, "REFERENCE_GATE");
  EXPECT_GT(u.raw_nis, 10.827566);
  EXPECT_GT(u.nis, 10.827566);
  EXPECT_TRUE(e.P.isApprox(before.P, 0.));
  z.p_base.x() = 0.;
  z.p_base.y() = 6.;
  u = m.update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), s);
  EXPECT_TRUE(u.accepted); // y was excluded by this one-dimensional selector
  z.p_base.x() = 6.;
  u = m.update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), s);
  EXPECT_EQ(u.reason, "PHYSICAL_GATE");
}

TEST(LidarManager, LargeInnovationRequestsRecoveryWithoutInvalidatingMatcher)
{
  Manager m(config());
  auto z = good();
  z.p_base.x() = 3.;
  auto e = estimate();
  Manager::State s;
  for (int i = 0; i < 3; ++i) {
    z.stamp_ns += 50000000;
    auto u = m.update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), s);
    EXPECT_EQ(u.quality, "GOOD");
  }
  EXPECT_TRUE(s.recovery_requested);
  EXPECT_EQ(s.phase, Manager::Phase::PendingRecovery);
}

TEST(LidarManager, RecoveryAndInterruption)
{
  auto c = config();
  c.recovery_confirmations = 2;
  Manager m(c);
  auto e = estimate();
  auto z = good();
  Manager::State s;
  auto update = [&] {
    auto u = m.update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), s);
    z.stamp_ns += 50000000;
    return u;
  };
  EXPECT_EQ(update().reason, "RECOVERY_CONFIRMING");
  EXPECT_EQ(s.phase, Manager::Phase::Confirming);
  EXPECT_TRUE(update().accepted);
  EXPECT_EQ(s.phase, Manager::Phase::Tracking);
  EXPECT_TRUE(update().accepted);
  EXPECT_EQ(s.confirmations, 0u);
  EXPECT_EQ(m.phaseAt(s, z.stamp_ns + 1000000000), Manager::Phase::Interrupted);
  z.stamp_ns += 1000000000;
  EXPECT_EQ(update().reason, "RECOVERY_CONFIRMING");
}

TEST(LidarManager, JosephRejectsInvalidFullCovariance)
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

TEST(LidarManager, ReplayDeterminismDuplicateAndResearchIsolation)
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
  auto c = config();
  c.recovery_confirmations = 2;
  a.configureLidar(c);
  b.configureLidar(c);
  auto z1 = good(initial.x.stamp_ns + 10000000);
  auto z2 = good(initial.x.stamp_ns + 20000000);
  z2.p_base.x() = .1;
  SensorEvent e1{z1.stamp_ns, 1, z1}, e2{z2.stamp_ns, 2, z2};
  // Even malicious research inflation/clipping cannot affect production policy.
  e2.covariance_scale = 1e9;
  e2.robust_mode = SensorEvent::RobustMode::FarReference;
  e2.robust_bound_diagonal = {1e-9};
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
  EXPECT_THROW(a.configureLidar(c), std::logic_error);
}

TEST(LidarManager, HeaderMismatchAndResetClearLifecycle)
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
  replay.configureLidar(config());
  auto z = good(initial.x.stamp_ns + 10000000);
  EXPECT_EQ(replay.ingest({z.stamp_ns + 1, 1, z}).reason, "LIDAR_HEADER_MISMATCH");
  EXPECT_TRUE(replay.ingest({z.stamp_ns, 2, z}).accepted);
  EXPECT_GT(replay.lidarState().last_stamp_ns, 0);
  replay.reset(initial, held);
  EXPECT_EQ(replay.lidarState().last_stamp_ns, 0);
  EXPECT_FALSE(replay.lidarState().recovery_requested);
}

TEST(LidarManager, LateObservationRevisesEarlierReportedAcceptance)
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
  auto c = config();
  c.mode = Manager::Mode::CalibratedFixed;
  c.fitness_backend.clear();
  replay.configureLidar(c);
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
  EXPECT_EQ(replay.finalDecision(10)->reason, "LIDAR:PHYSICAL_GATE");
  ASSERT_EQ(inserted.revised_decisions.size(), 1u);
  EXPECT_EQ(inserted.revised_decisions[0].id, 10u);
  EXPECT_FALSE(inserted.revised_decisions[0].measurement_accepted);
}

TEST(LidarManager, LateObservationCanFlipEarlierRejectionToAcceptance)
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
  auto c = config();
  c.mode = Manager::Mode::CalibratedFixed;
  c.fitness_backend.clear();
  replay.configureLidar(c);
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
  ASSERT_EQ(first.reason, "LIDAR:PHYSICAL_GATE");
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

TEST(LidarManager, DisabledGeometryMetadataIsInert)
{
  auto z = good();
  z.direction_inflation = Eigen::Matrix<double, 6, 1>::Constant(NAN);
  z.reliable_projection = Eigen::MatrixXd::Zero(6, 6);
  auto d = Manager(config()).evaluate(estimate().x, z);
  EXPECT_TRUE(d.usable);
  EXPECT_EQ(d.quality, Manager::Quality::Good);
  auto c = config();
  c.enable_direction_weights = true;
  EXPECT_FALSE(Manager(c).evaluate(estimate().x, z).usable);
}

TEST(LidarManager, AllObservationDimensionsUseMatchingGateAndFullProjection)
{
  for (int n = 1; n <= 6; ++n) {
    auto c = config();
    c.enable_subspace = true;
    auto z = good();
    z.reliable_projection = Eigen::MatrixXd::Identity(6, 6).topRows(n).eval();
    auto e = estimate();
    Manager::State s;
    auto u = Manager(c).update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), s);
    ASSERT_TRUE(u.accepted);
    EXPECT_EQ(u.observation_dimension, n);
    EXPECT_EQ(u.kalman_gain.cols(), n);
    EXPECT_EQ(u.innovation.size(), n);
  }
}

TEST(LidarManager, LegacyReplayMatchesOriginalSingleJoseph)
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

TEST(LidarManager, OptionalRecoveryWeightIsBoundedAndNeverSlowsNormalTracking)
{
  auto c = config();
  c.recovery_scale = 3.;
  Manager m(c);
  Manager::State s;
  auto e = estimate();
  auto z = good();
  LidarPoseObservation model(Eigen::Vector3d::Zero());
  auto u = m.update(e, z, model, s);
  ASSERT_TRUE(u.accepted);
  EXPECT_NEAR(u.measurement_covariance(0, 0), .75, 1e-12);
  z.stamp_ns += 50000000;
  u = m.update(e, z, model, s);
  ASSERT_TRUE(u.accepted);
  EXPECT_NEAR(u.measurement_covariance(0, 0), .25, 1e-12);
  c.recovery_scale = 6.;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
}

TEST(LidarManager, DirectionWeightsCannotTightenRotatedBaseCovariance)
{
  auto c = config();
  c.enable_direction_weights = true;
  c.position_in_body = true;
  c.position_variance << .05, .25, .5;
  auto x = estimate().x;
  x.R = so3Exp(Eigen::Vector3d(.1, .2, .7));
  auto z = good();
  Eigen::Matrix<double, 6, 1> weights;
  weights << 5., 1., 2., 1., 1., 1.;
  z.direction_inflation = weights;
  const auto d = Manager(c).evaluate(x, z);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> diff(d.R - d.base_R);
  EXPECT_GE(diff.eigenvalues().minCoeff(), -1e-12);
  EXPECT_EQ(d.quality, Manager::Quality::Degraded);
}

TEST(LidarManager, CalibratedFixedDoesNotInventGoodQualityOrInflateMissingData)
{
  auto c = config();
  c.mode = Manager::Mode::CalibratedFixed;
  c.position_variance << .05, .05, .25;
  auto z = good();
  z.fitness.reset();
  auto d = Manager(c).evaluate(estimate().x, z);
  EXPECT_EQ(d.quality, Manager::Quality::Degraded);
  EXPECT_NEAR(d.R(0, 0), .05, 1e-12);
}

TEST(LidarManager, BoundedXYInflationKeepsCorrectionAndJosephUsesFinalR)
{
  auto c = config();
  c.mode = Manager::Mode::CalibratedFixed;
  c.maximum_scale = 3.;
  c.position_variance << .01, .01, .25;
  c.bounded_xy_inflation = true;
  Manager robust(c);
  auto hard_config = c;
  hard_config.bounded_xy_inflation = false;
  Manager hard(hard_config);
  auto z = good();
  z.p_base.x() = 1.4;
  auto e = estimate(), hard_e = e;
  const auto prior = e;
  Manager::State s, hard_s;
  const auto model = LidarPoseObservation(Eigen::Vector3d::Zero());
  const auto u = robust.update(e, z, model, s);
  const auto hard_u = hard.update(hard_e, z, model, hard_s);
  EXPECT_TRUE(u.accepted);
  EXPECT_FALSE(hard_u.accepted);
  EXPECT_EQ(hard_u.reason, "NIS_GATE");
  EXPECT_GT(u.raw_model_nis, 22.457744);
  EXPECT_LE(u.nis, 22.457744 + 1e-9);
  EXPECT_GT(u.inflation_multiplier, 1.);
  EXPECT_LE(u.measurement_covariance(0, 0), .25 + 1e-12);
  EXPECT_NEAR(e.x.p.x(), u.kalman_gain(0, 0) * 1.4, 1e-12);
  EXPECT_GT(u.inflation_multiplier, c.maximum_scale);
  auto expected = prior;
  auto observation = model.linearize(prior.x, z);
  observation.R = u.measurement_covariance;
  observation.nis_limit = 22.457744;
  ASSERT_TRUE(josephUpdate(expected, observation).accepted);
  EXPECT_TRUE(e.P.isApprox(expected.P, 1e-12));
  EXPECT_TRUE(e.x.p.isApprox(expected.x.p, 1e-12));
}

TEST(LidarManager, BoundedXYInflationMatchesR4ForSmallInnovationsAndHonorsBudget)
{
  auto c = config();
  c.mode = Manager::Mode::CalibratedFixed;
  c.position_variance << .01, .01, .25;
  c.bounded_xy_inflation = true;
  auto hard_config = c;
  hard_config.bounded_xy_inflation = false;
  auto z = good();
  z.p_base.y() = .05;
  auto a = estimate(), b = a;
  Manager::State sa, sb;
  const auto model = LidarPoseObservation(Eigen::Vector3d::Zero());
  auto ua = Manager(c).update(a, z, model, sa);
  auto ub = Manager(hard_config).update(b, z, model, sb);
  ASSERT_TRUE(ua.accepted);
  ASSERT_TRUE(ub.accepted);
  EXPECT_DOUBLE_EQ(ua.inflation_multiplier, 1.);
  EXPECT_FALSE(ua.robust_applied);
  EXPECT_TRUE(a.P.isApprox(b.P, 1e-14));
  EXPECT_TRUE(a.x.p.isApprox(b.x.p, 1e-14));

  c.maximum_xy_variance = .03;
  Manager bounded(c);
  z = good();
  z.p_base.x() = .95;
  auto e = estimate();
  const auto prior = e;
  Manager::State s;
  const auto rejected = bounded.update(e, z, model, s);
  EXPECT_FALSE(rejected.accepted);
  EXPECT_EQ(rejected.reason, "NIS_GATE");
  EXPECT_GT(rejected.raw_model_nis, 22.457744);
  EXPECT_LE(rejected.raw_nis, 22.457744);
  EXPECT_NEAR(rejected.measurement_covariance(0, 0), .03, 1e-12);
  EXPECT_TRUE(e.x.p.isApprox(prior.x.p, 0.));
  EXPECT_TRUE(e.P.isApprox(prior.P, 0.));
}

TEST(LidarManager, BoundedXYInflationCannotBypassReferenceOrPhysicalGates)
{
  auto c = config();
  c.mode = Manager::Mode::CalibratedFixed;
  c.position_variance << .01, .01, .25;
  c.bounded_xy_inflation = true;
  Manager m(c);
  const auto model = LidarPoseObservation(Eigen::Vector3d::Zero());
  auto e = estimate();
  Manager::State s;
  auto z = good();
  z.p_base.y() = 4.;
  const auto before = e;
  auto u = m.update(e, z, model, s);
  EXPECT_FALSE(u.accepted);
  EXPECT_EQ(u.reason, "REFERENCE_GATE");
  EXPECT_GT(u.raw_nis, 22.457744);
  EXPECT_DOUBLE_EQ(u.inflation_multiplier, 1.);
  EXPECT_TRUE(e.P.isApprox(before.P, 0.));
  z = good();
  z.p_base.x() = 5.1;
  u = m.update(e, z, model, s);
  EXPECT_FALSE(u.accepted);
  EXPECT_EQ(u.reason, "PHYSICAL_GATE");
}

TEST(LidarManager, MissingQualityCannotBypassConfiguredGoodRecoveryConfirmation)
{
  auto c = config();
  c.recovery_confirmations = 2;
  Manager m(c);
  Manager::State s;
  auto e = estimate();
  auto z = good();
  LidarPoseObservation model(Eigen::Vector3d::Zero());
  z.fitness = 20.;
  EXPECT_FALSE(m.update(e, z, model, s).accepted);
  z.stamp_ns += 50000000;
  z.fitness.reset();
  EXPECT_TRUE(m.update(e, z, model, s).accepted);
  z.stamp_ns += 50000000;
  z.fitness = 1.;
  EXPECT_EQ(m.update(e, z, model, s).reason, "RECOVERY_CONFIRMING");
  z.stamp_ns += 50000000;
  EXPECT_TRUE(m.update(e, z, model, s).accepted);
  EXPECT_FALSE(s.awaiting_good_recovery);
}

TEST(LidarManager, OptionalPriorJacobianAndInnovationCovarianceCaptureIsExact)
{
  auto c = config();
  c.mode = Manager::Mode::CalibratedFixed;
  c.capture_update_matrices = true;
  Manager m(c);
  auto e = estimate();
  const auto prior = e;
  auto z = good();
  Manager::State state;
  const auto u = m.update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), state);
  ASSERT_TRUE(u.accepted);
  ASSERT_EQ(u.prior_state_covariance.rows(), 15);
  ASSERT_EQ(u.prior_state_covariance.cols(), 15);
  ASSERT_EQ(u.observation_jacobian.rows(), 6);
  ASSERT_EQ(u.observation_jacobian.cols(), 15);
  EXPECT_TRUE(u.prior_state_covariance.isApprox(prior.P, 0.));
  EXPECT_TRUE(u.innovation_covariance.isApprox(u.observation_jacobian * prior.P *
                                                       u.observation_jacobian.transpose() +
                                                   u.measurement_covariance,
                                               1e-12));
  c.capture_update_matrices = false;
  Manager default_manager(c);
  auto default_e = prior;
  Manager::State default_state;
  const auto default_u = default_manager.update(
      default_e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), default_state);
  ASSERT_TRUE(default_u.accepted);
  EXPECT_EQ(default_u.prior_state_covariance.size(), 0);
  EXPECT_EQ(default_u.observation_jacobian.size(), 0);
}

TEST(LidarManager, LegacyPhysicalRejectionStillReportsUnmodifiedInnovation)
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

TEST(LidarManager, InnovationMonitorDisabledByDefaultAndReportsNoStatistic)
{
  Manager m(config());
  Manager::State s;
  auto e = estimate();
  auto z = good();
  z.p_base.x() = .2;
  const auto u = m.update(e, z, LidarPoseObservation(Eigen::Vector3d::Zero()), s);
  EXPECT_FALSE(m.config().monitor.enable);
  EXPECT_TRUE(u.accepted);
  EXPECT_FALSE(u.monitor_faulted);
  EXPECT_TRUE(std::isnan(u.monitor_statistic));
  EXPECT_DOUBLE_EQ(u.measurement_covariance(0, 0), .25);
}

TEST(LidarManager, InnovationMonitorLatchesOnSustainedBiasAndDownweightsR)
{
  auto c = config();
  c.monitor.enable = true;
  c.monitor.settle_frames = 0;
  c.monitor.delta_threshold = {.5, .5, .5, .5, .5, .5};
  c.monitor.level_threshold = {.1, .1, .1, .1, .1, .1};
  c.monitor.release_frames = 1;
  c.monitor.max_isolation_frames = 3;
  c.monitor.normal_scale = {1., 1., 1., 1., 1., 1.};
  Manager m(c);
  Manager::State s;
  auto e = estimate();
  LidarPoseObservation model(Eigen::Vector3d::Zero());
  auto z = good();
  z.p_base.x() = .4;
  const auto first = m.update(e, z, model, s); // first frame is untested
  EXPECT_FALSE(first.monitor_faulted);
  z.stamp_ns += 100000000;
  auto u = m.update(e, z, model, s);
  EXPECT_TRUE(u.monitor_faulted);
  EXPECT_NE(u.quality_reason.find("INNOVATION_FAULT"), std::string::npos);
  EXPECT_TRUE(u.accepted);
  EXPECT_GT(u.monitor_statistic, 1.);
  EXPECT_DOUBLE_EQ(u.measurement_covariance(0, 0), .25 * c.monitor.action_scale);
  // Forced release after max_isolation_frames keeps the estimate finite.
  for (int i = 0; i < 2; ++i) {
    z.stamp_ns += 100000000;
    m.update(e, z, model, s);
  }
  EXPECT_FALSE(s.monitor_faulted);
  EXPECT_TRUE(e.x.p.allFinite());
}

TEST(LidarManager, InnovationMonitorIsolationSkipsUpdateWithoutCorruptingRecoveryState)
{
  auto c = config();
  c.monitor.enable = true;
  c.monitor.settle_frames = 0;
  c.monitor.delta_threshold = {.5, .5, .5, .5, .5, .5};
  c.monitor.level_threshold = {.1, .1, .1, .1, .1, .1};
  c.monitor.release_frames = 1;
  c.monitor.max_isolation_frames = 2;
  c.monitor.isolate = true;
  c.monitor.normal_scale = {1., 1., 1., 1., 1., 1.};
  Manager m(c);
  Manager::State s;
  auto e = estimate();
  LidarPoseObservation model(Eigen::Vector3d::Zero());
  auto z = good();
  z.p_base.x() = .4;
  m.update(e, z, model, s); // first frame is untested
  const auto prior = e;
  z.stamp_ns += 100000000;
  auto u = m.update(e, z, model, s);
  EXPECT_EQ(u.reason, "INNOVATION_MONITOR_ISOLATION");
  EXPECT_EQ(u.observation_dimension, 0);
  EXPECT_TRUE(u.monitor_faulted);
  EXPECT_TRUE(e.x.p.isApprox(prior.x.p, 0.));
  EXPECT_TRUE(e.P.isApprox(prior.P, 0.));
  // The monitor resets across a configured interruption instead of staying latched.
  z.stamp_ns += c.interruption_ns * 2;
  z.p_base.x() = 0.;
  u = m.update(e, z, model, s);
  EXPECT_FALSE(u.monitor_faulted);
  EXPECT_TRUE(u.accepted);
}

TEST(LidarManager, InnovationMonitorRejectsInvalidConfiguration)
{
  auto c = config();
  c.monitor.enable = true;
  c.monitor.level_threshold[2] = 0.;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = config();
  c.monitor.enable = true;
  c.monitor.delta_threshold[1] = 0.;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = config();
  c.monitor.enable = true;
  c.monitor.release_ratio = 1.;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = config();
  c.monitor.normal_scale[2] = 0.;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = config();
  c.monitor.action_scale = .5;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
}

TEST(LidarManager, XyzYawLegacyUsesHistoricalRSelectedAxesAndFourDofNis)
{
  const auto config_yaw = legacyXyzYawConfig();
  Manager m(config_yaw);
  const auto model = LidarPoseObservation(Eigen::Vector3d::Zero());
  auto e = estimate();
  e.x.R = so3Exp(Eigen::Vector3d(.13, -.21, .42));
  auto z = good();
  z.p_base.x() = .1;
  z.R_base = e.x.R * so3Exp(Eigen::Vector3d(.2, 0., .01));
  const auto prior = e;
  const auto projection = LidarPoseObservation::xyzYawProjection();
  auto effective = z;
  effective.horizontal_yaw_only = true;
  const auto full = model.linearize(prior.x, effective);
  const Eigen::VectorXd residual4 = projection * full.residual;
  const Eigen::MatrixXd H4 = projection * full.H;
  const Eigen::MatrixXd R4 = projection * full.R * projection.transpose();
  const Eigen::MatrixXd S4 = H4 * prior.P * H4.transpose() + R4;
  const double expected_nis = residual4.dot(S4.ldlt().solve(residual4));
  const auto yaw = [](const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); };
  const double expected_yaw_residual =
      std::atan2(std::sin(yaw(z.R_base) - yaw(prior.x.R)),
                 std::cos(yaw(z.R_base) - yaw(prior.x.R)));

  Manager::State state;
  const auto u = m.update(e, z, model, state);
  ASSERT_TRUE(u.accepted) << u.reason;
  EXPECT_EQ(u.observation_dimension, 4);
  ASSERT_EQ(u.measurement_covariance.rows(), 4);
  ASSERT_EQ(u.measurement_covariance.cols(), 4);
  EXPECT_DOUBLE_EQ(u.measurement_covariance(0, 0), .25);
  EXPECT_DOUBLE_EQ(u.measurement_covariance(1, 1), .25);
  EXPECT_DOUBLE_EQ(u.measurement_covariance(2, 2), .25);
  EXPECT_DOUBLE_EQ(u.measurement_covariance(3, 3), std::pow(M_PI / 180., 2));
  EXPECT_TRUE((u.measurement_covariance - R4).cwiseAbs().maxCoeff() < 1e-15);
  ASSERT_EQ(u.base_measurement_covariance.rows(), 6);
  EXPECT_DOUBLE_EQ(u.base_measurement_covariance(0, 0), .25);
  EXPECT_DOUBLE_EQ(u.base_measurement_covariance(5, 5), std::pow(M_PI / 180., 2));
  ASSERT_EQ(u.reliable_projection.rows(), 4);
  ASSERT_EQ(u.reliable_projection.cols(), 6);
  EXPECT_TRUE(u.reliable_projection.isApprox(projection, 0.));
  ASSERT_EQ(u.gate_measurement_covariance.rows(), 4);
  EXPECT_TRUE(u.gate_measurement_covariance.isApprox(R4, 1e-12));
  EXPECT_NEAR(u.nis_limit, 18.466827, 1e-12);
  EXPECT_NEAR(u.nis, expected_nis, 1e-12);
  EXPECT_NEAR(u.raw_model_nis, expected_nis, 1e-12);
  ASSERT_EQ(u.raw_innovation.size(), 4);
  EXPECT_NEAR(u.raw_innovation[3], expected_yaw_residual, 1e-12);
  EXPECT_TRUE(std::isfinite(u.full_reference_nis));
  EXPECT_FALSE(u.full_physical_gate_pass);
  EXPECT_EQ(u.quality, "UNASSESSED_LEGACY");
  EXPECT_EQ(u.quality_reason, "LEGACY_FIXED");
  EXPECT_EQ(u.fusion_state, "LEGACY");

  // A pure excluded roll residual beyond the 5 degree physical bound cannot veto
  // the selected XYZ+yaw axes.
  auto roll_z = good();
  roll_z.p_base.x() = .05;
  roll_z.R_base = prior.x.R * so3Exp(Eigen::Vector3d(.2, 0., 0.));
  auto roll_e = prior;
  Manager::State roll_state;
  const auto roll_u = m.update(roll_e, roll_z, model, roll_state);
  ASSERT_TRUE(roll_u.accepted) << roll_u.reason;
  EXPECT_EQ(roll_u.observation_dimension, 4);
  EXPECT_NEAR(roll_u.raw_innovation[3], 0., 1e-12);
  EXPECT_FALSE(roll_u.full_physical_gate_pass);

  // The real 4-DOF gate is 18.466827, not the 6-DOF 22.457744 threshold.
  auto nis_z = good();
  nis_z.p_base.x() = 2.4;
  auto nis_e = estimate();
  const auto nis_prior = nis_e;
  Manager::State nis_state;
  const auto nis_u = m.update(nis_e, nis_z, model, nis_state);
  EXPECT_FALSE(nis_u.accepted);
  EXPECT_EQ(nis_u.reason, "REFERENCE_GATE");
  EXPECT_GT(nis_u.raw_nis, 18.466827);
  EXPECT_LT(nis_u.raw_nis, 22.457744);
  EXPECT_EQ(nis_u.observation_dimension, 4);
  EXPECT_TRUE(nis_e.P.isApprox(nis_prior.P, 0.));

  // Selected axes still obey 5 m / 5 degree bounds.
  auto xyz_z = good();
  xyz_z.p_base.z() = 5.1;
  auto xyz_e = estimate();
  Manager::State xyz_state;
  const auto xyz_u = m.update(xyz_e, xyz_z, model, xyz_state);
  EXPECT_FALSE(xyz_u.accepted);
  EXPECT_EQ(xyz_u.reason, "PHYSICAL_GATE");
  EXPECT_EQ(xyz_u.observation_dimension, 4);
  auto yaw_z = good();
  yaw_z.R_base = so3Exp(Eigen::Vector3d(0., 0., 6. * M_PI / 180.));
  auto yaw_e = estimate();
  Manager::State yaw_state;
  const auto yaw_u = m.update(yaw_e, yaw_z, model, yaw_state);
  EXPECT_FALSE(yaw_u.accepted);
  EXPECT_EQ(yaw_u.reason, "PHYSICAL_GATE");
}

TEST(LidarManager, XyzYawRejectsUnadaptedPolicyCombinations)
{
  const auto valid = legacyXyzYawConfig();
  EXPECT_NO_THROW(Manager{valid});
  Manager::Config c = valid;
  c.mode = Manager::Mode::CalibratedFixed;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = valid;
  c.mode = Manager::Mode::QualityAdaptive;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = valid;
  c.enable_subspace = true;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = valid;
  c.enable_direction_weights = true;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = valid;
  c.position_in_body = true;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = valid;
  c.monitor.enable = true;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = valid;
  c.bounded_xy_inflation = true;
  EXPECT_THROW(Manager{c}, std::invalid_argument);
  c = Manager::Config{};
  c.pose_observation = static_cast<Manager::PoseObservation>(7);
  EXPECT_THROW(Manager{c}, std::invalid_argument);
}

TEST(LidarManager, XyzYawLegacyReplayDeterministicOutOfOrderAndDefaultUnchanged)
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
  const auto config_yaw = legacyXyzYawConfig();
  auto a = make(), b = make();
  a.configureLidar(config_yaw);
  b.configureLidar(config_yaw);
  const int64_t t1 = initial.x.stamp_ns + 10000000LL;
  const int64_t t2 = initial.x.stamp_ns + 20000000LL;
  auto z1 = good(t1);
  z1.p_base = Eigen::Vector3d(.05, .02, 0.);
  z1.R_base = initial.x.R * so3Exp(Eigen::Vector3d(.2, 0., .02));
  auto z2 = good(t2);
  z2.p_base = Eigen::Vector3d(.12, -.01, 0.);
  z2.R_base = initial.x.R * so3Exp(Eigen::Vector3d(.15, 0., .04));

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
  EXPECT_EQ(u.observation_dimension, 4);
  ASSERT_EQ(u.measurement_covariance.rows(), 4);
  ASSERT_EQ(u.measurement_covariance.cols(), 4);
  EXPECT_DOUBLE_EQ(u.measurement_covariance(0, 0), .25);
  EXPECT_DOUBLE_EQ(u.measurement_covariance(3, 3), std::pow(M_PI / 180., 2));
  ASSERT_EQ(u.reliable_projection.rows(), 4);
  ASSERT_EQ(u.reliable_projection.cols(), 6);
  EXPECT_TRUE(u.reliable_projection.isApprox(LidarPoseObservation::xyzYawProjection(), 0.));
  ASSERT_EQ(u.base_measurement_covariance.rows(), 6);
  EXPECT_NEAR(u.nis_limit, 18.466827, 1e-12);
  EXPECT_EQ(u.quality, "UNASSESSED_LEGACY");
  EXPECT_EQ(u.quality_reason, "LEGACY_FIXED");
  EXPECT_EQ(u.fusion_state, "LEGACY");
  ASSERT_EQ(u.raw_innovation.size(), 4);
  EXPECT_TRUE(std::isfinite(u.full_reference_nis));
  EXPECT_EQ(u.gate_measurement_covariance.rows(), 4);

  auto mismatch = make();
  mismatch.configureLidar(config_yaw);
  auto z_mismatch = good(t1);
  EXPECT_EQ(mismatch.ingest({t1 + 1, 3, z_mismatch}).reason, "LIDAR_HEADER_MISMATCH");

  auto nis_replay = make();
  nis_replay.configureLidar(config_yaw);
  auto z_nis = good(t1);
  z_nis.p_base.x() = 2.4;
  z_nis.R_base = initial.x.R;
  const auto nis_result = nis_replay.ingest({t1, 5, z_nis});
  ASSERT_TRUE(nis_result.accepted);
  EXPECT_FALSE(nis_result.update.accepted);
  EXPECT_EQ(nis_result.reason, "LIDAR:NIS_GATE");
  EXPECT_GT(nis_result.update.nis, 18.466827);
  EXPECT_LT(nis_result.update.nis, 22.457744);
  EXPECT_NEAR(nis_result.update.nis_limit, 18.466827, 1e-12);
  EXPECT_EQ(nis_result.update.observation_dimension, 4);
  EXPECT_NEAR(nis_result.update.raw_model_nis, nis_result.update.nis, 1e-12);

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
  EXPECT_TRUE(LidarObservationManager::Config{}.pose_observation ==
              LidarObservationManager::PoseObservation::XyzRpy);
}

TEST(LidarManager, XyzYawRejectsLegacyResearchControlsAndStationaryPolicies)
{
  auto initial = estimate();
  ImuSample held;
  held.stamp_ns = initial.x.stamp_ns;
  held.force.z() = 9.81;
  const auto zero = Eigen::Vector3d::Zero();
  auto make = [&] {
    return DelayedReplay(initial, held, ImuNoise{}, zero, zero, zero,
                         Eigen::Matrix3d::Identity());
  };
  const auto config_yaw = legacyXyzYawConfig();
  {
    auto replay = make();
    replay.configureLidar(config_yaw);
    auto z = good(initial.x.stamp_ns + 10000000LL);
    SensorEvent robust{initial.x.stamp_ns + 10000000LL, 1, z};
    robust.robust_mode = SensorEvent::RobustMode::FarReference;
    robust.robust_bound_diagonal = {1., 1., 1., .01, .01, .01};
    const auto result = replay.ingest(robust);
    EXPECT_TRUE(result.accepted);
    EXPECT_FALSE(result.update.accepted);
    EXPECT_EQ(result.reason, "LIDAR_XYZ_YAW_RESEARCH_CONTROLS_UNSUPPORTED");
    EXPECT_EQ(result.update.observation_dimension, 0);
  }
  {
    auto replay = make();
    replay.configureLidar(config_yaw);
    auto z = good(initial.x.stamp_ns + 10000000LL);
    SensorEvent virtual_r{initial.x.stamp_ns + 10000000LL, 2, z};
    virtual_r.covariance_scale = 2.;
    const auto result = replay.ingest(virtual_r);
    EXPECT_TRUE(result.accepted);
    EXPECT_FALSE(result.update.accepted);
    EXPECT_EQ(result.reason, "LIDAR_XYZ_YAW_RESEARCH_CONTROLS_UNSUPPORTED");
  }

  StationaryConfig static_scale;
  static_scale.enabled = true;
  static_scale.strict_radar_stop = true;
  static_scale.ndt_horizontal_variance_scale = 10.;
  ASSERT_TRUE(static_scale.valid());
  auto a = make();
  a.configureLidar(config_yaw);
  EXPECT_THROW(a.configureStationary(static_scale), std::invalid_argument);
  auto b = make();
  b.configureStationary(static_scale);
  EXPECT_THROW(b.configureLidar(config_yaw), std::invalid_argument);

  StationaryConfig first_zupt;
  first_zupt.enabled = true;
  first_zupt.strict_radar_stop = true;
  first_zupt.first_zupt_half_information = true;
  ASSERT_TRUE(first_zupt.valid());
  auto c = make();
  c.configureLidar(config_yaw);
  EXPECT_THROW(c.configureStationary(first_zupt), std::invalid_argument);

  StationaryConfig isolation;
  isolation.enabled = true;
  isolation.lidar_isolation = true;
  ASSERT_TRUE(isolation.valid());
  auto d = make();
  d.configureLidar(config_yaw);
  EXPECT_THROW(d.configureStationary(isolation), std::invalid_argument);
}

TEST(LidarManager, FiveAxisLeverJacobianWrapGatesAndReplay)
{
  using P = Manager::PoseObservation;
  using A = Eigen::AngleAxisd;
  using V = Eigen::Vector3d;
  const auto rotation = [](double r, double p, double y) {
    return (A(y, V::UnitZ()) * A(p, V::UnitY()) * A(r, V::UnitX())).toRotationMatrix();
  };
  const V lever(1.465, .172, .0403);
  LidarPoseObservation model(lever);
  for (auto mode : {P::XyzPitchYaw, P::XyzRollYaw}) {
    const bool roll = mode == P::XyzRollYaw;
    Manager::Config cfg;
    cfg.pose_observation = mode;
    auto initial = estimate();
    auto& x = initial.x;
    x.R = rotation(M_PI - .01, .23, M_PI - .01);
    auto z = good(x.stamp_ns + 10000000);
    z.p_base = x.p - x.R * lever;
    z.R_base = rotation(roll ? -M_PI + .01 : .3, roll ? -.4 : .24, -M_PI + .01);
    auto effective = z;
    cfg.selectChart(effective);
    const auto L = cfg.reducedProjection();
    const auto o = model.linearize(x, effective);
    EXPECT_NEAR((L * o.residual)[4], .02, 1e-12);
    EXPECT_NEAR((L * o.residual)[3], roll ? .02 : .01, 1e-12);
    EXPECT_TRUE(model.physicalGate(x, effective, L));
    EXPECT_FALSE(model.physicalGate(x, z));
    const double eps = 1e-7;
    for (int i = 0; i < 3; ++i) {
      auto a = x, b = x;
      a.R *= so3Exp(eps * V::Unit(i));
      b.R *= so3Exp(-eps * V::Unit(i));
      const Eigen::VectorXd fd = (model.linearize(b, effective).residual -
                                  model.linearize(a, effective).residual) / (2. * eps);
      EXPECT_LT((L * (fd - o.H.col(6 + i))).norm(), 1e-7);
    }
    auto bad = effective;
    bad.R_base = rotation(2.9, .4, M_PI);
    EXPECT_FALSE(model.physicalGate(x, bad, L));
    ImuSample held;
    held.stamp_ns = x.stamp_ns;
    held.force.z() = 9.81;
    auto make = [&] {
      return DelayedReplay(initial, held, ImuNoise{}, lever, V::Zero(), V::Zero(),
                           Eigen::Matrix3d::Identity());
    };
    auto a = make(), b = make();
    a.configureLidar(cfg);
    b.configureLidar(cfg);
    auto late = z;
    late.stamp_ns += 10000000;
    ASSERT_TRUE(a.ingest({late.stamp_ns, 2, late}).update.accepted);
    auto u = a.ingest({z.stamp_ns, 1, z}).update;
    ASSERT_TRUE(u.accepted) << u.reason;
    EXPECT_EQ(u.observation_dimension, 5);
    EXPECT_DOUBLE_EQ(u.nis_limit, 20.515006);
    EXPECT_FALSE(u.full_physical_gate_pass);
    EXPECT_TRUE(u.measurement_covariance.isApprox(L * o.R * L.transpose(), 1e-10));
    if (roll) {
      EXPECT_GT(std::abs(u.measurement_covariance(3, 4)), 1e-6);
    }
    auto gap = held;
    gap.stamp_ns += 120000000;
    const auto snapshot = a.current();
    const auto failed = a.ingest({gap.stamp_ns, 4, gap});
    EXPECT_FALSE(failed.accepted);
    EXPECT_EQ(failed.reason, "DEFERRED_IMU_GAP");
    EXPECT_EQ(a.current().x.stamp_ns, snapshot.x.stamp_ns);
    EXPECT_TRUE(a.current().P.isApprox(snapshot.P, 0.));
    EXPECT_TRUE(a.current().x.R.isApprox(snapshot.x.R, 0.));
    EXPECT_FALSE(a.finalDecision(4));
    ASSERT_TRUE(b.ingest({z.stamp_ns, 1, z}).update.accepted);
    ASSERT_TRUE(b.ingest({late.stamp_ns, 2, late}).update.accepted);
    EXPECT_TRUE(a.current().P.isApprox(b.current().P, 1e-12));
    EXPECT_TRUE(a.current().x.R.isApprox(b.current().x.R, 1e-12));
    EXPECT_TRUE(a.current().x.p.isApprox(b.current().x.p, 1e-12));
    EXPECT_FALSE(a.ingest({z.stamp_ns, 3, z}).accepted);
    EXPECT_TRUE(a.current().P.isApprox(b.current().P, 1e-12));
  }
}
