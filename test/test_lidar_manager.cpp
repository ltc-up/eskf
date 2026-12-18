#include <gtest/gtest.h>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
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
