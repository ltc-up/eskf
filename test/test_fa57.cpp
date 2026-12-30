#include <gtest/gtest.h>
#include "eskf_localizer/estimation/output_predictor.hpp"
using namespace eskf_localizer;

TEST(RearTracker, PhysicalVelocityAndLatchedError)
{
  RearTracker d;
  const Eigen::Vector2d v(0.87, 0.01);
  Eigen::Vector2d p(1, 0);
  ASSERT_EQ(d.update(1, true, true, p, v, 0), d.Valid);
  for (int i = 1; i <= 100; ++i) {
    p += .01 * v;
    ASSERT_EQ(d.update(1+i*10000000LL, false, true, p, v, 0), d.Valid);
    EXPECT_LT((p-d.p).norm(), 1e-10);
  }
  p += .01*v + Eigen::Vector2d(0, .03);
  EXPECT_EQ(d.update(1010000001, false, true, p, v, 0), d.Valid);
  EXPECT_EQ(d.velocity, v);
  EXPECT_LT(d.correction.y(), .005);
  EXPECT_GT(d.correction.y(), 0);
  EXPECT_EQ(d.update(1020000001, false, true, p + Eigen::Vector2d(0, 1), v, 0), d.Excess);
  EXPECT_EQ(d.update(1030000001, false, true, p, v, 0), d.Excess);
  EXPECT_EQ(d.update(1040000001, true, true, p, v, 0), d.Valid);
  EXPECT_TRUE(d.integral.isZero());
  EXPECT_EQ(d.update(1100000001, false, true, p, v, 0), d.Gap);
  EXPECT_EQ(d.update(1110000001, true, true, p, v, NAN), d.BadInput);
  EXPECT_EQ(d.update(1120000001, false, false, p, v, 0), d.Inactive);
}

TEST(RearTracker, HandoverOnly)
{
  EXPECT_TRUE(useHandoverSnapshot(true, true, 917082138000, 917123106000));
  EXPECT_FALSE(useHandoverSnapshot(false, true, 10, 60));
  EXPECT_FALSE(useHandoverSnapshot(true, false, 10, 60));
  EXPECT_FALSE(useHandoverSnapshot(true, true, 60, 60));
}

TEST(ContinuousRearOutput, LifecycleAndSeparateDeliveryTimeout)
{
  ContinuousRearOutput output(Eigen::Vector3d::Zero());
  Estimate e;
  ImuSample imu;
  imu.stamp_ns = e.x.stamp_ns = 1000000000;
  imu.force.z() = 9.80665;
  auto out = output.advance(imu, &e, &e, 0, false, true);
  ASSERT_EQ(out.status, RearTracker::Valid);
  ASSERT_TRUE(out.estimate);
  EXPECT_TRUE(out.track_attempt);
  output.recordStatus(*out.status, false);
  output.noteTrackAttempt(imu.stamp_ns);
  EXPECT_EQ(output.delivery(imu.stamp_ns + 50000000), ContinuousRearOutput::Delivery::Ok);
  EXPECT_EQ(output.delivery(imu.stamp_ns + 50000001), ContinuousRearOutput::Delivery::Timeout);
  output.recordStatus(RearTracker::Gap, true);
  EXPECT_EQ(output.delivery(imu.stamp_ns + 50000001), ContinuousRearOutput::Delivery::Timeout);
  imu.stamp_ns = e.x.stamp_ns += 10000000;
  out = output.advance(imu, &e, &e, 0, false, true);
  ASSERT_EQ(out.status, RearTracker::Valid);
  ASSERT_TRUE(out.estimate);
  output.recordStatus(*out.status, false);
  out = output.advance(imu, &e, nullptr, 0, false, false);
  ASSERT_EQ(out.status, RearTracker::Inactive);
  EXPECT_FALSE(out.estimate);
  output.recordStatus(*out.status, false);
  imu.stamp_ns = e.x.stamp_ns += 10000000;
  out = output.advance(imu, &e, &e, 0, false, true);
  ASSERT_EQ(out.status, RearTracker::Valid);
  EXPECT_TRUE(out.estimate);
  out = output.advance(imu, nullptr, &e, 0, false, true);
  ASSERT_EQ(out.status, RearTracker::BadInput);
  EXPECT_FALSE(out.estimate);
}
