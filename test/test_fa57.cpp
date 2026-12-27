#include <gtest/gtest.h>
#include "eskf_localizer/estimation/rear_tracker.hpp"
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
