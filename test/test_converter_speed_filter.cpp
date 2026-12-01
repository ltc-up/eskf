#include <gtest/gtest.h>

#include "../research/i6_9c_loop10/i8a_periodic_fusion/converter_speed_filter.hpp"

using eskf_localizer::i8b2::ConverterSpeedFilter;

TEST(ConverterSpeedFilter, PreservesPhysicalSampleTimeAndPredictsWithoutRetiming)
{
  ConverterSpeedFilter filter;
  filter.push(1000000000LL, 4.0);
  const auto at_measurement = filter.atMeasurementTime();
  ASSERT_TRUE(at_measurement.initialized);
  EXPECT_EQ(at_measurement.measurement_stamp_ns, 1000000000LL);
  EXPECT_DOUBLE_EQ(at_measurement.velocity, 4.0);

  const auto predicted = filter.query(1050000000LL);
  ASSERT_TRUE(predicted.initialized);
  EXPECT_EQ(predicted.measurement_stamp_ns, 1000000000LL);
  EXPECT_NEAR(predicted.query_age_s, 0.05, 1e-12);
  EXPECT_DOUBLE_EQ(at_measurement.measurement_stamp_ns, 1000000000LL);
}

TEST(ConverterSpeedFilter, ReproducesThreeStateUpdateAndProducesFiniteCovariance)
{
  ConverterSpeedFilter filter;
  filter.push(1000000000LL, 7.0);
  filter.push(1010000000LL, 7.5);
  const auto value = filter.atMeasurementTime();
  ASSERT_TRUE(value.initialized);
  EXPECT_GT(value.velocity, 7.0);
  EXPECT_LT(value.velocity, 7.5);
  EXPECT_TRUE(std::isfinite(value.variance));
  EXPECT_GT(value.variance, 0.0);
}

TEST(ConverterSpeedFilter, OneSecondGapResetsInitializationBeforeNextInput)
{
  ConverterSpeedFilter filter;
  filter.push(1000000000LL, 3.0);
  const auto stale = filter.query(2000000001LL);
  EXPECT_FALSE(stale.initialized);
  EXPECT_FALSE(filter.initialized());
  filter.push(2010000000LL, -1.0);
  const auto restarted = filter.atMeasurementTime();
  EXPECT_TRUE(restarted.initialized);
  EXPECT_EQ(restarted.measurement_stamp_ns, 2010000000LL);
  EXPECT_DOUBLE_EQ(restarted.velocity, -1.0);
}

