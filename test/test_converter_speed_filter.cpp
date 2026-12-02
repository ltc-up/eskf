#include <gtest/gtest.h>
#include <limits>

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

TEST(ConverterSpeedFilter, BackwardQueryIsIdentifiedAndMustNotBeUsedAsForecast)
{
  ConverterSpeedFilter filter;
  filter.push(2000000000LL, 8.0);
  filter.push(2010000000LL, 9.0);
  const auto backward = filter.query(2005000000LL);
  ASSERT_TRUE(backward.initialized);
  EXPECT_LT(backward.query_age_s, 0.0);
  EXPECT_EQ(backward.measurement_stamp_ns, 2010000000LL);
  // This verifies the legacy filter API's behavior. The I8-B2a V1 wrapper
  // separately rejects such a query and waits for an IMU Header >= sample time.
}

TEST(ConverterSpeedFilter, StepInputSettlesAndDropoutRecoveryStartsFromNewSample)
{
  ConverterSpeedFilter filter;
  filter.push(1000000000LL, 5.0);
  for (int i = 1; i <= 20; ++i)
    filter.push(1000000000LL + i * 4000000LL, i < 5 ? 5.0 : 12.0);
  const auto step = filter.atMeasurementTime();
  ASSERT_TRUE(step.initialized);
  EXPECT_GT(step.velocity, 5.0);
  // The original [v,a,j] model can overshoot because acceleration and jerk
  // remain estimated states; preserve and characterize that behavior.
  EXPECT_GT(step.velocity, 12.0);
  EXPECT_LT(step.velocity, 15.0);
  const auto stale = filter.query(2100000001LL);
  EXPECT_FALSE(stale.initialized);
  filter.push(2110000000LL, -2.0);
  const auto recovered = filter.atMeasurementTime();
  EXPECT_TRUE(recovered.initialized);
  EXPECT_DOUBLE_EQ(recovered.velocity, -2.0);
}

TEST(ConverterSpeedFilter, HeaderOnlyPathDoesNotInvokeLegacyTimeoutReset)
{
  ConverterSpeedFilter f;
  f.push(1000000000LL, 5.);
  f.push(1010000000LL, 6.);
  // V1H uses push/atMeasurementTime, not the mutating query timeout path.
  f.push(3010000000LL, -2.);
  EXPECT_TRUE(f.initialized());
  EXPECT_GT(f.covariance().norm(), 1.);
  EXPECT_GT(std::abs(f.state()[1]), 0.01);
}

TEST(ConverterSpeedFilter, NonfiniteSamplePoisonsLaterFiniteSamples)
{
  ConverterSpeedFilter f;
  f.push(1000000000LL, 5.);
  f.push(1004000000LL, std::numeric_limits<double>::quiet_NaN());
  f.push(1008000000LL, 5.);
  EXPECT_FALSE(std::isfinite(f.atMeasurementTime().velocity));
  // Characterization of the isolated legacy candidate, not accepted behavior.
}

TEST(ConverterSpeedFilter, SpikePersistsAfterRawInputReturnsToNormal)
{
  ConverterSpeedFilter clean, spiked;
  for (int i = 0; i < 300; ++i) {
    const int64_t t = 1000000000LL + i * 4000000LL;
    clean.push(t, 2.);
    spiked.push(t, i == 250 ? 12. : 2.);
    if (i == 251) {
      EXPECT_GT(std::abs(spiked.atMeasurementTime().velocity -
                         clean.atMeasurementTime().velocity), 0.1);
    }
  }
  EXPECT_TRUE(spiked.state().allFinite());
}
