#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "fast_layer/cloud_age.hpp"

using fast_layer::isCloudStale;

TEST(CloudAge, FreshAndStale)
{
  const int64_t t0 = 1000000000LL;
  EXPECT_FALSE(isCloudStale(t0 + 100000000LL, t0, 0.5));
  EXPECT_FALSE(isCloudStale(t0 + 500000000LL, t0, 0.5));  // exactly at limit
  EXPECT_TRUE(isCloudStale(t0 + 500000001LL, t0, 0.5));
  EXPECT_TRUE(isCloudStale(t0 + 5000000000LL, t0, 0.5));
}

TEST(CloudAge, DisabledWhenNonPositive)
{
  EXPECT_FALSE(isCloudStale(100000000000LL, 0, 0.0));
  EXPECT_FALSE(isCloudStale(100000000000LL, 0, -1.0));
  EXPECT_FALSE(isCloudStale(100000000000LL, 0, std::nan("")));
}

TEST(CloudAge, ClockJumpBackwardsIsNotStale)
{
  EXPECT_FALSE(isCloudStale(1000, 2000000000LL, 0.5));
}
