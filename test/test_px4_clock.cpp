// Px4Clock: the offset is the smallest (received - timestamp) seen in the window, and a clock
// jump (PX4 reboot, simulation reset) starts the estimate again.
#include <gtest/gtest.h>

#include "DronePose/px4_clock.hpp"

using px4_autonav::Px4Clock;

namespace
{
constexpr int64_t kMs = 1'000'000;  // ns
}

TEST(Px4Clock, SmallestDelayGivesTheOffset)
{
  Px4Clock clock;
  EXPECT_FALSE(clock.toRos(1000));
  const int64_t true_offset = 5'000 * kMs;  // ROS clock 5 s ahead of PX4's
  const int64_t delays[] = {7, 3, 12, 4, 9};  // [ms] transport delay of each message
  uint64_t px4_us = 1'000'000;
  for (const int64_t d : delays) {
    clock.observe(px4_us, static_cast<int64_t>(px4_us) * 1000 + true_offset + d * kMs);
    px4_us += 10'000;
  }
  ASSERT_TRUE(clock.offset());
  EXPECT_EQ(*clock.offset(), true_offset + 3 * kMs);
  EXPECT_EQ(*clock.toRos(2'000'000), 2'000'000'000 + true_offset + 3 * kMs);
}

TEST(Px4Clock, OldSamplesLeaveTheWindow)
{
  Px4Clock clock(1'000 * kMs);  // 1 s window
  clock.observe(1'000'000, 1'000 * kMs + 1 * kMs);  // 1 ms delay
  // 2 s later, every message is 20 ms late (a slower link): the 1 ms sample has expired.
  for (int i = 0; i < 10; ++i) {
    const int64_t px4_ns = 3'000 * kMs + i * 10 * kMs;
    clock.observe(static_cast<uint64_t>(px4_ns / 1000), px4_ns + 20 * kMs);
  }
  EXPECT_EQ(*clock.offset(), 20 * kMs);
}

TEST(Px4Clock, ClockJumpRestartsTheEstimate)
{
  Px4Clock clock;
  clock.observe(100'000'000, 100'000 * kMs + 2 * kMs);  // PX4 up for 100 s
  // PX4 rebooted: its clock starts near 0 while ROS time goes on.
  clock.observe(1'000'000, 100'500 * kMs);
  EXPECT_EQ(clock.resets(), 1u);
  EXPECT_EQ(*clock.offset(), 100'500 * kMs - 1'000 * kMs);
  // ROS time going backwards (simulation reset) restarts it too.
  clock.observe(2'000'000, 1'000 * kMs);
  EXPECT_EQ(clock.resets(), 2u);
  EXPECT_FALSE(clock.toRos(0));
}
