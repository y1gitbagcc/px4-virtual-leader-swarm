#include <gtest/gtest.h>

#include "swarm/clock_offset.hpp"

TEST(ClockOffset, FirstSampleStepsAndLocks) {
  swarm::ClockOffset c;
  EXPECT_FALSE(c.locked(100.0));
  EXPECT_DOUBLE_EQ(c.offset(100.0), 0.0);          // no sample: no correction
  c.add(100.0, 100.0 + 3.7 + 0.004);               // local clock 3.7 s behind, 4 ms delay
  EXPECT_NEAR(c.offset(100.0), 3.704, 1e-9);       // the first lock is a single step
  EXPECT_TRUE(c.locked(100.0));
}

TEST(ClockOffset, MinimumLatencySampleWins) {
  swarm::ClockOffset c;
  const double truth = 0.250;
  const double delays[] = {0.030, 0.012, 0.045, 0.004, 0.020, 0.060};   // network/driver delays (>= 0)
  double t = 10.0;
  for (double d : delays) {
    c.add(t, t + truth - d);
    t += 0.2;
  }
  EXPECT_NEAR(c.target(), truth - 0.004, 1e-9);
}

TEST(ClockOffset, GlitchSampleIsRejected) {
  swarm::ClockOffset c;
  double t = 10.0;
  for (int i = 0; i < 20; ++i, t += 0.2) {c.add(t, t + 0.1 - 0.01 * (i % 3));}
  c.add(t, t + 5.0);   // GNSS glitch: 5 s ahead
  EXPECT_LT(c.target(), 0.11);
}

TEST(ClockOffset, SmallChangeSlewsLargeChangeSteps) {
  swarm::ClockOffset c;
  c.add(0.0, 0.0);
  EXPECT_NEAR(c.offset(0.0), 0.0, 1e-12);
  // after 21 s the window is renewed; the offset has moved to 0.2 s
  for (double t = 30.0; t < 32.0; t += 0.2) {c.add(t, t + 0.2);}
  const double a = c.offset(30.5), b = c.offset(31.5);
  EXPECT_GT(b, a);
  EXPECT_LT(b - a, 0.021);          // at most 20 ms per second
  EXPECT_LT(b, 0.2);                // not there yet
  for (double t = 32.0; t < 60.0; t += 0.2) {c.add(t, t + 0.2); c.offset(t);}
  EXPECT_NEAR(c.offset(60.0), 0.2, 1e-9);
  for (double t = 60.0; t < 85.0; t += 0.2) {c.add(t, t + 2.0);}
  EXPECT_NEAR(c.offset(85.0), 2.0, 1e-9);   // large difference: a single step
}

TEST(ClockOffset, LockExpiresWithoutSamples) {
  swarm::ClockOffset c;
  c.add(10.0, 10.0);
  EXPECT_TRUE(c.locked(60.0));
  EXPECT_FALSE(c.locked(80.0));
  EXPECT_NEAR(c.offset(80.0), 0.0, 1e-12);   // the last offset is kept (holdover)
}

TEST(ClockOffset, ClockJumpDoesNotWaitForWindow) {
  swarm::ClockOffset c;
  double t = 10.0;
  for (int i = 0; i < 50; ++i, t += 0.1) {c.add(t, t);}                // 5 s ago: offset 0
  for (int i = 0; i < 6; ++i, t += 0.1) {c.add(t, t + 1.5);}           // the clock jumped by 1.5 s
  EXPECT_NEAR(c.target(), 1.5, 1e-9);                                   // within ~0.6 s, without waiting for the 10 s window
}
