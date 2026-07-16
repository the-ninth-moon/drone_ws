#include <gtest/gtest.h>
#include <thread>
#include "drone_control/command_arbiter.hpp"

using namespace drone::control;

TEST(Arbiter, AcquireFirstLease)
{
  CommandArbiter arbiter;
  auto result = arbiter.acquire("cli", PRIORITY_CLI, std::chrono::seconds(30));
  EXPECT_TRUE(result.granted);
  EXPECT_FALSE(result.lease_id.empty());
  EXPECT_TRUE(arbiter.is_current_lease(result.lease_id));
}

TEST(Arbiter, ReleaseLease)
{
  CommandArbiter arbiter;
  auto result = arbiter.acquire("cli", PRIORITY_CLI, std::chrono::seconds(30));
  auto rel = arbiter.release(result.lease_id);
  EXPECT_TRUE(rel.released);
  EXPECT_FALSE(arbiter.is_current_lease(result.lease_id));
}

TEST(Arbiter, SamePriorityDoesNotPreempt)
{
  CommandArbiter arbiter;
  auto r1 = arbiter.acquire("cli1", PRIORITY_CLI, std::chrono::seconds(30));
  auto r2 = arbiter.acquire("cli2", PRIORITY_CLI, std::chrono::seconds(30));
  EXPECT_FALSE(r2.granted);
  EXPECT_TRUE(arbiter.is_current_lease(r1.lease_id));
}

TEST(Arbiter, HigherPriorityPreempts)
{
  CommandArbiter arbiter;
  auto r1 = arbiter.acquire("yopo", PRIORITY_YOPO, std::chrono::seconds(30));
  auto r2 = arbiter.acquire("cli", PRIORITY_CLI, std::chrono::seconds(30));
  EXPECT_TRUE(r2.granted);
  EXPECT_TRUE(arbiter.is_current_lease(r2.lease_id));
  EXPECT_FALSE(arbiter.is_current_lease(r1.lease_id));
}

TEST(Arbiter, SafetyPreemptsAll)
{
  CommandArbiter arbiter;
  arbiter.acquire("cli", PRIORITY_CLI, std::chrono::seconds(30));
  auto r = arbiter.acquire("safety", PRIORITY_SAFETY, std::chrono::seconds(10));
  EXPECT_TRUE(r.granted);
  EXPECT_TRUE(arbiter.is_current_lease(r.lease_id));
}

TEST(Arbiter, LeaseExpires)
{
  CommandArbiter arbiter;
  auto r = arbiter.acquire("cli", PRIORITY_CLI, std::chrono::milliseconds(10));
  EXPECT_TRUE(r.granted);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  EXPECT_FALSE(arbiter.is_current_lease(r.lease_id));
}
