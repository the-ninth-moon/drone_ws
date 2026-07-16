#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "drone_px4_gateway/timestamp_converter.hpp"

using drone::px4_gateway::TimestampConverter;

class TimestampConverterTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("test_timestamp_converter");
    converter_ = std::make_unique<TimestampConverter>(node_.get());
  }

  void TearDown() override
  {
    converter_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<TimestampConverter> converter_;
};

TEST_F(TimestampConverterTest, FirstConversionReturnsValidTime)
{
  const uint64_t px4_ts = 1000000;  // 1 second after PX4 boot
  auto ros_time = converter_->px4_to_ros_time(px4_ts);

  // Should produce a valid ROS time (sec > 0 or nanosec >= 0)
  EXPECT_GE(ros_time.sec, 0);
  EXPECT_LT(ros_time.nanosec, 1000000000U);
  EXPECT_TRUE(converter_->is_initialized());
}

TEST_F(TimestampConverterTest, MonotonicProgression)
{
  const uint64_t ts1 = 1000000;
  const uint64_t ts2 = 2000000;  // 1 second later

  auto ros1 = converter_->px4_to_ros_time(ts1);
  auto ros2 = converter_->px4_to_ros_time(ts2);

  // ts2 should be later than ts1 in ROS time (~1 second later)
  int64_t ns1 = static_cast<int64_t>(ros1.sec) * 1000000000LL + ros1.nanosec;
  int64_t ns2 = static_cast<int64_t>(ros2.sec) * 1000000000LL + ros2.nanosec;
  EXPECT_GT(ns2, ns1);
  // Should be approximately 1 second apart
  EXPECT_NEAR(static_cast<double>(ns2 - ns1) / 1e9, 1.0, 0.1);
}

TEST_F(TimestampConverterTest, RestartDetectedOnLargeRegression)
{
  const uint64_t ts1 = 5000000;   // 5 sec
  const uint64_t ts2 = 1000000;   // 1 sec (regression of 4 sec > threshold)

  converter_->px4_to_ros_time(ts1);
  // Use detect_restart directly
  bool restart = converter_->detect_restart(ts2);
  EXPECT_TRUE(restart) << "Should detect restart when timestamp regresses by > 1s";
  EXPECT_FALSE(converter_->is_initialized()) << "Should be reset after restart detection";
}

TEST_F(TimestampConverterTest, SmallRegressionNotRestart)
{
  const uint64_t ts1 = 2000000;           // 2 sec
  const uint64_t ts2 = 1900000;           // 1.9 sec (regression of 0.1 sec < threshold)

  converter_->px4_to_ros_time(ts1);
  bool restart = converter_->detect_restart(ts2);
  EXPECT_FALSE(restart) << "Should NOT detect restart for regression < 1s";
}

TEST_F(TimestampConverterTest, ResetClearsState)
{
  converter_->px4_to_ros_time(1000000);
  EXPECT_TRUE(converter_->is_initialized());

  converter_->reset();
  EXPECT_FALSE(converter_->is_initialized());
  EXPECT_EQ(converter_->last_px4_timestamp_us(), 0U);
}

TEST_F(TimestampConverterTest, LastTimesAccessible)
{
  const uint64_t px4_ts = 3000000;
  auto ros_time = converter_->px4_to_ros_time(px4_ts);

  EXPECT_EQ(converter_->last_px4_timestamp_us(), px4_ts);
  EXPECT_EQ(converter_->last_ros_time().sec, ros_time.sec);
  EXPECT_EQ(converter_->last_ros_time().nanosec, ros_time.nanosec);
}
