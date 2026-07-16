#include <gtest/gtest.h>
#include <cmath>

#include "drone_telemetry/telemetry_cache.hpp"

using drone::telemetry::TelemetryCache;

class TelemetryCacheTest : public ::testing::Test
{
protected:
  TelemetryCache cache_;

  sensor_msgs::msg::Imu make_valid_imu()
  {
    sensor_msgs::msg::Imu msg;
    msg.orientation.w = 1.0;
    msg.orientation.x = 0.0;
    msg.orientation.y = 0.0;
    msg.orientation.z = 0.0;
    msg.angular_velocity.x = 0.1;
    msg.angular_velocity.y = 0.0;
    msg.angular_velocity.z = 0.0;
    msg.linear_acceleration.x = 0.0;
    msg.linear_acceleration.y = 0.0;
    msg.linear_acceleration.z = -9.81;
    return msg;
  }

  nav_msgs::msg::Odometry make_valid_odom()
  {
    nav_msgs::msg::Odometry msg;
    msg.pose.pose.position.x = 1.0;
    msg.pose.pose.position.y = 2.0;
    msg.pose.pose.position.z = 3.0;
    msg.pose.pose.orientation.w = 1.0;
    msg.twist.twist.linear.x = 1.0;
    msg.twist.twist.linear.y = 0.0;
    msg.twist.twist.linear.z = 0.0;
    return msg;
  }
};

// ── IMU tests ──

TEST_F(TelemetryCacheTest, ValidImuPasses)
{
  auto msg = make_valid_imu();
  EXPECT_TRUE(cache_.update_imu(msg));
  EXPECT_TRUE(cache_.has_valid_imu());
}

TEST_F(TelemetryCacheTest, ImuRejectsNanOrientation)
{
  auto msg = make_valid_imu();
  msg.orientation.w = NAN;
  EXPECT_FALSE(cache_.update_imu(msg));
  EXPECT_FALSE(cache_.has_valid_imu());
}

TEST_F(TelemetryCacheTest, ImuRejectsInfAngularVelocity)
{
  auto msg = make_valid_imu();
  msg.angular_velocity.x = INFINITY;
  EXPECT_FALSE(cache_.update_imu(msg));
}

TEST_F(TelemetryCacheTest, ImuRejectsExcessiveAngularVelocity)
{
  auto msg = make_valid_imu();
  msg.angular_velocity.x = 100.0;  // > 50 rad/s limit
  EXPECT_FALSE(cache_.update_imu(msg));
}

// ── GPS Fix tests ──

TEST_F(TelemetryCacheTest, ValidGpsFixPasses)
{
  sensor_msgs::msg::NavSatFix msg;
  msg.latitude = 47.3977;
  msg.longitude = 8.5456;
  msg.altitude = 488.0;
  EXPECT_TRUE(cache_.update_gps_fix(msg));
  EXPECT_TRUE(cache_.has_valid_gps_fix());
}

TEST_F(TelemetryCacheTest, GpsFixRejectsInvalidLatitude)
{
  sensor_msgs::msg::NavSatFix msg;
  msg.latitude = 100.0;  // > 90
  msg.longitude = 8.5456;
  msg.altitude = 488.0;
  EXPECT_FALSE(cache_.update_gps_fix(msg));
}

TEST_F(TelemetryCacheTest, GpsFixRejectsNanAltitude)
{
  sensor_msgs::msg::NavSatFix msg;
  msg.latitude = 47.0;
  msg.longitude = 8.0;
  msg.altitude = NAN;
  EXPECT_FALSE(cache_.update_gps_fix(msg));
}

// ── Odometry tests ──

TEST_F(TelemetryCacheTest, ValidOdomPasses)
{
  auto msg = make_valid_odom();
  EXPECT_TRUE(cache_.update_odometry(msg));
  EXPECT_TRUE(cache_.has_valid_odometry());
}

TEST_F(TelemetryCacheTest, OdomRejectsNanPosition)
{
  auto msg = make_valid_odom();
  msg.pose.pose.position.x = NAN;
  EXPECT_FALSE(cache_.update_odometry(msg));
}

TEST_F(TelemetryCacheTest, OdomRejectsExcessiveVelocity)
{
  auto msg = make_valid_odom();
  msg.twist.twist.linear.x = 2000.0;  // > 1000 m/s
  EXPECT_FALSE(cache_.update_odometry(msg));
}

// ── Battery tests ──

TEST_F(TelemetryCacheTest, ValidBatteryPasses)
{
  sensor_msgs::msg::BatteryState msg;
  msg.voltage = 16.2;
  msg.percentage = 0.8;
  EXPECT_TRUE(cache_.update_battery(msg));
  EXPECT_TRUE(cache_.has_valid_battery());
}

TEST_F(TelemetryCacheTest, BatteryRejectsHighVoltage)
{
  sensor_msgs::msg::BatteryState msg;
  msg.voltage = 100.0;  // > 60V
  msg.percentage = 0.5;
  EXPECT_FALSE(cache_.update_battery(msg));
}

// ── VehicleState tests ──

TEST_F(TelemetryCacheTest, ValidVehicleStatePasses)
{
  drone_interfaces::msg::VehicleState msg;
  msg.header.stamp.sec = 100;
  msg.header.stamp.nanosec = 0;
  msg.armed = false;
  EXPECT_TRUE(cache_.update_vehicle_state(msg));
  EXPECT_TRUE(cache_.has_valid_vehicle_state());
}

TEST_F(TelemetryCacheTest, VehicleStateTimestampRegressionRejected)
{
  drone_interfaces::msg::VehicleState msg1;
  msg1.header.stamp.sec = 1000;
  msg1.header.stamp.nanosec = 0;

  drone_interfaces::msg::VehicleState msg2;
  msg2.header.stamp.sec = 100;  // 900 seconds earlier — regression
  msg2.header.stamp.nanosec = 0;

  EXPECT_TRUE(cache_.update_vehicle_state(msg1));
  EXPECT_FALSE(cache_.update_vehicle_state(msg2));
}

// ── Staleness tests ──

TEST_F(TelemetryCacheTest, StalenessReturnsInfinityBeforeAnyData)
{
  double s = cache_.seconds_since_last_imu();
  EXPECT_TRUE(std::isinf(s));
}

TEST_F(TelemetryCacheTest, StalenessReturnsFiniteAfterValidData)
{
  cache_.update_imu(make_valid_imu());
  double s = cache_.seconds_since_last_imu();
  EXPECT_TRUE(std::isfinite(s));
  EXPECT_GE(s, 0.0);
}
