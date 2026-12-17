/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, the pointcloud_to_laserscan contributors
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pointcloud_to_laserscan/pointcloud_to_laserscan_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

using namespace std::chrono_literals;

namespace
{

std::mutex g_log_mutex;
std::vector<std::string> g_warnings;

void capture_warnings(
  const rcutils_log_location_t *, int severity, const char *, rcutils_time_point_value_t,
  const char * format, va_list * args)
{
  if (severity != RCUTILS_LOG_SEVERITY_WARN) {
    return;
  }
  char buffer[1024];
  va_list args_copy;
  va_copy(args_copy, *args);
  vsnprintf(buffer, sizeof(buffer), format, args_copy);
  va_end(args_copy);
  std::lock_guard<std::mutex> lock(g_log_mutex);
  g_warnings.emplace_back(buffer);
}

sensor_msgs::msg::PointCloud2 make_cloud()
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "sensor";
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(1);
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  *x = 2.0f;
  *y = 0.0f;
  *z = 0.5f;
  return cloud;
}

// Run a node with target_frame base_link for the given time, publishing clouds in the frame
// sensor, and return the number of scans received.
size_t run(bool publish_transform, std::chrono::milliseconds duration)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {rclcpp::Parameter("target_frame", "base_link"), rclcpp::Parameter("queue_size", 50)});
  auto node = std::make_shared<pointcloud_to_laserscan::PointCloudToLaserScanNode>(options);
  auto helper = std::make_shared<rclcpp::Node>("test_helper");

  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster;
  if (publish_transform) {
    broadcaster = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*helper);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "base_link";
    transform.child_frame_id = "sensor";
    transform.transform.rotation.w = 1.0;
    broadcaster->sendTransform(transform);
  }

  size_t scans = 0;
  auto sub = helper->create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::SensorDataQoS(),
    [&scans](sensor_msgs::msg::LaserScan::SharedPtr) {++scans;});
  auto pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(
    "cloud_in", rclcpp::SensorDataQoS());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(helper);
  const auto deadline = std::chrono::steady_clock::now() + duration;
  while (std::chrono::steady_clock::now() < deadline) {
    auto msg = make_cloud();
    msg.header.stamp = helper->now();
    pub->publish(msg);
    executor.spin_all(100ms);
    std::this_thread::sleep_for(100ms);
  }
  return scans;
}

bool warned_about_transform()
{
  std::lock_guard<std::mutex> lock(g_log_mutex);
  for (const auto & warning : g_warnings) {
    if (warning.find("'sensor'") != std::string::npos &&
      warning.find("'base_link'") != std::string::npos)
    {
      return true;
    }
  }
  return false;
}

}  // namespace

class TestPointCloudToLaserScanNode : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    previous_handler_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(capture_warnings);
    std::lock_guard<std::mutex> lock(g_log_mutex);
    g_warnings.clear();
  }

  void TearDown() override
  {
    rcutils_logging_set_output_handler(previous_handler_);
    rclcpp::shutdown();
  }

  rcutils_logging_output_handler_t previous_handler_;
};

// A missing transform to target_frame is reported as a warning while the clouds wait, before the
// queue of the message filter is full.
TEST_F(TestPointCloudToLaserScanNode, missing_transform_is_reported)
{
  EXPECT_EQ(run(false, 3s), 0u);
  EXPECT_TRUE(warned_about_transform()) << "no warning about the missing transform";
}

// With the transform available, scans are published and nothing is reported.
TEST_F(TestPointCloudToLaserScanNode, available_transform_is_not_reported)
{
  EXPECT_GT(run(true, 3s), 0u);
  EXPECT_FALSE(warned_about_transform());
}
