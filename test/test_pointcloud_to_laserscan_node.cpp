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
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "pointcloud_to_laserscan/pointcloud_to_laserscan_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

using namespace std::chrono_literals;

namespace
{

sensor_msgs::msg::PointCloud2 make_cloud(const std::vector<std::array<float, 3>> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "sensor";
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  for (const auto & point : points) {
    *x = point[0];
    *y = point[1];
    *z = point[2];
    ++x;
    ++y;
    ++z;
  }
  return cloud;
}

// Run the node with the given parameters and return the scan made from the cloud.
sensor_msgs::msg::LaserScan::SharedPtr convert(
  const std::vector<rclcpp::Parameter> & parameters,
  const sensor_msgs::msg::PointCloud2 & cloud)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(parameters);
  auto node = std::make_shared<pointcloud_to_laserscan::PointCloudToLaserScanNode>(options);
  auto helper = std::make_shared<rclcpp::Node>("test_helper");

  sensor_msgs::msg::LaserScan::SharedPtr scan;
  auto sub = helper->create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::SensorDataQoS(),
    [&scan](sensor_msgs::msg::LaserScan::SharedPtr msg) {scan = msg;});
  auto pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(
    "cloud_in", rclcpp::SensorDataQoS());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(helper);
  // The node only subscribes to the cloud once the scan has a subscriber, so keep publishing.
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (!scan && std::chrono::steady_clock::now() < deadline) {
    auto msg = cloud;
    msg.header.stamp = helper->now();
    pub->publish(msg);
    executor.spin_all(100ms);
    std::this_thread::sleep_for(50ms);
  }
  return scan;
}

}  // namespace

class TestPointCloudToLaserScanNode : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
  }

  void TearDown() override
  {
    rclcpp::shutdown();
  }
};

// With use_inf false, rays with no point are set above range_max, even when range_max is so large
// that adding inf_epsilon to it in a float gives range_max again (the default).
TEST_F(TestPointCloudToLaserScanNode, no_return_is_above_default_range_max)
{
  auto scan = convert(
    {rclcpp::Parameter("use_inf", false)}, make_cloud({{2.0f, 0.0f, 0.5f}}));
  ASSERT_NE(scan, nullptr) << "no scan received";
  size_t hits = 0;
  for (float range : scan->ranges) {
    if (range <= scan->range_max) {
      ++hits;
    } else {
      EXPECT_FALSE(std::isinf(range));
    }
  }
  EXPECT_EQ(hits, 1u) << "only the ray with the point should be within range_max";
}

// When range_max + inf_epsilon fits in a float, it is used as it is.
TEST_F(TestPointCloudToLaserScanNode, no_return_is_range_max_plus_inf_epsilon)
{
  auto scan = convert(
    {rclcpp::Parameter("use_inf", false), rclcpp::Parameter("range_max", 4.0),
      rclcpp::Parameter("inf_epsilon", 0.5)},
    make_cloud({{2.0f, 0.0f, 0.5f}}));
  ASSERT_NE(scan, nullptr) << "no scan received";
  size_t no_return = 0;
  for (float range : scan->ranges) {
    if (range != 2.0f) {
      EXPECT_FLOAT_EQ(range, 4.5f);
      ++no_return;
    }
  }
  EXPECT_EQ(no_return, scan->ranges.size() - 1);
}
