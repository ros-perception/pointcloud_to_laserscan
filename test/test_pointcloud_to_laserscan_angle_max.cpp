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
#include <memory>
#include <stdexcept>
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

}  // namespace

class TestPointCloudToLaserScanAngleMax : public ::testing::Test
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

TEST_F(TestPointCloudToLaserScanAngleMax, PointAtAngleMaxGoesToLastRay)
{
  // atan2(0, -2) is +pi, which is the default angle_max: the point is one past the last ray.
  auto node = std::make_shared<pointcloud_to_laserscan::PointCloudToLaserScanNode>(
    rclcpp::NodeOptions());
  auto helper = std::make_shared<rclcpp::Node>("test_helper");

  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  auto sub = helper->create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::SensorDataQoS(),
    [&scan](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {scan = msg;});
  auto pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(
    "cloud_in", rclcpp::SensorDataQoS());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(helper);
  // The node only subscribes to the cloud once the scan has a subscriber, so keep publishing.
  const auto cloud = make_cloud({{-2.0f, 0.0f, 0.5f}});
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (!scan && std::chrono::steady_clock::now() < deadline) {
    auto msg = cloud;
    msg.header.stamp = helper->now();
    pub->publish(msg);
    executor.spin_all(100ms);
    std::this_thread::sleep_for(50ms);
  }

  ASSERT_TRUE(scan);
  ASSERT_EQ(scan->ranges.size(), 360u);
  EXPECT_FLOAT_EQ(scan->ranges.back(), 2.0f);
}

TEST_F(TestPointCloudToLaserScanAngleMax, InvalidAngleParametersAreRejected)
{
  auto make_node = [](const std::vector<rclcpp::Parameter> & parameters) {
      rclcpp::NodeOptions options;
      options.parameter_overrides(parameters);
      return std::make_shared<pointcloud_to_laserscan::PointCloudToLaserScanNode>(options);
    };
  EXPECT_THROW(make_node({{"angle_increment", 0.0}}), std::invalid_argument);
  EXPECT_THROW(make_node({{"angle_increment", -0.01}}), std::invalid_argument);
  EXPECT_THROW(make_node({{"angle_min", 1.0}, {"angle_max", -1.0}}), std::invalid_argument);
  EXPECT_NO_THROW(make_node({}));
}
