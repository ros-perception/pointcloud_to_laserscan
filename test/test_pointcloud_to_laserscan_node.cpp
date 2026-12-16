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
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pointcloud_to_laserscan/pointcloud_to_laserscan_node.hpp"
#include "pointcloud_validation.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

using pointcloud_to_laserscan::checkPointCloud2;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{

constexpr char kSensorFrame[] = "sensor";
constexpr char kTargetFrame[] = "base_link";
constexpr std::chrono::seconds kTimeout{5};

PointField makeField(
  const std::string & name, uint32_t offset, uint8_t datatype = PointField::FLOAT32)
{
  PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = 1;
  return field;
}

PointCloud2 makeCloud(
  const std::vector<std::array<float, 3>> & points, int32_t stamp_sec = 1, uint32_t height = 1)
{
  PointCloud2 cloud;
  cloud.header.frame_id = kSensorFrame;
  cloud.header.stamp.sec = stamp_sec;
  cloud.height = height;
  cloud.width = height > 0 ? static_cast<uint32_t>(points.size() / height) : 0;
  cloud.fields = {makeField("x", 0), makeField("y", 4), makeField("z", 8)};
  cloud.is_bigendian = false;
  cloud.point_step = 16;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.data.resize(static_cast<size_t>(cloud.height) * cloud.row_step, 0);
  for (size_t i = 0; i < points.size(); ++i) {
    std::memcpy(&cloud.data[i * cloud.point_step], points[i].data(), sizeof(points[i]));
  }
  cloud.is_dense = true;
  return cloud;
}

// With angle_min=-1, angle_max=1, angle_increment=0.5, these points land in rays 0 and 2.
PointCloud2 makeValidCloud(int32_t stamp_sec)
{
  return makeCloud({{1.0f, -1.0f, 0.0f}, {2.0f, 0.0f, 0.0f}}, stamp_sec);
}

void expectScanOfValidCloud(const LaserScan & scan, const std::string & frame_id)
{
  EXPECT_EQ(scan.header.frame_id, frame_id);
  ASSERT_EQ(scan.ranges.size(), 4u);
  EXPECT_FLOAT_EQ(scan.ranges[0], std::sqrt(2.0f));
  EXPECT_TRUE(std::isinf(scan.ranges[1]));
  EXPECT_FLOAT_EQ(scan.ranges[2], 2.0f);
  EXPECT_TRUE(std::isinf(scan.ranges[3]));
}

PointCloud2 makeIssue115CaseA()
{
  PointCloud2 cloud = makeCloud(std::vector<std::array<float, 3>>(16), 2, 4);
  cloud.data.resize(219);
  return cloud;
}

PointCloud2 makeIssue115CaseB()
{
  PointCloud2 cloud = makeCloud({{1.0f, 0.0f, 0.0f}}, 2);
  cloud.point_step = 1;
  return cloud;
}

struct InvalidCloudCase
{
  const char * name;
  std::function<PointCloud2()> build;
  bool will_transform;
  const char * expected_substring;
};

}  // namespace

TEST(PointCloudValidationTest, accepts_unorganized_organized_and_empty_clouds)
{
  EXPECT_EQ(checkPointCloud2(makeValidCloud(1), false), "");

  // Organized 2x2 tightly packed cloud.
  const PointCloud2 organized = makeCloud(
    {{1.0f, -1.0f, 0.0f}, {2.0f, 0.0f, 0.0f}, {3.0f, 0.0f, 0.0f}, {4.0f, -4.0f, 0.0f}}, 1, 2);
  EXPECT_EQ(checkPointCloud2(organized, false), "");

  // Valid empty clouds (width == 0 or height == 0).
  EXPECT_EQ(checkPointCloud2(makeCloud({}, 1, 1), false), "");
  EXPECT_EQ(checkPointCloud2(makeCloud({}, 1, 0), true), "");

  // Incomplete normals are ignored when no TF transform will run.
  PointCloud2 unrotated_normals = makeValidCloud(1);
  unrotated_normals.fields.push_back(makeField("normal_x", 12));
  EXPECT_EQ(checkPointCloud2(unrotated_normals, false), "");
}

class PointCloudValidationRejectionTest : public ::testing::TestWithParam<InvalidCloudCase> {};

TEST_P(PointCloudValidationRejectionTest, rejects_malformed_cloud)
{
  const auto & param = GetParam();
  const std::string error = checkPointCloud2(param.build(), param.will_transform);
  EXPECT_FALSE(error.empty()) << param.name;
  EXPECT_NE(error.find(param.expected_substring), std::string::npos)
    << param.name << ": got '" << error << "'";
}

INSTANTIATE_TEST_SUITE_P(
  MalformedPointClouds,
  PointCloudValidationRejectionTest,
  ::testing::Values(
    InvalidCloudCase{"issue_115_case_a_short_data", makeIssue115CaseA, false, "data size"},
    InvalidCloudCase{"issue_115_case_b_offset_past_step", makeIssue115CaseB, false, "row_step"},
    InvalidCloudCase{
  "field_offset_past_point_step_valid_sizes",
  []() {
    PointCloud2 cloud = makeCloud({{1.0f, 0.0f, 0.0f}});
    cloud.point_step = 8;
    cloud.row_step = 8;
    cloud.data.resize(8);
    return cloud;
  },
  false, "does not fit in point_step"},
    InvalidCloudCase{
  "zero_point_step",
  []() {
    PointCloud2 cloud = makeValidCloud(1);
    cloud.point_step = 0;
    return cloud;
  },
  false, "point_step is 0"},
    InvalidCloudCase{
  "uint32_offset_overflow",
  []() {
    PointCloud2 cloud = makeValidCloud(1);
    cloud.fields[2].offset = std::numeric_limits<uint32_t>::max();
    return cloud;
  },
  false, "does not fit in point_step"},
    InvalidCloudCase{
  "row_step_smaller_than_row",
  []() {
    PointCloud2 cloud = makeValidCloud(1);
    cloud.row_step = 16;
    cloud.data.resize(16);
    return cloud;
  },
  false, "row_step"},
    InvalidCloudCase{
  "padded_row_multiple_of_point_step",
  []() {
    PointCloud2 cloud = makeCloud({{1.0f, 0.0f, 0.0f}});
    cloud.row_step = 32;
    cloud.data.resize(32);
    return cloud;
  },
  false, "padded rows"},
    InvalidCloudCase{
  "padded_row_non_multiple_of_point_step",
  []() {
    PointCloud2 cloud = makeCloud({{1.0f, 0.0f, 0.0f}});
    cloud.row_step = 17;
    cloud.data.resize(17);
    return cloud;
  },
  false, "padded rows"},
    InvalidCloudCase{
  "missing_row",
  []() {
    PointCloud2 cloud = makeCloud({{1.0f, 0.0f, 0.0f}});
    cloud.height = 2;
    return cloud;
  },
  false, "data size"},
    InvalidCloudCase{
  "height_zero_with_non_empty_data",
  []() {
    PointCloud2 cloud = makeCloud({{1.0f, 0.0f, 0.0f}});
    cloud.height = 0;
    return cloud;
  },
  false, "data size"},
    InvalidCloudCase{
  "missing_z_field",
  []() {
    PointCloud2 cloud = makeValidCloud(1);
    cloud.fields.pop_back();
    return cloud;
  },
  false, "missing field 'z'"},
    InvalidCloudCase{
  "non_float32_z_field",
  []() {
    PointCloud2 cloud = makeValidCloud(1);
    cloud.fields[2].datatype = PointField::FLOAT64;
    return cloud;
  },
  false, "FLOAT32"},
    InvalidCloudCase{
  "zero_count_field",
  []() {
    PointCloud2 cloud = makeValidCloud(1);
    cloud.fields[2].count = 0;
    return cloud;
  },
  false, "FLOAT32"},
    InvalidCloudCase{
  "incomplete_normals_when_transforming",
  []() {
    PointCloud2 cloud = makeValidCloud(1);
    cloud.fields.push_back(makeField("normal_x", 12));
    return cloud;
  },
  true, "missing field 'normal_y'"}));

class TestPointCloudToLaserScanNode : public ::testing::Test
{
protected:
  void SetUp() override {rclcpp::init(0, nullptr);}

  void TearDown() override
  {
    if (executor_) {
      executor_->cancel();
    }
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    executor_.reset();
    tf_static_pub_.reset();
    scan_sub_.reset();
    cloud_pub_.reset();
    test_node_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  void startNodes(const std::string & target_frame = "")
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
    {
      {"target_frame", target_frame},
      {"min_height", -1.0},
      {"max_height", 1.0},
      {"angle_min", -1.0},
      {"angle_max", 1.0},
      {"angle_increment", 0.5},
    });
    node_ = std::make_shared<pointcloud_to_laserscan::PointCloudToLaserScanNode>(options);
    test_node_ = std::make_shared<rclcpp::Node>("test_pointcloud_to_laserscan");
    cloud_pub_ = test_node_->create_publisher<PointCloud2>("cloud_in", rclcpp::SensorDataQoS());
    scan_sub_ = test_node_->create_subscription<LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](LaserScan::ConstSharedPtr scan) {
        std::lock_guard<std::mutex> lock(mutex_);
        scans_.push_back(*scan);
        scan_received_.notify_all();
      });

    if (!target_frame.empty()) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.frame_id = target_frame;
      transform.child_frame_id = kSensorFrame;
      transform.transform.rotation.w = 1.0;
      tf2_msgs::msg::TFMessage transforms;
      transforms.transforms.push_back(transform);
      tf_static_pub_ = test_node_->create_publisher<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(1).transient_local());
      tf_static_pub_->publish(transforms);
    }

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(test_node_);
    spin_thread_ = std::thread([this]() {executor_->spin();});
  }

  ::testing::AssertionResult publishUntilScanned(const PointCloud2 & cloud)
  {
    const int32_t stamp_sec = cloud.header.stamp.sec;
    const auto deadline = std::chrono::steady_clock::now() + kTimeout;
    std::unique_lock<std::mutex> lock(mutex_);
    while (std::chrono::steady_clock::now() < deadline) {
      lock.unlock();
      cloud_pub_->publish(cloud);
      lock.lock();
      const bool scanned = scan_received_.wait_for(
        lock, std::chrono::milliseconds(100), [this, stamp_sec]() {
          return findScan(stamp_sec) != nullptr;
        });
      if (scanned) {
        return ::testing::AssertionSuccess();
      }
    }
    return ::testing::AssertionFailure() << "no scan for stamp " << stamp_sec;
  }

  const LaserScan * findScan(int32_t stamp_sec) const
  {
    for (const auto & scan : scans_) {
      if (scan.header.stamp.sec == stamp_sec) {
        return &scan;
      }
    }
    return nullptr;
  }

  std::shared_ptr<pointcloud_to_laserscan::PointCloudToLaserScanNode> node_;
  std::shared_ptr<rclcpp::Node> test_node_;
  rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::mutex mutex_;
  std::condition_variable scan_received_;
  std::vector<LaserScan> scans_;
};

TEST_F(TestPointCloudToLaserScanNode, converts_unorganized_and_organized_clouds)
{
  startNodes();
  ASSERT_TRUE(publishUntilScanned(makeValidCloud(1)));
  {
    std::lock_guard<std::mutex> lock(mutex_);
    expectScanOfValidCloud(*findScan(1), kSensorFrame);
  }

  // Organized 2x2 cloud: closer points in each ray win.
  const PointCloud2 organized = makeCloud(
    {{1.0f, -1.0f, 0.0f}, {3.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f}, {4.0f, -4.0f, 0.0f}}, 2, 2);
  ASSERT_TRUE(publishUntilScanned(organized));
  {
    std::lock_guard<std::mutex> lock(mutex_);
    expectScanOfValidCloud(*findScan(2), kSensorFrame);
  }
}

TEST_F(TestPointCloudToLaserScanNode, publishes_empty_scan_for_empty_cloud)
{
  startNodes();
  ASSERT_TRUE(publishUntilScanned(makeCloud({}, 1, 1)));
  std::lock_guard<std::mutex> lock(mutex_);
  const LaserScan * scan = findScan(1);
  ASSERT_NE(scan, nullptr);
  ASSERT_EQ(scan->ranges.size(), 4u);
  for (float range : scan->ranges) {
    EXPECT_TRUE(std::isinf(range));
  }
}

TEST_F(TestPointCloudToLaserScanNode, survives_malformed_clouds_and_keeps_converting)
{
  startNodes();
  ASSERT_TRUE(publishUntilScanned(makeValidCloud(1)));
  cloud_pub_->publish(makeIssue115CaseA());
  cloud_pub_->publish(makeIssue115CaseB());
  ASSERT_TRUE(publishUntilScanned(makeValidCloud(3)));
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ(findScan(2), nullptr);
  expectScanOfValidCloud(*findScan(3), kSensorFrame);
}

TEST_F(TestPointCloudToLaserScanNode, transforms_valid_cloud_and_survives_malformed_input)
{
  startNodes(kTargetFrame);
  ASSERT_TRUE(publishUntilScanned(makeValidCloud(1)));
  PointCloud2 bad_normals = makeValidCloud(2);
  bad_normals.fields.push_back(makeField("normal_x", 12));
  cloud_pub_->publish(makeIssue115CaseA());
  cloud_pub_->publish(bad_normals);
  ASSERT_TRUE(publishUntilScanned(makeValidCloud(3)));
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ(findScan(2), nullptr);
  expectScanOfValidCloud(*findScan(3), kTargetFrame);
}
