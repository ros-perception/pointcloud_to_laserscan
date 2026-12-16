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

#ifndef POINTCLOUD_VALIDATION_HPP_
#define POINTCLOUD_VALIDATION_HPP_

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include "pointcloud_to_laserscan/visibility_control.h"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace pointcloud_to_laserscan
{

// Returns an empty string if PointCloud2 iterators can read the named FLOAT32 field within every
// point of the cloud, or else describes what is wrong with the field.
POINTCLOUD_TO_LASERSCAN_LOCAL
inline std::string checkFloat32Field(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::string & field_name)
{
  // Like PointCloud2ConstIterator, inspect the first field with this name.
  const auto field = std::find_if(
    cloud.fields.begin(), cloud.fields.end(),
    [&field_name](const sensor_msgs::msg::PointField & f) {return f.name == field_name;});
  if (field == cloud.fields.end()) {
    return "missing field '" + field_name + "'";
  }
  if (field->datatype != sensor_msgs::msg::PointField::FLOAT32 || field->count == 0) {
    return "field '" + field_name + "' does not hold a FLOAT32 value";
  }
  // Widen before adding so an offset near UINT32_MAX cannot wrap around.
  if (static_cast<uint64_t>(field->offset) + sizeof(float) > cloud.point_step) {
    return "field '" + field_name + "' at offset " + std::to_string(field->offset) +
           " does not fit in point_step " + std::to_string(cloud.point_step);
  }
  return "";
}

// Validates that a PointCloud2 layout is safe for sensor_msgs::PointCloud2ConstIterator and
// tf2_sensor_msgs::doTransform. Both step linearly across cloud.data by point_step without
// skipping per-row padding, so only tightly packed rows (row_step == width * point_step when
// height > 0) and exact buffer size (data.size() == height * row_step) are accepted.
POINTCLOUD_TO_LASERSCAN_LOCAL
inline std::string checkPointCloud2(
  const sensor_msgs::msg::PointCloud2 & cloud, bool will_transform)
{
  if (cloud.point_step == 0) {
    return "point_step is 0";
  }
  // Widen products so malformed 32-bit dimensions cannot wrap around.
  if (cloud.height > 0) {
    const uint64_t row_size = static_cast<uint64_t>(cloud.width) * cloud.point_step;
    if (row_size != cloud.row_step) {
      return "row_step " + std::to_string(cloud.row_step) +
             " does not match width * point_step " + std::to_string(row_size) +
             " (padded rows are not supported)";
    }
  }
  const uint64_t data_size = static_cast<uint64_t>(cloud.height) * cloud.row_step;
  if (data_size != cloud.data.size()) {
    return "data size " + std::to_string(cloud.data.size()) +
           " does not match height * row_step " + std::to_string(data_size);
  }

  std::vector<std::string> field_names{"x", "y", "z"};
  // tf2_sensor_msgs also iterates normal_x, normal_y and normal_z whenever normal_x is present.
  const bool has_normals = std::any_of(
    cloud.fields.begin(), cloud.fields.end(),
    [](const sensor_msgs::msg::PointField & f) {return f.name == "normal_x";});
  if (will_transform && has_normals) {
    field_names.insert(field_names.end(), {"normal_x", "normal_y", "normal_z"});
  }
  for (const auto & field_name : field_names) {
    const std::string error = checkFloat32Field(cloud, field_name);
    if (!error.empty()) {
      return error;
    }
  }
  return "";
}

}  // namespace pointcloud_to_laserscan

#endif  // POINTCLOUD_VALIDATION_HPP_
