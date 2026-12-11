# ROS 2 pointcloud <-> laserscan converters

This is a ROS 2 package that provides components to convert `sensor_msgs/msg/PointCloud2` messages to `sensor_msgs/msg/LaserScan` messages and back.
It is essentially a port of the original ROS 1 package.

## pointcloud\_to\_laserscan::PointCloudToLaserScanNode

This ROS 2 component projects `sensor_msgs/msg/PointCloud2` messages into `sensor_msgs/msg/LaserScan` messages.

### Published Topics

* `scan` (`sensor_msgs/msg/LaserScan`) - The output laser scan.

### Subscribed Topics

* `cloud_in` (`sensor_msgs/msg/PointCloud2`) - The input point cloud. No input will be processed if there isn't at least one subscriber to the `scan` topic.

### Parameters

* `min_height` (double, default: 2.2e-308) - The minimum height to sample in the point cloud in meters.
* `max_height` (double, default: 1.8e+308) - The maximum height to sample in the point cloud in meters.
* `angle_min` (double, default: -π) - The minimum scan angle in radians.
* `angle_max` (double, default: π) - The maximum scan angle in radians.
* `angle_increment` (double, default: π/180) - Resolution of laser scan in radians per ray.
* `queue_size` (double, default: detected number of cores) - Input point cloud queue size.
* `scan_time` (double, default: 1.0/30.0) - The scan rate in seconds. Only used to populate the scan_time field of the output laser scan message.
* `range_min` (double, default: 0.0) - The minimum ranges to return in meters.
* `range_max` (double, default: 1.8e+308) - The maximum ranges to return in meters.
* `target_frame` (str, default: none) - If provided, transform the pointcloud into this frame before converting to a laser scan. Otherwise, laser scan will be generated in the same frame as the input point cloud.
* `transform_tolerance` (double, default: 0.01) - Time tolerance for transform lookups. Only used if a `target_frame` is provided.
* `use_inf` (boolean, default: true) - If disabled, report infinite range (no obstacle) as range_max + 1. Otherwise report infinite range as +inf.

## pointcloud\_to\_laserscan::LaserScanToPointCloudNode

This ROS 2 component re-publishes `sensor_msgs/msg/LaserScan` messages as `sensor_msgs/msg/PointCloud2` messages.

### Published Topics

* `cloud` (`sensor_msgs/msg/PointCloud2`) - The output point cloud.

### Subscribed Topics

* `scan_in` (`sensor_msgs/msg/LaserScan`) - The input laser scan. No input will be processed if there isn't at least one subscriber to the `cloud` topic.

### Parameters

* `queue_size` (double, default: detected number of cores) - Input laser scan queue size.
* `target_frame` (str, default: none) - If provided, transform the laser scan into this frame before converting to a pointcloud. Otherwise, pointcloud will be generated in the same frame as the input laser scan.
* `transform_tolerance` (double, default: 0.01) - Time tolerance for transform lookups. Only used if a `target_frame` is provided.

If you're trying to create a virtual laserscan from your RGBD device,
and your sensor is forward-facing, you'll find
[depthimage_to_laserscan](https://index.ros.org/p/depthimage_to_laserscan)
will be much more straightforward and efficient since it operates on
image data instead of bulky pointclouds. However, if your sensor is
angled, or you have some other esoteric use case, you may find this node
to be very helpful!

Please check the for common problems, or open an
[issue](https://github.com/ros-perception/pointcloud_to_laserscan/issues)
if still unsolved.

## Node

### pointcloud_to_laserscan_node

`pointcloud_to_laserscan_node` takes a point cloud and generates a 2D
laser scan based on the provided parameters.

#### Subscribed Topics

- `cloud_in`
  ([sensor_msgs/msg/PointCloud2](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/PointCloud2.html)):
  The input point cloud.

#### Published Topics

- `scan`
  ([sensor_msgs/msg/LaserScan](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/LaserScan.html)):
  The output laser scan.

#### Parameters

- `~min_height` (`double`, default: `0.0`): The minimum height to sample
  in the point cloud in meters.
- `~max_height` (`double`, default: `1.0`): The maximum height to sample
  in the point cloud in meters.
- `~angle_min` (`double`, default: `-&pi;/2`): The minimum scan angle in
  radians.
- `~angle_max` (`double`, default: `&pi;/2`): The maximum scan angle in
  radians.
- `~angle_increment` (`double`, default: `&pi;/360`): Resolution of
  laser scan in radians per ray.
- `~scan_time` (`double`, default: `1.0/30.0`): The scan rate in
  seconds.
- `~range_min` (`double`, default: `0.45`): The minimum ranges to return
  in meters.
- `~range_max` (`double`, default: `4.0`): The maximum ranges to return
  in meters.
- `~target_frame` (`str`, default: `none`): If provided, transform the
  pointcloud into this frame before converting to a laser scan.
  Otherwise, laser scan will be generated in the same frame as the input
  point cloud.
- `~concurrency_level` (`int`, default: `1`): Number of threads to use
  for processing pointclouds. If 0, automatically detect number of cores
  and use the equivalent number of threads. Input queue size for
  pointclouds is tied to this parameter. In nodelet form, number of
  threads is capped by the nodelet manager configuration.
- `~use_inf` (`boolean`, default: `true`): If disabled, report infinite
  range (no obstacle) as `range_max + 1`. Otherwise report infinite
  range as `+inf`. Associated with the `inf_is_valid` parameter for
  [costmap_2d](https://index.ros.org/p/costmap_2d) obstacle layers.

## Nodelet

Same API as node, available as
`pointcloud_to_laserscan/pointcloud_to_laserscan_nodelet`.
