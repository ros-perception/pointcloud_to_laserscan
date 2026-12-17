Tutorials
=========

The tutorials use ``shape_cloud_publisher.py`` and ``scan_summary.py`` from
:doc:`getting_started`.
Unless a tutorial says otherwise, start the publisher in terminal 1:

.. code-block:: bash

   python3 shape_cloud_publisher.py

Then start the converter in terminal 2 and run ``python3 scan_summary.py`` in terminal 3.
``scan_summary.py`` needs ``matplotlib`` only when it is given a file name.

Choosing the height band
------------------------

Only the points whose ``z`` is between ``min_height`` and ``max_height`` are used.
The heights are measured in the frame of the scan: the frame of the cloud, or ``target_frame``
when it is set (see `Scanning in another frame`_).
Use the band to drop the floor and anything above the robot, and keep the obstacles it can hit.

.. image:: images/height_band.png
   :alt: Side view of the tutorial cloud with the height band between 0.05 and 1.5 m

``max_height`` has no limit by default, so the ceiling of the tutorial cloud shows up in the scan
unless it is set.

``min_height`` defaults to ``2.2e-308``, the smallest positive ``double``, not to "no limit".
With the default value, every point at ``z = 0`` or below is dropped.
To see it, this publisher sends the points given on the command line.
Save it as ``points_pub.py``:

.. code-block:: python

   """Publish fixed points, given as 'x,y,z;x,y,z;...', on the topic cloud in the sensor frame."""

   import sys

   import rclpy
   from rclpy.executors import ExternalShutdownException
   from rclpy.qos import qos_profile_sensor_data
   from sensor_msgs.msg import PointCloud2
   from sensor_msgs_py import point_cloud2
   from std_msgs.msg import Header


   def main():
       points = [tuple(float(v) for v in p.split(',')) for p in sys.argv[1].split(';')]
       rclpy.init()
       node = rclpy.create_node('points_pub')
       publisher = node.create_publisher(PointCloud2, 'cloud', qos_profile_sensor_data)

       def publish():
           header = Header(stamp=node.get_clock().now().to_msg(), frame_id='sensor')
           publisher.publish(point_cloud2.create_cloud_xyz32(header, points))

       node.create_timer(0.5, publish)
       try:
           rclpy.spin(node)
       except (KeyboardInterrupt, ExternalShutdownException):
           pass


   if __name__ == '__main__':
       main()

and this script prints the rays that have a range.
Save it as ``hits.py``:

.. code-block:: python

   """Print the rays of one scan that have a range, as {ray: range}."""

   import math

   import rclpy
   from rclpy.qos import qos_profile_sensor_data
   from sensor_msgs.msg import LaserScan


   def main():
       rclpy.init()
       node = rclpy.create_node('hits')
       got = []
       node.create_subscription(LaserScan, 'scan', got.append, qos_profile_sensor_data)
       while not got:
           rclpy.spin_once(node, timeout_sec=1.0)
       scan = got[0]
       hits = {i: round(r, 3) for i, r in enumerate(scan.ranges)
               if math.isfinite(r) and r <= scan.range_max}
       print(f'{len(scan.ranges)} rays, with a range: {hits}')
       rclpy.shutdown()


   if __name__ == '__main__':
       main()

Terminal 1, three points 2 m away, at ``z = 0`` (ahead), ``z = 0.01`` (on the left) and
``z = -0.01`` (on the right):

.. code-block:: bash

   python3 points_pub.py '2,0,0;0,2,0.01;0,-2,-0.01'

Terminal 2, the converter with the default height band:

.. code-block:: bash

   ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args -r cloud_in:=cloud

Terminal 3:

.. code-block:: bash

   python3 hits.py

Only the point at ``z = 0.01`` (ray 270, at 90 degrees) is in the scan:

.. code-block:: text

   360 rays, with a range: {270: 2.0}

With ``-p min_height:=-0.05`` added to the converter, all three are:

.. code-block:: text

   360 rays, with a range: {90: 2.0, 180: 2.0, 270: 2.0}

Always set ``min_height`` explicitly if your obstacles can be at or below ``z = 0`` in the frame
of the scan.

Angles and resolution
---------------------

``angle_min`` and ``angle_max`` set the part of the turn that is scanned, in radians, measured
counter-clockwise from the ``x`` axis.
``angle_increment`` is the width of each ray.
The scan has ``ceil((angle_max - angle_min) / angle_increment)`` rays, and each one stores the
closest point that falls inside it:

.. image:: images/projection.png
   :alt: Top view with wide rays and the closest point of each ray

For example, from -0.5 to 1.2 rad in steps of 0.05 rad:

.. code-block:: bash

   ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
     -r cloud_in:=cloud -p min_height:=0.1 -p max_height:=1.5 \
     -p angle_min:=-0.5 -p angle_max:=1.2 -p angle_increment:=0.05

.. code-block:: text

   frame_id: sensor, 34 rays, angle_min=-0.5000, angle_max=1.2000, angle_increment=0.0500
     rays    0-  19 (  -28.6 to    25.8 deg): ranges 2.00 to 2.22 m
     rays   20-  25 (   28.6 to    43.0 deg): no return (inf)
     rays   26-  32 (   45.8 to    63.0 deg): ranges 1.12 to 1.33 m
     rays   33-  33 (   65.9 to    65.9 deg): no return (inf)

A ray only has a range if at least one point falls inside it.
If ``angle_increment`` is finer than the angle between neighboring points, many rays stay empty.
The tutorial wall has a point every centimeter, which is about 0.005 rad seen from 2 m away.
With ``angle_increment`` set to 0.002, between -0.5 and 0.5 rad:

.. code-block:: text

   frame_id: sensor, 500 rays, angle_min=-0.5000, angle_max=0.5000, angle_increment=0.0020
     201 rays with a return, 299 without

Only 201 of the 500 rays have a range: one per column of the wall.
With 0.0087 (half a degree), every ray that sees the wall gets a range, and the 8 empty rays are
the ones beyond the ends of the wall:

.. code-block:: text

   frame_id: sensor, 115 rays, angle_min=-0.5000, angle_max=0.5000, angle_increment=0.0087
     107 rays with a return, 8 without

Choose an ``angle_increment`` a bit coarser than the angular spacing of your cloud at the
distances you care about.

``scan_time`` is only copied into the ``scan_time`` field of the message; it does not change how
often the node publishes.
The node publishes one scan for each point cloud it receives.

Range limits and empty rays
---------------------------

Points closer than ``range_min`` or farther than ``range_max``, measured in the ``x``-``y``
plane, are dropped.
With ``range_min`` set to 1.5 and ``range_max`` to 2.1, the box (closer than 1.5 m) and the ends
of the wall (farther than 2.1 m) disappear:

.. code-block:: bash

   ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
     -r cloud_in:=cloud -p min_height:=0.1 -p max_height:=1.5 \
     -p range_min:=1.5 -p range_max:=2.1

.. code-block:: text

   frame_id: sensor, 360 rays, angle_min=-3.1416, angle_max=3.1416, angle_increment=0.0175
     rays    0- 161 ( -180.0 to   -19.0 deg): no return (inf)
     rays  162- 197 (  -18.0 to    17.0 deg): ranges 2.00 to 2.09 m
     rays  198- 359 (   18.0 to   179.0 deg): no return (inf)

``range_min`` and ``range_max`` are also written into the scan message, so consumers know which
ranges are valid.

By default, rays with no point are set to ``+inf``.
Some consumers do not accept infinite ranges.
With ``use_inf`` set to ``false``, those rays are set to ``range_max + inf_epsilon`` instead, a
value just beyond ``range_max`` that means "nothing seen up to the maximum range":

.. code-block:: bash

   ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
     -r cloud_in:=cloud -p min_height:=0.1 -p max_height:=1.5 \
     -p range_max:=4.0 -p use_inf:=false

.. code-block:: text

   frame_id: sensor, 360 rays, angle_min=-3.1416, angle_max=3.1416, angle_increment=0.0175
     rays    0- 152 ( -180.0 to   -28.0 deg): no return (5)
     rays  153- 206 (  -27.0 to    26.0 deg): ranges 2.00 to 2.23 m
     rays  207- 227 (   27.0 to    47.0 deg): no return (5)
     rays  228- 243 (   48.0 to    63.0 deg): ranges 1.12 to 1.33 m
     rays  244- 359 (   64.0 to   179.0 deg): no return (5)

With ``-p inf_epsilon:=0.5`` added, the empty rays are set to 4.5:

.. code-block:: text

   frame_id: sensor, 360 rays, angle_min=-3.1416, angle_max=3.1416, angle_increment=0.0175
     rays    0- 152 ( -180.0 to   -28.0 deg): no return (4.5)
     rays  153- 206 (  -27.0 to    26.0 deg): ranges 2.00 to 2.23 m
     rays  207- 227 (   27.0 to    47.0 deg): no return (4.5)
     rays  228- 243 (   48.0 to    63.0 deg): ranges 1.12 to 1.33 m
     rays  244- 359 (   64.0 to   179.0 deg): no return (4.5)

Set ``range_max`` when you turn ``use_inf`` off.
Its default is the largest ``float``, and adding ``inf_epsilon`` to it gives the same number.

Whether infinite ranges are accepted depends on the consumer.
For example, the obstacle layer of the Nav2 costmap has an ``inf_is_valid`` option for its
observation sources.

Scanning in another frame
-------------------------

A sensor is usually mounted somewhere on the robot, and the scan is more useful in the frame of
the robot base, where the height band can be measured from the floor.
Set ``target_frame`` and the node transforms each cloud into that frame before projecting it.
The scan then uses ``target_frame`` as its ``frame_id``.

In this example the sensor is 0.2 m in front of ``base_link`` and 0.3 m above it.
The floor of the tutorial cloud is at ``z = 0`` in ``base_link``, so a band from 0.05 m to 1.5 m
drops it.

Terminal 2, the transform from ``base_link`` to ``sensor``:

.. code-block:: bash

   ros2 run tf2_ros static_transform_publisher --x 0.2 --z 0.3 \
     --frame-id base_link --child-frame-id sensor

.. code-block:: text

   [INFO] [1797462496.716891720] [static_transform_publisher_9uBCBp7Ef8243pCQ]: Spinning until stopped - publishing transform
   translation: ('0.200000', '0.000000', '0.300000')
   rotation: ('0.000000', '0.000000', '0.000000', '1.000000')
   from 'base_link' to 'sensor'

Terminal 3, the converter:

.. code-block:: bash

   ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
     -r cloud_in:=cloud -p target_frame:=base_link \
     -p min_height:=0.05 -p max_height:=1.5

Terminal 4:

.. code-block:: bash

   python3 scan_summary.py base_link.png

.. code-block:: text

   frame_id: base_link, 360 rays, angle_min=-3.1416, angle_max=3.1416, angle_increment=0.0175
     rays    0- 154 ( -180.0 to   -26.0 deg): no return (inf)
     rays  155- 204 (  -25.0 to    24.0 deg): ranges 2.20 to 2.41 m
     rays  205- 221 (   25.0 to    41.0 deg): no return (inf)
     rays  222- 235 (   42.0 to    55.0 deg): ranges 1.22 to 1.47 m
     rays  236- 359 (   56.0 to   179.0 deg): no return (inf)

The scan is in ``base_link``, and the wall is now 2.2 m away, because the sensor is 0.2 m in front
of ``base_link``.

.. image:: images/scan_base_link.png
   :alt: Scan in base_link with the wall at 2.2 m

The node waits until the transform for the time stamp of each cloud is available, using a tf2
message filter.
``transform_tolerance`` is the timeout, in seconds, of the transform itself.
If the transform never arrives, the clouds pile up in the queue of the message filter, which holds
``queue_size`` clouds (the number of CPU cores by default), and no scan is published.
When the transform is still missing one second after the first cloud, the node logs a warning
with the reason, and repeats it every 5 seconds.
Once the queue is full, the message filter also logs a message for each dropped cloud.
Without the static transform, on a machine with 20 cores:

.. code-block:: text

   [INFO] [1797498450.591083092] [pointcloud_to_laserscan]: Got a subscriber to laserscan, starting pointcloud subscriber
   [WARN] [1797498452.500002927] [pointcloud_to_laserscan]: No transform from 'sensor' to target_frame 'base_link', clouds are waiting for it: Invalid frame ID "base_link" passed to canTransform argument target_frame - frame does not exist
   [WARN] [1797498457.500111542] [pointcloud_to_laserscan]: No transform from 'sensor' to target_frame 'base_link', clouds are waiting for it: Invalid frame ID "base_link" passed to canTransform argument target_frame - frame does not exist
   [INFO] [1797498460.999912854] [pointcloud_to_laserscan]: Message Filter dropping message: frame 'sensor' at time 1797498450.999 for reason 'discarding message because the queue is full'

If the scan stays silent after you set ``target_frame``, check the transform from the frame of the
cloud to ``target_frame`` with ``ros2 run tf2_ros tf2_echo``.

When ``target_frame`` is set, the node also creates a tf2 listener, which shows up in
``ros2 node list`` as an extra node named ``transform_listener_impl_...``.

Back to a point cloud
---------------------

``laserscan_to_pointcloud_node`` converts a ``LaserScan`` into a flat ``PointCloud2`` with one
point per ray that has a valid range.
It subscribes to ``scan_in`` and publishes ``cloud``.

To chain both converters, keep terminals 1 and 2 of the first example running
(``-p min_height:=0.1 -p max_height:=1.5``), and in terminal 3 start:

.. code-block:: bash

   ros2 run pointcloud_to_laserscan laserscan_to_pointcloud_node --ros-args \
     -r scan_in:=scan -r cloud:=flat_cloud

In terminal 4:

.. code-block:: bash

   ros2 topic echo --once /flat_cloud --no-arr

The cloud is in the frame of the scan, and has 70 points (``width``):

.. code-block:: text

   header:
     stamp:
       sec: 1797462528
       nanosec: 839458777
     frame_id: sensor
   height: 1
   width: 70
   fields: '<sequence type: sensor_msgs/msg/PointField, length: 4>'
   is_bigendian: false
   point_step: 16
   row_step: 1120
   data: '<sequence type: uint8, length: 1120>'
   is_dense: false
   ---

That is the number of rays of the scan that have a range:

.. code-block:: bash

   python3 scan_summary.py --count

.. code-block:: text

   frame_id: sensor, 360 rays, angle_min=-3.1416, angle_max=3.1416, angle_increment=0.0175
     70 rays with a return, 290 without

The 4 fields of the cloud are ``x``, ``y``, ``z`` and ``index``, the number of the ray that
produced the point.
If the scan has intensities, there is also an ``intensity`` field.

``laserscan_to_pointcloud_node`` also has ``target_frame``, ``transform_tolerance`` and
``queue_size``, which work as in the other node.

Running as components
---------------------

Both nodes are components, so they can run in the same process as the driver that produces the
data, which avoids copying large point clouds between processes.

In a running container:

.. code-block:: bash

   ros2 run rclcpp_components component_container

load them from another terminal, with the same remappings and parameters as before:

.. code-block:: bash

   ros2 component load /ComponentManager pointcloud_to_laserscan \
     pointcloud_to_laserscan::PointCloudToLaserScanNode \
     -r cloud_in:=cloud -p min_height:=0.1 -p max_height:=1.5
   ros2 component load /ComponentManager pointcloud_to_laserscan \
     pointcloud_to_laserscan::LaserScanToPointCloudNode \
     -r scan_in:=scan -r cloud:=flat_cloud
   ros2 component list
   ros2 topic echo --once /flat_cloud --field width

.. code-block:: text

   Loaded component 1 into '/ComponentManager' container node as '/pointcloud_to_laserscan'
   Loaded component 2 into '/ComponentManager' container node as '/laserscan_to_pointcloud'
   /ComponentManager
     1  /pointcloud_to_laserscan
     2  /laserscan_to_pointcloud
   70
   ---

The same from a launch file, with intra-process communication enabled.
Save it as ``scan_pipeline.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch_ros.actions import ComposableNodeContainer
   from launch_ros.descriptions import ComposableNode


   def generate_launch_description():
       return LaunchDescription([
           ComposableNodeContainer(
               name='scan_container',
               namespace='',
               package='rclcpp_components',
               executable='component_container',
               composable_node_descriptions=[
                   ComposableNode(
                       package='pointcloud_to_laserscan',
                       plugin='pointcloud_to_laserscan::PointCloudToLaserScanNode',
                       name='pointcloud_to_laserscan',
                       remappings=[('cloud_in', 'cloud')],
                       parameters=[{'min_height': 0.1, 'max_height': 1.5}],
                       extra_arguments=[{'use_intra_process_comms': True}]),
                   ComposableNode(
                       package='pointcloud_to_laserscan',
                       plugin='pointcloud_to_laserscan::LaserScanToPointCloudNode',
                       name='laserscan_to_pointcloud',
                       remappings=[('scan_in', 'scan'), ('cloud', 'flat_cloud')],
                       extra_arguments=[{'use_intra_process_comms': True}]),
               ],
               output='screen',
           ),
       ])

.. code-block:: bash

   ros2 launch scan_pipeline.launch.py

.. code-block:: text

   [INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/pointcloud_to_laserscan' in container '/scan_container'
   [INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/laserscan_to_pointcloud' in container '/scan_container'

Subscribers inside the same process count too: the node starts its point cloud subscription when
another component subscribes to ``scan``.

QoS and lazy subscription
-------------------------

Both nodes publish and subscribe with the sensor data QoS profile: best effort, keeping the last
``queue_size`` messages for the subscription.
A subscriber that asks for reliable delivery does not match, and gets no data.
For example:

.. code-block:: bash

   ros2 topic echo --once /scan --qos-reliability reliable --no-arr

.. code-block:: text

   [WARN] [1797462550.751476537] [_ros2cli_907040]: New publisher discovered on topic '/scan', offering incompatible QoS. No messages will be received from it. Last incompatible policy: RELIABILITY

The node logs the same mismatch:

.. code-block:: text

   [WARN] [1797462550.745931304] [pointcloud_to_laserscan]: New subscription discovered on topic '/scan', requesting incompatible QoS. No messages will be sent to it. Last incompatible policy: RELIABILITY_QOS_POLICY

An incompatible subscriber does not count as a subscriber, so the node does not even subscribe to
the point cloud.
Use best effort for subscribers of ``scan`` and ``cloud``, for example in the topic settings of
RViz.

The input topic is only subscribed to while the output topic has at least one matching subscriber,
so an idle converter costs nothing.
The node checks for subscribers when the ROS graph changes, and at least every 100 ms.
