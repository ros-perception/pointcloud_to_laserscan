Getting started
===============

``pointcloud_to_laserscan`` turns a 3D point cloud into a 2D laser scan, so that tools made for
planar lasers (2D SLAM, costmaps, localization) can use a depth camera or a 3D lidar.
It also does the opposite: it turns a laser scan back into a point cloud.

The package has two nodes, each also available as a component:

- ``pointcloud_to_laserscan_node`` (``pointcloud_to_laserscan::PointCloudToLaserScanNode``)
  subscribes to ``cloud_in`` (``sensor_msgs/msg/PointCloud2``) and publishes ``scan``
  (``sensor_msgs/msg/LaserScan``).
- ``laserscan_to_pointcloud_node`` (``pointcloud_to_laserscan::LaserScanToPointCloudNode``)
  subscribes to ``scan_in`` (``sensor_msgs/msg/LaserScan``) and publishes ``cloud``
  (``sensor_msgs/msg/PointCloud2``).

.. note::

   If your sensor is a depth camera looking straight ahead,
   `depthimage_to_laserscan <https://index.ros.org/p/depthimage_to_laserscan>`__ is simpler and
   cheaper, because it works on the depth image instead of a point cloud.
   ``pointcloud_to_laserscan`` is the better choice for tilted sensors, 3D lidars, or any source
   that already produces a point cloud.

How it works
------------

For every point cloud, the node keeps the points inside a height band, works out the angle and
the distance of each point seen from above, and stores the closest point of each angular step
("ray") as the range of that ray.
Rays that get no point are reported as "no return".

.. image:: images/pipeline.png
   :alt: Processing steps from cloud_in to scan

Installing
----------

.. code-block:: bash

   sudo apt install ros-rolling-pointcloud-to-laserscan

Your first scan
---------------

The examples use a small publisher that sends the same point cloud twice per second, in the
``sensor`` frame: a wall 2 m in front of the sensor, a box on its left, the floor 0.3 m below the
sensor and a ceiling at 2 m.
Save it as ``shape_cloud_publisher.py``:

.. code-block:: python

   """Publish a point cloud with a known shape: a wall, a box, a floor and a ceiling."""

   import numpy as np
   import rclpy
   from rclpy.executors import ExternalShutdownException
   from rclpy.node import Node
   from rclpy.qos import qos_profile_sensor_data
   from sensor_msgs.msg import PointCloud2
   from sensor_msgs_py import point_cloud2
   from std_msgs.msg import Header


   def make_points():
       points = []
       # A wall 2 m in front of the sensor, from y=-1 to y=1, from 0 to 1 m high.
       for y in np.linspace(-1.0, 1.0, 201):
           for z in np.linspace(0.0, 1.0, 11):
               points.append((2.0, y, z))
       # A box on the left: from x=0.5 to x=0.9 at y=1, from 0 to 0.5 m high.
       for x in np.linspace(0.5, 0.9, 41):
           for z in np.linspace(0.0, 0.5, 6):
               points.append((x, 1.0, z))
       # The floor (z=-0.3) and the ceiling (z=2.0).
       for x in np.linspace(0.5, 3.0, 11):
           for y in np.linspace(-1.5, 1.5, 13):
               points.append((x, y, -0.3))
               points.append((x, y, 2.0))
       return points


   class ShapeCloudPublisher(Node):

       def __init__(self):
           super().__init__('shape_cloud_publisher')
           self.frame_id = self.declare_parameter('frame_id', 'sensor').value
           self.points = make_points()
           self.publisher = self.create_publisher(PointCloud2, 'cloud', qos_profile_sensor_data)
           self.timer = self.create_timer(0.5, self.publish)

       def publish(self):
           header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.frame_id)
           self.publisher.publish(point_cloud2.create_cloud_xyz32(header, self.points))


   def main():
       rclpy.init()
       try:
           rclpy.spin(ShapeCloudPublisher())
       except (KeyboardInterrupt, ExternalShutdownException):
           pass


   if __name__ == '__main__':
       main()

Start each command in its own terminal, after sourcing your ROS 2 installation.

Terminal 1, the point cloud:

.. code-block:: bash

   python3 shape_cloud_publisher.py

Terminal 2, the converter.
The publisher uses the topic ``cloud``, so ``cloud_in`` is remapped to it.
The height band keeps the points between 0.1 m and 1.5 m above the sensor, which drops the floor
and the ceiling:

.. code-block:: bash

   ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
     -r cloud_in:=cloud -p min_height:=0.1 -p max_height:=1.5

Terminal 3, the scan:

.. code-block:: bash

   ros2 topic echo --once /scan --no-arr

.. code-block:: text

   header:
     stamp:
       sec: 1797462430
       nanosec: 323862155
     frame_id: sensor
   angle_min: -3.1415927410125732
   angle_max: 3.1415927410125732
   angle_increment: 0.01745329238474369
   time_increment: 0.0
   scan_time: 0.03333333507180214
   range_min: 0.0
   range_max: 3.4028232635611926e+38
   ranges: '<sequence type: float, length: 360>'
   intensities: '<sequence type: float, length: 0>'
   ---

The scan is in the frame of the cloud (``sensor``), covers a full turn in 360 rays of 1 degree,
and its ``range_max`` is the largest ``float``, because no range limit was set.

While ``ros2 topic echo`` runs, terminal 2 shows that the node only subscribes to the point cloud
while someone listens to the scan:

.. code-block:: text

   [INFO] [1797462429.902446155] [pointcloud_to_laserscan]: Got a subscriber to laserscan, starting pointcloud subscriber
   [INFO] [1797462430.326346476] [pointcloud_to_laserscan]: No subscribers to laserscan, shutting down pointcloud subscriber

To see the content of ``ranges``, this script prints groups of consecutive rays and, if given a
file name, saves a top view of the scan.
Save it as ``scan_summary.py``; the tutorials use it too:

.. code-block:: python

   """Print one LaserScan as groups of consecutive rays, and optionally plot it."""

   import math
   import sys

   import rclpy
   from rclpy.qos import qos_profile_sensor_data
   from sensor_msgs.msg import LaserScan


   def summarize(msg, count_only=False):
       print(f'frame_id: {msg.header.frame_id}, {len(msg.ranges)} rays, '
             f'angle_min={msg.angle_min:.4f}, angle_max={msg.angle_max:.4f}, '
             f'angle_increment={msg.angle_increment:.4f}')
       if count_only:
           hits = sum(1 for r in msg.ranges if math.isfinite(r) and r <= msg.range_max)
           print(f'  {hits} rays with a return, {len(msg.ranges) - hits} without')
           return
       groups = []
       for i, r in enumerate(msg.ranges):
           finite = math.isfinite(r) and r <= msg.range_max
           key = 'hit' if finite else ('inf' if math.isinf(r) else f'{r:g}')
           if groups and groups[-1][0] == key and i == groups[-1][2] + 1:
               groups[-1][2] = i
               groups[-1][3].append(r)
           else:
               groups.append([key, i, i, [r]])
       for key, first, last, values in groups:
           a0 = math.degrees(msg.angle_min + first * msg.angle_increment)
           a1 = math.degrees(msg.angle_min + last * msg.angle_increment)
           if key == 'hit':
               desc = f'ranges {min(values):.2f} to {max(values):.2f} m'
           else:
               desc = f'no return ({key})'
           print(f'  rays {first:4d}-{last:4d} ({a0:7.1f} to {a1:7.1f} deg): {desc}')


   def plot(msg, path, title):
       import matplotlib
       matplotlib.use('Agg')
       import matplotlib.pyplot as plt
       xs, ys = [], []
       for i, r in enumerate(msg.ranges):
           if math.isfinite(r) and r <= msg.range_max:
               a = msg.angle_min + i * msg.angle_increment
               xs.append(r * math.cos(a))
               ys.append(r * math.sin(a))
       fig, ax = plt.subplots(figsize=(4.5, 4.5))
       ax.scatter(ys, xs, s=6, color='tab:blue')
       ax.plot([0], [0], marker='^', color='black', markersize=9)
       ax.set_xlabel('y (m)')
       ax.set_ylabel('x (m)')
       ax.set_xlim(2.5, -2.5)
       ax.set_ylim(-0.5, 3.5)
       ax.set_aspect('equal')
       ax.grid(True, alpha=0.3)
       ax.set_title(title)
       fig.tight_layout()
       fig.savefig(path, dpi=110)


   def main():
       args = [a for a in sys.argv[1:] if a != '--count']
       count_only = '--count' in sys.argv
       rclpy.init()
       node = rclpy.create_node('scan_summary')
       got = []
       node.create_subscription(LaserScan, 'scan', got.append, qos_profile_sensor_data)
       while not got:
           rclpy.spin_once(node, timeout_sec=1.0)
       summarize(got[0], count_only)
       if args:
           plot(got[0], args[0], args[1] if len(args) > 1 else got[0].header.frame_id)
       rclpy.shutdown()


   if __name__ == '__main__':
       main()

.. code-block:: bash

   python3 scan_summary.py scan.png

.. code-block:: text

   frame_id: sensor, 360 rays, angle_min=-3.1416, angle_max=3.1416, angle_increment=0.0175
     rays    0- 152 ( -180.0 to   -28.0 deg): no return (inf)
     rays  153- 206 (  -27.0 to    26.0 deg): ranges 2.00 to 2.23 m
     rays  207- 227 (   27.0 to    47.0 deg): no return (inf)
     rays  228- 243 (   48.0 to    63.0 deg): ranges 1.12 to 1.33 m
     rays  244- 359 (   64.0 to   179.0 deg): no return (inf)

The wall covers the rays between -27 and 26 degrees, at 2 to 2.23 m, and the box the rays between
48 and 63 degrees.
Everything else has no return (``inf``).
On the left, the same run without the height band: the floor and ceiling grids end up in the scan
(they fall in the same rays).

.. list-table::

   * - .. image:: images/scan_default.png
          :alt: Scan with the default parameters, full of floor and ceiling points
     - .. image:: images/scan_band.png
          :alt: Scan with a height band, showing only the wall and the box

The sample launch files
-----------------------

The package installs two launch files that run a converter against generated data, in the
``scanner`` namespace.

``sample_pointcloud_to_laserscan_launch.py`` starts ``dummy_pointcloud_publisher`` (500 random
points in a 2 m cube), a static transform from ``map`` to ``cloud`` and a
``pointcloud_to_laserscan_node`` configured for a half turn in front of the sensor:

.. code-block:: bash

   ros2 launch pointcloud_to_laserscan sample_pointcloud_to_laserscan_launch.py

In another terminal:

.. code-block:: bash

   ros2 topic echo --once /scanner/scan --no-arr

.. code-block:: text

   header:
     stamp:
       sec: 1797462563
       nanosec: 409361698
     frame_id: cloud
   angle_min: -1.5707999467849731
   angle_max: 1.5707999467849731
   angle_increment: 0.008700000122189522
   time_increment: 0.0
   scan_time: 0.33329999446868896
   range_min: 0.44999998807907104
   range_max: 4.0
   ranges: '<sequence type: float, length: 362>'
   intensities: '<sequence type: float, length: 0>'
   ---

``sample_laserscan_to_pointcloud_launch.py`` publishes a fixed 21-ray scan with ``ros2 topic pub``
and converts it with ``laserscan_to_pointcloud_node``:

.. code-block:: bash

   ros2 launch pointcloud_to_laserscan sample_laserscan_to_pointcloud_launch.py

In another terminal:

.. code-block:: bash

   ros2 topic echo --once /scanner/cloud --no-arr

.. code-block:: text

   header:
     stamp:
       sec: 0
       nanosec: 0
     frame_id: scan
   height: 1
   width: 21
   fields: '<sequence type: sensor_msgs/msg/PointField, length: 4>'
   is_bigendian: false
   point_step: 16
   row_step: 336
   data: '<sequence type: uint8, length: 336>'
   is_dense: false
   ---

The time stamp is zero because ``ros2 topic pub`` sends the scan without one.

Where to go next
----------------

- :doc:`tutorials` explains each parameter with an example: the height band, angles and
  resolution, range limits, other frames, converting back to a point cloud, composition and QoS.
- :doc:`reference` lists every topic and parameter of both nodes.
