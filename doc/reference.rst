Reference
=========

pointcloud_to_laserscan_node
----------------------------

Component ``pointcloud_to_laserscan::PointCloudToLaserScanNode``, default node name
``pointcloud_to_laserscan``.
Projects ``PointCloud2`` messages into ``LaserScan`` messages.

Topics
^^^^^^

.. list-table::
   :header-rows: 1

   * - Topic
     - Direction
     - Type
   * - ``cloud_in``
     - subscribed
     - ``sensor_msgs/msg/PointCloud2``
   * - ``scan``
     - published
     - ``sensor_msgs/msg/LaserScan``

Both use the sensor data QoS profile (best effort).
``cloud_in`` is only subscribed to while ``scan`` has at least one matching subscriber.
One scan is published for each point cloud.

The cloud must have ``float32`` fields named ``x``, ``y`` and ``z``.

Parameters
^^^^^^^^^^

.. list-table::
   :header-rows: 1

   * - Name
     - Type
     - Default
   * - ``target_frame``
     - string
     - ``''``
   * - ``transform_tolerance``
     - double
     - ``0.01``
   * - ``queue_size``
     - int
     - number of CPU cores
   * - ``min_height``
     - double
     - ``2.2e-308``
   * - ``max_height``
     - double
     - ``1.8e+308``
   * - ``angle_min``
     - double
     - ``-π``
   * - ``angle_max``
     - double
     - ``π``
   * - ``angle_increment``
     - double
     - ``π/180``
   * - ``scan_time``
     - double
     - ``1/30``
   * - ``range_min``
     - double
     - ``0.0``
   * - ``range_max``
     - double
     - ``3.4e+38``
   * - ``use_inf``
     - bool
     - ``true``
   * - ``inf_epsilon``
     - double
     - ``1.0``

``target_frame``
  Frame to transform each cloud into before projecting it.
  The scan uses it as its ``frame_id``.
  When empty, the scan is in the frame of the cloud and no transform is needed.

``transform_tolerance``
  Timeout, in seconds, of the transform of each cloud into ``target_frame``.
  Only used when ``target_frame`` is set.

``queue_size``
  Depth of the ``cloud_in`` subscription, and size of the queue of clouds that wait for their
  transform when ``target_frame`` is set.

``min_height``, ``max_height``
  Points whose ``z`` is outside this range, in the frame of the scan, are dropped.
  The default ``min_height`` is the smallest positive ``double``, so points at ``z <= 0`` are
  dropped unless it is set.

``angle_min``, ``angle_max``
  Part of the turn that is scanned, in radians, counter-clockwise from the ``x`` axis.
  Points outside it are dropped.

``angle_increment``
  Width of each ray, in radians.
  The scan has ``ceil((angle_max - angle_min) / angle_increment)`` rays.

``scan_time``
  Copied into the ``scan_time`` field of the scan.
  It does not change how often scans are published.

``range_min``, ``range_max``
  Points closer or farther than this, measured in the ``x``-``y`` plane, are dropped.
  Both are also written into the scan.
  ``range_max`` must be between 0 and the largest ``float``, which is also its default;
  with a larger value the node fails at startup.

``use_inf``
  When ``true``, rays with no point are set to ``+inf``.
  When ``false``, they are set to ``range_max + inf_epsilon``, or to the next ``float`` above
  ``range_max`` if that sum rounds back to ``range_max`` (as with the default ``range_max``).

``inf_epsilon``
  Added to ``range_max`` for rays with no point when ``use_inf`` is ``false``.

laserscan_to_pointcloud_node
----------------------------

Component ``pointcloud_to_laserscan::LaserScanToPointCloudNode``, default node name
``laserscan_to_pointcloud``.
Converts ``LaserScan`` messages into ``PointCloud2`` messages, using
`laser_geometry <https://index.ros.org/p/laser_geometry>`__.

Topics
^^^^^^

.. list-table::
   :header-rows: 1

   * - Topic
     - Direction
     - Type
   * - ``scan_in``
     - subscribed
     - ``sensor_msgs/msg/LaserScan``
   * - ``cloud``
     - published
     - ``sensor_msgs/msg/PointCloud2``

Both use the sensor data QoS profile (best effort).
``scan_in`` is only subscribed to while ``cloud`` has at least one matching subscriber.

The cloud has one point for each ray with a range between ``range_min`` and ``range_max`` of the
scan, with the fields ``x``, ``y``, ``z`` and ``index``, plus ``intensity`` when the scan has
intensities.

Parameters
^^^^^^^^^^

.. list-table::
   :header-rows: 1

   * - Name
     - Type
     - Default
   * - ``target_frame``
     - string
     - ``''``
   * - ``transform_tolerance``
     - double
     - ``0.01``
   * - ``queue_size``
     - int
     - number of CPU cores

They work as in ``pointcloud_to_laserscan_node``: when ``target_frame`` is set, each cloud is
transformed into it before it is published.

dummy_pointcloud_publisher
--------------------------

Test executable used by ``sample_pointcloud_to_laserscan_launch.py``.
It publishes the same random point cloud on ``cloud`` once per second, with the sensor data QoS
profile.

.. list-table::
   :header-rows: 1

   * - Parameter
     - Type
     - Default
   * - ``cloud_size``
     - int
     - ``100``
   * - ``cloud_seed``
     - int
     - ``0``
   * - ``cloud_extent``
     - double
     - ``10.0``
   * - ``cloud_frame_id``
     - string
     - ``''``

The points are uniformly spread in a cube of side ``cloud_extent`` centered on the origin of
``cloud_frame_id``.

Launch files
------------

``sample_pointcloud_to_laserscan_launch.py``
  Runs ``dummy_pointcloud_publisher``, a static transform from ``map`` to ``cloud`` and
  ``pointcloud_to_laserscan_node``, with topics in the namespace given by the ``scanner``
  argument (default ``scanner``).

``sample_laserscan_to_pointcloud_launch.py``
  Publishes a fixed scan with ``ros2 topic pub``, a static transform from ``map`` to ``scan``,
  and runs ``laserscan_to_pointcloud_node``, with topics in the ``scanner`` namespace.
