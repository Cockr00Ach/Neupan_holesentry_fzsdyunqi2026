# MID360 and Point-LIO source integration

These packages were copied from `fzsd2026/src/fzsd2026_sentry_nav` on
2026-12-02. Their original licenses remain in each package. The historical
copies under `optional/hardware_stack` are retained separately; build only
this `src/hardware` copy for the new navigation entry points.

Changes made for the standalone project:

- `livox_ros_driver2` installs its bundled architecture-specific SDK library
  into its own install prefix. The driver library uses `$ORIGIN` to locate it.
  Bundled x86_64 and aarch64 SDKs both require glibc 2.34 or newer; rebuild all
  native packages on the target architecture.
- The driver's `imu_frame_id` parameter defaults to `mid360_imu`, independently
  of the LiDAR point `frame_id`. The driver keeps its upstream acceleration
  units of g on `livox/imu`; Point-LIO's `mapping.acc_norm=1.0` matches those
  units and converts them using the configured gravity magnitude. This raw
  topic is not SI acceleration for general-purpose ROS IMU consumers.
- `point_lio` uses C++17, PCL, Eigen, glog, OpenMP and ROS 2 directly. Unused
  `pcl_ros`, Python C API and Python library dependencies have been removed.
- Source-directory paths are no longer compiled into Point-LIO output paths.
  With logging and PCD saving disabled, it opens no output files. To enable
  either, set `output_directory` to a writable runtime directory; subdirectories
  `Log/` and `PCD/` are created as needed.
- Point-LIO now publishes linear and angular velocity in its IMU `body`
  coordinate frame. Pose remains the IMU pose in `camera_init`, matching the
  original estimator. Covariance arrays remain zero and are unspecified,
  rather than calibrated uncertainty estimates.

The local Livox driver is a modified ROS 2 driver: with `xfer_format=4` and
`multi_topic=0` it publishes `livox/lidar` as `livox_ros_driver2/msg/CustomMsg`,
`livox/lidar/pointcloud` as `sensor_msgs/msg/PointCloud2`, and `livox/imu` as
`sensor_msgs/msg/Imu`. The first topic feeds Point-LIO; a navigation adapter
must consume sensor-frame points, rather than treating `cloud_registered`
world-frame points as raw scans.

Point-LIO's `mapping.extrinsic_R` and `mapping.extrinsic_T` mean
`p_imu = R * p_lidar + T`. Its published `body` pose is the IMU origin, not
the LiDAR or chassis origin. Real chassis installation transforms and map
alignment belong in the project hardware configuration and adapter. The
old machine-specific tilted gravity values and dual-LiDAR IP list are not
generic installation calibration.

This source migration does not establish that a physical MID360, IMU or
chassis has been connected or calibrated on this computer.
