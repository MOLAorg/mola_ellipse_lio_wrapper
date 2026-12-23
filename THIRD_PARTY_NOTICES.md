# Third-party notices

This repository is a [MOLA](https://github.com/MOLAorg/mola) wrapper that integrates
**EllipseLIO**, a LiDAR-inertial odometry algorithm developed by V4RL, University of
Cyprus. The code under `third_party/` is derived from, or vendored verbatim from, the
following upstream projects. None of it is original work of this repository's author
except where explicitly noted.

## EllipseLIO

- Upstream: https://github.com/v4rl-ucy/ellipselio
- Commit pinned: `15655fe888f928c0337959c3afb7d29504df65ac` (2026-10-09)
- License: **MIT**, full text in `third_party/ellipse_lio_core/LICENSE`.
- Copyright (c) 2026 Rowan Border and Margarita Chli.
- Paper: Border & Chli, *EllipseLIO: Adaptive LiDAR Inertial Odometry with an Ellipsoid
  Representation*, arXiv:2605.21150.
- Files derived from it in this repository:
  - `third_party/ellipse_lio_core/include/ellipse_lio_core/CommonLib.h` and
    `CommonPcl.h` (ported from `include/common_lib.h`/`common_pcl.h`): `rclcpp::Time`
    fields replaced by integer nanoseconds; ROS-parameter-array conversion helpers
    (`Vec3dFromArray`/`QuaterniondFromArray`/`Mat3dFromArray`) dropped (this port
    receives already-parsed Eigen types); the vendor-specific PCL point types
    (`LivoxPoint`, `VelodynePoint`, `OusterPoint`, `HesaiPoint`, `GazeboPoint`,
    `IsaacSimPoint`) and the `pcl_conversions` include were removed, since this port
    never parses a raw `sensor_msgs::PointCloud2` -- see `ImuProcess.h`/`LidarProcess.h`
    below.
    `PointXYZNRGBIT` (the internal working point type) is otherwise unchanged.
  - `third_party/ellipse_lio_core/include/ellipse_lio_core/ImuProcess.h` and
    `src/ImuProcess.cpp` (ported from `include/imu_processing.h` /
    `src/imu_processing.cpp`): `sensor_msgs::msg::Imu` -> plain `ImuSample`;
    `rclcpp::Time` -> integer nanoseconds; the ROS subscription/callback-group machinery replaced
    by a public `feedImu()` entry point; `RCLCPP_*` logging replaced by an optional
    `LogFn` sink; the camera-colorization path (`GetMatchingImages`/`ColorisePoint`,
    the `cams` parameter of `UndistortPointCloud`) removed together with camera
    support (see below). Also dropped: `SetGyrCov`, `SetAccCov`, `SetGyrBiasCov`,
    `SetAccBiasCov`, `SetExtrinsic` -- declared in the upstream header but never
    defined or called anywhere in the upstream repository (confirmed by inspection;
    dead API surface, not algorithm logic). Gravity/bias initialization and IMU
    propagation/undistortion/iterated-update logic is otherwise **unchanged**.
  - `third_party/ellipse_lio_core/include/ellipse_lio_core/LidarProcess.h` and
    `src/LidarProcess.cpp` (ported from `include/lidar_processing.h` /
    `src/lidar_processing.cpp`): the ROS `PointCloud2` subscription and the
    vendor-specific point-decoding templates (`PointCloudHandler<T>`,
    `ConvertPoint<T>`, the per-vendor `SetPoint()` overloads for Livox, Velodyne,
    Ouster and the two simulators) removed -- this port receives points already
    decoded into `LidarPointVector` (see `Types.hpp` and the MOLA module's adapters),
    so there is no raw `PointCloud2` to parse. The Hesai decoding path is preserved in spirit:
    upstream's `SetPoint(HesaiPoint, ...)` used the point's own absolute timestamp
    field, ignoring the message-header-based time entirely, which is exactly what
    `LidarPoint::t` holds. **The range-binning and
    per-bin octree-indexing logic (the adaptive-filtering contribution this method is
    being studied for) is unchanged.** Points are put into their range bins serially, in
    scan order: upstream does it from several threads, and that order decides which points
    the octree filter keeps. As upstream, only the first 200000 entries of a scan's message
    are read (`kMaxScanPoints`), which cuts the last channels of a full 128x2048 scan; the
    adapter makes the cut, before it drops the missing returns. The octree of a range bin
    has room for a whole scan instead of upstream's 20000 leaves, which ended the process
    with some dense scans; the output for the scans that fit in both is the same. For the sensors
    whose drivers give times relative to the message (Ouster, Velodyne), upstream delays a
    scan whose stamp is earlier than the last point of the previous one until they no longer
    overlap; this port keeps the measured times. Together with the missing returns, which
    upstream reads as points at the origin of the sensor when the minimum range is 0, this can
    change the result: if a missing return carries a time seconds after the sweep, as in some
    recordings, upstream delays the scans that follow it by about that much. Without missing
    returns the delay stays below the
    overlap of two scans (up to 31 ms in the recordings tried).
  - `third_party/ellipse_lio_core/include/ellipse_lio_core/EllipseLioCore.h` and
    `src/EllipseLioCore.cpp` (ported from `include/map_processing.h` /
    `src/map_processing.cpp`): `MappingNode` (an `rclcpp::Node`) replaced by a
    stateful, push-based class. The four ROS timers collapse into
    `addImu()`/`addLidarScan()` triggering the same processing steps
    `TimerCallback()` ran (`SyncPackages()`, IMU propagation/undistortion, the
    iterated-EKF tensor-voting update, `MapIncremental()`); the five ROS publishers
    and the `tf2_ros` broadcaster are replaced by the returned `OdometryOutput` and
    the `currentMap()` accessor. `SplitMap()` (PointCloud2 message chunking, needed
    only for ROS message size limits) and the whole camera pipeline are dropped, and
    so are upstream's `publish.*` keys (`map`, `scan`, `markers`, `odometry`,
    `analytics`, `tf`): they only switch ROS publishers and their timers on or off.
    The analytics payload is always filled in, as upstream does with its default
    `publish.analytics: true`; nothing in it feeds back into the estimate. The
    per-primitive map colors (`r`/`g`/`b`, set in `ComputeTensorEigen()`) are not
    written either, since nothing here reads them.
    `imu_process_`/`lid_process_` are built directly in the constructor instead of
    lazily on the first timer tick (upstream deferred this only because it needed
    `shared_from_this()`, unavailable inside an `rclcpp::Node` constructor -- not
    needed here). Also dropped as dead code (declared, assigned, never read anywhere
    in upstream): `n_res_`, `map_search_rad_`, `vel_pose_counter_`, `ekfom_upd_cnt_`,
    and the per-bin scan centroids of the registration (`ctr_mean_bins_`,
    `centroid_mean`). The registration looks up the position 100 entries back in
    `vel_poses_` with a signed index, clamped at 0; upstream subtracts 100 from the
    unsigned size, which wraps around while fewer than 100 positions exist.
    Three more differences, none of them in the math:
    (1) with `iekf_wall_clock_limit: false`, an option of this port, the iterated update has
    no time budget, see `README.md`;
    (2) where upstream numbers its results as the threads finish (the points of each range
    bin, the matched points of `TensorRegistration()`, the new neighbors in
    `TensorVotePass1()`, the split of a scan at the last IMU sample), this port keeps the scan
    order, which is upstream's own order with one thread. The output of the port does not
    depend on the number of threads, and equals that of upstream with one thread (see
    "Equivalence with upstream" below);
    (3) the work arrays grow when a scan merged with the rest of the previous one exceeds
    the 30000 points upstream allocates, or when a scan touches more than the 200000 map
    points of upstream's arrays, and the map has room for 40 million points instead of 10
    million. When it is full the port stops, with an error, where upstream ends the process.
    For maps over 16.7 million points, the octree (`third_party/ioctree/ioctree.h`) keeps the
    index of each point as an integer, and not as the value of a float.
    **The tensor-voting map construction (`ComputeTensorVote`, `ComputeTensorEigen`,
    `TensorVotePass1`/`TensorVotePass2`) and the point-to-ellipsoid measurement model
    (`TensorRegistration`, ported as `hShareModel`) are transcribed as closely to
    upstream as the ROS-type removal allows** -- this is the core algorithmic
    contribution under study and no intentional logic change was made.
- Cameras are dropped structurally (not just by config): `cam_processing.{h,cpp}` was
  not vendored at all, and every reference to `CamProcessVec`/`InitCamProcess()`/the
  `cameras.*` parameters/the colorization branch of `SyncRawCloudWithImu()`'s ancestor
  was removed. This drops the `cv_bridge`, `image_transport` and OpenCV dependencies.

### Equivalence with upstream

Checked by compiling upstream's sources at the pinned commit, unmodified, with the flags of
its Release build (`-O3 -DNDEBUG`), and driving its own callbacks (`ImuCallback()`,
`LidarCallback()`, `TimerCallback()`) from a recording of the Oxford Spires dataset. With the
same input and extrinsic values, one thread, and upstream's clock held still so that its time
budget never runs out, the 4000 poses of a 403 s sequence are identical in both to the last
printed digit (1e-6 m, 1e-8 in the quaternion). The port gives the same with 1 and 4 threads.
Two differences in the treatment of the input do not show there: the recording has no missing
returns (the module's adapters drop them, where upstream keeps them as points at the sensor
if the minimum range is 0), and upstream's shift of overlapping scans (see above) does not
apply to this sensor, whose points carry absolute times.

With several threads upstream's output changes from run to run. The algorithm amplifies such
differences: a rounding error can become centimeters within a few scans, and on sequences
with a marginal registration two runs can end apart by far more. The port gives one of those
outcomes, always the same.

## i-Octree

- Upstream: bundled inside the EllipseLIO repository at `include/ioctree/ioctree.h`.
  The file's own header attributes it to Jun Zhu, Tsinghua University (2023); the
  upstream i-Octree project is https://github.com/zhujun3753/i-octree.
- License: **MIT** (per the license text embedded at the top of `ioctree.h`; no
  separate `LICENSE` file is bundled with this single-header copy).
- Copyright (c) 2023 Jun Zhu, Tsinghua University.
- Vendored at `third_party/ioctree/ioctree.h`. One change: the index of each point, kept in
  its fourth component, is stored as the bits of an integer (`SetPointIndex()`,
  `GetPointIndex()`), since a float is only exact up to 16.7 million.

## IKFoM (Iterated Kalman Filter on Manifolds) toolkit

- Bundled inside the EllipseLIO repository at `include/ikfom/` (itself vendored from
  the same IKFoM lineage `mola_fast_lio2_wrapper` uses, but as its own independent copy
  under EllipseLIO's repository, with EllipseLIO-specific `so3_math.h` naming).
- License: **BSD 3-Clause** (`esekfom/`, `mtk/`), same terms as
  `mola_fast_lio2_wrapper`'s `IKFoM_toolkit`.
- Copyright (c) 2019-2023, The University of Hong Kong. Author: Dongjiao HE
  (IKFoM is itself a fork of the MTK manifold toolkit; some files retain an older
  University of Bremen attribution from that lineage).
- Vendored at `third_party/ikfom/{esekfom,mtk}`, **unmodified**.
- `third_party/ikfom/so3_math.h` and `use_ikfom.h` (EllipseLIO's own small header
  defining the state vector on top of IKFoM, distinct from the toolkit itself, itself
  ultimately derived from Fast-LIO2's `use-ikfom.hpp`) are vendored **unmodified** --
  unlike `mola_fast_lio2_wrapper`'s copy, no `inline` fix was needed here since
  EllipseLIO's version already declares its free functions `inline`.
- `esekfom.hpp`'s measurement-model callback (`init_dyn_share`'s `h_share_model`
  parameter) is a `std::function`, not a plain function pointer as in the vanilla
  Fast-LIO2 `IKFoM_toolkit` -- EllipseLIO's fork of the toolkit already supports
  binding a member function directly (`EllipseLioCore::hShareModel` via a capturing
  lambda), so no trampoline indirection is needed here (unlike
  `mola_fast_lio2_wrapper`'s `g_active_core` thread-local pointer, which exists to work
  around exactly that plain-function-pointer limitation in vanilla IKFoM).

## Licensing note

EllipseLIO is MIT-licensed, i-Octree is MIT-licensed, and the vendored IKFoM files carry
BSD-3-Clause headers. MIT and BSD-3 are both permissive licenses compatible with
combination into a GPL-3.0-only work (this repository's own license).
