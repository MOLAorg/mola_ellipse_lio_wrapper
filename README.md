# mola_ellipse_lio_wrapper

A [MOLA](https://github.com/MOLAorg/mola) wrapper around
[EllipseLIO](https://github.com/v4rl-ucy/ellipselio) that mimics the interface of
[`mola-lidar-odometry-cli`](https://docs.mola-slam.org/latest/mola_lo_apps.html#mola-lidar-odometry-cli),
so EllipseLIO can be run on any MOLA-supported dataset for comparison against other
LiDAR-odometry methods.

**Status:** research wrapper, used for cross-method benchmarking.

## What this provides

1. **`mola::EllipseLioOdometry`**: an online module loadable from a `mola-cli` YAML
   pipeline (`type: mola::EllipseLioOdometry`), publishing live localization and map
   updates so the existing MOLA GUI (`mola_viz`/`mola_viz_imgui`) draws trajectory and
   the growing map in real time, plus a status sub-window with EllipseLIO's own
   per-scan instrumentation (registration iterations, mean residual, primitive-type
   counts).
2. **`mola-ellipse-lio-cli`**: an offline command-line tool that processes a dataset
   scan-by-scan, waiting for each scan to finish before feeding the next, so no scan
   is ever dropped.

Both are built on top of `ellipse_lio_core`, a small library containing the EllipseLIO
algorithm with all ROS dependencies stripped out (plain C++ structs in/out, no camera
support), so the same core logic backs both the live module and the offline CLI.

## Datasets

Any ROS 1 or ROS 2 bag (`--input-rosbag1`, `--input-rosbag2`; packages `mola_input_rosbag1`
and `mola_input_rosbag2`), with one pipeline per sensor setup, plus:

- **KITTI odometry**: `--input-kitti-seq`, with a synthetic IMU (see below).
- **LiDAR-only rawlogs** (e.g. MVSim synthetic datasets): `--input-rawlog`
  plus `--synthetic-imu`, which interleaves a constant-gravity, zero-rate IMU
  sample before each scan (the same decorator the other LIO wrappers use).
  See `pipelines/ellipselio-mvsim.yaml`:

  ```bash
  mola-ellipse-lio-cli -c pipelines/ellipselio-mvsim.yaml --synthetic-imu \
    --input-rawlog dataset.rawlog --output-tum-path out.tum
  ```

EllipseLIO's parameters describe the sensors, and are never tuned here. They come from
upstream's own configuration of the same dataset, or else from upstream's configuration of
the same LiDAR, with the generic IMU noise of upstream's code:

| pipeline `ellipselio-*.yaml` | sensors | upstream configuration |
|---|---|---|
| `oxford-spires` | Hesai QT64, Alphasense IMU | `qt64_spires` |
| `newer-college` | Ouster OS1-64 (2020 collection) | `os64_ncd` |
| `newer-college-2021` | Ouster OS0-128, Alphasense IMU | `os128_ncd` |
| `botanic` | Velodyne VLP-16, Xsens IMU | `vlp16_bot` |
| `botanic-livox` | Livox Avia, Xsens IMU | LiDAR of `avia_geode`, IMU of `vlp16_bot` |
| `geode-alpha`, `-beta`, `-gamma` | VLP-16, OS1-64, Livox Avia | `vlp16_geode`, `os64_geode`, `avia_geode` |
| `grandtour` | Hesai XT32 (undistorted clouds), STIM320 IMU | `xt32_grandtour` |
| `hilti2022` | Hesai XT32, Alphasense IMU | LiDAR of `xt32_grandtour` |
| `vbr` | Ouster OS0-128 (hand-held) or OS1-64 (car) | LiDAR of `os128_ncd` or `os64_ncd` |
| `odyssey`, `mcd` | Ouster OS1-128 (MCD also OS1-64) | LiDAR of `os64_ncd`, with 128 lines |
| `tiers` | Ouster OS0-128 | LiDAR of `os128_ncd` |
| `ntu-viral` | Ouster OS1-16, on a drone | data sheet |
| `conslam`, `citrusfarm` | Velodyne VLP-16 | LiDAR of `vlp16_bot` |
| `fomo`, `kitti` | RoboSense 128, Velodyne HDL-64E | data sheet |

Each file states the origin of its values. VBR and MCD were recorded with two LiDARs each: the
header of their pipelines gives the variables to export for the second one.

## Build

```bash
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select mola_ellipse_lio_wrapper --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

## Usage

```bash
# Online, live GUI:
scripts/mola-ellipselio-gui-oxford-spires /path/to/oxford-spires/data/sequences/<seq>/
# Headless (no GUI):
scripts/mola-ellipselio-gui-oxford-spires /path/to/oxford-spires/data/sequences/<seq>/ --headless

# Offline, lossless, with TUM trajectory output:
SEQ=/path/to/oxford-spires/2024-03-13-observatory-quarter-01
BAG=$SEQ/raw/ros2bag/1710338090_2024-03-13-13-54-51
LIDAR_POSE_X=0 LIDAR_POSE_Y=0 LIDAR_POSE_Z=0 LIDAR_POSE_YAW=0 LIDAR_POSE_PITCH=0 LIDAR_POSE_ROLL=0 \
MOLA_USE_FIXED_LIDAR_POSE=true \
IMU_POSE_X=0.018771 IMU_POSE_Y=-0.008218 IMU_POSE_Z=-0.070474 \
IMU_POSE_YAW=-90.6263 IMU_POSE_PITCH=-0.1665 IMU_POSE_ROLL=-0.1287 \
MOLA_USE_FIXED_IMU_POSE=true \
mola-ellipse-lio-cli -c pipelines/ellipselio-oxford-spires.yaml \
  --input-rosbag2 "$BAG" \
  --lidar-topic /hesai/pandar --imu-topic /alphasense_driver_ros/imu \
  --output-tum-path ellipselio_oq01.tum
```

The TUM output holds the pose of `base_link`, stamped as upstream stamps its odometry: at the
first IMU sample after the last point of each scan, which is the time the pose refers to.

## Parameters (`pipelines/*.yaml`)

Mirrors upstream's `mapping.*`/`lidar.*`/`imu.*` YAML schema (dots replaced by
underscores), plus the module-level `imu_pose_in_lidar` (MOLA `x y z yaw_deg pitch_deg
roll_deg` convention), `baselink2lidar_pose_str` (pose of the LiDAR wrt `base_link`, same
key and convention as the DLIO, Fast-LIO2 and GLIM wrappers) and
`lidar_sensor_label`/`imu_sensor_label` regexes. `ignore_point_timestamps` gives every point
the scan time, for clouds that are already motion-compensated; `lidar_time_offset` (seconds)
is added to every LiDAR timestamp, for clouds stamped at another instant than the one their
per-point times count from. The reported pose is `base_link`'s, or
the LiDAR's when `baselink2lidar_pose_str` is left at identity. See
`third_party/ellipse_lio_core/include/ellipse_lio_core/Types.hpp`'s `Config` struct for
the authoritative field list.

## Determinism

Upstream ends the iterated update of each scan once its wall-clock time exceeds a
quarter of the scan period (25 ms at 10 Hz), which keeps the filter real-time on a
multi-core CPU. The number of iterations, and so the result, then depends on the CPU
speed and on its load.

`iekf_wall_clock_limit: false` (env `ELLIPSELIO_IEKF_WALL_CLOCK_LIMIT`) lifts it: the update
then ends when it converges, or at upstream's maximum of 10 iterations. The pipelines for
offline benchmarks set it; the default of the library is `true`, upstream's behavior, which
is also the choice for live use on a slow CPU.

Upstream's parallel loops also number their results in the order in which the threads
finish. Here those few steps are serial, or are put back in scan order (see
`THIRD_PARTY_NOTICES.md`), so with the limit off two runs of the same input give identical
output, whatever the number of threads (`OMP_NUM_THREADS`): that of upstream's code with one
thread.

## Instrumentation

`ellipse_lio_core::OdometryOutput::analytics` mirrors upstream's own
`EllipseLioAnalytics` message field for field (residual mean, adaptive-weight
statistics, primitive-type counts, map/octree size, per-stage timings): the single
highest-value instrumentation payload of the MOLA LIO wrappers, since it is EllipseLIO's
own internal research telemetry, unmodified.

Two extra, env-gated, zero-cost-when-off debug dumps (`third_party/ellipse_lio_core/src/EllipseLioCore.cpp`):

- `MOLA_ELLIPSELIO_DUMP_ESTIMATED_GRAV=1`: appends `<time> <gx> <gy> <gz>` to
  `grav.txt` after every scan (same format as `mola_fast_lio2_wrapper`'s own dump, so
  the two can be diffed directly).
- `MOLA_ELLIPSELIO_DEBUG_DUMP=1`: appends a fuller per-scan state line (position,
  velocity, biases, gravity, feature/rejection counts, residual mean, observability
  scores, map size) to `debug_dump.txt`.

## Known limitations

- **Sensitivity.** The estimate amplifies tiny differences of its input (see
  `THIRD_PARTY_NOTICES.md`, "Equivalence with upstream"). On hard sequences a single run is
  one draw of a wide distribution, although a reproducible one: perturb the input slightly to
  see the spread.
- **IMU rate.** `imu_rate` also sets the number of samples that the start-up average of
  gravity and gyroscope bias takes (as many as one second at that rate), so it matters even
  when it is not the actual rate of the recording.
- **Map size.** The map is never trimmed. The port has room for 40 million points instead of
  upstream's 10 million (about 0.6 GB of memory per million points in use). Beyond that it
  stops processing scans, and the trajectory ends there.
- **Dense scans.** As upstream, the first 200000 entries of a scan are read. The sizes
  upstream reserves for one scan are larger here: a range bin can hold a whole scan (upstream
  ends with "Octant overflow max" at 20000 leaves of its octree, which happened with clouds of
  about 245000 points inside parking garages), and the arrays of a merged scan grow when full
  (30000 points in upstream).
- **Time stamps.** Where a scan is split depends on whether an IMU sample comes just before or
  just after its last point. If both sensors share a clock, a rounding of 100 ns in the stamps
  can change that, and with it the result.

## Notes

- `ellipse_lio_core` (`third_party/ellipse_lio_core/`) is EllipseLIO's algorithm with
  every ROS dependency stripped out (plain C++ structs in/out, no MOLA dependency
  either, no camera colorization support), and is unit-tested standalone
  (`test_ellipse_lio_core`, a synthetic stationary-room scan sequence). It builds with
  `-DPCL_NO_PRECOMPILE` for the same ABI-safety reason `fast_lio2_core` does -- see that
  package's README for the full explanation.
- EllipseLIO and its i-Octree/IKFoM dependencies are MIT and BSD-3, both compatible
  with this repository's GPL-3.0. See `THIRD_PARTY_NOTICES.md`.
