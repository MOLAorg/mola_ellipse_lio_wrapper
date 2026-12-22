// SPDX-License-Identifier: GPL-3.0-only
// mola_ellipse_lio_wrapper: original test code (not derived from EllipseLIO).
#include <ellipse_lio_core/EllipseLioCore.h>
#include <gtest/gtest.h>
#include <omp.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{
using ellipse_lio_core::Config;
using ellipse_lio_core::EllipseLioCore;
using ellipse_lio_core::G_m_s2;
using ellipse_lio_core::ImuSample;
using ellipse_lio_core::LidarPoint;
using ellipse_lio_core::LidarPointVector;
using ellipse_lio_core::OdometryOutput;
using ellipse_lio_core::TimeNs;
using ellipse_lio_core::toSeconds;

// A hollow box (floor, ceiling, four walls) centered on the sensor,
// simulating a LiDAR inside a small room: gives the tensor-voting map
// enough dense, multi-bin structure to build planes. Every point gets a
// synthetic (linearly spaced) timestamp.
LidarPointVector makeBoxScan(TimeNs t_beg, TimeNs t_scan_period)
{
  LidarPointVector cloud;
  int idx = 0;

  const auto addPoint = [&](float x, float y, float z) {
    LidarPoint p;
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = 0.5f;
    p.t = t_beg + t_scan_period * (idx % 100) / 100;
    cloud.push_back(p);
    idx++;
  };

  constexpr float kStep = 0.25f;
  constexpr float kHalfSide = 2.5f;
  constexpr float kFloorZ = -2.0f;
  constexpr float kCeilZ = 2.0f;

  for (float x = -kHalfSide; x <= kHalfSide; x += kStep) {
    for (float y = -kHalfSide; y <= kHalfSide; y += kStep) {
      addPoint(x, y, kFloorZ);
      addPoint(x, y, kCeilZ);
    }
  }
  for (float x = -kHalfSide; x <= kHalfSide; x += kStep) {
    for (float z = kFloorZ; z <= kCeilZ; z += kStep) {
      addPoint(x, -kHalfSide, z);
      addPoint(x, kHalfSide, z);
    }
  }
  for (float y = -kHalfSide; y <= kHalfSide; y += kStep) {
    for (float z = kFloorZ; z <= kCeilZ; z += kStep) {
      addPoint(-kHalfSide, y, z);
      addPoint(kHalfSide, y, z);
    }
  }
  return cloud;
}

Config roomConfig()
{
  Config cfg;
  cfg.map_resolution = 0.2;
  cfg.lidar_min_range = 0.3;
  cfg.lidar_max_range = 20.0;
  cfg.lidar_scan_lines = 32;
  cfg.lidar_vertical_fov = 90.0;
  cfg.imu_rate = 200;
  cfg.lidar_rate = 10;
  cfg.imu_gyr_noise = 0.01;
  cfg.imu_acc_noise = 0.01;
  cfg.imu_gyr_bias = 1e-5;
  cfg.imu_acc_bias = 1e-5;
  cfg.iekf_wall_clock_limit = false;
  return cfg;
}

constexpr TimeNs kImuPeriod = 5000000;     // 200 Hz
constexpr TimeNs kScanPeriod = 100000000;  // 10 Hz

// Feeds `numScans` scans of the room and its IMU to a sensor that stays at rest
// for the initialization, and then moves along x with a sinusoidal acceleration
// of amplitude `accX`.
std::vector<OdometryOutput> runRoom(EllipseLioCore & core, int numScans, double accX)
{
  constexpr double kStartMoving = 1.2;
  constexpr double kOmega = 3.0;

  const auto accAt = [&](TimeNs t) {
    const double s = std::max(0.0, toSeconds(t) - kStartMoving);
    return accX * std::sin(kOmega * s);
  };
  const auto posAt = [&](TimeNs t) {
    const double s = std::max(0.0, toSeconds(t) - kStartMoving);
    return accX * (s / kOmega - std::sin(kOmega * s) / (kOmega * kOmega));
  };

  std::vector<OdometryOutput> outputs;
  const auto drain = [&]() {
    for (auto & out : core.drainReady()) {
      outputs.push_back(std::move(out));
    }
  };

  TimeNs t = 0;
  for (int i = 0; i < numScans; i++) {
    const TimeNs tScan = i * kScanPeriod;
    for (; t <= tScan + kScanPeriod + kImuPeriod; t += kImuPeriod) {
      ImuSample s;
      s.t = t;
      s.acc = Eigen::Vector3d(accAt(t), 0, G_m_s2);
      core.addImu(s);
      drain();
    }
    auto scan = makeBoxScan(tScan, kScanPeriod);
    for (auto & p : scan) {
      p.x -= static_cast<float>(posAt(p.t));
    }
    core.addLidarScan(scan);
    drain();
  }
  return outputs;
}

}  // namespace

TEST(EllipseLioCore, StationaryRunConvergesAndBuildsMap)
{
  EllipseLioCore core(roomConfig());
  const auto outputs = runRoom(core, 20, 0.0);

  ASSERT_FALSE(outputs.empty());
  for (const auto & out : outputs) {
    ASSERT_TRUE(out.pose_imu.matrix().allFinite());
    ASSERT_TRUE(out.vel.allFinite());
  }

  const auto & last = outputs.back();
  EXPECT_LT(last.pose_imu.translation().norm(), 0.1);
  EXPECT_NEAR(last.gravity.norm(), G_m_s2, 0.1);

  // The rolling registration scores are means of values clamped to [1e-4, 1].
  const auto & a = last.analytics;
  for (const double score : {a.obs_score, a.vert_score, a.cov_score, a.wt_score, a.bin_score}) {
    EXPECT_GT(score, 0.0);
    EXPECT_LE(score, 1.0 + 1e-9);
  }
  EXPECT_GE(a.kf_iterations, 1);

  const auto map = core.currentMap();
  ASSERT_TRUE(static_cast<bool>(map));
  EXPECT_GT(map->size(), 0u);
}

TEST(EllipseLioCore, StampedAtTheImuSampleAfterTheScan)
{
  EllipseLioCore core(roomConfig());
  const auto outputs = runRoom(core, 20, 0.0);
  ASSERT_FALSE(outputs.empty());
  for (const auto & out : outputs) {
    // The IMU runs from t=0: every stamp is the time of one of its samples.
    EXPECT_EQ(out.timestamp % kImuPeriod, 0);
  }
}

TEST(EllipseLioCore, SameOutputWhateverTheThreads)
{
  const int defaultThreads = omp_get_max_threads();
  std::vector<std::vector<OdometryOutput>> runs;
  for (const int n : {1, 4, 7}) {
    omp_set_num_threads(n);
    EllipseLioCore core(roomConfig());
    runs.push_back(runRoom(core, 30, 0.5));
  }
  omp_set_num_threads(defaultThreads);

  ASSERT_FALSE(runs[0].empty());
  EXPECT_GT(runs[0].back().pose_imu.translation().norm(), 0.1) << "expected some motion";
  for (size_t r = 1; r < runs.size(); r++) {
    ASSERT_EQ(runs[r].size(), runs[0].size());
    for (size_t i = 0; i < runs[0].size(); i++) {
      EXPECT_EQ(runs[r][i].timestamp, runs[0][i].timestamp);
      EXPECT_TRUE(runs[r][i].pose_imu.matrix() == runs[0][i].pose_imu.matrix())
        << "run " << r << ", output " << i;
    }
  }
}
