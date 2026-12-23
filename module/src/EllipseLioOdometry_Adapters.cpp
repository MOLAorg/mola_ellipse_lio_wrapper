/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2026, Jose Luis Blanco-Claraco
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/

/**
 * @file   EllipseLioOdometry_Adapters.cpp
 * @brief  Conversions between MRPT/MOLA and ellipse_lio_core plain types
 */
#include "EllipseLioOdometry_Adapters.h"

#include <mrpt/core/lock_helper.h>
#include <mrpt/maps/CSimplePointsMap.h>

#include <algorithm>
#include <cmath>

namespace mola
{
using ellipse_lio_core::LidarPoint;
using ellipse_lio_core::LidarPointVector;
using ellipse_lio_core::XYZIPoint;
using ellipse_lio_core::XYZIPointVector;

namespace
{
using ellipse_lio_core::TimeNs;

/// MRPT clock ticks (100 ns) between 1601-01-01 and the UNIX epoch.
constexpr int64_t kUnixEpochOffsetTicks = INT64_C(116444736) * INT64_C(1000000000);

TimeNs secondsToNs(double s) { return static_cast<TimeNs>(std::llround(s * 1e9)); }

/// True for an actual return: finite coordinates, and not the all-zero
/// placeholder that LiDAR drivers write for a missing return.
bool isValidReturn(float x, float y, float z)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return false;
  }
  return x != 0.0f || y != 0.0f || z != 0.0f;
}
}  // namespace

TimeNs toNanoseconds(const mrpt::Clock::time_point & t)
{
  return (t.time_since_epoch().count() - kUnixEpochOffsetTicks) * 100;
}

mrpt::Clock::time_point fromNanoseconds(TimeNs ns)
{
  return mrpt::Clock::time_point(mrpt::Clock::duration(ns / 100 + kUnixEpochOffsetTicks));
}

/** Converts an incoming LiDAR observation into EllipseLIO points, each with
 * its absolute time.
 *
 * Where the time of each point comes from:
 * - The cloud's per-point relative-time channel
 *   (`CPointsMap::POINT_FIELD_TIMESTAMP`, seconds from the observation
 *   timestamp), if it has one: the absolute time of each point, as in
 *   upstream's own point decoders.
 * - `params.ignore_point_timestamps`: the observation timestamp for all the
 *   points (no de-skew), as upstream does with sensors without point times.
 * - Otherwise, an offset synthesized from each point's azimuth, assuming a
 *   constant angular velocity across `params.fallback_scan_period` seconds and
 *   that the observation timestamp marks the end of the scan.
 *
 * Missing returns are dropped: they carry no measurement, their time may lie
 * outside the sweep, and with a zero minimum range they would enter the map as
 * points at the sensor's origin.
 *
 * Only the first `kMaxScanPoints` entries of the cloud are read, as upstream
 * does. Missing returns count, so the cut is made here, before dropping them.
 *
 * Unlike the Fast-LIO2 adapter, no minimum-range cut is applied here:
 * EllipseLIO's own `LidarProcess` performs `min_range`/`max_range`
 * filtering internally (see ellipse_lio_core/LidarProcess.cpp), so cutting
 * here too would just duplicate upstream's own behavior.
 */
LidarPointVector toEllipseLioCloud(
  const mrpt::obs::CObservationPointCloud & obs, const CloudTimeParams & params)
{
  LidarPointVector out;

  const auto & pts = obs.pointcloud;
  if (!pts) {
    return out;
  }

  const TimeNs obsTime = toNanoseconds(obs.timestamp) + secondsToNs(params.lidar_time_offset);

  const auto & xs = pts->getPointsBufferRef_x();
  const auto & ys = pts->getPointsBufferRef_y();
  const auto & zs = pts->getPointsBufferRef_z();
  const auto n = xs.size();
  const auto nRead = std::min(n, static_cast<size_t>(ellipse_lio_core::kMaxScanPoints));

  const auto * is =
    pts->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_INTENSITY);
  const auto * ts =
    pts->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  const bool hasPointTimes = ts != nullptr && ts->size() == n;

  out.reserve(nRead);
  for (size_t i = 0; i < nRead; i++) {
    if (!isValidReturn(xs[i], ys[i], zs[i])) {
      continue;
    }
    LidarPoint p;
    p.x = xs[i];
    p.y = ys[i];
    p.z = zs[i];
    p.intensity = is && i < is->size() ? (*is)[i] : 0.f;
    p.t = obsTime;

    if (!params.ignore_point_timestamps) {
      if (hasPointTimes) {
        p.t += secondsToNs(static_cast<double>((*ts)[i]));
      } else {
        // Azimuth in [0, 1], 0 at the scan start (fallback_scan_period ago).
        const double azimuth = std::atan2(static_cast<double>(ys[i]), static_cast<double>(xs[i]));
        const double azimuth01 = (azimuth + M_PI) / (2.0 * M_PI);
        p.t += secondsToNs((azimuth01 - 1.0) * params.fallback_scan_period);
      }
    }
    out.push_back(p);
  }
  return out;
}

ellipse_lio_core::ImuSample toEllipseLioImu(const mrpt::obs::CObservationIMU & obs)
{
  ellipse_lio_core::ImuSample s;
  s.t = toNanoseconds(obs.timestamp);
  s.acc = Eigen::Vector3d(
    obs.get(mrpt::obs::IMU_X_ACC), obs.get(mrpt::obs::IMU_Y_ACC), obs.get(mrpt::obs::IMU_Z_ACC));
  s.gyro = Eigen::Vector3d(
    obs.get(mrpt::obs::IMU_WX), obs.get(mrpt::obs::IMU_WY), obs.get(mrpt::obs::IMU_WZ));
  return s;
}

mrpt::maps::CPointsMap::Ptr toMrptPointsMap(const XYZIPointVector & points)
{
  auto out = mrpt::maps::CSimplePointsMap::Create();
  out->reserve(points.size());
  for (const auto & p : points) {
    out->insertPointFast(p.x, p.y, p.z);
  }
  return out;
}

}  // namespace mola
