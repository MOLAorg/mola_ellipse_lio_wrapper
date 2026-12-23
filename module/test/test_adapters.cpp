/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2026, Jose Luis Blanco-Claraco
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
 See THIRD_PARTY_NOTICES.md: wraps EllipseLIO (third_party/ellipse_lio_core),
 copyright Rowan Border and Margarita Chli (V4RL, University of Cyprus).
*/

/**
 * @file   test_adapters.cpp
 * @brief  Points and time span of a converted LiDAR scan.
 */

#include <gtest/gtest.h>

#include "EllipseLioOdometry_Adapters.h"
//
#include <mrpt/maps/CGenericPointsMap.h>

using mola::CloudTimeParams;
using mola::fromNanoseconds;
using mola::toEllipseLioCloud;
using mola::toNanoseconds;

namespace
{
constexpr double kObsTime = 1000.0;  // [s]
constexpr float kFirst = -0.0625f;   // [s], exact in binary
constexpr float kLast = 0.03125f;    // [s], exact in binary

// Three returns with point times from kFirst to kLast, and two missing returns
// (all zeros) with a time from outside the sweep.
mrpt::obs::CObservationPointCloud makeScan(bool withTimes)
{
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  if (withTimes) {
    pc->registerField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  }
  auto add = [&](float x, float y, float z, float t) {
    pc->insertPointFast(x, y, z);
    if (withTimes) {
      pc->insertPointField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP, t);
    }
  };
  add(0.0f, 0.0f, 0.0f, -3.5f);
  add(5.0f, 0.0f, 0.0f, 0.0f);
  add(0.0f, 5.0f, 0.0f, kFirst);
  add(0.0f, -5.0f, 0.0f, kLast);
  add(0.0f, 0.0f, 0.0f, 3.5f);

  mrpt::obs::CObservationPointCloud obs;
  obs.timestamp = mrpt::Clock::fromDouble(kObsTime);
  obs.pointcloud = pc;
  return obs;
}
}  // namespace

TEST(EllipseLioAdapters, PointTimesOfTheValidReturns)
{
  CloudTimeParams params;
  params.lidar_time_offset = -0.5;

  const auto pts = toEllipseLioCloud(makeScan(true), params);

  ASSERT_EQ(pts.size(), 3u);
  EXPECT_EQ(pts[0].t, INT64_C(999500000000));
  EXPECT_EQ(pts[1].t, INT64_C(999437500000));
  EXPECT_EQ(pts[2].t, INT64_C(999531250000));
}

TEST(EllipseLioAdapters, IgnoredPointTimes)
{
  CloudTimeParams params;
  params.ignore_point_timestamps = true;

  const auto pts = toEllipseLioCloud(makeScan(true), params);

  ASSERT_EQ(pts.size(), 3u);
  for (const auto & p : pts) {
    EXPECT_EQ(p.t, INT64_C(1000000000000));
  }
}

TEST(EllipseLioAdapters, SynthesizedPointTimesEndAtTheObservation)
{
  CloudTimeParams params;
  params.fallback_scan_period = 0.1;

  const auto pts = toEllipseLioCloud(makeScan(false), params);

  ASSERT_EQ(pts.size(), 3u);
  // Azimuths 0, 90 and -90 deg of a sweep from -180 to 180 deg:
  EXPECT_EQ(pts[0].t, INT64_C(999950000000));
  EXPECT_EQ(pts[1].t, INT64_C(999975000000));
  EXPECT_EQ(pts[2].t, INT64_C(999925000000));
}

TEST(EllipseLioAdapters, TimesSurviveTheRoundTrip)
{
  // A present-day time that a double in seconds cannot hold:
  const ellipse_lio_core::TimeNs t = INT64_C(1710406748123456700);
  EXPECT_EQ(toNanoseconds(fromNanoseconds(t)), t);
}

TEST(EllipseLioAdapters, OnlyTheFirstEntriesOfALargeScanAreRead)
{
  // Two entries more than are read; the first one is a missing return:
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  pc->insertPointFast(0.0f, 0.0f, 0.0f);
  for (int i = 1; i < ellipse_lio_core::kMaxScanPoints + 2; i++) {
    pc->insertPointFast(static_cast<float>(i), 1.0f, 0.0f);
  }
  mrpt::obs::CObservationPointCloud obs;
  obs.timestamp = mrpt::Clock::fromDouble(kObsTime);
  obs.pointcloud = pc;

  const auto pts = toEllipseLioCloud(obs, CloudTimeParams());

  ASSERT_EQ(pts.size(), static_cast<size_t>(ellipse_lio_core::kMaxScanPoints - 1));
  EXPECT_EQ(pts.back().x, static_cast<float>(ellipse_lio_core::kMaxScanPoints - 1));
}
