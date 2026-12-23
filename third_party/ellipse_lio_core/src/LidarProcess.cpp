// SPDX-License-Identifier: MIT
//
// Derived from EllipseLIO's src/lidar_processing.cpp
// (https://github.com/v4rl-ucy/ellipselio), MIT License, Copyright (c) 2026
// Rowan Border and Margarita Chli. See LidarProcess.h and
// THIRD_PARTY_NOTICES.md for what was ported/removed.
#include <ellipse_lio_core/LidarProcess.h>

#include <algorithm>
#include <cmath>

namespace ellipse_lio_core
{
LidarProcess::~LidarProcess() {}

LidarProcess::LidarProcess(LidarParams params, float map_resolution, LogFn log)
: log_(std::move(log)),
  process_pc_(new EllipseLioPointCloud()),
  ellipselio_pc_(new EllipseLioPointCloud()),
  params_(params)
{
  num_bins_ = static_cast<int>(std::ceil(params_.max_range + 1));
  scan_res_ = static_cast<float>(kPi * (params_.vertical_fov / (params_.scan_lines - 1)) / 180.0);

  bin_pcs_i_ = Eigen::ArrayXi::Zero(num_bins_);
  bin_pcs_sizes_ = Eigen::ArrayXi::Zero(num_bins_);
  bin_sizes_ = std::vector<std::atomic<int>>(num_bins_);
  bin_octrees_ = std::vector<iOctree::Octree>(num_bins_);
  bin_idxs_ = std::vector<std::vector<int>>(num_bins_, std::vector<int>(kMaxScanPoints));
  bin_pcs_ = std::vector<EllipseLioPointCloud>(num_bins_);
  bin_min_times_ = std::vector<TimeNs>(num_bins_, 0);
  bin_max_times_ = std::vector<TimeNs>(num_bins_, 0);

  std::fill(bin_sizes_.begin(), bin_sizes_.end(), 0);

  process_pc_->resize(kMaxScanPoints);
  ellipselio_pc_->reserve(kMaxProcPoints);

  bucket_sizes_ = std::vector<int>(num_bins_, 1);
  cnt_neighbours_ = std::vector<int>(num_bins_, 1);
  scan_line_sep_ = std::vector<float>(num_bins_, scan_res_);
  min_neighbours_ = std::vector<int>(num_bins_, kMinNeighbours);
  max_neighbours_ = std::vector<int>(num_bins_, kMaxNeighbours);
  search_radii_ = std::vector<float>(num_bins_, kMaxSearchRes);
  match_radii_ = std::vector<float>(num_bins_, kMaxSearchRes);
  octree_resolutions_ = std::vector<float>(num_bins_, kMinSearchRes);

#pragma omp parallel for
  for (int i = 0; i < num_bins_; i++) {
    float octree_res, search_rad, bucket_size, scan_line_sep, match_rad;

    scan_line_sep = (i + 1) * scan_res_;
    scan_line_sep = static_cast<float>(std::floor(scan_line_sep * 100.0) / 100.0);
    scan_line_sep = std::fmax(scan_line_sep, static_cast<float>(kMinBinRes));

    octree_res = (i + 1) * scan_res_;
    octree_res = static_cast<float>(std::floor(octree_res * 100.0) / 100.0);
    octree_res = std::fmax(octree_res, static_cast<float>(kMinBinRes));

    match_rad = static_cast<float>(std::fmin(std::fmax(10.0 * octree_res, kMinSearchRes), 10.0));
    search_rad =
      static_cast<float>(std::fmin(std::fmax(10.0 * octree_res, kMinSearchRes), kMaxSearchRes));

    bucket_size = kMaxNeighbours * std::pow(map_resolution, 2);
    bucket_size /= kPi * std::pow(search_rad, 2);
    bucket_size = std::fmin(std::ceil(bucket_size), static_cast<float>(kMinNeighbours));

    bucket_sizes_[i] = static_cast<int>(bucket_size);
    search_radii_[i] = search_rad;
    match_radii_[i] = match_rad;
    scan_line_sep_[i] = scan_line_sep;
    octree_resolutions_[i] = octree_res;

    bin_pcs_i_(i) = i;
    bin_pcs_[i].reserve(kMaxScanPoints);
    bin_octrees_[i].SetMaxNewPoints(kMaxScanPoints);
    // Room for a whole scan in one range bin: upstream's tenth of it overflows
    // with dense scans in confined places.
    bin_octrees_[i].SetMaxOctants(kMaxScanPoints + 1);
  }
}

void LidarProcess::ConvertScan(const LidarPointVector & points)
{
  int rej_points = 0;
  const int num_points = std::min(static_cast<int>(points.size()), kMaxScanPoints);

  std::fill(bin_sizes_.begin(), bin_sizes_.end(), 0);

  // Serial, unlike upstream: the order of the points inside a bin decides
  // which ones the octree filter keeps, so it must not depend on the threads.
  for (int i = 0; i < num_points; i++) {
    const LidarPoint & sp = points[i];
    EllipseLioPoint & dp = process_pc_->points[i];

    dp.x = sp.x;
    dp.y = sp.y;
    dp.z = sp.z;
    dp.intensity = sp.intensity;

    dp.time_secs = static_cast<uint32_t>(sp.t / 1000000000);
    dp.time_nsecs = static_cast<uint32_t>(sp.t % 1000000000);

    const float range = std::sqrt(dp.x * dp.x + dp.y * dp.y + dp.z * dp.z);

    if (
      range < params_.min_range || range > params_.max_range || std::isnan(range) ||
      std::isinf(range)) {
      rej_points++;
      continue;
    }

    const int bin_idx = static_cast<int>(std::floor(range));
    dp.bin_idx = bin_idx;
    bin_idxs_[bin_idx][bin_sizes_[bin_idx]++] = i;
  }

  const int proc_points = num_points - rej_points;

  float mean_bin = 0, mean_num = 0;
  for (int i = 0; i < num_bins_; i++) {
    if (mean_num > 0.5 * proc_points && bin_sizes_[i] < 0.01 * proc_points) {
      break;
    }
    mean_num += bin_sizes_[i];
    mean_bin += i * bin_sizes_[i];
  }

  mean_bin_ = static_cast<int>(std::floor(mean_bin / mean_num));
  start_bin_ = std::min(mean_bin_, static_cast<int>(kMaxStartBin));
}

void LidarProcess::feedScan(const LidarPointVector & points)
{
  lidar_counter_++;

  lidar_time_offset_ = 0.0;
  if (!points.empty()) {
    const auto last = std::max_element(
      points.begin(), points.end(),
      [](const LidarPoint & a, const LidarPoint & b) { return a.t < b.t; });
    if (last->t < lidar_end_time_) {
      lidar_time_offset_ = toSeconds(lidar_end_time_ - last->t);
      if (log_) {
        log_(2, "LidarProcess: WARNING: Lidar time offset detected!");
      }
    }
  }

  std::lock_guard<std::mutex> lck(lidar_mutex_);

  ConvertScan(points);

  int end_bin = num_bins_;
  int prev_start_bin = -1;
  while (start_bin_ > prev_start_bin && prev_start_bin < kMaxStartBin) {
#pragma omp parallel for
    for (int i = 0; i < end_bin; i++) {
      std::vector<int> new_idxs, added_idxs;
      if (!bin_sizes_[i]) {
        continue;
      }

      bin_pcs_sizes_[i] = 0;
      bin_pcs_[i].clear();
      bin_octrees_[i].clear();

      bin_octrees_[i].SetBucketSize(1);
      bin_octrees_[i].SetMinExtent(octree_resolutions_[std::max(i, start_bin_)]);
      bin_octrees_[i].Update(*process_pc_, bin_sizes_[i], bin_idxs_[i], added_idxs, new_idxs);

      if (!added_idxs.size()) {
        continue;
      }
      bin_pcs_[i] = EllipseLioPointCloud(*process_pc_, added_idxs);
      bin_pcs_sizes_[i] = static_cast<int>(bin_pcs_[i].size());
      SetMinMaxTime(i);

      bin_idxs_[i] = added_idxs;
      bin_sizes_[i] = bin_pcs_sizes_[i];
    }

    float mean_bin = 0, mean_num = 0;
    int proc_points = bin_pcs_sizes_.sum();
    for (int i = 0; i < num_bins_; i++) {
      if (mean_num > 0.5 * proc_points && bin_sizes_[i] < 0.01 * proc_points) {
        break;
      }
      mean_num += bin_sizes_[i];
      mean_bin += i * bin_sizes_[i];
    }

    prev_start_bin = start_bin_;
    mean_bin_ = static_cast<int>(std::floor(mean_bin / mean_num));
    start_bin_ = std::min(mean_bin_, static_cast<int>(kMaxStartBin));
    end_bin = start_bin_;
  }

  ellipselio_pc_->clear();
  bool init_time = true;
  for (int i = 0; i < num_bins_; i++) {
    if (!bin_pcs_sizes_[i]) {
      continue;
    }
    if ((ellipselio_pc_->size() + bin_pcs_[i].size()) > kMaxProcPoints) {
      break;
    }

    *ellipselio_pc_ += bin_pcs_[i];

    if (init_time) {
      lidar_start_time_ = bin_min_times_[i];
      lidar_end_time_ = bin_max_times_[i];
      init_time = false;
    } else {
      lidar_start_time_ = std::min(lidar_start_time_, bin_min_times_[i]);
      lidar_end_time_ = std::max(lidar_end_time_, bin_max_times_[i]);
    }
  }
  lidar_has_data_ = true;
}

void LidarProcess::ClearBins()
{
#pragma omp parallel for
  for (int i = 0; i < num_bins_; i++) {
    if (!bin_pcs_sizes_[i]) {
      continue;
    }
    bin_pcs_sizes_[i] = 0;
    bin_pcs_[i].clear();
    bin_octrees_[i].clear();
  }
}

void LidarProcess::ClearPointCloud()
{
  std::lock_guard<std::mutex> lck(lidar_mutex_);
  ClearBins();
  lidar_has_data_ = false;
}

bool LidarProcess::GetPointCloud(
  EllipseLioPointCloudPtr pc, TimeNs * start_time, TimeNs * end_time,
  Eigen::ArrayXi * bin_pcs_sizes, int * start_bin, int * mean_bin)
{
  if (!lidar_has_data_) {
    return false;
  }

  std::lock_guard<std::mutex> lck(lidar_mutex_);
  *mean_bin = mean_bin_;
  *start_bin = start_bin_;
  if (pc->empty()) {
    *start_time = lidar_start_time_;
  }
  *end_time = lidar_end_time_;
  *pc += *ellipselio_pc_;
  *bin_pcs_sizes += bin_pcs_sizes_;
  ClearBins();
  lidar_has_data_ = false;

  return true;
}

void LidarProcess::SetMinMaxTime(int bin_idx)
{
  const TimeNs t1 = pointTime(bin_pcs_[bin_idx].points[0]);
  bin_min_times_[bin_idx] = t1;
  bin_max_times_[bin_idx] = t1;
  for (size_t i = 1; i < bin_pcs_[bin_idx].size(); i++) {
    const TimeNs t2 = pointTime(bin_pcs_[bin_idx].points[i]);
    bin_min_times_[bin_idx] = std::min(bin_min_times_[bin_idx], t2);
    bin_max_times_[bin_idx] = std::max(bin_max_times_[bin_idx], t2);
  }
}

}  // namespace ellipse_lio_core
