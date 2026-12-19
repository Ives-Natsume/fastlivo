#pragma once

#include <cstddef>
#include <string>

#include <Eigen/Geometry>
#include <opencv2/core/mat.hpp>
#include <rosbag/bag.h>
#include <sensor_msgs/PointCloud2.h>

#include "utils/types.h"

class GsBagExporter
{
public:
  GsBagExporter(const std::string &path, double period, const Eigen::Isometry3d &imu_from_lidar,
                const Eigen::Isometry3d &imu_from_camera);

  void cacheScan(double time, const PointCloudXYZI &scan);
  bool hasScan(double time) const;
  void writeFrame(double time, const cv::Mat &bgr, const Eigen::Matrix3d &rotation, const Eigen::Vector3d &position);
  void finish();

private:
  std::string path_;
  std::string active_path_;
  double period_;
  Eigen::Isometry3d imu_from_lidar_;
  Eigen::Isometry3d imu_from_camera_;
  rosbag::Bag bag_;
  sensor_msgs::PointCloud2 scan_;
  double scan_time_ = 0.0;
  double last_written_ = 0.0;
  std::size_t frames_written_ = 0;
};
