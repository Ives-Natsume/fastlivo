#include "gs_bag_exporter.h"

#include <cerrno>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <system_error>

#include <cv_bridge/cv_bridge.h>
#include <fcntl.h>
#include <nav_msgs/Odometry.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/console.h>
#include <sensor_msgs/image_encodings.h>
#include <unistd.h>

namespace
{
constexpr char world_frame[] = "camera_init";
constexpr char imu_frame[] = "imu_link";
constexpr char lidar_frame[] = "livox_frame";
constexpr char camera_frame[] = "camera_color_optical_frame";

nav_msgs::Odometry makeOdometry(const ros::Time &stamp, const char *frame, const Eigen::Isometry3d &pose)
{
  nav_msgs::Odometry msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = world_frame;
  msg.child_frame_id = frame;
  const Eigen::Quaterniond orientation = Eigen::Quaterniond(pose.linear()).normalized();
  msg.pose.pose.position.x = pose.translation().x();
  msg.pose.pose.position.y = pose.translation().y();
  msg.pose.pose.position.z = pose.translation().z();
  msg.pose.pose.orientation.x = orientation.x();
  msg.pose.pose.orientation.y = orientation.y();
  msg.pose.pose.orientation.z = orientation.z();
  msg.pose.pose.orientation.w = orientation.w();
  return msg;
}
} // namespace

GsBagExporter::GsBagExporter(const std::string &path, double period, const Eigen::Isometry3d &imu_from_lidar,
                             const Eigen::Isometry3d &imu_from_camera)
    : path_(path), active_path_(path + ".active"), period_(period),
      imu_from_lidar_(imu_from_lidar), imu_from_camera_(imu_from_camera)
{
  if (!std::isfinite(period_) || period_ <= 0.0)
    throw std::invalid_argument("GS export period must be finite and positive");
  const std::filesystem::path output(path_);
  if (!output.is_absolute() || output.extension() != ".bag")
    throw std::invalid_argument("GS export requires an absolute .bag path");
  if (std::filesystem::exists(std::filesystem::symlink_status(output)))
    throw std::runtime_error("GS export output already exists: " + path_);

  const int fd = ::open(active_path_.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0666);
  if (fd < 0)
    throw std::system_error(errno, std::generic_category(), active_path_);
  ::close(fd);
  bag_.open(active_path_, rosbag::bagmode::Write);
}

void GsBagExporter::cacheScan(double time, const PointCloudXYZI &scan)
{
  scan_.data.clear();
  if (scan.empty() || (frames_written_ != 0 && (time <= last_written_ || time - last_written_ + 1e-6 < period_)))
    return;
  pcl::toROSMsg(scan, scan_);
  scan_time_ = time;
}

bool GsBagExporter::hasScan(double time) const
{
  return !scan_.data.empty() && std::abs(scan_time_ - time) < 1e-5;
}

void GsBagExporter::writeFrame(double time, const cv::Mat &bgr, const Eigen::Matrix3d &rotation,
                               const Eigen::Vector3d &position)
{
  ros::Time stamp;
  stamp.fromSec(time);
  scan_.header.stamp = stamp;
  scan_.header.frame_id = lidar_frame;
  std_msgs::Header image_header;
  image_header.stamp = stamp;
  image_header.frame_id = camera_frame;
  const auto image = cv_bridge::CvImage(image_header, sensor_msgs::image_encodings::BGR8, bgr).toImageMsg();

  Eigen::Isometry3d world_from_imu = Eigen::Isometry3d::Identity();
  world_from_imu.linear() = rotation;
  world_from_imu.translation() = position;
  bag_.write("/origin_img", stamp, *image);
  bag_.write("/cloud_registered_body", stamp, scan_);
  bag_.write("/aft_mapped_to_init", stamp, makeOdometry(stamp, imu_frame, world_from_imu));
  bag_.write("/aft_mapped_to_init_lidar", stamp, makeOdometry(stamp, lidar_frame, world_from_imu * imu_from_lidar_));
  bag_.write("/aft_mapped_to_init_cam", stamp, makeOdometry(stamp, camera_frame, world_from_imu * imu_from_camera_));
  scan_.data.clear();
  last_written_ = time;
  ++frames_written_;
}

void GsBagExporter::finish()
{
  bag_.close();
  if (frames_written_ == 0)
  {
    std::filesystem::remove(active_path_);
    throw std::runtime_error("GS export received no synchronized LiDAR/image frames");
  }
  // Publish the closed bag without replacing a destination created during replay.
  std::filesystem::create_hard_link(active_path_, path_);
  std::filesystem::remove(active_path_);
  ROS_INFO_STREAM("GS export: wrote " << frames_written_ << " synchronized frames to " << path_);
}
