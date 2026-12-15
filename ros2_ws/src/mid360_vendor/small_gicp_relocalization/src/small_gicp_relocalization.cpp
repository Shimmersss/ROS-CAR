// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

#include <cmath>
#include <stdexcept>

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity())
{
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  const auto odom_topic = this->declare_parameter<std::string>("correction_odom_topic", "");
  max_iterations_ = this->declare_parameter("max_iterations", 10);
  tracking_dist_sq_ = this->declare_parameter("tracking_dist_sq", 0.0);
  min_inliers_ = this->declare_parameter("min_inliers", 50);
  min_inlier_ratio_ = this->declare_parameter("min_inlier_ratio", 0.35);
  max_mean_error_ = this->declare_parameter("max_mean_error", 0.25);
  max_result_age_s_ = this->declare_parameter("max_result_age_s", 1.25);
  if (!std::isfinite(tracking_dist_sq_) || tracking_dist_sq_ < 0.0 ||
    max_iterations_ <= 0 || max_iterations_ > 50 || min_inliers_ <= 0 || !std::isfinite(min_inlier_ratio_) ||
    min_inlier_ratio_ <= 0.0 || min_inlier_ratio_ > 1.0 ||
    !std::isfinite(max_mean_error_) || max_mean_error_ <= 0.0 ||
    !std::isfinite(max_result_age_s_) || max_result_age_s_ <= 0.0)
  {
    throw std::invalid_argument("Invalid localization quality limits");
  }
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});
  this->declare_parameter("input_cloud_topic", "registered_scan");

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);

  // [x, y, z, roll, pitch, yaw] - init_pose parameters
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
  }
  previous_result_t_ = result_t_;

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  loadGlobalMap(prior_pcd_file_);
  health_pub_ = this->create_publisher<std_msgs::msg::Header>("/navigation/localization_health", 1);

  // Downsample points and convert them into pcl::PointCloud<pcl::PointCovariance>
  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, global_leaf_size_);

  // Estimate covariances of points
  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);

  // Create KdTree for target
  target_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target_, small_gicp::KdTreeBuilderOMP(num_threads_));

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, 10,
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  if (!odom_topic.empty()) {
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 1, std::bind(&SmallGicpRelocalizationNode::onOdometry, this, std::placeholders::_1));
  }

  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),  // 2 Hz
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this));

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this));
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
    throw std::runtime_error("Could not load PCD map: " + file_name);
  }
  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());

  if (global_map_->size() < static_cast<size_t>(min_inliers_)) {
    throw std::runtime_error("PCD map has too few points");
  }
  if (base_frame_ == lidar_frame_) {
    return;  // ROSCAR map points are already expressed in map.
  }

  // NOTE: Transform global pcd_map (based on `lidar_odom` frame) to the `odom` frame
  Eigen::Affine3d odom_to_lidar_odom;
  while (true) {
    try {
      auto tf_stamped = tf_buffer_->lookupTransform(
        base_frame_, lidar_frame_, this->now(), rclcpp::Duration::from_seconds(1.0));
      odom_to_lidar_odom = tf2::transformToEigen(tf_stamped.transform);
      RCLCPP_INFO_STREAM(
        this->get_logger(), "odom_to_lidar_odom: translation = "
                              << odom_to_lidar_odom.translation().transpose() << ", rpy = "
                              << odom_to_lidar_odom.rotation().eulerAngles(0, 1, 2).transpose());
      break;
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s Retrying...", ex.what());
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }
  pcl::transformPointCloud(*global_map_, *global_map_, odom_to_lidar_odom);
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  const rclcpp::Time stamp(msg->header.stamp);
  const double age = (this->now() - stamp).seconds();
  if (msg->header.frame_id != odom_frame_ || stamp.nanoseconds() <= 0 ||
    stamp <= last_scan_time_ || age < 0.0 || age > max_result_age_s_ || msg->width == 0)
  {
    return;
  }
  const auto received = std::chrono::steady_clock::now();
  if (std::chrono::duration<double>(received - last_scan_received_).count() > max_result_age_s_ ||
    (stamp - last_scan_time_).seconds() > max_result_age_s_)
  {
    accumulated_cloud_->clear();
    invalidateResult();
  }
  last_scan_time_ = stamp;
  last_scan_received_ = received;
  current_scan_frame_id_ = msg->header.frame_id;

  pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*msg, *scan);
  *accumulated_cloud_ += *scan;
}

void SmallGicpRelocalizationNode::performRegistration()
{
  if (accumulated_cloud_->empty()) {
    RCLCPP_WARN(this->get_logger(), "No accumulated points to process.");
    return;
  }

  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *accumulated_cloud_, registered_leaf_size_);

  accumulated_cloud_->clear();
  if (source_->size() < static_cast<size_t>(min_inliers_) ||
    target_->size() < static_cast<size_t>(min_inliers_))
  {
    invalidateResult();
    return;
  }

  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);

  // align() searches target_tree_ only. estimate_covariances_omp already
  // builds its own neighborhood index for the source.
  register_->reduction.num_threads = num_threads_;
  // LIO has already compensated vehicle motion in the odom frame. Only
  // tighten correspondences while tracking a fresh, verified correction.
  const bool tracking = tracking_dist_sq_ > 0.0 && tracking_dist_sq_ < max_dist_sq_ && validResult();
  register_->rejector.max_dist_sq = tracking ? tracking_dist_sq_ : max_dist_sq_;
  register_->optimizer.max_iterations = max_iterations_;

  auto result = register_->align(*target_, *source_, *target_tree_, previous_result_t_);

  if (tracking && !result.converged && result.T_target_source.matrix().allFinite() &&
    result.num_inliers >= static_cast<size_t>(min_inliers_) && validResult())
  {
    // One bounded retry on the same cloud, from the last verified seed.
    // Exclude more distant pairs that can alternate between adjacent surfaces.
    register_->rejector.max_dist_sq = tracking_dist_sq_ * (4.0 / 9.0);
    result = register_->align(*target_, *source_, *target_tree_, previous_result_t_);
  }

  const double inlier_ratio = static_cast<double>(result.num_inliers) / source_->size();
  const double mean_error = result.num_inliers ? result.error / result.num_inliers : INFINITY;
  if (!result.converged || !result.T_target_source.matrix().allFinite() ||
    result.num_inliers < static_cast<size_t>(min_inliers_) || inlier_ratio < min_inlier_ratio_ ||
    !std::isfinite(mean_error) || mean_error < 0.0 || mean_error > max_mean_error_)
  {
    invalidateResult();
    RCLCPP_WARN(
      this->get_logger(), "GICP rejected: converged=%d, iterations=%d, inliers=%zu, ratio=%.3f, mean error=%.3f",
      result.converged, static_cast<int>(result.iterations + 1), result.num_inliers, inlier_ratio, mean_error);
    return;
  }

  result_t_ = previous_result_t_ = result.T_target_source;
  accepted_scan_time_ = last_scan_time_;
  accepted_scan_received_ = last_scan_received_;
}

void SmallGicpRelocalizationNode::invalidateResult()
{
  accepted_scan_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  std_msgs::msg::Header status;
  status.frame_id = map_frame_;
  health_pub_->publish(status);
}

bool SmallGicpRelocalizationNode::validResult()
{
  if (accepted_scan_time_.nanoseconds() == 0) {
    return false;
  }
  const double age = (this->now() - accepted_scan_time_).seconds();
  const double steady_age =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - accepted_scan_received_).count();
  if (age < 0.0 || age > max_result_age_s_ || steady_age > max_result_age_s_) {
    invalidateResult();
    return false;
  }
  return true;
}

void SmallGicpRelocalizationNode::publishTransform()
{
  if (!validResult()) {
    return;
  }

  std_msgs::msg::Header status;
  status.frame_id = map_frame_;
  status.stamp = accepted_scan_time_;
  health_pub_->publish(status);

  if (!odom_sub_) {
    sendCorrection(last_scan_time_ + rclcpp::Duration::from_seconds(0.1));
  }
}

void SmallGicpRelocalizationNode::onOdometry(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  // Apply the accepted rigid map correction at the exact odom->base sample.
  // This does not advance the independently checked registration evidence.
  const rclcpp::Time stamp(msg->header.stamp);
  const double age = (this->now() - stamp).seconds();
  if (msg->header.frame_id != odom_frame_ || msg->child_frame_id != robot_base_frame_ ||
    stamp <= last_correction_ || stamp < accepted_scan_time_ ||
    age < 0.0 || age > 0.5 || !validResult())
  {
    return;
  }
  last_correction_ = stamp;
  sendCorrection(stamp);
}

void SmallGicpRelocalizationNode::sendCorrection(const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped transform_stamped;
  transform_stamped.header.stamp = stamp;
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = result_t_.translation();
  const Eigen::Quaterniond rotation(result_t_.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_stamped);
}

void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  const auto & p = msg->pose.pose.position;
  const auto & q = msg->pose.pose.orientation;
  const Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
  if (msg->header.frame_id != map_frame_ || !std::isfinite(p.x) || !std::isfinite(p.y) ||
    !std::isfinite(p.z) || !orientation.coeffs().allFinite() ||
    std::abs(orientation.squaredNorm() - 1.0) > 0.01)
  {
    RCLCPP_WARN(this->get_logger(), "Ignoring invalid initial pose");
    return;
  }

  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << p.x, p.y, p.z;
  map_to_robot_base.linear() = orientation.normalized().toRotationMatrix();

  try {
    auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, current_scan_frame_id_, tf2::TimePointZero);
    Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    previous_result_t_ = map_to_odom;
    accumulated_cloud_->clear();
    invalidateResult();
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      robot_base_frame_.c_str(), current_scan_frame_id_.c_str(), ex.what());
  }
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
