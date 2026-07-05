#include "my_slam/frontend/frontend.hpp"
#include "my_slam/msg/frontend_debug.hpp"
#include "my_slam/sensor/laser_scan.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace my_slam
{
namespace
{

int checkedPositiveInt(std::int64_t value, const char * parameter_name)
{
  if (value <= 0 || value > std::numeric_limits<int>::max()) {
    throw std::invalid_argument(std::string(parameter_name) + " is outside the supported range");
  }
  return static_cast<int>(value);
}

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & quaternion)
{
  const double sine = 2.0 *
    (quaternion.w * quaternion.z + quaternion.x * quaternion.y);
  const double cosine = 1.0 - 2.0 *
    (quaternion.y * quaternion.y + quaternion.z * quaternion.z);
  return std::atan2(sine, cosine);
}

geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.z = std::sin(0.5 * yaw);
  quaternion.w = std::cos(0.5 * yaw);
  return quaternion;
}

bool isPastExtrapolation(const tf2::TransformException & error)
{
  const std::string message = error.what();
  return message.find("extrapolation into the past") != std::string::npos ||
         message.find("TF_OLD_DATA") != std::string::npos;
}

}  // namespace

/// ROS 2 adapter for the stateful odometry-predicted scan-matching frontend.
class SlamNode : public rclcpp::Node
{
public:
  SlamNode()
  : Node("my_slam"),
    map_frame_(declare_parameter<std::string>("map_frame", "map")),
    odom_frame_(declare_parameter<std::string>("odom_frame", "odom")),
    map_topic_(declare_parameter<std::string>("map_topic", "/my_slam/map")),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    if (map_frame_ == odom_frame_) {
      throw std::invalid_argument("map_frame and odom_frame must differ when publishing correction TF");
    }

    const SlamSystemConfig mapping_config{
      checkedPositiveInt(declare_parameter<std::int64_t>("map_width", 400), "map_width"),
      checkedPositiveInt(declare_parameter<std::int64_t>("map_height", 400), "map_height"),
      declare_parameter<double>("map_resolution", 0.05),
      declare_parameter<double>("map_origin_x", -10.0),
      declare_parameter<double>("map_origin_y", -10.0)};
    const CorrelativeMatcherConfig matcher_config{
      declare_parameter<double>("matcher.linear_search_window", 0.20),
      declare_parameter<double>("matcher.angular_search_window", 0.15),
      declare_parameter<double>("matcher.coarse_linear_step", 0.05),
      declare_parameter<double>("matcher.coarse_angular_step", 0.05),
      declare_parameter<double>("matcher.fine_linear_step", 0.01),
      declare_parameter<double>("matcher.fine_angular_step", 0.01),
      declare_parameter<double>("matcher.minimum_score", 0.55),
      static_cast<std::size_t>(checkedPositiveInt(
        declare_parameter<std::int64_t>("matcher.minimum_valid_points", 30),
        "matcher.minimum_valid_points")),
      static_cast<std::size_t>(checkedPositiveInt(
        declare_parameter<std::int64_t>("matcher.point_stride", 2),
        "matcher.point_stride"))};
    frontend_ = std::make_unique<Frontend>(FrontendConfig{
        mapping_config,
        matcher_config,
        static_cast<std::size_t>(checkedPositiveInt(
          declare_parameter<std::int64_t>("matcher.bootstrap_scans", 10),
          "matcher.bootstrap_scans")),
        declare_parameter<bool>("matcher.apply_corrections", true),
        declare_parameter<double>("frontend.keyframe_translation_threshold", 0.50),
        declare_parameter<double>("frontend.keyframe_rotation_threshold", 0.35),
        {declare_parameter<bool>("frontend.submaps.enabled", true),
          static_cast<std::size_t>(checkedPositiveInt(
            declare_parameter<std::int64_t>("frontend.submaps.keyframes_per_submap", 8),
            "frontend.submaps.keyframes_per_submap")),
          {declare_parameter<bool>("frontend.submaps.loop_closure.enabled", true),
            static_cast<std::size_t>(checkedPositiveInt(
              declare_parameter<std::int64_t>(
                "frontend.submaps.loop_closure.minimum_submap_index_gap", 3),
              "frontend.submaps.loop_closure.minimum_submap_index_gap")),
            declare_parameter<double>(
              "frontend.submaps.loop_closure.maximum_candidate_distance", 2.5),
            static_cast<std::size_t>(checkedPositiveInt(
              declare_parameter<std::int64_t>(
                "frontend.submaps.loop_closure.maximum_candidates", 3),
              "frontend.submaps.loop_closure.maximum_candidates")),
            declare_parameter<double>(
              "frontend.submaps.loop_closure.minimum_validation_score", 0.55),
            static_cast<std::size_t>(checkedPositiveInt(
              declare_parameter<std::int64_t>(
                "frontend.submaps.loop_closure.minimum_validation_points", 20),
              "frontend.submaps.loop_closure.minimum_validation_points")),
            static_cast<std::size_t>(checkedPositiveInt(
              declare_parameter<std::int64_t>(
                "frontend.submaps.loop_closure.validation_cell_stride", 2),
              "frontend.submaps.loop_closure.validation_cell_stride")),
            declare_parameter<double>(
              "frontend.submaps.loop_closure.refinement_linear_search_window", 0.15),
            declare_parameter<double>(
              "frontend.submaps.loop_closure.refinement_angular_search_window", 0.10),
            declare_parameter<double>(
              "frontend.submaps.loop_closure.refinement_linear_step", 0.05),
            declare_parameter<double>(
              "frontend.submaps.loop_closure.refinement_angular_step", 0.05)}}});

    map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      map_topic_, rclcpp::QoS(1).reliable().transient_local());
    pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/my_slam/pose", 10);
    matched_pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/my_slam/matched_pose", 10);
    frontend_debug_publisher_ = create_publisher<my_slam::msg::FrontendDebug>(
      "/my_slam/frontend_debug", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr message) {
        handleScan(*message);
      });

    const double publish_period =
      declare_parameter<double>("map_publish_period_sec", 1.0);
    if (!std::isfinite(publish_period) || publish_period <= 0.0) {
      throw std::invalid_argument("map_publish_period_sec must be positive and finite");
    }
    map_timer_ = create_wall_timer(
      std::chrono::duration<double>(publish_period),
      [this]() {publishMap();});

    RCLCPP_INFO(
      get_logger(), "Frontend waiting for /scan (%s -> %s correction enabled)",
      odom_frame_.c_str(), map_frame_.c_str());
  }

private:
  bool lookupOdomFromLaser(
    const sensor_msgs::msg::LaserScan & message,
    geometry_msgs::msg::TransformStamped & odom_from_laser_message)
  {
    try {
      odom_from_laser_message = tf_buffer_.lookupTransform(
        odom_frame_, message.header.frame_id, message.header.stamp,
        rclcpp::Duration::from_seconds(0.1));
      return true;
    } catch (const tf2::TransformException & error) {
      if (isPastExtrapolation(error)) {
        try {
          odom_from_laser_message = tf_buffer_.lookupTransform(
            odom_frame_, message.header.frame_id, tf2::TimePointZero);
          ++latest_tf_fallback_count_;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Using latest TF for %s -> %s after timestamped lookup failed: %s",
            message.header.frame_id.c_str(), odom_frame_.c_str(), error.what());
          return true;
        } catch (const tf2::TransformException & fallback_error) {
          ++tf_skip_count_;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Skipping scan: cannot transform %s to %s (exact and latest failed): %s / %s",
            message.header.frame_id.c_str(), odom_frame_.c_str(),
            error.what(), fallback_error.what());
          return false;
        }
      }

      ++tf_skip_count_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Skipping scan: cannot transform %s to %s: %s",
        message.header.frame_id.c_str(), odom_frame_.c_str(), error.what());
      return false;
    }
  }

  void handleScan(const sensor_msgs::msg::LaserScan & message)
  {
    geometry_msgs::msg::TransformStamped odom_from_laser_message;
    if (!lookupOdomFromLaser(message, odom_from_laser_message)) {
      return;
    }

    const LaserScan scan = scan_converter_.convert(
      rclcpp::Time(message.header.stamp).seconds(),
      message.ranges, message.angle_min, message.angle_increment,
      message.range_min, message.range_max);
    const auto & translation = odom_from_laser_message.transform.translation;
    const SE2 odom_from_laser(
      translation.x, translation.y,
      yawFromQuaternion(odom_from_laser_message.transform.rotation));

    FrontendResult result{
      odom_from_laser, odom_from_laser,
      {odom_from_laser, 0.0, 0U, 0U, false}, false, false, false, 0U, 0U, 0U, 0U, 0U, 0U,
      0U, 0U};
    try {
      result = frontend_->process(scan, odom_from_laser);
    } catch (const std::exception & error) {
      ++invalid_scan_skip_count_;
      RCLCPP_WARN(get_logger(), "Skipping invalid scan: %s", error.what());
      return;
    }

    updateFrontendStats(result);
    publishFrontendDebug(message.header.stamp, scan, result);
    publishPose(message.header.stamp, result.selected_pose, pose_publisher_);
    if (result.matcher_ran && result.match.accepted) {
      publishPose(message.header.stamp, result.match.pose, matched_pose_publisher_);
    }
    publishMapToOdom(message.header.stamp, result.selected_pose, odom_from_laser);

    if (frontend_->processedScanCount() == 1U) {
      RCLCPP_INFO(
        get_logger(), "Accepted first scan with %zu beams in frame %s",
        scan.beams.size(), message.header.frame_id.c_str());
    }
    if (result.matcher_ran) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Frontend: %s score=%.3f support=%zu correction=(%.3f, %.3f, %.3f) "
        "acceptance_rate=%.1f%% avg_correction=%.3f keyframes=%zu latest=%s "
        "submaps=%zu frozen=%zu active_submap=%zu pose_graph=(nodes=%zu edges=%zu) "
        "loop=(candidates=%zu validated=%zu accepted=%zu) skips(tf=%zu invalid=%zu) "
        "latest_tf_fallbacks=%zu",
        result.used_match ? "MATCH" : "PREDICT",
        result.match.score, result.match.valid_points,
        result.selected_pose.x() - result.predicted_pose.x(),
        result.selected_pose.y() - result.predicted_pose.y(),
        SE2::normalizeAngle(result.selected_pose.theta() - result.predicted_pose.theta()),
        matcherRunCount() == 0U ? 0.0 : 100.0 *
        static_cast<double>(accepted_match_count_) / static_cast<double>(matcherRunCount()),
        processed_scan_count_ == 0U ? 0.0 : accumulated_translation_correction_ /
        static_cast<double>(processed_scan_count_),
        frontend_->keyframeCount(),
        result.keyframe_created ? "NEW" : "HOLD",
        frontend_->submapCount(),
        result.frozen_submap_count,
        result.active_submap_id,
        result.pose_graph_node_count,
        result.pose_graph_edge_count,
        result.loop_closure_candidate_count,
        result.loop_closure_validation_count,
        result.accepted_loop_closure_count,
        tf_skip_count_, invalid_scan_skip_count_, latest_tf_fallback_count_);
    }
  }

  void updateFrontendStats(const FrontendResult & result)
  {
    ++processed_scan_count_;
    const double dx = result.selected_pose.x() - result.predicted_pose.x();
    const double dy = result.selected_pose.y() - result.predicted_pose.y();
    accumulated_translation_correction_ += std::hypot(dx, dy);
    accumulated_angular_correction_ += std::abs(
      SE2::normalizeAngle(result.selected_pose.theta() - result.predicted_pose.theta()));

    if (!result.matcher_ran) {
      return;
    }

    ++matcher_ran_count_;
    if (result.match.accepted) {
      ++accepted_match_count_;
    } else {
      ++rejected_match_count_;
    }
  }

  void publishFrontendDebug(
    const builtin_interfaces::msg::Time & stamp,
    const LaserScan & scan,
    const FrontendResult & result)
  {
    my_slam::msg::FrontendDebug message;
    const double translation_correction = std::hypot(
      result.selected_pose.x() - result.predicted_pose.x(),
      result.selected_pose.y() - result.predicted_pose.y());
    const double angular_correction = std::abs(
      SE2::normalizeAngle(result.selected_pose.theta() - result.predicted_pose.theta()));

    message.stamp = stamp;
    message.beam_count = static_cast<std::uint32_t>(scan.beams.size());
    message.matcher_ran = result.matcher_ran;
    message.accepted = result.match.accepted;
    message.used_match = result.used_match;
    message.score = result.match.score;
    message.valid_points = static_cast<std::uint32_t>(result.match.valid_points);
    message.predicted_x = result.predicted_pose.x();
    message.predicted_y = result.predicted_pose.y();
    message.predicted_theta = result.predicted_pose.theta();
    message.selected_x = result.selected_pose.x();
    message.selected_y = result.selected_pose.y();
    message.selected_theta = result.selected_pose.theta();
    message.matched_x = result.match.pose.x();
    message.matched_y = result.match.pose.y();
    message.matched_theta = result.match.pose.theta();
    message.correction_translation = translation_correction;
    message.correction_theta = angular_correction;
    message.acceptance_rate = matcherRunCount() == 0U ? 0.0 : 100.0 *
      static_cast<double>(accepted_match_count_) / static_cast<double>(matcherRunCount());
    message.average_translation_correction = processed_scan_count_ == 0U ? 0.0 :
      accumulated_translation_correction_ / static_cast<double>(processed_scan_count_);
    message.average_angular_correction = processed_scan_count_ == 0U ? 0.0 :
      accumulated_angular_correction_ / static_cast<double>(processed_scan_count_);
    message.keyframe_created = result.keyframe_created;
    message.keyframe_count = static_cast<std::uint32_t>(frontend_->keyframeCount());
    message.active_submap_id = static_cast<std::uint32_t>(result.active_submap_id);
    message.submap_count = static_cast<std::uint32_t>(result.submap_count);
    message.frozen_submap_count = static_cast<std::uint32_t>(result.frozen_submap_count);
    message.pose_graph_node_count = static_cast<std::uint32_t>(result.pose_graph_node_count);
    message.pose_graph_edge_count = static_cast<std::uint32_t>(result.pose_graph_edge_count);
    message.loop_closure_candidate_count =
      static_cast<std::uint32_t>(result.loop_closure_candidate_count);
    message.loop_closure_validation_count =
      static_cast<std::uint32_t>(result.loop_closure_validation_count);
    message.accepted_loop_closures =
      static_cast<std::uint32_t>(result.accepted_loop_closure_count);
    message.rejected_matches = static_cast<std::uint32_t>(rejected_match_count_);
    message.tf_skips = static_cast<std::uint32_t>(tf_skip_count_);
    message.invalid_skips = static_cast<std::uint32_t>(invalid_scan_skip_count_);
    message.latest_tf_fallbacks = static_cast<std::uint32_t>(latest_tf_fallback_count_);
    frontend_debug_publisher_->publish(message);
  }

  std::size_t matcherRunCount() const
  {
    return matcher_ran_count_;
  }

  void publishPose(
    const builtin_interfaces::msg::Time & stamp,
    const SE2 & pose,
    const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & publisher)
  {
    geometry_msgs::msg::PoseStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = map_frame_;
    message.pose.position.x = pose.x();
    message.pose.position.y = pose.y();
    message.pose.orientation = quaternionFromYaw(pose.theta());
    publisher->publish(message);
  }

  void publishMapToOdom(
    const builtin_interfaces::msg::Time & stamp,
    const SE2 & map_from_laser,
    const SE2 & odom_from_laser)
  {
    const SE2 map_from_odom = map_from_laser.compose(odom_from_laser.inverse());
    geometry_msgs::msg::TransformStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = map_frame_;
    message.child_frame_id = odom_frame_;
    message.transform.translation.x = map_from_odom.x();
    message.transform.translation.y = map_from_odom.y();
    message.transform.rotation = quaternionFromYaw(map_from_odom.theta());
    tf_broadcaster_->sendTransform(message);
  }

  void publishMap()
  {
    if (frontend_->processedScanCount() == 0U) {
      return;
    }

    const OccupancyGrid & map = frontend_->map();
    nav_msgs::msg::OccupancyGrid message;
    message.header.stamp = now();
    message.header.frame_id = map_frame_;
    message.info.map_load_time = message.header.stamp;
    message.info.resolution = static_cast<float>(map.resolution());
    message.info.width = static_cast<std::uint32_t>(map.width());
    message.info.height = static_cast<std::uint32_t>(map.height());
    message.info.origin.position.x = map.originX();
    message.info.origin.position.y = map.originY();
    message.info.origin.orientation.w = 1.0;
    message.data.reserve(
      static_cast<std::size_t>(map.width()) * static_cast<std::size_t>(map.height()));
    for (int y = 0; y < map.height(); ++y) {
      for (int x = 0; x < map.width(); ++x) {
        message.data.push_back(map.toOccupancyValue(x, y));
      }
    }
    map_publisher_->publish(message);
  }

  std::string map_frame_;
  std::string odom_frame_;
  std::string map_topic_;
  LaserScanConverter scan_converter_;
  std::unique_ptr<Frontend> frontend_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr matched_pose_publisher_;
  rclcpp::Publisher<my_slam::msg::FrontendDebug>::SharedPtr frontend_debug_publisher_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  std::size_t processed_scan_count_{0U};
  std::size_t matcher_ran_count_{0U};
  std::size_t accepted_match_count_{0U};
  std::size_t rejected_match_count_{0U};
  std::size_t tf_skip_count_{0U};
  std::size_t latest_tf_fallback_count_{0U};
  std::size_t invalid_scan_skip_count_{0U};
  double accumulated_translation_correction_{0.0};
  double accumulated_angular_correction_{0.0};
};

}  // namespace my_slam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<my_slam::SlamNode>());
  rclcpp::shutdown();
  return 0;
}
