#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include "coordinate_manager/frame_profile.hpp"
#include "coordinate_manager/transform_utils.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "urdf/model.h"

namespace coordinate_manager
{
namespace
{

struct EdgeSample
{
  bool seen{false};
  std::int64_t stamp_ns{0};
  std::int64_t received_ns{0};
  std::int64_t regression_detected_ns{0};
};

struct SensorSample
{
  bool seen{false};
  std::int64_t stamp_ns{0};
  std::string frame;
};

bool isFresh(
  const std::int64_t stamp_ns,
  const std::int64_t now_ns,
  const double max_age_s,
  const double future_tolerance_s,
  std::string & reason)
{
  const double age_s = static_cast<double>(now_ns - stamp_ns) / 1.0e9;
  if (age_s < -future_tolerance_s) {
    reason = "timestamp is in the future";
    return false;
  }
  if (age_s > max_age_s) {
    reason = "timestamp is stale";
    return false;
  }
  return true;
}

}  // namespace

class FrameManagerNode : public rclcpp::Node
{
public:
  FrameManagerNode()
  : Node("frame_manager"),
    buffer_(std::make_shared<tf2_ros::Buffer>(get_clock())),
    listener_(std::make_shared<tf2_ros::TransformListener>(*buffer_, this, true))
  {
    const auto profile_file = declare_parameter<std::string>("profile_file", "");
    const auto robot_description = declare_parameter<std::string>("robot_description", "");
    strict_mode_ = declare_parameter<bool>("strict_mode", true);
    publish_period_s_ = declare_parameter<double>("publish_period_s", 0.2);
    const auto tf_topic = declare_parameter<std::string>("tf_topic", "/tf");
    const auto tf_static_topic = declare_parameter<std::string>("tf_static_topic", "/tf_static");

    if (profile_file.empty()) {
      throw std::invalid_argument("Parameter 'profile_file' is required");
    }
    loaded_ = loadAndValidateProfile(profile_file);
    profile_ = loaded_.profile;

    if (!robot_description.empty()) {
      urdf_model_ = std::make_shared<urdf::Model>();
      if (!urdf_model_->initString(robot_description)) {
        urdf_error_ = "Unable to parse robot_description";
        urdf_model_.reset();
      }
    } else {
      urdf_error_ = "robot_description is empty; fixed transform value checks are unavailable";
    }

    auto tf_qos = rclcpp::QoS(rclcpp::KeepLast(200)).reliable();
    tf_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
      tf_topic, tf_qos,
      [this](const tf2_msgs::msg::TFMessage::SharedPtr message) {
        onTf(*message);
      });
    tf_static_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
      tf_static_topic, rclcpp::QoS(rclcpp::KeepLast(100)).transient_local().reliable(),
      [this](const tf2_msgs::msg::TFMessage::SharedPtr) {
        ++static_message_count_;
      });

    if (!profile_.perception.point_cloud_topic.empty()) {
      point_cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        profile_.perception.point_cloud_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr message) {
          point_cloud_.seen = true;
          point_cloud_.frame = message->header.frame_id;
          point_cloud_.stamp_ns =
            rclcpp::Time(message->header.stamp, get_clock()->get_clock_type()).nanoseconds();
        });
    }
    if (!profile_.perception.detection_topic.empty()) {
      detection_subscription_ = create_subscription<geometry_msgs::msg::PoseArray>(
        profile_.perception.detection_topic, rclcpp::QoS(10).reliable(),
        [this](const geometry_msgs::msg::PoseArray::SharedPtr message) {
          detection_.seen = true;
          detection_.frame = message->header.frame_id;
          detection_.stamp_ns =
            rclcpp::Time(message->header.stamp, get_clock()->get_clock_type()).nanoseconds();
        });
    }

    status_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "coordinate_manager/status", rclcpp::QoS(10).reliable());
    motion_publisher_ = create_publisher<std_msgs::msg::Bool>(
      "coordinate_manager/autonomous_motion_ready",
      rclcpp::QoS(1).reliable().transient_local());

    timer_ = create_wall_timer(
      std::chrono::duration<double>(publish_period_s_),
      [this]() {
        updateReadiness();
      });

    RCLCPP_INFO(
      get_logger(), "Loaded coordinate profile '%s' for robot '%s'",
      profile_.profile_id.c_str(), profile_.robot_id.c_str());
    if (!loaded_.validation.structural_valid) {
      for (const auto & error : loaded_.validation.structural_errors) {
        RCLCPP_ERROR(get_logger(), "Profile error: %s", error.c_str());
      }
    }
    for (const auto & error : loaded_.validation.ekf_errors) {
      RCLCPP_WARN(get_logger(), "EKF contract: %s", error.c_str());
    }
  }

private:
  void onTf(const tf2_msgs::msg::TFMessage & message)
  {
    const auto now_ns = now().nanoseconds();
    for (const auto & transform : message.transforms) {
      EdgeSample & sample = dynamic_edges_[makeEdgeKey(
          transform.header.frame_id, transform.child_frame_id)];
      const auto stamp_ns =
        rclcpp::Time(transform.header.stamp, get_clock()->get_clock_type()).nanoseconds();
      if (sample.seen && stamp_ns < sample.stamp_ns) {
        sample.regression_detected_ns = now_ns;
      }
      sample.seen = true;
      sample.stamp_ns = stamp_ns;
      sample.received_ns = now_ns;
    }
  }

  bool checkStaticEdge(const StaticEdge & edge, std::string & reason) const
  {
    if (!edge.required) {
      return true;
    }
    if (!urdf_model_) {
      reason = urdf_error_;
      return false;
    }
    geometry_msgs::msg::Transform expected;
    std::string urdf_error;
    if (!expectedFixedTransform(
        *urdf_model_, edge.parent, edge.child, expected, urdf_error))
    {
      reason = "URDF chain error: " + urdf_error;
      return false;
    }

    try {
      const auto actual = buffer_->lookupTransform(
        edge.parent, edge.child, rclcpp::Time(0));
      if (!transformsEquivalent(
          actual.transform, expected,
          profile_.health.static_translation_tolerance_m,
          profile_.health.static_rotation_tolerance_rad))
      {
        reason = "runtime fixed transform differs from URDF";
        return false;
      }
    } catch (const tf2::TransformException & error) {
      reason = error.what();
      return false;
    }
    return true;
  }

  bool checkFixedChain(std::string & reason)
  {
    if (!loaded_.validation.structural_valid) {
      reason = "coordinate profile is structurally invalid";
      return false;
    }
    for (const auto & edge : profile_.static_edges) {
      if (!checkStaticEdge(edge, reason)) {
        return false;
      }
    }
    return true;
  }

  const DynamicEdge * findDynamicEdge(const std::string & role) const
  {
    const auto it = std::find_if(
      profile_.dynamic_edges.begin(), profile_.dynamic_edges.end(),
      [&role](const DynamicEdge & edge) {return edge.role == role;});
    return it == profile_.dynamic_edges.end() ? nullptr : &(*it);
  }

  bool checkDynamicEdge(
    const std::string & role,
    const bool require_value_check,
    std::string & reason) const
  {
    const DynamicEdge * edge = findDynamicEdge(role);
    if (!edge) {
      reason = "dynamic edge role is not configured: " + role;
      return false;
    }
    const auto sample_it =
      dynamic_edges_.find(makeEdgeKey(edge->parent, edge->child));
    if (sample_it == dynamic_edges_.end() || !sample_it->second.seen) {
      reason = "no TF samples received for " + makeEdgeKey(edge->parent, edge->child);
      return false;
    }
    const auto & sample = sample_it->second;
    const auto now_ns = now().nanoseconds();
    if (sample.regression_detected_ns > 0 &&
      (now_ns - sample.regression_detected_ns) <
      static_cast<std::int64_t>(profile_.health.dynamic_transform_max_age_s * 1.0e9))
    {
      reason = "dynamic TF timestamp regressed";
      return false;
    }
    if (!isFresh(
        sample.stamp_ns, now_ns,
        profile_.health.dynamic_transform_max_age_s,
        profile_.health.future_tolerance_s, reason))
    {
      return false;
    }
    if (require_value_check) {
      try {
        const auto transform = buffer_->lookupTransform(
          edge->parent, edge->child, rclcpp::Time(0));
        if (!std::isfinite(transform.transform.translation.x) ||
          !std::isfinite(transform.transform.translation.y) ||
          !std::isfinite(transform.transform.translation.z) ||
          !std::isfinite(transform.transform.rotation.x) ||
          !std::isfinite(transform.transform.rotation.y) ||
          !std::isfinite(transform.transform.rotation.z) ||
          !std::isfinite(transform.transform.rotation.w))
        {
          reason = "dynamic transform contains non-finite values";
          return false;
        }
      } catch (const tf2::TransformException & error) {
        reason = error.what();
        return false;
      }
    }
    return true;
  }

  bool perceptionFrameAllowed(const std::string & frame) const
  {
    return std::find(
      profile_.perception.allowed_frames.begin(),
      profile_.perception.allowed_frames.end(), frame) !=
           profile_.perception.allowed_frames.end();
  }

  bool checkPerception(std::string & reason) const
  {
    const auto now_ns = now().nanoseconds();
    if (!point_cloud_.seen) {
      reason = "no point cloud received";
      return false;
    }
    if (!perceptionFrameAllowed(point_cloud_.frame)) {
      reason = "point cloud frame is not allowed: " + point_cloud_.frame;
      return false;
    }
    if (!isFresh(
        point_cloud_.stamp_ns, now_ns, profile_.perception.max_age_s,
        profile_.health.future_tolerance_s, reason))
    {
      reason = "point cloud " + reason;
      return false;
    }
    if (!detection_.seen) {
      reason = "no wheel detection output received";
      return false;
    }
    if (detection_.frame != profile_.frames.detection_frame) {
      reason = "detection frame '" + detection_.frame + "' must equal '" +
        profile_.frames.detection_frame + "'";
      return false;
    }
    if (!isFresh(
        detection_.stamp_ns, now_ns, profile_.perception.max_age_s,
        profile_.health.future_tolerance_s, reason))
    {
      reason = "wheel detection " + reason;
      return false;
    }
    if (detection_.frame != profile_.frames.base_link) {
      const rclcpp::Time query_time(
        detection_.stamp_ns, get_clock()->get_clock_type());
      if (!buffer_->canTransform(profile_.frames.base_link, detection_.frame, query_time)) {
        reason = "detection timestamp cannot be transformed to base_link";
        return false;
      }
    }
    return true;
  }

  void addValue(
    diagnostic_msgs::msg::DiagnosticStatus & status,
    const std::string & key,
    const std::string & value) const
  {
    diagnostic_msgs::msg::KeyValue item;
    item.key = key;
    item.value = value;
    status.values.push_back(item);
  }

  void updateReadiness()
  {
    Readiness current;
    current.l0 = loaded_.validation.structural_valid;
    current.l1 = current.l0 && checkFixedChain(current.reason);
    current.l2 = current.l1 &&
      checkDynamicEdge("ekf", true, current.reason) &&
      loaded_.validation.ekf_contract_valid;
    if (current.l1 && !current.l2 && !loaded_.validation.ekf_contract_valid) {
      current.reason = loaded_.validation.ekf_errors.empty() ?
        "EKF contract is not verified" : loaded_.validation.ekf_errors.front();
    }
    current.l3 = current.l2 && checkDynamicEdge("global_localization", true, current.reason);
    current.l4 = current.l3 && checkPerception(current.reason);
    current.l5 = current.l4 &&
      profile_.calibration_status == "calibrated" &&
      profile_.urdf_calibration_status == "calibrated";
    if (current.l4 && !current.l5) {
      if (profile_.calibration_status != "calibrated") {
        current.reason = "profile calibration_status is '" +
          profile_.calibration_status + "'; automatic motion is blocked";
      } else if (profile_.urdf_calibration_status != "calibrated") {
        current.reason = "URDF calibration_status is '" +
          profile_.urdf_calibration_status + "'; automatic motion is blocked";
      }
    }
    if (!current.l1 && current.reason.empty()) {
      current.reason = "base transform chain is unavailable";
    }
    if (!current.l2 && current.reason.empty()) {
      current.reason = "local state estimation is unavailable";
    }
    if (!current.l3 && current.reason.empty()) {
      current.reason = "global localization is unavailable";
    }
    if (!current.l4 && current.reason.empty()) {
      current.reason = "perception target is unavailable";
    }
    if (current.l5) {
      current.reason = "all coordinate readiness gates passed";
    }

    const int level =
      current.l5 ? 5 : current.l4 ? 4 : current.l3 ? 3 :
      current.l2 ? 2 : current.l1 ? 1 : 0;
    if (level != current_level_) {
      if (level > current_level_) {
        RCLCPP_INFO(get_logger(), "Coordinate readiness advanced to L%d: %s", level,
          current.reason.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "Coordinate readiness fell to L%d: %s", level,
          current.reason.c_str());
      }
      current_level_ = level;
    }

    diagnostic_msgs::msg::DiagnosticArray report;
    report.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "coordinate_manager/" + profile_.robot_id;
    status.hardware_id = profile_.robot_serial;
    status.level = current.l0 ? (
      current.l5 ? diagnostic_msgs::msg::DiagnosticStatus::OK :
      diagnostic_msgs::msg::DiagnosticStatus::WARN) :
      diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = current.reason;
    addValue(status, "level", std::to_string(level));
    addValue(status, "l0_config_valid", current.l0 ? "true" : "false");
    addValue(status, "l1_base_tf_ready", current.l1 ? "true" : "false");
    addValue(status, "l2_local_state_ready", current.l2 ? "true" : "false");
    addValue(status, "l3_global_localization_ready", current.l3 ? "true" : "false");
    addValue(status, "l4_perception_target_ready", current.l4 ? "true" : "false");
    addValue(status, "l5_autonomous_motion_ready", current.l5 ? "true" : "false");
    addValue(status, "profile_id", profile_.profile_id);
    addValue(status, "frame_prefix", profile_.frame_prefix);
    addValue(status, "ekf_contract_valid",
      loaded_.validation.ekf_contract_valid ? "true" : "false");
    report.status.push_back(status);
    status_publisher_->publish(report);

    std_msgs::msg::Bool motion;
    motion.data = current.l5 && strict_mode_;
    motion_publisher_->publish(motion);
  }

  struct Readiness
  {
    bool l0{false};
    bool l1{false};
    bool l2{false};
    bool l3{false};
    bool l4{false};
    bool l5{false};
    std::string reason;
  };

  LoadedProfile loaded_;
  FrameProfile profile_;
  bool strict_mode_{true};
  double publish_period_s_{0.2};
  std::shared_ptr<urdf::Model> urdf_model_;
  std::string urdf_error_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  std::unordered_map<std::string, EdgeSample> dynamic_edges_;
  SensorSample point_cloud_;
  SensorSample detection_;
  std::size_t static_message_count_{0};
  int current_level_{0};
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_subscription_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr detection_subscription_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr motion_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace coordinate_manager

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<coordinate_manager::FrameManagerNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("frame_manager"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
