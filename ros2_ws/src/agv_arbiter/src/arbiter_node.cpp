#include <chrono>
#include <cmath>
#include <optional>
#include <string>

#include "agv_arbiter/command_limiter.hpp"
#include "agv_arbiter/command_switcher.hpp"
#include "agv_arbiter/command_validator.hpp"
#include "agv_interfaces/msg/controller_status.hpp"
#include "agv_interfaces/msg/data_quality.hpp"
#include "agv_interfaces/msg/motion_command.hpp"
#include "agv_interfaces/msg/wheel_command.hpp"
#include "agv_interfaces/srv/set_control_mode.hpp"
#include "rclcpp/rclcpp.hpp"

namespace agv_arbiter
{

using ControllerStatus = agv_interfaces::msg::ControllerStatus;
using DataQuality = agv_interfaces::msg::DataQuality;
using MotionCommand = agv_interfaces::msg::MotionCommand;
using WheelCommand = agv_interfaces::msg::WheelCommand;
using SetControlMode = agv_interfaces::srv::SetControlMode;

class ArbiterNode : public rclcpp::Node
{
public:
  ArbiterNode()
  : Node("agv_arbiter")
  {
    command_timeout_s_ = declare_parameter("command_timeout_s", 0.25);
    command_ttl_s_ = declare_parameter("command_ttl_s", 0.15);
    switch_hold_s_ = declare_parameter("switch_hold_s", 0.10);
    status_publish_period_s_ = declare_parameter("status_publish_period_s", 0.10);
    update_rate_hz_ = declare_parameter("update_rate_hz", 50.0);
    max_wheel_velocity_ = declare_parameter("max_wheel_velocity", 12.0);
    max_steering_angle_ = declare_parameter("max_steering_angle", 0.0);

    command_pub_ = create_publisher<WheelCommand>("/control/command", 10);
    status_pub_ = create_publisher<ControllerStatus>(
      "/control/active_controller",
      rclcpp::QoS(1).reliable().transient_local());
    nav_sub_ = create_subscription<WheelCommand>(
      "/control/nav_command", 10,
      [this](WheelCommand::SharedPtr msg) {on_proposal(Source::NAV, *msg);});
    nmpc_sub_ = create_subscription<WheelCommand>(
      "/control/nmpc_command", 10,
      [this](WheelCommand::SharedPtr msg) {on_proposal(Source::NMPC, *msg);});
    manual_sub_ = create_subscription<WheelCommand>(
      "/control/manual_command", 10,
      [this](WheelCommand::SharedPtr msg) {on_proposal(Source::MANUAL, *msg);});
    mode_service_ = create_service<SetControlMode>(
      "/control/set_control_mode",
      [this](
        const std::shared_ptr<SetControlMode::Request> request,
        std::shared_ptr<SetControlMode::Response> response) {
        handle_mode_request(*request, *response);
      });

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / update_rate_hz_),
      [this]() {on_timer();});

    publish_status(ControllerStatus::STATE_STOPPED);
    RCLCPP_INFO(get_logger(), "Arbiter ready: stop mode, switch_id=%llu",
      static_cast<unsigned long long>(switch_id_));
  }

private:
  enum class Source { NAV, NMPC, MANUAL };

  void handle_mode_request(
    const SetControlMode::Request & request,
    SetControlMode::Response & response)
  {
    if (!mode_is_valid(request.mode)) {
      response.accepted = false;
      response.switch_id = switch_id_;
      response.message = "unsupported mode";
      return;
    }
    response.switch_id = switch_id_;
    if (request.mode == current_mode_) {
      response.accepted = true;
      response.message = switching_ ? "switch already in progress" : "mode already active";
      return;
    }
    previous_mode_ = current_mode_;
    target_mode_ = request.mode;
    current_mode_ = request.mode;
    switch_id_ += 1;
    switching_ = true;
    switch_started_ = now();
    latest_ = {};
    publish_stop(switch_id_);
    publish_status(ControllerStatus::STATE_TRANSITIONING);
    response.accepted = true;
    response.switch_id = switch_id_;
    response.message = "switch started";
    RCLCPP_INFO(get_logger(), "Mode request accepted: %u -> %u, switch_id=%llu",
      previous_mode_, current_mode_,
      static_cast<unsigned long long>(switch_id_));
  }

  void on_proposal(Source source, const WheelCommand & command)
  {
    if (switching_ || command.switch_id != switch_id_) {
      return;
    }
    if (!source_matches_mode(source, current_mode_)) {
      return;
    }
    std::string reason;
    if (!validate_command(command, now().nanoseconds(), reason)) {
      return;
    }
    latest_ = limit_command(
      command, max_wheel_velocity_, max_steering_angle_);
    latest_rx_ = now();
  }

  void on_timer()
  {
    if (switching_) {
      const auto elapsed = now() - switch_started_;
      if (elapsed.seconds() >= switch_hold_s_) {
        switching_ = false;
        publish_status(
          current_mode_ == SetControlMode::Request::MODE_STOP ?
          ControllerStatus::STATE_STOPPED :
          ControllerStatus::STATE_ACTIVE);
        RCLCPP_INFO(get_logger(), "Arbiter switched to mode %u, switch_id=%llu",
          current_mode_,
          static_cast<unsigned long long>(switch_id_));
      } else {
        publish_stop(switch_id_);
      }
      return;
    }
    if ((now() - last_status_pub_).seconds() >= status_publish_period_s_) {
      publish_status(
        current_mode_ == SetControlMode::Request::MODE_STOP ?
        ControllerStatus::STATE_STOPPED :
        ControllerStatus::STATE_ACTIVE);
    }
    if (current_mode_ == SetControlMode::Request::MODE_STOP) {
      publish_stop(switch_id_);
      return;
    }
    if (!latest_ || now() - latest_rx_ > rclcpp::Duration::from_seconds(command_timeout_s_)) {
      publish_stop(switch_id_);
      return;
    }
    auto output = *latest_;
    output.header.stamp = now();
    output.sequence = output_sequence_++;
    output.switch_id = switch_id_;
    output.valid_until = now() + rclcpp::Duration::from_seconds(command_ttl_s_);
    command_pub_->publish(output);
  }

  void publish_stop(std::uint64_t switch_id)
  {
    WheelCommand stop;
    stop.header.stamp = now();
    stop.header.frame_id = "base_link";
    stop.sequence = output_sequence_++;
    stop.switch_id = switch_id;
    stop.valid_until = now() + rclcpp::Duration::from_seconds(command_ttl_s_);
    stop.kinematics_status = WheelCommand::KINEMATICS_OK;
    command_pub_->publish(stop);
  }

  void publish_status(std::uint8_t state)
  {
    ControllerStatus status;
    status.header.stamp = now();
    status.header.frame_id = "base_link";
    status.sequence = status_sequence_++;
    status.switch_id = switch_id_;
    const auto controller = switching_ ?
      ControllerStatus::CONTROLLER_NONE :
      mode_to_controller(current_mode_);
    status.active_controller = controller;
    status.target_controller = switching_ ?
      mode_to_controller(target_mode_) : controller;
    status.previous_controller = mode_to_controller(previous_mode_);
    status.state = state;
    status.motion_mode = motion_mode_for(current_mode_);
    status.switched_at = now();
    status.reason = reason_;
    status.quality.status = DataQuality::STATUS_GOOD;
    status.quality.source = "agv_arbiter";
    last_status_pub_ = now();
    status_pub_->publish(status);
  }

  static bool source_matches_mode(Source source, std::uint8_t mode)
  {
    if (source == Source::NAV) {
      return mode == SetControlMode::Request::MODE_NAV;
    }
    if (source == Source::NMPC) {
      return mode == SetControlMode::Request::MODE_NMPC;
    }
    return mode == SetControlMode::Request::MODE_MANUAL;
  }

  static std::uint8_t motion_mode_for(std::uint8_t mode)
  {
    if (mode == SetControlMode::Request::MODE_NMPC) {
      return MotionCommand::MOTION_MODE_PRECISE_ALIGNMENT;
    }
    if (mode == SetControlMode::Request::MODE_NAV) {
      return MotionCommand::MOTION_MODE_NORMAL_NAVIGATION;
    }
    return MotionCommand::MOTION_MODE_STOP;
  }

  double command_timeout_s_;
  double command_ttl_s_;
  double switch_hold_s_;
  double status_publish_period_s_;
  double update_rate_hz_;
  double max_wheel_velocity_;
  double max_steering_angle_;
  std::uint8_t current_mode_ = SetControlMode::Request::MODE_STOP;
  std::uint8_t target_mode_ = SetControlMode::Request::MODE_STOP;
  std::uint8_t previous_mode_ = SetControlMode::Request::MODE_STOP;
  bool switching_ = false;
  std::uint64_t switch_id_ = 1;
  std::uint64_t output_sequence_ = 0;
  std::uint64_t status_sequence_ = 0;
  std::string reason_;
  std::optional<WheelCommand> latest_;
  rclcpp::Time latest_rx_;
  rclcpp::Time switch_started_;
  rclcpp::Time last_status_pub_;
  rclcpp::Publisher<WheelCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<ControllerStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<WheelCommand>::SharedPtr nav_sub_;
  rclcpp::Subscription<WheelCommand>::SharedPtr nmpc_sub_;
  rclcpp::Subscription<WheelCommand>::SharedPtr manual_sub_;
  rclcpp::Service<SetControlMode>::SharedPtr mode_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace agv_arbiter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<agv_arbiter::ArbiterNode>());
  rclcpp::shutdown();
  return 0;
}
