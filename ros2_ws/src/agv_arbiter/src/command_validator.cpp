#include "agv_arbiter/command_validator.hpp"

#include <cmath>

namespace agv_arbiter
{

bool validate_command(
  const agv_interfaces::msg::WheelCommand & command,
  std::uint64_t now_ns,
  std::string & reason)
{
  if (command.header.frame_id != "base_link") {
    reason = "command frame must be base_link";
    return false;
  }
  const auto valid_ns = static_cast<std::uint64_t>(
    command.valid_until.sec) * 1000000000ULL +
    static_cast<std::uint64_t>(command.valid_until.nanosec);
  if (valid_ns <= now_ns) {
    reason = "command is expired";
    return false;
  }
  const double values[] = {
    command.left_wheel_velocity,
    command.right_wheel_velocity,
    command.steering_angle,
    command.max_steering_velocity,
  };
  for (double value : values) {
    if (!std::isfinite(value)) {
      reason = "command contains non-finite values";
      return false;
    }
  }
  if (command.max_steering_velocity < 0.0) {
    reason = "max steering velocity must not be negative";
    return false;
  }
  if (
    command.kinematics_status ==
    agv_interfaces::msg::WheelCommand::KINEMATICS_UNREACHABLE)
  {
    reason = "command is kinematics-unreachable";
    return false;
  }
  return true;
}

}  // namespace agv_arbiter
