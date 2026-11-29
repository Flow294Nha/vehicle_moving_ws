#include "agv_arbiter/command_limiter.hpp"

#include <algorithm>

namespace agv_arbiter
{

agv_interfaces::msg::WheelCommand limit_command(
  const agv_interfaces::msg::WheelCommand & command,
  double max_wheel_velocity,
  double max_steering_angle)
{
  auto limited = command;
  auto clamp = [](double value, double limit) {
    return std::max(-limit, std::min(limit, value));
  };
  limited.left_wheel_velocity = clamp(
    limited.left_wheel_velocity, max_wheel_velocity);
  limited.right_wheel_velocity = clamp(
    limited.right_wheel_velocity, max_wheel_velocity);
  if (max_steering_angle > 0.0) {
    limited.steering_angle = clamp(
      limited.steering_angle, max_steering_angle);
  }
  return limited;
}

}  // namespace agv_arbiter
