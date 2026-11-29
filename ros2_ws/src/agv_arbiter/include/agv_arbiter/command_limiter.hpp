#pragma once

#include "agv_interfaces/msg/wheel_command.hpp"

namespace agv_arbiter
{

agv_interfaces::msg::WheelCommand limit_command(
  const agv_interfaces::msg::WheelCommand & command,
  double max_wheel_velocity,
  double max_steering_angle);

}  // namespace agv_arbiter
