#pragma once

#include <cstdint>
#include <string>

#include "agv_interfaces/msg/wheel_command.hpp"

namespace agv_arbiter
{

bool validate_command(
  const agv_interfaces::msg::WheelCommand & command,
  std::uint64_t now_ns,
  std::string & reason);

}  // namespace agv_arbiter
