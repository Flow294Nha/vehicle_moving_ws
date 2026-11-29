#pragma once

#include <cstdint>

#include "agv_interfaces/srv/set_control_mode.hpp"

namespace agv_arbiter
{

bool mode_is_valid(std::uint8_t mode);
std::uint8_t mode_to_controller(std::uint8_t mode);

}  // namespace agv_arbiter
