#include "agv_arbiter/command_switcher.hpp"

#include "agv_interfaces/msg/controller_status.hpp"

namespace agv_arbiter
{

bool mode_is_valid(std::uint8_t mode)
{
  return mode >= agv_interfaces::srv::SetControlMode::Request::MODE_STOP &&
         mode <= agv_interfaces::srv::SetControlMode::Request::MODE_NMPC;
}

std::uint8_t mode_to_controller(std::uint8_t mode)
{
  using Request = agv_interfaces::srv::SetControlMode::Request;
  using ControllerStatus = agv_interfaces::msg::ControllerStatus;
  switch (mode) {
    case Request::MODE_MANUAL:
      return ControllerStatus::CONTROLLER_MANUAL;
    case Request::MODE_NAV:
      return ControllerStatus::CONTROLLER_DWB;
    case Request::MODE_NMPC:
      return ControllerStatus::CONTROLLER_NMPC;
    default:
      return ControllerStatus::CONTROLLER_NONE;
  }
}

}  // namespace agv_arbiter
