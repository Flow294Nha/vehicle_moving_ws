#include "agv_arbiter/command_switcher.hpp"
#include "agv_arbiter/command_validator.hpp"
#include "agv_interfaces/msg/controller_status.hpp"
#include "agv_interfaces/msg/wheel_command.hpp"

#include "gtest/gtest.h"

TEST(CommandValidator, RejectsNonBaseLink)
{
  agv_interfaces::msg::WheelCommand command;
  command.header.frame_id = "map";
  std::string reason;
  EXPECT_FALSE(agv_arbiter::validate_command(command, 0, reason));
  EXPECT_FALSE(reason.empty());
}

TEST(CommandSwitcher, MapsModesToControllers)
{
  using Request = agv_interfaces::srv::SetControlMode::Request;
  using ControllerStatus = agv_interfaces::msg::ControllerStatus;
  EXPECT_EQ(
    agv_arbiter::mode_to_controller(Request::MODE_NAV),
    ControllerStatus::CONTROLLER_DWB);
  EXPECT_EQ(
    agv_arbiter::mode_to_controller(Request::MODE_NMPC),
    ControllerStatus::CONTROLLER_NMPC);
  EXPECT_EQ(
    agv_arbiter::mode_to_controller(Request::MODE_MANUAL),
    ControllerStatus::CONTROLLER_MANUAL);
}
