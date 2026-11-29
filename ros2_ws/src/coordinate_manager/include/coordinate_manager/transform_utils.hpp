#pragma once

#include <string>

#include "geometry_msgs/msg/transform.hpp"

namespace urdf
{
class ModelInterface;
}

namespace coordinate_manager
{

bool isValidFrameName(const std::string & frame);

bool hasFramePrefix(const std::string & frame, const std::string & prefix);

bool transformsEquivalent(
  const geometry_msgs::msg::Transform & actual,
  const geometry_msgs::msg::Transform & expected,
  double translation_tolerance_m,
  double rotation_tolerance_rad);

bool expectedFixedTransform(
  const urdf::ModelInterface & model,
  const std::string & root_frame,
  const std::string & leaf_frame,
  geometry_msgs::msg::Transform & transform,
  std::string & error);

std::string makeEdgeKey(const std::string & parent, const std::string & child);

}  // namespace coordinate_manager
