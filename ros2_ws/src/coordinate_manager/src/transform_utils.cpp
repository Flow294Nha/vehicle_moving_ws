#include "coordinate_manager/transform_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/convert.h"
#include "urdf_model/model.h"

namespace coordinate_manager
{
namespace
{

bool isFinite(double value)
{
  return std::isfinite(value);
}

tf2::Transform jointTransform(const urdf::Joint & joint)
{
  const auto & origin = joint.parent_to_joint_origin_transform;
  const tf2::Vector3 translation(
    origin.position.x, origin.position.y, origin.position.z);
  const tf2::Quaternion rotation(
    origin.rotation.x, origin.rotation.y, origin.rotation.z, origin.rotation.w);
  return tf2::Transform(rotation.normalized(), translation);
}

}  // namespace

bool isValidFrameName(const std::string & frame)
{
  if (frame.empty() || frame.front() == '/' || frame.find_first_of(" \t\r\n") != std::string::npos) {
    return false;
  }
  return frame != "none";
}

bool hasFramePrefix(const std::string & frame, const std::string & prefix)
{
  return !prefix.empty() && frame.rfind(prefix, 0) == 0;
}

bool transformsEquivalent(
  const geometry_msgs::msg::Transform & actual,
  const geometry_msgs::msg::Transform & expected,
  double translation_tolerance_m,
  double rotation_tolerance_rad)
{
  const auto & av = actual.translation;
  const auto & ev = expected.translation;
  if (!isFinite(av.x) || !isFinite(av.y) || !isFinite(av.z) ||
    !isFinite(ev.x) || !isFinite(ev.y) || !isFinite(ev.z))
  {
    return false;
  }
  const double dx = av.x - ev.x;
  const double dy = av.y - ev.y;
  const double dz = av.z - ev.z;
  if (std::sqrt(dx * dx + dy * dy + dz * dz) > translation_tolerance_m) {
    return false;
  }

  const auto & aq = actual.rotation;
  const auto & eq = expected.rotation;
  if (!isFinite(aq.x) || !isFinite(aq.y) || !isFinite(aq.z) || !isFinite(aq.w) ||
    !isFinite(eq.x) || !isFinite(eq.y) || !isFinite(eq.z) || !isFinite(eq.w))
  {
    return false;
  }
  const double actual_norm = std::sqrt(aq.x * aq.x + aq.y * aq.y + aq.z * aq.z + aq.w * aq.w);
  const double expected_norm = std::sqrt(eq.x * eq.x + eq.y * eq.y + eq.z * eq.z + eq.w * eq.w);
  if (actual_norm <= 0.0 || expected_norm <= 0.0) {
    return false;
  }
  const double dot =
    (aq.x * eq.x + aq.y * eq.y + aq.z * eq.z + aq.w * eq.w) /
    (actual_norm * expected_norm);
  const double rotation_error = 2.0 * std::acos(std::clamp(std::abs(dot), 0.0, 1.0));
  return rotation_error <= rotation_tolerance_rad;
}

bool expectedFixedTransform(
  const urdf::ModelInterface & model,
  const std::string & root_frame,
  const std::string & leaf_frame,
  geometry_msgs::msg::Transform & transform,
  std::string & error)
{
  transform = geometry_msgs::msg::Transform();
  transform.rotation.w = 1.0;
  if (root_frame == leaf_frame) {
    return true;
  }

  std::map<std::string, urdf::JointConstSharedPtr> joint_by_child;
  for (const auto & joint_entry : model.joints_) {
    const auto & joint = joint_entry.second;
    if (joint) {
      joint_by_child[joint->child_link_name] = joint;
    }
  }

  std::vector<urdf::JointConstSharedPtr> chain;
  std::string current = leaf_frame;
  std::size_t guard = 0;
  while (current != root_frame) {
    const auto joint_it = joint_by_child.find(current);
    if (joint_it == joint_by_child.end()) {
      error = "No parent joint for frame '" + current + "'";
      return false;
    }
    const auto & joint = joint_it->second;
    if (joint->type != urdf::Joint::FIXED) {
      error = "Non-fixed joint in requested static chain: '" + joint->name + "'";
      return false;
    }
    chain.push_back(joint);
    current = joint->parent_link_name;
    if (++guard > joint_by_child.size() + 1U) {
      error = "Cycle detected while resolving fixed transform";
      return false;
    }
  }

  tf2::Transform result;
  result.setIdentity();
  for (auto it = chain.rbegin(); it != chain.rend(); ++it) {
    result = result * jointTransform(**it);
  }
  const auto origin = result.getOrigin();
  const auto rotation = result.getRotation();
  transform.translation.x = origin.x();
  transform.translation.y = origin.y();
  transform.translation.z = origin.z();
  transform.rotation.x = rotation.x();
  transform.rotation.y = rotation.y();
  transform.rotation.z = rotation.z();
  transform.rotation.w = rotation.w();
  return true;
}

std::string makeEdgeKey(const std::string & parent, const std::string & child)
{
  return parent + "->" + child;
}

}  // namespace coordinate_manager
