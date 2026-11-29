#include "coordinate_manager/frame_profile.hpp"

#include <filesystem>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include "coordinate_manager/transform_utils.hpp"
#include "yaml-cpp/yaml.h"

namespace coordinate_manager
{
namespace
{

std::string requiredString(const YAML::Node & node, const std::string & key)
{
  if (!node[key] || !node[key].IsScalar()) {
    throw std::runtime_error("Missing or invalid string field: " + key);
  }
  return node[key].as<std::string>();
}

std::string optionalString(
  const YAML::Node & node,
  const std::string & key,
  const std::string & fallback = "")
{
  if (!node[key]) {
    return fallback;
  }
  if (!node[key].IsScalar()) {
    throw std::runtime_error("Invalid string field: " + key);
  }
  return node[key].as<std::string>();
}

bool optionalBool(const YAML::Node & node, const std::string & key, bool fallback)
{
  if (!node[key]) {
    return fallback;
  }
  try {
    return node[key].as<bool>();
  } catch (const YAML::Exception &) {
    throw std::runtime_error("Invalid boolean field: " + key);
  }
}

double optionalDouble(const YAML::Node & node, const std::string & key, double fallback)
{
  if (!node[key]) {
    return fallback;
  }
  try {
    return node[key].as<double>();
  } catch (const YAML::Exception &) {
    throw std::runtime_error("Invalid numeric field: " + key);
  }
}

void rejectEmbeddedExtrinsicValues(
  const YAML::Node & node,
  std::vector<std::string> & errors,
  const std::string & path = "")
{
  if (!node || !node.IsMap()) {
    return;
  }
  for (const auto & entry : node) {
    const std::string key = entry.first.as<std::string>();
    const std::string current_path = path.empty() ? key : path + "." + key;
    if (key == "xyz_m" || key == "rpy_rad") {
      errors.push_back(
        "Fixed extrinsic field '" + current_path +
        "' is forbidden in a profile; define it in URDF/Xacro instead");
    }
    rejectEmbeddedExtrinsicValues(entry.second, errors, current_path);
  }
}

FrameProfile parseProfile(const YAML::Node & root, const std::string & source_path)
{
  FrameProfile profile;
  profile.source_path = source_path;
  profile.schema_version = root["schema_version"].as<int>();
  profile.profile_id = requiredString(root, "profile_id");
  profile.robot_id = requiredString(root, "robot_id");
  profile.config_version = requiredString(root, "config_version");
  profile.robot_serial = requiredString(root, "robot_serial");
  profile.frame_prefix = requiredString(root, "frame_prefix");
  profile.urdf_calibration_status = requiredString(root, "urdf_calibration_status");
  profile.calibration_status = requiredString(root, "calibration_status");
  profile.strict_mode = optionalBool(root, "strict_mode", true);

  const auto frames = root["frames"];
  if (!frames || !frames.IsMap()) {
    throw std::runtime_error("Missing frames mapping");
  }
  profile.frames.map = requiredString(frames, "map");
  profile.frames.odom = requiredString(frames, "odom");
  profile.frames.base_footprint = requiredString(frames, "base_footprint");
  profile.frames.base_link = requiredString(frames, "base_link");
  profile.frames.imu_link = requiredString(frames, "imu_link");
  profile.frames.lidar_link = optionalString(frames, "lidar_link");
  profile.frames.detection_frame = requiredString(frames, "detection_frame");

  const auto static_edges = root["static_edges"];
  if (!static_edges || !static_edges.IsSequence()) {
    throw std::runtime_error("Missing static_edges sequence");
  }
  for (const auto & edge_node : static_edges) {
    StaticEdge edge;
    edge.parent = requiredString(edge_node, "parent");
    edge.child = requiredString(edge_node, "child");
    edge.required = optionalBool(edge_node, "required", true);
    profile.static_edges.push_back(edge);
  }

  const auto dynamic_edges = root["dynamic_edges"];
  if (!dynamic_edges || !dynamic_edges.IsSequence()) {
    throw std::runtime_error("Missing dynamic_edges sequence");
  }
  for (const auto & edge_node : dynamic_edges) {
    DynamicEdge edge;
    edge.parent = requiredString(edge_node, "parent");
    edge.child = requiredString(edge_node, "child");
    edge.role = requiredString(edge_node, "role");
    profile.dynamic_edges.push_back(edge);
  }

  const auto sensors = root["sensors"];
  if (!sensors || !sensors.IsMap()) {
    throw std::runtime_error("Missing sensors mapping");
  }
  const auto lidar = sensors["lidar"];
  const auto imu = sensors["imu"];
  if (!lidar || !imu) {
    throw std::runtime_error("Missing sensors.lidar or sensors.imu");
  }
  profile.sensors.lidar_enabled = optionalBool(lidar, "enabled", false);
  profile.sensors.imu_enabled = optionalBool(imu, "enabled", false);
  for (auto & edge : profile.static_edges) {
    if (edge.child == profile.frames.imu_link) {
      edge.required = profile.sensors.imu_enabled;
    } else if (edge.child == profile.frames.lidar_link) {
      edge.required = profile.sensors.lidar_enabled;
    }
  }

  const auto perception = root["perception"];
  if (!perception || !perception.IsMap()) {
    throw std::runtime_error("Missing perception mapping");
  }
  profile.perception.point_cloud_topic = requiredString(perception, "point_cloud_topic");
  profile.perception.detection_topic = requiredString(perception, "detection_topic");
  profile.perception.detection_frame = requiredString(perception, "detection_frame");
  profile.perception.max_age_s = optionalDouble(perception, "max_age_s", 0.5);
  if (!perception["allowed_frames"] || !perception["allowed_frames"].IsSequence()) {
    throw std::runtime_error("Missing perception.allowed_frames sequence");
  }
  for (const auto & frame : perception["allowed_frames"]) {
    profile.perception.allowed_frames.push_back(frame.as<std::string>());
  }

  const auto health = root["health"];
  if (!health || !health.IsMap()) {
    throw std::runtime_error("Missing health mapping");
  }
  profile.health.dynamic_transform_max_age_s =
    optionalDouble(health, "dynamic_transform_max_age_s", 0.3);
  profile.health.future_tolerance_s = optionalDouble(health, "future_tolerance_s", 0.05);
  profile.health.static_translation_tolerance_m =
    optionalDouble(health, "static_translation_tolerance_m", 0.001);
  profile.health.static_rotation_tolerance_rad =
    optionalDouble(health, "static_rotation_tolerance_rad", 0.001);
  profile.health.startup_grace_s = optionalDouble(health, "startup_grace_s", 2.0);

  const auto ekf = root["ekf"];
  if (!ekf || !ekf.IsMap()) {
    throw std::runtime_error("Missing ekf mapping");
  }
  profile.ekf.node_name = optionalString(ekf, "node_name", "ekf_filter_node");
  profile.ekf.parameter_file = requiredString(ekf, "parameter_file");
  profile.ekf.config_status = requiredString(ekf, "config_status");

  const auto urdf = root["urdf"];
  if (!urdf || !urdf.IsMap()) {
    throw std::runtime_error("Missing urdf mapping");
  }
  profile.urdf_file = requiredString(urdf, "file");

  const auto ekf_path = std::filesystem::path(profile.ekf.parameter_file);
  if (ekf_path.is_relative()) {
    profile.ekf.parameter_file =
      (std::filesystem::path(source_path).parent_path() / ekf_path).lexically_normal().string();
  }
  return profile;
}

ValidationResult validateProfile(const FrameProfile & profile)
{
  ValidationResult result;
  auto & errors = result.structural_errors;

  if (profile.schema_version != 1) {
    errors.push_back("Unsupported schema_version; expected 1");
  }
  if (profile.profile_id.empty() || profile.robot_id.empty()) {
    errors.push_back("profile_id and robot_id must be non-empty");
  }
  if (profile.config_version.empty() || profile.robot_serial.empty()) {
    errors.push_back("config_version and robot_serial must be non-empty");
  }
  if (profile.frame_prefix.empty() || profile.frame_prefix.front() == '/') {
    errors.push_back("frame_prefix must be non-empty and must not start with '/'");
  }
  if (profile.frames.map != "map") {
    errors.push_back("The shared global frame must be named 'map'");
  }

  const std::vector<std::string> vehicle_frames = {
    profile.frames.odom,
    profile.frames.base_footprint,
    profile.frames.base_link,
    profile.frames.imu_link};
  for (const auto & frame : vehicle_frames) {
    if (!isValidFrameName(frame)) {
      errors.push_back("Invalid frame name: '" + frame + "'");
    }
    if (!hasFramePrefix(frame, profile.frame_prefix)) {
      errors.push_back(
        "Frame '" + frame + "' does not use required prefix '" + profile.frame_prefix + "'");
    }
  }
  if (!profile.frames.lidar_link.empty()) {
    if (!isValidFrameName(profile.frames.lidar_link)) {
      errors.push_back("Invalid lidar frame name: '" + profile.frames.lidar_link + "'");
    }
    if (!hasFramePrefix(profile.frames.lidar_link, profile.frame_prefix)) {
      errors.push_back("lidar_link does not use the profile frame prefix");
    }
  }
  if (profile.frames.detection_frame != profile.frames.base_link) {
    errors.push_back("Perception output frame must equal this vehicle's base_link frame");
  }
  if (!isValidFrameName(profile.frames.detection_frame) ||
    !hasFramePrefix(profile.frames.detection_frame, profile.frame_prefix))
  {
    errors.push_back("Perception output frame does not use the vehicle frame prefix");
  }

  std::unordered_set<std::string> unique_frames = {profile.frames.map};
  for (const auto & frame : vehicle_frames) {
    if (!unique_frames.insert(frame).second) {
      errors.push_back("Duplicate vehicle frame name: '" + frame + "'");
    }
  }
  if (!profile.frames.lidar_link.empty() &&
    !unique_frames.insert(profile.frames.lidar_link).second)
  {
    errors.push_back("lidar_link duplicates another vehicle frame");
  }

  bool base_edge_found = false;
  bool ekf_edge_found = false;
  bool localization_edge_found = false;
  for (const auto & edge : profile.static_edges) {
    if (!isValidFrameName(edge.parent) || !isValidFrameName(edge.child)) {
      errors.push_back("Static edge contains an invalid frame name");
    }
    if (edge.parent == edge.child) {
      errors.push_back("Static edge cannot connect a frame to itself");
    }
    if (edge.parent == profile.frames.base_footprint &&
      edge.child == profile.frames.base_link && edge.required)
    {
      base_edge_found = true;
    }
  }
  for (const auto & edge : profile.dynamic_edges) {
    if (!isValidFrameName(edge.parent) || !isValidFrameName(edge.child)) {
      errors.push_back("Dynamic edge contains an invalid frame name");
    }
    if (edge.role == "ekf" &&
      edge.parent == profile.frames.odom &&
      edge.child == profile.frames.base_footprint)
    {
      ekf_edge_found = true;
    }
    if (edge.role == "global_localization" &&
      edge.parent == profile.frames.map &&
      edge.child == profile.frames.odom)
    {
      localization_edge_found = true;
    }
  }
  if (!base_edge_found) {
    errors.push_back("Missing required base_footprint -> base_link static edge");
  }
  if (!ekf_edge_found) {
    errors.push_back("Missing odom -> base_footprint dynamic edge with role 'ekf'");
  }
  if (!localization_edge_found) {
    errors.push_back("Missing map -> odom dynamic edge with role 'global_localization'");
  }

  if (profile.sensors.lidar_enabled && profile.frames.lidar_link.empty()) {
    errors.push_back("lidar_link must be configured when sensors.lidar.enabled is true");
  }
  if (profile.sensors.lidar_enabled &&
    profile.frames.lidar_link == profile.frames.base_link)
  {
    errors.push_back(
      "An enabled lidar_link must be independent; use base_link directly only when omitted");
  }
  if (profile.perception.point_cloud_topic.empty() ||
    profile.perception.detection_topic.empty())
  {
    errors.push_back("Perception topics must be configured");
  }
  if (profile.perception.allowed_frames.empty()) {
    errors.push_back("perception.allowed_frames must not be empty");
  }
  for (const auto & frame : profile.perception.allowed_frames) {
    if (!isValidFrameName(frame)) {
      errors.push_back("Invalid perception frame: '" + frame + "'");
    }
  }
  if (profile.health.dynamic_transform_max_age_s <= 0.0 ||
    profile.health.future_tolerance_s < 0.0 ||
    profile.health.static_translation_tolerance_m <= 0.0 ||
    profile.health.static_rotation_tolerance_rad <= 0.0)
  {
    errors.push_back("Health thresholds must be non-negative and transform ages must be positive");
  }

  result.structural_valid = errors.empty();
  return result;
}

ValidationResult validateEkfContract(const FrameProfile & profile)
{
  ValidationResult result;
  auto & errors = result.ekf_errors;
  const std::string verified_status = "verified";
  if (profile.ekf.config_status != verified_status) {
    errors.push_back(
      "EKF config_status is '" + profile.ekf.config_status +
      "'; expected 'verified' before L2 can pass");
  }
  if (profile.ekf.parameter_file.empty() ||
    !std::filesystem::exists(profile.ekf.parameter_file))
  {
    errors.push_back("EKF parameter file does not exist: " + profile.ekf.parameter_file);
    return result;
  }

  try {
    const YAML::Node root = YAML::LoadFile(profile.ekf.parameter_file);
    const auto parameters = root[profile.ekf.node_name]["ros__parameters"];
    if (!parameters || !parameters.IsMap()) {
      errors.push_back(
        "Missing '" + profile.ekf.node_name + ".ros__parameters' in EKF parameter file");
    } else {
      auto expect_string = [&](const std::string & key, const std::string & expected) {
          if (!parameters[key] || parameters[key].as<std::string>() != expected) {
            errors.push_back(
              "EKF parameter '" + key + "' must equal '" + expected + "'");
          }
        };
      expect_string("world_frame", profile.frames.odom);
      expect_string("map_frame", profile.frames.map);
      expect_string("odom_frame", profile.frames.odom);
      expect_string("base_link_frame", profile.frames.base_footprint);
      if (!parameters["publish_tf"] || !parameters["publish_tf"].as<bool>()) {
        errors.push_back("EKF parameter 'publish_tf' must be true");
      }
    }
  } catch (const YAML::Exception & error) {
    errors.push_back(std::string("Unable to parse EKF parameter file: ") + error.what());
  }

  result.ekf_contract_valid = errors.empty();
  return result;
}

}  // namespace

LoadedProfile loadAndValidateProfile(const std::string & profile_path)
{
  LoadedProfile loaded;
  try {
    const YAML::Node root = YAML::LoadFile(profile_path);
    if (!root.IsMap()) {
      throw std::runtime_error("Profile root must be a mapping");
    }
    std::vector<std::string> forbidden_extrinsics;
    rejectEmbeddedExtrinsicValues(root, forbidden_extrinsics);
    loaded.profile = parseProfile(root, profile_path);
    loaded.validation = validateProfile(loaded.profile);
    loaded.validation.structural_errors.insert(
      loaded.validation.structural_errors.end(),
      forbidden_extrinsics.begin(), forbidden_extrinsics.end());
    loaded.validation.structural_valid =
      loaded.validation.structural_valid && forbidden_extrinsics.empty();
  } catch (const std::exception & error) {
    loaded.validation.structural_errors.push_back(
      std::string("Unable to load profile: ") + error.what());
    loaded.validation.structural_valid = false;
    return loaded;
  }

  const ValidationResult ekf_validation = validateEkfContract(loaded.profile);
  loaded.validation.ekf_contract_valid = ekf_validation.ekf_contract_valid;
  loaded.validation.ekf_errors = ekf_validation.ekf_errors;
  return loaded;
}

}  // namespace coordinate_manager
