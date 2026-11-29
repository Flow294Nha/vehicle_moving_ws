#pragma once

#include <string>
#include <vector>

namespace coordinate_manager
{

struct FrameNames
{
  std::string map;
  std::string odom;
  std::string base_footprint;
  std::string base_link;
  std::string imu_link;
  std::string lidar_link;
  std::string detection_frame;
};

struct StaticEdge
{
  std::string parent;
  std::string child;
  bool required{true};
};

struct DynamicEdge
{
  std::string parent;
  std::string child;
  std::string role;
};

struct SensorConfig
{
  bool lidar_enabled{false};
  bool imu_enabled{false};
};

struct PerceptionConfig
{
  std::string point_cloud_topic;
  std::string detection_topic;
  std::string detection_frame;
  std::vector<std::string> allowed_frames;
  double max_age_s{0.5};
};

struct HealthConfig
{
  double dynamic_transform_max_age_s{0.3};
  double future_tolerance_s{0.05};
  double static_translation_tolerance_m{0.001};
  double static_rotation_tolerance_rad{0.001};
  double startup_grace_s{2.0};
};

struct EkfConfig
{
  std::string node_name{"ekf_filter_node"};
  std::string parameter_file;
  std::string config_status;
};

struct FrameProfile
{
  int schema_version{0};
  std::string profile_id;
  std::string robot_id;
  std::string config_version;
  std::string robot_serial;
  std::string frame_prefix;
  std::string source_path;
  FrameNames frames;
  std::vector<StaticEdge> static_edges;
  std::vector<DynamicEdge> dynamic_edges;
  SensorConfig sensors;
  PerceptionConfig perception;
  HealthConfig health;
  EkfConfig ekf;
  std::string urdf_file;
  std::string urdf_calibration_status;
  std::string calibration_status;
  bool strict_mode{true};
};

struct ValidationResult
{
  bool structural_valid{false};
  bool ekf_contract_valid{false};
  std::vector<std::string> structural_errors;
  std::vector<std::string> ekf_errors;
};

struct LoadedProfile
{
  FrameProfile profile;
  ValidationResult validation;
};

LoadedProfile loadAndValidateProfile(const std::string & profile_path);

}  // namespace coordinate_manager
