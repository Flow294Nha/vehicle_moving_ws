#include <filesystem>
#include <fstream>
#include <string>

#include "coordinate_manager/frame_profile.hpp"
#include "coordinate_manager/transform_utils.hpp"
#include "gtest/gtest.h"
#include "urdf/model.h"

namespace
{

TEST(CoordinateProfile, LoadsDualVehiclePrefix)
{
  const auto loaded = coordinate_manager::loadAndValidateProfile(TEST_PROFILE_PATH);
  ASSERT_TRUE(loaded.validation.structural_valid);
  EXPECT_EQ(loaded.profile.frames.map, "map");
  EXPECT_EQ(loaded.profile.frames.odom, "agv1/odom");
  EXPECT_EQ(loaded.profile.frames.base_footprint, "agv1/base_footprint");
  EXPECT_EQ(loaded.profile.frames.base_link, "agv1/base_link");
  EXPECT_EQ(loaded.profile.frames.detection_frame, loaded.profile.frames.base_link);
  EXPECT_FALSE(loaded.validation.ekf_contract_valid);
}

TEST(CoordinateProfile, KeepsSecondVehicleFramesIndependent)
{
  const auto loaded = coordinate_manager::loadAndValidateProfile(TEST_AGV2_PROFILE_PATH);
  ASSERT_TRUE(loaded.validation.structural_valid);
  EXPECT_EQ(loaded.profile.frames.map, "map");
  EXPECT_EQ(loaded.profile.frames.odom, "agv2/odom");
  EXPECT_EQ(loaded.profile.frames.base_link, "agv2/base_link");
  EXPECT_NE(
    loaded.profile.frames.base_link,
    std::string("agv1/base_link"));
  EXPECT_EQ(loaded.profile.perception.detection_frame, "agv2/base_link");
}

TEST(CoordinateProfile, RejectsExtrinsicValuesInYaml)
{
  const auto source = std::filesystem::path(TEST_PROFILE_PATH);
  const auto temporary =
    std::filesystem::temp_directory_path() / "coordinate_manager_forbidden_extrinsic.yaml";
  {
    std::ifstream input(source);
    std::ofstream output(temporary);
    output << input.rdbuf();
    output << "\nforbidden_extrinsic:\n  xyz_m: [0.0, 0.0, 1.0]\n";
  }
  const auto loaded = coordinate_manager::loadAndValidateProfile(temporary.string());
  std::filesystem::remove(temporary);
  EXPECT_FALSE(loaded.validation.structural_valid);
  ASSERT_FALSE(loaded.validation.structural_errors.empty());
  EXPECT_NE(
    loaded.validation.structural_errors.back().find("forbidden"),
    std::string::npos);
}

TEST(CoordinateTransform, ValidatesFrameNamesAndTolerances)
{
  EXPECT_TRUE(coordinate_manager::isValidFrameName("agv1/base_link"));
  EXPECT_FALSE(coordinate_manager::isValidFrameName("/agv1/base_link"));
  EXPECT_TRUE(coordinate_manager::hasFramePrefix("agv1/base_link", "agv1/"));
  EXPECT_FALSE(coordinate_manager::hasFramePrefix("agv2/base_link", "agv1/"));

  geometry_msgs::msg::Transform actual;
  actual.rotation.w = 1.0;
  geometry_msgs::msg::Transform expected;
  expected.rotation.w = 1.0;
  expected.translation.z = 0.100;
  EXPECT_FALSE(coordinate_manager::transformsEquivalent(
      actual, expected, 0.001, 0.001));
  EXPECT_TRUE(coordinate_manager::transformsEquivalent(
      expected, expected, 0.001, 0.001));
}

TEST(CoordinateTransform, ResolvesFixedUrdfChain)
{
  const std::string description = R"(
    <robot name="test">
      <link name="agv1/base_footprint"/>
      <link name="agv1/base_link"/>
      <joint name="height" type="fixed">
        <parent link="agv1/base_footprint"/>
        <child link="agv1/base_link"/>
        <origin xyz="0 0 0.25" rpy="0 0 0"/>
      </joint>
    </robot>
  )";
  urdf::Model model;
  ASSERT_TRUE(model.initString(description));
  geometry_msgs::msg::Transform transform;
  std::string error;
  ASSERT_TRUE(coordinate_manager::expectedFixedTransform(
      model, "agv1/base_footprint", "agv1/base_link", transform, error)) << error;
  EXPECT_NEAR(transform.translation.x, 0.0, 1.0e-12);
  EXPECT_NEAR(transform.translation.y, 0.0, 1.0e-12);
  EXPECT_NEAR(transform.translation.z, 0.25, 1.0e-12);
  EXPECT_NEAR(transform.rotation.w, 1.0, 1.0e-12);
}

}  // namespace
