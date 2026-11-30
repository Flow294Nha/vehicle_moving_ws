#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "dwb_core/exceptions.hpp"
#include "dwb_plugins/standard_traj_generator.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sci_dwb_critics/spatiotemporal_obstacle_critic.hpp"
#include "sci_dwb_msgs/msg/predicted_obstacle_array.hpp"

namespace
{

class SpatiotemporalCriticFixture : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override
  {
    node_ = std::make_shared<nav2_util::LifecycleNode>("test_spatiotemporal_node");
    // Configure real Humble StandardTrajectoryGenerator with include_last_point = true
    const std::string gen_ns = "FollowPath";
    node_->declare_parameter(gen_ns + ".sim_time", 2.0);
    node_->declare_parameter(gen_ns + ".sim_granularity", 0.05);
    node_->declare_parameter(gen_ns + ".angular_sim_granularity", 0.025);
    node_->declare_parameter(gen_ns + ".include_last_point", true);
    node_->declare_parameter(gen_ns + ".discretize_by_time", true);
    node_->declare_parameter(gen_ns + ".time_granularity", 0.10);
    node_->declare_parameter(gen_ns + ".linear_granularity", 0.05);
    node_->declare_parameter(gen_ns + ".angular_granularity", 0.025);
    node_->declare_parameter(gen_ns + ".min_vel_x", 0.0);
    node_->declare_parameter(gen_ns + ".max_vel_x", 0.85);
    node_->declare_parameter(gen_ns + ".min_vel_y", 0.0);
    node_->declare_parameter(gen_ns + ".max_vel_y", 0.0);
    node_->declare_parameter(gen_ns + ".max_vel_theta", 1.0);
    node_->declare_parameter(gen_ns + ".min_speed_xy", 0.0);
    node_->declare_parameter(gen_ns + ".max_speed_xy", 0.85);
    node_->declare_parameter(gen_ns + ".min_speed_theta", 0.0);
    node_->declare_parameter(gen_ns + ".acc_lim_x", 0.65);
    node_->declare_parameter(gen_ns + ".acc_lim_y", 0.0);
    node_->declare_parameter(gen_ns + ".acc_lim_theta", 2.0);
    node_->declare_parameter(gen_ns + ".decel_lim_x", -0.65);
    node_->declare_parameter(gen_ns + ".decel_lim_y", 0.0);
    node_->declare_parameter(gen_ns + ".decel_lim_theta", -2.0);
    node_->declare_parameter(gen_ns + ".vx_samples", 10);
    node_->declare_parameter(gen_ns + ".vy_samples", 1);
    node_->declare_parameter(gen_ns + ".vtheta_samples", 10);

    traj_gen_ = std::make_shared<dwb_plugins::StandardTrajectoryGenerator>();
    traj_gen_->initialize(node_, gen_ns);

    critic_ = std::make_shared<sci_dwb_critics::SpatiotemporalObstacleCritic>();
    critic_->initialize(node_, "SpatiotemporalObstacle", gen_ns, nullptr);
  }

  dwb_msgs::msg::Trajectory2D makeStraightNorthTraj(double y_start, double v_mps)
  {
    geometry_msgs::msg::Pose2D start_pose;
    start_pose.x = 0.0;
    start_pose.y = y_start;
    start_pose.theta = M_PI / 2.0;  // heading +Y

    nav_2d_msgs::msg::Twist2D vel;
    vel.x = v_mps;
    vel.y = 0.0;
    vel.theta = 0.0;

    return traj_gen_->generateTrajectory(start_pose, vel, vel);
  }

  sci_dwb_msgs::msg::PredictedObstacleArray makeCartCvPrediction(
    double t_origin_s,
    double last_obs_x,
    double vx_mps,
    bool observed,
    double age_s,
    double a_brake = 0.72)
  {
    sci_dwb_msgs::msg::PredictedObstacleArray arr;
    arr.header.frame_id = "odom";
    arr.header.stamp.sec = static_cast<int32_t>(std::floor(t_origin_s));
    arr.header.stamp.nanosec = static_cast<uint32_t>(
      std::round((t_origin_s - std::floor(t_origin_s)) * 1e9));
    arr.batch_id = 1;

    sci_dwb_msgs::msg::PredictedObstacle obs;
    obs.track_id = 1;
    obs.observed = observed;
    obs.age_s = age_s;
    obs.last_obs_pose.x = last_obs_x;
    obs.last_obs_pose.y = 0.0;
    obs.last_obs_pose.theta = (vx_mps < 0.0) ? M_PI : 0.0;
    obs.last_obs_vel.x = vx_mps;
    obs.last_obs_vel.y = 0.0;
    obs.last_obs_vel.z = 0.0;
    obs.half_length_m = 0.38;
    obs.half_width_m = 0.25;
    obs.max_brake_decel_mps2 = a_brake;

    // Constant-velocity rollout from current estimated position (last_obs_x + vx * age_s)
    const double x_now = last_obs_x + vx_mps * age_s;
    for (int k = 0; k <= 20; ++k) {
      const double tk = 0.1 * static_cast<double>(k);
      obs.pred_times_s.push_back(tk);
      geometry_msgs::msg::Pose2D p;
      p.x = x_now + vx_mps * tk;
      p.y = 0.0;
      p.theta = obs.last_obs_pose.theta;
      obs.pred_poses.push_back(p);
      obs.pred_sigmas_m.push_back(0.0);
    }

    arr.obstacles.push_back(obs);
    return arr;
  }

  nav2_util::LifecycleNode::SharedPtr node_;
  std::shared_ptr<dwb_plugins::StandardTrajectoryGenerator> traj_gen_;
  std::shared_ptr<sci_dwb_critics::SpatiotemporalObstacleCritic> critic_;
};

TEST_F(SpatiotemporalCriticFixture, RealStandardTrajectoryGeneratorIndexing)
{
  const auto traj = makeStraightNorthTraj(-2.0, 0.85);
  ASSERT_GT(traj.poses.size(), 5u);
  ASSERT_GT(traj.time_offsets.size(), 5u);

  const auto timed = sci_dwb_critics::SpatiotemporalObstacleCritic::extractTimedPoses(traj);
  ASSERT_FALSE(timed.empty());
  EXPECT_NEAR(timed.front().t_s, 0.0, 1e-6);
  EXPECT_NEAR(timed.front().pose.y, -2.0, 1e-6);
  EXPECT_NEAR(timed.back().t_s, 2.0, 0.12);
  // Strictly increasing timestamps and no duplicate terminal pose
  for (size_t i = 1; i < timed.size(); ++i) {
    EXPECT_GT(timed[i].t_s, timed[i - 1].t_s);
    const double step_dist = std::hypot(
      timed[i].pose.x - timed[i - 1].pose.x,
      timed[i].pose.y - timed[i - 1].pose.y);
    EXPECT_GT(step_dist, 1e-4);
  }
}

TEST_F(SpatiotemporalCriticFixture, TimeAlignedBeatsMergedOnStaggeredCrossing)
{
  // Robot at y=-0.20 moving +Y at 0.85 m/s clears y=+0.73 by t=1.09s.
  // Cart at x=2.00 moving -1.00 m/s reaches x=0.0 at t=2.0s (well after robot clears!).
  const auto traj = makeStraightNorthTraj(-0.20, 0.85);
  const auto msg = makeCartCvPrediction(10.0, 2.00, -1.00, true, 0.0);

  critic_->setTestClockTime(10.0);
  critic_->updatePredictions(msg);

  geometry_msgs::msg::Pose2D dummy_pose;
  nav_2d_msgs::msg::Twist2D dummy_vel;
  nav_2d_msgs::msg::Path2D dummy_plan;

  // Group 1 (merged): static union covers x in [0.0, 2.00] -> blocks x=0 and throws!
  critic_->setMode("merged");
  ASSERT_TRUE(critic_->prepare(dummy_pose, dummy_vel, dummy_pose, dummy_plan));
  EXPECT_THROW(critic_->scoreTrajectory(traj), dwb_core::IllegalTrajectoryException);

  // Group 2 (time_aligned): robot passes well before cart arrives -> exact 0.0 cost!
  critic_->setMode("time_aligned");
  ASSERT_TRUE(critic_->prepare(dummy_pose, dummy_vel, dummy_pose, dummy_plan));
  EXPECT_DOUBLE_EQ(critic_->scoreTrajectory(traj), 0.0);
}

TEST_F(SpatiotemporalCriticFixture, TimeAlignedRejectsSimultaneousCollision)
{
  // Robot reaches y=0 at t=1.0s; Cart reaches x=0 at t=1.0s -> exact simultaneous collision!
  const auto traj = makeStraightNorthTraj(-0.85, 0.85);
  const auto msg = makeCartCvPrediction(10.0, 0.80, -0.80, true, 0.0);

  critic_->setTestClockTime(10.0);
  critic_->updatePredictions(msg);

  geometry_msgs::msg::Pose2D dummy_pose;
  nav_2d_msgs::msg::Twist2D dummy_vel;
  nav_2d_msgs::msg::Path2D dummy_plan;

  critic_->setMode("time_aligned");
  ASSERT_TRUE(critic_->prepare(dummy_pose, dummy_vel, dummy_pose, dummy_plan));
  EXPECT_THROW(critic_->scoreTrajectory(traj), dwb_core::IllegalTrajectoryException);

  critic_->setMode("time_aligned_occlusion");
  ASSERT_TRUE(critic_->prepare(dummy_pose, dummy_vel, dummy_pose, dummy_plan));
  EXPECT_THROW(critic_->scoreTrajectory(traj), dwb_core::IllegalTrajectoryException);
}

TEST_F(SpatiotemporalCriticFixture, OcclusionEnvelopeProtectsStopAndReleasesOnReobservation)
{
  // Exact Go/No-Go occlusion moment:
  // Cart entered shadow at last_obs_x = 3.00 m with vx = -0.78 m/s, currently occluded (age = 3.50 s).
  // Under naive CV, cart is assumed at x = 3.00 - 0.78*3.50 = +0.27 m and moving to x = -1.29 m over 2s,
  // so by the time AGV (starting y = -1.50 m, v = 0.85 m/s) reaches y = 0 (t = 1.76 s),
  // naive CV thinks cart is already at x = -1.10 m (cleared!).
  // BUT if the cart stopped inside the shadow (s_min = 0.42 m -> x = 2.58 m down to x = +0.27 m),
  // its braking reachable segment covers x = 0.27..2.58 m (cart left edge = -0.11 m -> IN AGV's LANE!).
  const auto fast_traj = makeStraightNorthTraj(-1.50, 0.85);
  const auto slow_traj = makeStraightNorthTraj(-1.50, 0.15);

  const auto occ_msg = makeCartCvPrediction(20.0, 3.00, -0.78, false, 4.15, 0.72);
  critic_->setTestClockTime(20.0);
  critic_->updatePredictions(occ_msg);

  geometry_msgs::msg::Pose2D dummy_pose;
  nav_2d_msgs::msg::Twist2D dummy_vel;
  nav_2d_msgs::msg::Path2D dummy_plan;

  // Group 2 (time_aligned without occlusion envelope): blindly thinks cart cleared -> score == 0.0!
  critic_->setMode("time_aligned");
  ASSERT_TRUE(critic_->prepare(dummy_pose, dummy_vel, dummy_pose, dummy_plan));
  EXPECT_DOUBLE_EQ(critic_->scoreTrajectory(fast_traj), 0.0);

  // Group 3 (time_aligned_occlusion): rejects fast charging entry, allows cautious slow approach!
  critic_->setMode("time_aligned_occlusion");
  ASSERT_TRUE(critic_->prepare(dummy_pose, dummy_vel, dummy_pose, dummy_plan));
  EXPECT_THROW(critic_->scoreTrajectory(fast_traj), dwb_core::IllegalTrajectoryException);
  EXPECT_DOUBLE_EQ(critic_->scoreTrajectory(slow_traj), 0.0);

  // Now Case A re-observation occurs: LiDAR spots cart emerging safely on the left at x = -1.05 m!
  const auto reobs_msg = makeCartCvPrediction(20.4, -1.05, -0.78, true, 0.0, 0.72);
  critic_->setTestClockTime(20.4);
  critic_->updatePredictions(reobs_msg);
  ASSERT_TRUE(critic_->prepare(dummy_pose, dummy_vel, dummy_pose, dummy_plan));
  // Braking envelope collapses immediately -> full speed allowed with zero penalty!
  EXPECT_DOUBLE_EQ(critic_->scoreTrajectory(fast_traj), 0.0);
}

TEST_F(SpatiotemporalCriticFixture, StalePredictionConservativeFallback)
{
  // Prediction stamped at t=10.0s, but current clock is t=11.0s (> stale_timeout_s=0.5s)
  const auto traj = makeStraightNorthTraj(-2.0, 0.85);
  const auto msg = makeCartCvPrediction(10.0, 4.0, -0.78, true, 0.0);

  critic_->setTestClockTime(11.0);
  critic_->updatePredictions(msg);
  critic_->setMode("time_aligned_occlusion");

  geometry_msgs::msg::Pose2D dummy_pose;
  nav_2d_msgs::msg::Twist2D dummy_vel;
  nav_2d_msgs::msg::Path2D dummy_plan;

  // prepare() MUST still return true and scoreTrajectory() MUST add conservative speed penalty
  ASSERT_TRUE(critic_->prepare(dummy_pose, dummy_vel, dummy_pose, dummy_plan));
  const double score = critic_->scoreTrajectory(traj);
  EXPECT_GT(score, 10.0);
}

TEST_F(SpatiotemporalCriticFixture, PluginlibDiscoveryLoadsCritic)
{
  pluginlib::ClassLoader<dwb_core::TrajectoryCritic> loader("dwb_core", "dwb_core::TrajectoryCritic");
  const std::string plugin_name = "sci_dwb_critics::SpatiotemporalObstacleCritic";
  ASSERT_TRUE(loader.isClassAvailable(plugin_name));
  auto instance = loader.createSharedInstance(plugin_name);
  ASSERT_NE(instance, nullptr);
}

}  // namespace
