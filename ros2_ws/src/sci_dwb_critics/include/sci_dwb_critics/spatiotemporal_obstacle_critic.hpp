#ifndef SCI_DWB_CRITICS__SPATIOTEMPORAL_OBSTACLE_CRITIC_HPP_
#define SCI_DWB_CRITICS__SPATIOTEMPORAL_OBSTACLE_CRITIC_HPP_

#include <mutex>
#include <string>
#include <vector>

#include "dwb_core/trajectory_critic.hpp"
#include "dwb_msgs/msg/trajectory2_d.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sci_dwb_msgs/msg/predicted_obstacle_array.hpp"

namespace sci_dwb_critics
{

enum class CriticMode
{
  MERGED = 0,
  TIME_ALIGNED = 1,
  TIME_ALIGNED_OCCLUSION = 2
};

struct TimedPose2D
{
  double t_s;
  geometry_msgs::msg::Pose2D pose;
};

struct OrientedBox2D
{
  double cx;
  double cy;
  double theta;
  double half_length;
  double half_width;
  double extra_radius;
};

/**
 * @class SpatiotemporalObstacleCritic
 * @brief Unified DWB TrajectoryCritic for fair controlled comparison across:
 *   (1) merged: static union of predicted obstacle poses over horizon
 *   (2) time_aligned: time-matched collision & clearance scoring
 *   (3) time_aligned_occlusion: time-aligned + analytical longitudinal braking
 *       reachable-set OBB envelope while an obstacle is occluded (age > age_thresh),
 *       immediately collapsing when directly re-observed.
 *
 * Fully YAML-parameterized (robot dimensions, disc count, margins, braking decel)
 * so the exact same plugin runs in Gazebo simulation and on a full-scale parking robot.
 */
class SpatiotemporalObstacleCritic : public dwb_core::TrajectoryCritic
{
public:
  SpatiotemporalObstacleCritic() = default;
  ~SpatiotemporalObstacleCritic() override = default;

  void onInit() override;
  void reset() override;
  bool prepare(
    const geometry_msgs::msg::Pose2D & pose,
    const nav_2d_msgs::msg::Twist2D & vel,
    const geometry_msgs::msg::Pose2D & goal,
    const nav_2d_msgs::msg::Path2D & global_plan) override;
  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj) override;

  // Public helpers for deterministic C++ unit testing & inspection
  void updatePredictions(const sci_dwb_msgs::msg::PredictedObstacleArray & msg);
  void setMode(const std::string & mode_str);
  CriticMode getMode() const {return mode_;}
  void setTestClockTime(double t_now_s);
  void clearTestClockTime();

  static std::vector<TimedPose2D> extractTimedPoses(const dwb_msgs::msg::Trajectory2D & traj);
  static double pointToObbDistance(double px, double py, const OrientedBox2D & obb);

protected:
  void predictionCallback(const sci_dwb_msgs::msg::PredictedObstacleArray::SharedPtr msg);

  double getCurrentTimeSec() const;
  double robotToObbClearance(
    const geometry_msgs::msg::Pose2D & robot_pose,
    const OrientedBox2D & obb) const;
  OrientedBox2D interpolateObstacleAt(
    const sci_dwb_msgs::msg::PredictedObstacle & obs,
    double t_query_s,
    double effective_age_s,
    double t_rollout_s,
    bool enable_occlusion_envelope) const;
  double clearanceToCost(double clearance_m) const;

  // ROS subscription & thread-safe incoming buffer
  rclcpp::Subscription<sci_dwb_msgs::msg::PredictedObstacleArray>::SharedPtr pred_sub_;
  mutable std::mutex msg_mutex_;
  bool has_received_msg_{false};
  sci_dwb_msgs::msg::PredictedObstacleArray latest_msg_;

  // Frozen snapshot for current DWB prepare()/scoreTrajectory() cycle (in costmap frame)
  bool snapshot_active_{false};
  bool snapshot_stale_{false};
  bool snapshot_tf_failed_{false};
  double snapshot_elapsed_since_origin_s_{0.0};
  std::vector<sci_dwb_msgs::msg::PredictedObstacle> snapshot_obstacles_;
  // Precomputed static union boxes for MERGED mode
  std::vector<OrientedBox2D> snapshot_merged_boxes_;

  // Optional deterministic test clock override
  bool use_test_clock_{false};
  double test_clock_s_{0.0};

  // YAML-configurable parameters (sim & full-scale robot ready)
  CriticMode mode_{CriticMode::TIME_ALIGNED_OCCLUSION};
  std::string prediction_topic_{"/dynamic_obstacle_predictions"};
  double robot_half_length_m_{0.18};
  double robot_half_width_m_{0.16};
  int robot_disc_count_{2};
  double safety_margin_m_{0.35};
  double hard_collision_margin_m_{0.05};
  bool throw_on_collision_{true};
  double collision_score_fallback_{1000.0};
  double age_thresh_s_{0.25};
  double min_moving_speed_mps_{0.10};
  double default_brake_decel_mps2_{0.72};
  double max_occlusion_horizon_s_{4.5};
  double stale_timeout_s_{0.50};
  double stale_speed_penalty_{25.0};
  int subsamples_per_segment_{2};
  bool use_uncertainty_radius_{false};
  double uncertainty_scale_{1.0};
  bool use_ttc_{false};
};

}  // namespace sci_dwb_critics

#endif  // SCI_DWB_CRITICS__SPATIOTEMPORAL_OBSTACLE_CRITIC_HPP_
