#include "sci_dwb_critics/spatiotemporal_obstacle_critic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "dwb_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sci_dwb_critics
{

namespace
{

inline double durationToSec(const builtin_interfaces::msg::Duration & d)
{
  return static_cast<double>(d.sec) + 1e-9 * static_cast<double>(d.nanosec);
}

inline double stampToSec(const builtin_interfaces::msg::Time & t)
{
  return static_cast<double>(t.sec) + 1e-9 * static_cast<double>(t.nanosec);
}

inline double normalizeAngle(double a)
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a < -M_PI) {a += 2.0 * M_PI;}
  return a;
}

inline double lerpAngle(double a0, double a1, double alpha)
{
  return normalizeAngle(a0 + alpha * normalizeAngle(a1 - a0));
}

inline bool samePose2D(
  const geometry_msgs::msg::Pose2D & a,
  const geometry_msgs::msg::Pose2D & b,
  double eps = 1e-6)
{
  return std::abs(a.x - b.x) < eps &&
         std::abs(a.y - b.y) < eps &&
         std::abs(normalizeAngle(a.theta - b.theta)) < eps;
}

inline void transformPose2DInPlace(
  geometry_msgs::msg::Pose2D & p,
  double tx, double ty, double cos_r, double sin_r, double yaw_r)
{
  const double nx = tx + cos_r * p.x - sin_r * p.y;
  const double ny = ty + sin_r * p.x + cos_r * p.y;
  p.x = nx;
  p.y = ny;
  p.theta = normalizeAngle(p.theta + yaw_r);
}

}  // namespace

void SpatiotemporalObstacleCritic::onInit()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("SpatiotemporalObstacleCritic: failed to lock lifecycle node");
  }

  const std::string prefix = dwb_plugin_name_ + "." + name_ + ".";

  std::string mode_str = "time_aligned_occlusion";
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "mode", rclcpp::ParameterValue(mode_str));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "prediction_topic", rclcpp::ParameterValue(prediction_topic_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "robot_half_length_m", rclcpp::ParameterValue(robot_half_length_m_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "robot_half_width_m", rclcpp::ParameterValue(robot_half_width_m_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "robot_disc_count", rclcpp::ParameterValue(robot_disc_count_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "safety_margin_m", rclcpp::ParameterValue(safety_margin_m_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "hard_collision_margin_m", rclcpp::ParameterValue(hard_collision_margin_m_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "throw_on_collision", rclcpp::ParameterValue(throw_on_collision_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "collision_score_fallback", rclcpp::ParameterValue(collision_score_fallback_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "age_thresh_s", rclcpp::ParameterValue(age_thresh_s_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "min_moving_speed_mps", rclcpp::ParameterValue(min_moving_speed_mps_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "default_brake_decel_mps2", rclcpp::ParameterValue(default_brake_decel_mps2_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "max_occlusion_horizon_s", rclcpp::ParameterValue(max_occlusion_horizon_s_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "stale_timeout_s", rclcpp::ParameterValue(stale_timeout_s_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "stale_speed_penalty", rclcpp::ParameterValue(stale_speed_penalty_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "subsamples_per_segment", rclcpp::ParameterValue(subsamples_per_segment_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "use_uncertainty_radius", rclcpp::ParameterValue(use_uncertainty_radius_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "uncertainty_scale", rclcpp::ParameterValue(uncertainty_scale_));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "use_ttc", rclcpp::ParameterValue(use_ttc_));

  node->get_parameter(prefix + "mode", mode_str);
  node->get_parameter(prefix + "prediction_topic", prediction_topic_);
  node->get_parameter(prefix + "robot_half_length_m", robot_half_length_m_);
  node->get_parameter(prefix + "robot_half_width_m", robot_half_width_m_);
  node->get_parameter(prefix + "robot_disc_count", robot_disc_count_);
  node->get_parameter(prefix + "safety_margin_m", safety_margin_m_);
  node->get_parameter(prefix + "hard_collision_margin_m", hard_collision_margin_m_);
  node->get_parameter(prefix + "throw_on_collision", throw_on_collision_);
  node->get_parameter(prefix + "collision_score_fallback", collision_score_fallback_);
  node->get_parameter(prefix + "age_thresh_s", age_thresh_s_);
  node->get_parameter(prefix + "min_moving_speed_mps", min_moving_speed_mps_);
  node->get_parameter(prefix + "default_brake_decel_mps2", default_brake_decel_mps2_);
  node->get_parameter(prefix + "max_occlusion_horizon_s", max_occlusion_horizon_s_);
  node->get_parameter(prefix + "stale_timeout_s", stale_timeout_s_);
  node->get_parameter(prefix + "stale_speed_penalty", stale_speed_penalty_);
  node->get_parameter(prefix + "subsamples_per_segment", subsamples_per_segment_);
  node->get_parameter(prefix + "use_uncertainty_radius", use_uncertainty_radius_);
  node->get_parameter(prefix + "uncertainty_scale", uncertainty_scale_);
  node->get_parameter(prefix + "use_ttc", use_ttc_);

  setMode(mode_str);
  robot_disc_count_ = std::max(1, robot_disc_count_);
  subsamples_per_segment_ = std::max(1, subsamples_per_segment_);

  auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort().durability_volatile();
  pred_sub_ = node->create_subscription<sci_dwb_msgs::msg::PredictedObstacleArray>(
    prediction_topic_, qos,
    std::bind(&SpatiotemporalObstacleCritic::predictionCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    node->get_logger(),
    "SpatiotemporalObstacleCritic initialized: mode=%s topic=%s robot=(%.2fx%.2fm, %d discs) "
    "margins=(hard=%.2fm, safe=%.2fm) age_thresh=%.2fs stale_timeout=%.2fs",
    mode_str.c_str(), prediction_topic_.c_str(),
    2.0 * robot_half_length_m_, 2.0 * robot_half_width_m_, robot_disc_count_,
    hard_collision_margin_m_, safety_margin_m_, age_thresh_s_, stale_timeout_s_);
}

void SpatiotemporalObstacleCritic::reset()
{
  snapshot_active_ = false;
  snapshot_stale_ = false;
  snapshot_tf_failed_ = false;
  snapshot_obstacles_.clear();
  snapshot_merged_boxes_.clear();
}

void SpatiotemporalObstacleCritic::setMode(const std::string & mode_str)
{
  if (mode_str == "merged") {
    mode_ = CriticMode::MERGED;
  } else if (mode_str == "time_aligned") {
    mode_ = CriticMode::TIME_ALIGNED;
  } else if (mode_str == "time_aligned_occlusion") {
    mode_ = CriticMode::TIME_ALIGNED_OCCLUSION;
  } else {
    throw std::invalid_argument(
            "SpatiotemporalObstacleCritic: invalid mode '" + mode_str +
            "' (expected merged | time_aligned | time_aligned_occlusion)");
  }
}

void SpatiotemporalObstacleCritic::setTestClockTime(double t_now_s)
{
  use_test_clock_ = true;
  test_clock_s_ = t_now_s;
}

void SpatiotemporalObstacleCritic::clearTestClockTime()
{
  use_test_clock_ = false;
}

void SpatiotemporalObstacleCritic::updatePredictions(
  const sci_dwb_msgs::msg::PredictedObstacleArray & msg)
{
  std::lock_guard<std::mutex> lock(msg_mutex_);
  latest_msg_ = msg;
  has_received_msg_ = true;
}

void SpatiotemporalObstacleCritic::predictionCallback(
  const sci_dwb_msgs::msg::PredictedObstacleArray::SharedPtr msg)
{
  if (!msg) {return;}
  updatePredictions(*msg);
}

double SpatiotemporalObstacleCritic::getCurrentTimeSec() const
{
  if (use_test_clock_) {
    return test_clock_s_;
  }
  auto node = node_.lock();
  if (!node) {
    return 0.0;
  }
  return node->now().seconds();
}

bool SpatiotemporalObstacleCritic::prepare(
  const geometry_msgs::msg::Pose2D &,
  const nav_2d_msgs::msg::Twist2D &,
  const geometry_msgs::msg::Pose2D &,
  const nav_2d_msgs::msg::Path2D &)
{
  snapshot_active_ = false;
  snapshot_stale_ = false;
  snapshot_tf_failed_ = false;
  snapshot_elapsed_since_origin_s_ = 0.0;
  snapshot_obstacles_.clear();
  snapshot_merged_boxes_.clear();

  sci_dwb_msgs::msg::PredictedObstacleArray local_copy;
  {
    std::lock_guard<std::mutex> lock(msg_mutex_);
    if (!has_received_msg_) {
      return true;
    }
    local_copy = latest_msg_;
  }

  snapshot_active_ = true;
  const double t_now = getCurrentTimeSec();
  const double t_origin = stampToSec(local_copy.header.stamp);
  snapshot_elapsed_since_origin_s_ = std::max(0.0, t_now - t_origin);
  if (stale_timeout_s_ > 0.0 && snapshot_elapsed_since_origin_s_ > stale_timeout_s_) {
    snapshot_stale_ = true;
  }

  // Transform all obstacle poses once per prepare() into costmap global frame if needed
  bool need_tf = false;
  double tx = 0.0, ty = 0.0, cos_r = 1.0, sin_r = 0.0, yaw_r = 0.0;
  if (costmap_ros_ && !local_copy.header.frame_id.empty()) {
    const std::string target_frame = costmap_ros_->getGlobalFrameID();
    if (!target_frame.empty() && target_frame != local_copy.header.frame_id) {
      try {
        auto tf_buf = costmap_ros_->getTfBuffer();
        if (tf_buf) {
          const auto tf = tf_buf->lookupTransform(
            target_frame, local_copy.header.frame_id, tf2::TimePointZero);
          tx = tf.transform.translation.x;
          ty = tf.transform.translation.y;
          yaw_r = tf2::getYaw(tf.transform.rotation);
          cos_r = std::cos(yaw_r);
          sin_r = std::sin(yaw_r);
          need_tf = true;
        }
      } catch (const tf2::TransformException & ex) {
        snapshot_tf_failed_ = true;
        auto node = node_.lock();
        if (node) {
          RCLCPP_WARN_THROTTLE(
            node->get_logger(), *node->get_clock(), 1000,
            "SpatiotemporalObstacleCritic TF lookup %s -> %s failed: %s",
            local_copy.header.frame_id.c_str(), target_frame.c_str(), ex.what());
        }
        // Always return true so DWB calls scoreTrajectory() and applies conservative fallback
        return true;
      }
    }
  }

  snapshot_obstacles_ = std::move(local_copy.obstacles);
  if (need_tf) {
    for (auto & obs : snapshot_obstacles_) {
      transformPose2DInPlace(obs.last_obs_pose, tx, ty, cos_r, sin_r, yaw_r);
      const double nvx = cos_r * obs.last_obs_vel.x - sin_r * obs.last_obs_vel.y;
      const double nvy = sin_r * obs.last_obs_vel.x + cos_r * obs.last_obs_vel.y;
      obs.last_obs_vel.x = nvx;
      obs.last_obs_vel.y = nvy;
      for (auto & p : obs.pred_poses) {
        transformPose2DInPlace(p, tx, ty, cos_r, sin_r, yaw_r);
      }
    }
  }

  // Precompute static union boxes once when in MERGED mode
  if (mode_ == CriticMode::MERGED) {
    for (const auto & obs : snapshot_obstacles_) {
      const size_t n = std::min(obs.pred_times_s.size(), obs.pred_poses.size());
      for (size_t i = 0; i < n; ++i) {
        double sigma = 0.0;
        if (use_uncertainty_radius_ && i < obs.pred_sigmas_m.size()) {
          sigma = uncertainty_scale_ * std::max(0.0, obs.pred_sigmas_m[i]);
        }
        snapshot_merged_boxes_.push_back(OrientedBox2D{
            obs.pred_poses[i].x,
            obs.pred_poses[i].y,
            obs.pred_poses[i].theta,
            std::max(0.01, obs.half_length_m),
            std::max(0.01, obs.half_width_m),
            sigma
          });
      }
    }
  }

  return true;
}

std::vector<TimedPose2D> SpatiotemporalObstacleCritic::extractTimedPoses(
  const dwb_msgs::msg::Trajectory2D & traj)
{
  std::vector<TimedPose2D> result;
  const size_t n_poses = traj.poses.size();
  const size_t n_times = traj.time_offsets.size();
  if (n_poses == 0) {
    return result;
  }

  result.reserve(n_poses);

  if (n_poses == n_times) {
    for (size_t i = 0; i < n_poses; ++i) {
      const double t = durationToSec(traj.time_offsets[i]);
      if (!result.empty() &&
        samePose2D(result.back().pose, traj.poses[i]) &&
        std::abs(result.back().t_s - t) < 1e-6)
      {
        continue;
      }
      result.push_back(TimedPose2D{t, traj.poses[i]});
    }
  } else if (n_poses == n_times + 1 && n_times > 0) {
    // Handle both Humble StandardTrajectoryGenerator conventions cleanly:
    // Case A: time_offsets[0] > 0 -> poses[0] is at t=0, poses[i+1] at time_offsets[i]
    // Case B: time_offsets[0] == 0 -> poses[i] at time_offsets[i], extra poses[n_times] at sim_time
    const double t0 = durationToSec(traj.time_offsets[0]);
    if (t0 > 1e-6) {
      result.push_back(TimedPose2D{0.0, traj.poses[0]});
      for (size_t i = 0; i < n_times; ++i) {
        const double t = durationToSec(traj.time_offsets[i]);
        if (samePose2D(result.back().pose, traj.poses[i + 1]) &&
          std::abs(result.back().t_s - t) < 1e-6)
        {
          continue;
        }
        result.push_back(TimedPose2D{t, traj.poses[i + 1]});
      }
    } else {
      for (size_t i = 0; i < n_times; ++i) {
        result.push_back(TimedPose2D{durationToSec(traj.time_offsets[i]), traj.poses[i]});
      }
      const double t_last = (n_times >= 2) ?
        (2.0 * durationToSec(traj.time_offsets[n_times - 1]) -
        durationToSec(traj.time_offsets[n_times - 2])) :
        durationToSec(traj.time_offsets[n_times - 1]);
      if (!samePose2D(result.back().pose, traj.poses[n_times])) {
        result.push_back(TimedPose2D{t_last, traj.poses[n_times]});
      }
    }
  } else {
    // Generic linear fallback
    const double t_end = (n_times > 0) ? durationToSec(traj.time_offsets.back()) : 0.0;
    for (size_t i = 0; i < n_poses; ++i) {
      const double alpha = (n_poses > 1) ?
        static_cast<double>(i) / static_cast<double>(n_poses - 1) : 0.0;
      result.push_back(TimedPose2D{alpha * t_end, traj.poses[i]});
    }
  }

  return result;
}

double SpatiotemporalObstacleCritic::pointToObbDistance(
  double px, double py, const OrientedBox2D & obb)
{
  const double dx = px - obb.cx;
  const double dy = py - obb.cy;
  const double c = std::cos(obb.theta);
  const double s = std::sin(obb.theta);
  // Rotate world offset into OBB local frame
  const double lx = c * dx + s * dy;
  const double ly = -s * dx + c * dy;

  const double ex = std::max(0.0, std::abs(lx) - obb.half_length);
  const double ey = std::max(0.0, std::abs(ly) - obb.half_width);
  return std::hypot(ex, ey) - obb.extra_radius;
}

double SpatiotemporalObstacleCritic::robotToObbClearance(
  const geometry_msgs::msg::Pose2D & robot_pose,
  const OrientedBox2D & obb) const
{
  // Exact multi-disc approximation of a rectangular vehicle (length >= width or vice versa)
  const double r_disc = std::min(robot_half_length_m_, robot_half_width_m_);
  const double long_span = std::max(0.0, robot_half_length_m_ - r_disc);

  if (robot_disc_count_ <= 1 || long_span < 1e-4) {
    return pointToObbDistance(robot_pose.x, robot_pose.y, obb) -
           std::max(robot_half_length_m_, robot_half_width_m_);
  }

  const double c = std::cos(robot_pose.theta);
  const double s = std::sin(robot_pose.theta);
  double min_clear = std::numeric_limits<double>::infinity();

  for (int i = 0; i < robot_disc_count_; ++i) {
    const double frac = -1.0 + 2.0 * static_cast<double>(i) /
      static_cast<double>(robot_disc_count_ - 1);
    const double offset = frac * long_span;
    const double dx = robot_pose.x + offset * c;
    const double dy = robot_pose.y + offset * s;
    const double clear = pointToObbDistance(dx, dy, obb) - r_disc;
    if (clear < min_clear) {
      min_clear = clear;
    }
  }
  return min_clear;
}

OrientedBox2D SpatiotemporalObstacleCritic::interpolateObstacleAt(
  const sci_dwb_msgs::msg::PredictedObstacle & obs,
  double t_query_s,
  double effective_age_s,
  double t_rollout_s,
  bool enable_occlusion_envelope) const
{
  const double hl = std::max(0.01, obs.half_length_m);
  const double hw = std::max(0.01, obs.half_width_m);

  // 1. Interpolate nominal predicted pose at t_query_s
  geometry_msgs::msg::Pose2D p_nom = obs.last_obs_pose;
  double sigma = 0.0;
  const size_t n = std::min(obs.pred_times_s.size(), obs.pred_poses.size());

  if (n == 1) {
    p_nom = obs.pred_poses[0];
    if (use_uncertainty_radius_ && !obs.pred_sigmas_m.empty()) {
      sigma = uncertainty_scale_ * std::max(0.0, obs.pred_sigmas_m[0]);
    }
  } else if (n >= 2) {
    if (t_query_s <= obs.pred_times_s.front()) {
      p_nom = obs.pred_poses.front();
      if (use_uncertainty_radius_ && !obs.pred_sigmas_m.empty()) {
        sigma = uncertainty_scale_ * std::max(0.0, obs.pred_sigmas_m.front());
      }
    } else if (t_query_s >= obs.pred_times_s.back()) {
      // Constant-velocity tail extrapolation beyond last sample if slightly past horizon
      const double dt_tail = std::min(1.0, t_query_s - obs.pred_times_s.back());
      const double dt_seg = std::max(1e-3, obs.pred_times_s[n - 1] - obs.pred_times_s[n - 2]);
      const double vx_tail = (obs.pred_poses[n - 1].x - obs.pred_poses[n - 2].x) / dt_seg;
      const double vy_tail = (obs.pred_poses[n - 1].y - obs.pred_poses[n - 2].y) / dt_seg;
      p_nom = obs.pred_poses.back();
      p_nom.x += vx_tail * dt_tail;
      p_nom.y += vy_tail * dt_tail;
      if (use_uncertainty_radius_ && n - 1 < obs.pred_sigmas_m.size()) {
        sigma = uncertainty_scale_ * std::max(0.0, obs.pred_sigmas_m[n - 1]);
      }
    } else {
      // Find bracketing interval [i, i+1]
      auto it = std::upper_bound(obs.pred_times_s.begin(), obs.pred_times_s.begin() + n, t_query_s);
      size_t idx_hi = static_cast<size_t>(std::distance(obs.pred_times_s.begin(), it));
      size_t idx_lo = (idx_hi > 0) ? (idx_hi - 1) : 0;
      idx_hi = std::min(idx_hi, n - 1);
      const double dt = std::max(1e-6, obs.pred_times_s[idx_hi] - obs.pred_times_s[idx_lo]);
      const double alpha = std::clamp((t_query_s - obs.pred_times_s[idx_lo]) / dt, 0.0, 1.0);
      p_nom.x = obs.pred_poses[idx_lo].x + alpha * (obs.pred_poses[idx_hi].x - obs.pred_poses[idx_lo].x);
      p_nom.y = obs.pred_poses[idx_lo].y + alpha * (obs.pred_poses[idx_hi].y - obs.pred_poses[idx_lo].y);
      p_nom.theta = lerpAngle(obs.pred_poses[idx_lo].theta, obs.pred_poses[idx_hi].theta, alpha);
      if (use_uncertainty_radius_ && idx_hi < obs.pred_sigmas_m.size()) {
        const double s0 = std::max(0.0, obs.pred_sigmas_m[idx_lo]);
        const double s1 = std::max(0.0, obs.pred_sigmas_m[idx_hi]);
        sigma = uncertainty_scale_ * (s0 + alpha * (s1 - s0));
      }
    }
  }

  // 2. If occlusion braking reachable-set protection is active, elongate OBB along travel axis
  //    from earliest possible stop s_min(tau) to nominal continuation s_max(tau)!
  if (enable_occlusion_envelope && !obs.observed && effective_age_s > age_thresh_s_) {
    const double v0 = std::hypot(obs.last_obs_vel.x, obs.last_obs_vel.y);
    if (v0 >= min_moving_speed_mps_) {
      const double ux = obs.last_obs_vel.x / v0;
      const double uy = obs.last_obs_vel.y / v0;
      const double travel_theta = std::atan2(uy, ux);
      const double a_brake = (obs.max_brake_decel_mps2 > 1e-3) ?
        obs.max_brake_decel_mps2 : default_brake_decel_mps2_;

      const double tau = std::min(max_occlusion_horizon_s_, effective_age_s + t_rollout_s);
      const double t_stop = v0 / a_brake;
      const double s_min = (tau <= t_stop) ?
        (v0 * tau - 0.5 * a_brake * tau * tau) :
        (0.5 * v0 * v0 / a_brake);

      // Project nominal predicted pose onto the travel axis starting at last_obs_pose
      const double rel_x = p_nom.x - obs.last_obs_pose.x;
      const double rel_y = p_nom.y - obs.last_obs_pose.y;
      const double s_nom = rel_x * ux + rel_y * uy;
      const double s_max = std::max(s_min, std::max(s_nom, v0 * tau));

      const double s_mid = 0.5 * (s_min + s_max);
      const double half_span = 0.5 * (s_max - s_min);

      return OrientedBox2D{
        obs.last_obs_pose.x + s_mid * ux,
        obs.last_obs_pose.y + s_mid * uy,
        travel_theta,
        hl + half_span,
        hw,
        sigma
      };
    }
  }

  return OrientedBox2D{p_nom.x, p_nom.y, p_nom.theta, hl, hw, sigma};
}

double SpatiotemporalObstacleCritic::clearanceToCost(double clearance_m) const
{
  if (clearance_m <= hard_collision_margin_m_) {
    if (throw_on_collision_) {
      throw dwb_core::IllegalTrajectoryException(
              name_, "Predicted spatiotemporal clearance below hard collision margin");
    }
    return collision_score_fallback_;
  }
  if (clearance_m >= safety_margin_m_) {
    return 0.0;
  }
  const double denom = std::max(1e-4, safety_margin_m_ - hard_collision_margin_m_);
  const double ratio = (safety_margin_m_ - clearance_m) / denom;  // in (0, 1)
  return 100.0 * ratio * ratio;
}

double SpatiotemporalObstacleCritic::scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj)
{
  if (!snapshot_active_) {
    return 0.0;
  }

  // Conservative fallback if TF failed during prepare()
  if (snapshot_tf_failed_) {
    const double v_mag = std::hypot(traj.velocity.x, traj.velocity.y);
    return stale_speed_penalty_ * v_mag;
  }

  if (snapshot_obstacles_.empty()) {
    return 0.0;
  }

  const auto timed_poses = extractTimedPoses(traj);
  if (timed_poses.empty()) {
    return 0.0;
  }

  double max_cost = 0.0;
  const bool enable_occ = (mode_ == CriticMode::TIME_ALIGNED_OCCLUSION);

  auto evalRobotPose = [&](const geometry_msgs::msg::Pose2D & rp, double t_rollout) {
      if (mode_ == CriticMode::MERGED) {
        for (const auto & obb : snapshot_merged_boxes_) {
          const double clear = robotToObbClearance(rp, obb);
          const double c = clearanceToCost(clear);
          if (c > max_cost) {max_cost = c;}
        }
      } else {
        const double t_query = snapshot_elapsed_since_origin_s_ + t_rollout;
        for (const auto & obs : snapshot_obstacles_) {
          // If message is stale, treat obstacle as unobserved for the extra elapsed time
          double eff_age = obs.age_s + snapshot_elapsed_since_origin_s_;
          sci_dwb_msgs::msg::PredictedObstacle obs_eff = obs;
          if (snapshot_stale_) {
            obs_eff.observed = false;
          }
          const OrientedBox2D obb = interpolateObstacleAt(
            obs_eff, t_query, eff_age, t_rollout, enable_occ);
          const double clear = robotToObbClearance(rp, obb);
          const double c = clearanceToCost(clear);
          if (c > max_cost) {max_cost = c;}
        }
      }
    };

  // Evaluate first pose at t = timed_poses[0].t_s
  evalRobotPose(timed_poses[0].pose, timed_poses[0].t_s);

  // Swept-segment subsampling between consecutive rollout poses to prevent tunneling
  for (size_t i = 1; i < timed_poses.size(); ++i) {
    const auto & p0 = timed_poses[i - 1];
    const auto & p1 = timed_poses[i];
    for (int sub = 1; sub <= subsamples_per_segment_; ++sub) {
      const double alpha = static_cast<double>(sub) /
        static_cast<double>(subsamples_per_segment_);
      geometry_msgs::msg::Pose2D interp;
      interp.x = p0.pose.x + alpha * (p1.pose.x - p0.pose.x);
      interp.y = p0.pose.y + alpha * (p1.pose.y - p0.pose.y);
      interp.theta = lerpAngle(p0.pose.theta, p1.pose.theta, alpha);
      const double t_interp = p0.t_s + alpha * (p1.t_s - p0.t_s);
      evalRobotPose(interp, t_interp);
    }
  }

  // Extra speed-damping bias if predictions have timed out (stale_timeout_s_)
  if (snapshot_stale_ && stale_speed_penalty_ > 0.0) {
    const double v_mag = std::hypot(traj.velocity.x, traj.velocity.y);
    max_cost += stale_speed_penalty_ * v_mag;
  }

  return max_cost;
}

}  // namespace sci_dwb_critics

PLUGINLIB_EXPORT_CLASS(
  sci_dwb_critics::SpatiotemporalObstacleCritic,
  dwb_core::TrajectoryCritic)
