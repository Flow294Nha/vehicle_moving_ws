// Copyright 2026
// Licensed under the Apache License, Version 2.0
//
// A small physics-rate steering servo for Gazebo Classic.
//
// The stock joint pose trajectory plugin applies a position once and then
// releases the joint. Wheel/ground reaction forces can therefore rotate a
// steering fork while it is supposed to be held. This plugin receives an
// absolute steering-angle target and applies a continuous, effort-limited
// PD+I torque at every physics iteration.

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/Shape.hh>
#include <gazebo/physics/SurfaceParams.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace robot_gazebo
{
class SteeringServoPlugin : public gazebo::ModelPlugin
{
public:
  SteeringServoPlugin() = default;
  ~SteeringServoPlugin() override = default;

  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model->GetWorld();
    gazebo::physics::ModelPtr ground_model;
    for (const auto & name : {
           "physics_floor", "ground_plane", "simulation_floor"})
    {
      ground_model = world_->ModelByName(name);
      if (ground_model) {
        break;
      }
    }
    if (!ground_model) {
      // Fall back to a static model that contains a plane collision.
      for (const auto & candidate : world_->Models()) {
        if (!candidate->IsStatic()) {
          continue;
        }
        bool has_plane = false;
        for (const auto & link : candidate->GetLinks()) {
          for (const auto & collision : link->GetCollisions()) {
            const auto shape = collision->GetShape();
            if (
              shape && shape->HasType(
                gazebo::physics::Base::PLANE_SHAPE))
            {
              has_plane = true;
              break;
            }
          }
          if (has_plane) {
            break;
          }
        }
        if (has_plane) {
          ground_model = candidate;
          break;
        }
      }
    }
    if (ground_model) {
      ground_link_ = ground_model->GetLink();
      RCLCPP_INFO(
        rclcpp::get_logger("steering_servo"),
        "Stationary body hold anchor uses ground model [%s]",
        ground_model->GetName().c_str());
    } else {
      RCLCPP_WARN(
        rclcpp::get_logger("steering_servo"),
        "No plane ground model found; stationary body hold is unavailable");
    }
    for (const auto & name : {
           "left_drive_wheel_link", "right_drive_wheel_link"})
    {
      const auto wheel_link = model_->GetLink(name);
      if (!wheel_link) {
        continue;
      }
      for (const auto & collision : wheel_link->GetCollisions()) {
        if (collision && collision->GetSurface()) {
          wheel_collisions_.push_back(collision);
        }
      }
    }
    joint_name_ = sdf->Get<std::string>("joint_name", "steering_joint").first;
    joint_ = model->GetJoint(joint_name_);
    if (!joint_) {
      RCLCPP_ERROR(
        rclcpp::get_logger("steering_servo"),
        "Joint [%s] does not exist", joint_name_.c_str());
      return;
    }
    // Anchor the actual parent of the steering joint. Fixed-joint lumping can
    // make the URDF's base_footprint/base_link names refer to a different
    // canonical physics link, so using the joint graph is unambiguous.
    base_link_ = joint_->GetParent();
    if (!base_link_) {
      base_link_ = model_->GetLink("base_footprint");
    }
    if (!base_link_) {
      base_link_ = model_->GetLink();
    }
    RCLCPP_INFO(
      rclcpp::get_logger("steering_servo"),
      "Steering graph: parent=[%s] child=[%s]",
      base_link_ ? base_link_->GetName().c_str() : "<none>",
      joint_->GetChild() ? joint_->GetChild()->GetName().c_str() : "<none>");

    kp_ = sdf->Get<double>("kp", 30.0).first;
    kd_ = sdf->Get<double>("kd", 1.5).first;
    ki_ = sdf->Get<double>("ki", 2.0).first;
    effort_limit_ = std::max(0.0, sdf->Get<double>("effort_limit", 20.0).first);
    effort_sign_ = sdf->Get<double>("effort_sign", 1.0).first;
    command_topic_ = sdf->Get<std::string>("command_topic", "steering_target").first;
    drive_topic_ = sdf->Get<std::string>("drive_topic", "cmd_drive").first;
    hold_base_when_stationary_ = sdf->Get<bool>(
      "hold_base_when_stationary", true).first;
    hold_position_tolerance_ = std::max(
      0.0, sdf->Get<double>("hold_position_tolerance", 0.002).first);
    hold_velocity_tolerance_ = std::max(
      0.0, sdf->Get<double>("hold_velocity_tolerance", 0.01).first);
    drive_motion_threshold_ = std::max(
      0.0, sdf->Get<double>("drive_motion_threshold", 1e-4).first);
    stationary_wheel_mu_ = std::max(
      0.0, sdf->Get<double>("stationary_wheel_mu", 0.02).first);
    ros_node_ = gazebo_ros::Node::Get(sdf);
    target_sub_ = ros_node_->create_subscription<std_msgs::msg::Float64>(
      command_topic_, rclcpp::QoS(10),
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        if (!std::isfinite(msg->data)) {
          return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        target_ = max_angle_ > 0.0
          ? std::clamp(msg->data, -max_angle_, max_angle_)
          : msg->data;
      });
    drive_sub_ = ros_node_->create_subscription<geometry_msgs::msg::Twist>(
      drive_topic_, rclcpp::QoS(10),
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        const double forward = msg->linear.x;
        const double lateral = msg->linear.y;
        const double yaw_rate = msg->angular.z;
        if (
          !std::isfinite(forward) || !std::isfinite(lateral) ||
          !std::isfinite(yaw_rate))
        {
          return;
        }
        const bool drive_active =
          std::abs(forward) > drive_motion_threshold_ ||
          std::abs(lateral) > drive_motion_threshold_ ||
          std::abs(yaw_rate) > drive_motion_threshold_;
        std::lock_guard<std::mutex> lock(mutex_);
        drive_active_ = drive_active;
      });

    max_angle_ = std::abs(sdf->Get<double>("max_angle", M_PI).first);
    last_update_time_ = world_->SimTime();
    update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&SteeringServoPlugin::OnUpdate, this, std::placeholders::_1));

    RCLCPP_INFO(
      ros_node_->get_logger(),
      "Steering servo ready: joint=%s topic=%s drive_topic=%s "
      "kp=%.2f kd=%.2f ki=%.2f effort_limit=%.2f hold_base=%s",
      joint_name_.c_str(), command_topic_.c_str(), drive_topic_.c_str(),
      kp_, kd_, ki_, effort_limit_,
      hold_base_when_stationary_ ? "true" : "false");
  }

  void Reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ReleaseHold();
    target_ = 0.0;
    integral_ = 0.0;
    drive_active_ = false;
    last_update_time_ = world_->SimTime();
  }

private:
  struct WheelFriction
  {
    gazebo::physics::CollisionPtr collision;
    double primary;
    double secondary;
    bool restore;
  };

  void ReleaseHold()
  {
    if (hold_joint_) {
      hold_joint_->Detach();
      hold_joint_->Fini();
      model_->RemoveJoint("stationary_steering_anchor");
      hold_joint_.reset();
    }
    for (const auto & entry : wheel_friction_) {
      if (!entry.restore) {
        continue;
      }
      const auto friction = entry.collision->GetSurface()->FrictionPyramid();
      if (friction) {
        friction->SetMuPrimary(entry.primary);
        friction->SetMuSecondary(entry.secondary);
      }
    }
    wheel_friction_.clear();
    holding_base_ = false;
  }

  void OnUpdate(const gazebo::common::UpdateInfo & info)
  {
    double target;
    bool drive_active;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      target = target_;
      drive_active = drive_active_;
    }

    const double dt = std::clamp(
      (info.simTime - last_update_time_).Double(), 0.0, 0.02);
    last_update_time_ = info.simTime;
    const double position = joint_->Position(0);
    const double velocity = joint_->GetVelocity(0);
    const double error = std::atan2(
      std::sin(target - position), std::cos(target - position));

    const bool steering_active =
      std::abs(error) > hold_position_tolerance_ ||
      std::abs(velocity) > hold_velocity_tolerance_;
    const bool should_hold =
      hold_base_when_stationary_ && !drive_active &&
      (steering_active || holding_base_);
    if (should_hold) {
      if (!holding_base_ && ground_link_) {
        hold_joint_ = model_->CreateJoint(
          "stationary_steering_anchor", "fixed", ground_link_, base_link_);
        if (!hold_joint_) {
          RCLCPP_ERROR(
            ros_node_->get_logger(),
            "Failed to create stationary steering anchor");
          holding_base_ = false;
        } else {
          hold_joint_->Init();
          wheel_friction_.clear();
          for (const auto & collision : wheel_collisions_) {
            const auto friction = collision->GetSurface()->FrictionPyramid();
            if (!friction) {
              wheel_friction_.push_back({collision, 0.0, 0.0, false});
              continue;
            }
            wheel_friction_.push_back(
              {collision, friction->MuPrimary(), friction->MuSecondary(), true});
            friction->SetMuPrimary(stationary_wheel_mu_);
            friction->SetMuSecondary(stationary_wheel_mu_);
          }
          holding_base_ = true;
        }
      }
    } else if (holding_base_) {
      ReleaseHold();
    }

    double candidate_integral = integral_ + error * dt;
    double effort = effort_sign_ * (
      kp_ * error - kd_ * velocity + ki_ * candidate_integral);
    if (std::abs(effort) <= effort_limit_ || effort * error < 0.0) {
      integral_ = candidate_integral;
    } else {
      effort = effort_sign_ * (kp_ * error - kd_ * velocity + ki_ * integral_);
    }
    effort = std::clamp(effort, -effort_limit_, effort_limit_);
    joint_->SetForce(0, effort);
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::LinkPtr base_link_;
  gazebo::physics::LinkPtr ground_link_;
  gazebo::physics::JointPtr joint_;
  gazebo::physics::JointPtr hold_joint_;
  std::vector<gazebo::physics::CollisionPtr> wheel_collisions_;
  std::vector<WheelFriction> wheel_friction_;
  gazebo::event::ConnectionPtr update_connection_;
  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr drive_sub_;

  std::string joint_name_;
  std::string command_topic_;
  std::string drive_topic_;
  double kp_{30.0};
  double kd_{1.5};
  double ki_{2.0};
  double effort_limit_{20.0};
  double effort_sign_{1.0};
  double max_angle_{M_PI};
  double target_{0.0};
  double integral_{0.0};
  bool hold_base_when_stationary_{true};
  bool holding_base_{false};
  bool drive_active_{false};
  double hold_position_tolerance_{0.002};
  double hold_velocity_tolerance_{0.01};
  double drive_motion_threshold_{1e-4};
  double stationary_wheel_mu_{0.02};
  gazebo::common::Time last_update_time_;
  std::mutex mutex_;
};
}  // namespace robot_gazebo

GZ_REGISTER_MODEL_PLUGIN(robot_gazebo::SteeringServoPlugin)
