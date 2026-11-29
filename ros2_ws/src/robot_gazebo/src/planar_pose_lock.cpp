#include <functional>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace gazebo
{
class PlanarPoseLock : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr) override
  {
    model_ = model;
    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&PlanarPoseLock::OnUpdate, this, std::placeholders::_1));
  }

private:
  void OnUpdate(const common::UpdateInfo &)
  {
    if (!model_)
    {
      return;
    }

    ignition::math::Pose3d pose = model_->WorldPose();
    const double yaw = pose.Rot().Yaw();
    pose.Pos().Z(0.0);
    pose.Rot() = ignition::math::Quaterniond(0.0, 0.0, yaw);
    model_->SetWorldPose(pose);
  }

  physics::ModelPtr model_;
  event::ConnectionPtr update_connection_;
};

GZ_REGISTER_MODEL_PLUGIN(PlanarPoseLock)
}  // namespace gazebo
