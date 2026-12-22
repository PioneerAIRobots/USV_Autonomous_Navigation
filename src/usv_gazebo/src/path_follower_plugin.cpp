// Moves a vessel kinematically along a closed list of waypoints, riding on the wave surface.
// Used for dynamic (moving) obstacles that the USV must avoid.
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

#include "usv_gazebo/wave_model.hpp"

namespace usv_gazebo
{

using ignition::math::Pose3d;
using ignition::math::Quaterniond;
using ignition::math::Vector2d;
using ignition::math::Vector3d;

class PathFollowerPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model->GetWorld();
    ocean_name_ = sdf->Get<std::string>("ocean_model", "ocean").first;
    speed_ = sdf->Get<double>("speed", 1.5).first;
    z_offset_ = sdf->Get<double>("z_offset", 0.0).first;
    std::istringstream ss(sdf->Get<std::string>("waypoints", "").first);
    double x, y;
    while (ss >> x >> y) {wps_.emplace_back(x, y);}
    if (wps_.size() < 2) {
      gzerr << "[path_follower] need at least two waypoints\n";
      return;
    }
    const auto p = model->WorldPose().Pos();
    pos_ = Vector2d(p.X(), p.Y());
    yaw_ = model->WorldPose().Rot().Yaw();
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&PathFollowerPlugin::OnUpdate, this));
  }

private:
  void OnUpdate()
  {
    if (!waves_loaded_) {waves_loaded_ = waves_.LoadFromWorld(world_, ocean_name_);}
    const double t = world_->SimTime().Double();
    const double dt = t - last_t_;
    last_t_ = t;
    if (dt <= 0.0 || dt > 0.1) {return;}

    Vector2d to = wps_[idx_] - pos_;
    if (to.Length() < 1.0) {
      idx_ = (idx_ + 1) % wps_.size();
      to = wps_[idx_] - pos_;
    }
    const double desired = std::atan2(to.Y(), to.X());
    double err = std::remainder(desired - yaw_, 2.0 * M_PI);
    const double max_rate = 0.15;  // rad/s, a realistic turn rate for a larger vessel
    yaw_ += std::clamp(err, -max_rate * dt, max_rate * dt);
    const Vector2d vel(std::cos(yaw_) * speed_, std::sin(yaw_) * speed_);
    pos_ += vel * dt;

    double sx, sy;
    waves_.Slope(pos_.X(), pos_.Y(), t, sx, sy);
    const double cy = std::cos(yaw_), sny = std::sin(yaw_);
    const double pitch = -std::atan(0.5 * (sx * cy + sy * sny));
    const double roll = std::atan(0.5 * (-sx * sny + sy * cy));
    const double z = waves_.Height(pos_.X(), pos_.Y(), t) + z_offset_;
    model_->SetWorldPose(Pose3d(Vector3d(pos_.X(), pos_.Y(), z), Quaterniond(roll, pitch, yaw_)));
    model_->SetLinearVel(Vector3d(vel.X(), vel.Y(), 0));
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::WorldPtr world_;
  gazebo::event::ConnectionPtr update_;
  WaveField waves_;
  bool waves_loaded_ = false;
  std::string ocean_name_;
  std::vector<Vector2d> wps_;
  size_t idx_ = 0;
  Vector2d pos_;
  double yaw_ = 0.0, speed_, z_offset_, last_t_ = 0.0;
};

GZ_REGISTER_MODEL_PLUGIN(PathFollowerPlugin)

}  // namespace usv_gazebo
