// Buoyancy for moored buoys: the floating body is approximated as a vertical cylinder that rides
// the Gerstner wave surface, with a soft mooring line pulling it back to its anchor.
#include <algorithm>
#include <string>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

#include "usv_gazebo/wave_model.hpp"

namespace usv_gazebo
{

using ignition::math::Vector3d;

class WaveBuoyancyPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    world_ = model->GetWorld();
    link_ = model->GetLink(sdf->Get<std::string>("link_name", "link").first);
    if (!link_) {link_ = model->GetLinks().front();}
    ocean_name_ = sdf->Get<std::string>("ocean_model", "ocean").first;
    radius_ = sdf->Get<double>("radius", 0.4).first;
    height_ = sdf->Get<double>("height", 1.5).first;
    bottom_ = sdf->Get<double>("bottom_offset", -0.7).first;
    buoyancy_point_ = sdf->Get<double>("buoyancy_point", 0.2).first;
    rho_ = sdf->Get<double>("water_density", 1025.0).first;
    lin_damp_ = sdf->Get<double>("linear_damping", 300.0).first;
    ang_damp_ = sdf->Get<double>("angular_damping", 60.0).first;
    k_moor_ = sdf->Get<double>("mooring_stiffness", 40.0).first;
    anchor_ = model->WorldPose().Pos();
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&WaveBuoyancyPlugin::OnUpdate, this));
  }

private:
  void OnUpdate()
  {
    if (!waves_loaded_) {waves_loaded_ = waves_.LoadFromWorld(world_, ocean_name_);}
    const double t = world_->SimTime().Double();
    const auto pose = link_->WorldPose();
    const Vector3d p = pose.Pos();
    const double eta = waves_.Height(p.X(), p.Y(), t);
    const double wetted = std::clamp(eta - (p.Z() + bottom_), 0.0, height_);
    const double area = M_PI * radius_ * radius_;
    const double g = std::abs(world_->Gravity().Z());
    const double frac = wetted / height_;

    Vector3d vel = link_->WorldLinearVel();
    vel.Z(vel.Z() - waves_.VerticalVelocity(p.X(), p.Y(), t));
    Vector3d f(0, 0, rho_ * g * area * wetted);
    f -= vel * lin_damp_ * std::max(frac, 0.05);
    // Horizontal mooring spring (slack inside 0.5 m).
    Vector3d off = p - anchor_;
    off.Z(0);
    const double len = off.Length();
    if (len > 0.5) {f -= off.Normalized() * k_moor_ * (len - 0.5);}

    // Apply buoyancy above the centre of mass: upright righting moment like a real spar buoy.
    const Vector3d at = p + pose.Rot().RotateVector(Vector3d(0, 0, buoyancy_point_));
    link_->AddForceAtWorldPosition(f, at);
    link_->AddTorque(-link_->WorldAngularVel() * ang_damp_);
  }

  gazebo::physics::WorldPtr world_;
  gazebo::physics::LinkPtr link_;
  gazebo::event::ConnectionPtr update_;
  WaveField waves_;
  bool waves_loaded_ = false;
  std::string ocean_name_;
  double radius_, height_, bottom_, buoyancy_point_, rho_, lin_damp_, ang_damp_, k_moor_;
  Vector3d anchor_;
};

GZ_REGISTER_MODEL_PLUGIN(WaveBuoyancyPlugin)

}  // namespace usv_gazebo
