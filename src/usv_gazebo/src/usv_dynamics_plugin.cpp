// USV hydrodynamics for Gazebo Classic:
//  * strip-theory buoyancy of each pontoon against the Gerstner wave surface
//  * heave damping relative to the wave orbital velocity
//  * Fossen-style linear + quadratic manoeuvring damping (surge / sway / yaw), sea current
//  * wind with Ornstein-Uhlenbeck gusts
//  * two outboard thrusters with first-order dynamics, asymmetric fwd/rev thrust and
//    ventilation when the propeller leaves the water
#include <algorithm>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <vector>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "usv_gazebo/wave_model.hpp"

namespace usv_gazebo
{

using ignition::math::Vector3d;

struct Hull
{
  Vector3d offset;   // centre of the pontoon in link frame
  double length = 4.6;
  double radius = 0.25;
  int slices = 12;
};

struct Thruster
{
  std::string name;
  Vector3d position;  // propeller location in link frame
  double max_forward = 300.0;
  double max_reverse = 120.0;
  double tau = 0.25;
  double cmd = 0.0;
  double thrust = 0.0;
  rclcpp::Time last_cmd;
  bool have_cmd = false;
  gazebo::physics::JointPtr joint;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub;
};

class UsvDynamicsPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model->GetWorld();
    const auto link_name = sdf->Get<std::string>("link_name", "base_link").first;
    link_ = model->GetLink(link_name);
    if (!link_) {
      gzerr << "[usv_dynamics] link '" << link_name << "' not found\n";
      return;
    }
    ros_ = gazebo_ros::Node::Get(sdf);

    ocean_name_ = sdf->Get<std::string>("ocean_model", "ocean").first;
    rho_ = sdf->Get<double>("water_density", 1025.0).first;
    heave_lin_ = sdf->Get<double>("heave_damping_linear", 1200.0).first;
    heave_quad_ = sdf->Get<double>("heave_damping_quadratic", 300.0).first;
    xu_ = sdf->Get<double>("xU", 51.3).first;
    xuu_ = sdf->Get<double>("xUU", 72.4).first;
    yv_ = sdf->Get<double>("yV", 40.0).first;
    yvv_ = sdf->Get<double>("yVV", 120.0).first;
    nr_ = sdf->Get<double>("nR", 400.0).first;
    nrr_ = sdf->Get<double>("nRR", 300.0).first;
    kp_ = sdf->Get<double>("kP", 80.0).first;
    mq_ = sdf->Get<double>("mQ", 150.0).first;
    current_ = sdf->Get<Vector3d>("current", Vector3d::Zero).first;
    wind_speed_ = sdf->Get<double>("wind_speed", 4.0).first;
    wind_dir_ = sdf->Get<double>("wind_direction", 0.6).first;
    gust_sigma_ = sdf->Get<double>("wind_gust_stddev", 1.0).first;
    gust_tau_ = sdf->Get<double>("wind_gust_time_constant", 8.0).first;
    wind_cx_ = sdf->Get<double>("wind_coef_x", 0.6).first;
    wind_cy_ = sdf->Get<double>("wind_coef_y", 1.6).first;
    wind_cn_ = sdf->Get<double>("wind_coef_n", 0.8).first;
    cmd_timeout_ = sdf->Get<double>("cmd_timeout", 1.0).first;

    for (auto e = sdf->HasElement("hull") ? sdf->GetElement("hull") : nullptr; e;
      e = e->GetNextElement("hull"))
    {
      Hull h;
      h.offset = e->Get<Vector3d>("offset", Vector3d::Zero).first;
      h.length = e->Get<double>("length", 4.6).first;
      h.radius = e->Get<double>("radius", 0.25).first;
      h.slices = std::max(2, e->Get<int>("slices", 12).first);
      hulls_.push_back(h);
    }

    for (auto e = sdf->HasElement("thruster") ? sdf->GetElement("thruster") : nullptr; e;
      e = e->GetNextElement("thruster"))
    {
      auto t = std::make_shared<Thruster>();
      t->name = e->Get<std::string>("name", "thruster").first;
      t->position = e->Get<Vector3d>("position", Vector3d::Zero).first;
      t->max_forward = e->Get<double>("max_forward", 300.0).first;
      t->max_reverse = e->Get<double>("max_reverse", 120.0).first;
      t->tau = std::max(0.01, e->Get<double>("time_constant", 0.25).first);
      const auto joint = e->Get<std::string>("propeller_joint", "").first;
      if (!joint.empty()) {t->joint = model->GetJoint(joint);}
      const auto topic = e->Get<std::string>("topic", "thrusters/" + t->name + "/cmd").first;
      t->last_cmd = ros_->now();
      std::weak_ptr<Thruster> wt = t;
      t->sub = ros_->create_subscription<std_msgs::msg::Float64>(
        topic, 10, [this, wt](std_msgs::msg::Float64::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (auto th = wt.lock()) {
            th->cmd = std::clamp(msg->data, -1.0, 1.0);
            th->last_cmd = ros_->now();
            th->have_cmd = true;
          }
        });
      thrusters_.push_back(t);
    }
    thrust_pub_ = ros_->create_publisher<std_msgs::msg::Float64MultiArray>("thrusters/feedback", 10);

    last_time_ = world_->SimTime().Double();
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&UsvDynamicsPlugin::OnUpdate, this));
    RCLCPP_INFO(
      ros_->get_logger(), "USV dynamics loaded: %zu hulls, %zu thrusters", hulls_.size(),
      thrusters_.size());
  }

private:
  void OnUpdate()
  {
    if (!waves_loaded_) {
      waves_loaded_ = waves_.LoadFromWorld(world_, ocean_name_);
      if (waves_loaded_) {
        gzmsg << "[usv_dynamics] wave field read from model '" << ocean_name_ << "'\n";
      }
    }
    const double t = world_->SimTime().Double();
    const double dt = t - last_time_;
    last_time_ = t;
    if (dt <= 0.0 || dt > 0.1) {return;}

    const auto pose = link_->WorldPose();
    const auto & rot = pose.Rot();
    const double g = std::abs(world_->Gravity().Z());

    // ---- Buoyancy + heave damping, strip theory ----
    double wet = 0.0, total = 0.0;
    for (const auto & h : hulls_) {
      const double dl = h.length / h.slices;
      const double full = M_PI * h.radius * h.radius;
      for (int j = 0; j < h.slices; ++j) {
        const Vector3d pl = h.offset + Vector3d(-0.5 * h.length + (j + 0.5) * dl, 0, 0);
        const Vector3d pw = pose.Pos() + rot.RotateVector(pl);
        const double eta = waves_.Height(pw.X(), pw.Y(), t);
        const double area = CircleSubmergedArea(eta - pw.Z(), h.radius);
        total += dl;
        if (area <= 0.0) {continue;}
        const double frac = area / full;
        wet += frac * dl;
        const double vz = link_->WorldLinearVel(pl).Z() - waves_.VerticalVelocity(pw.X(), pw.Y(), t);
        const double fb = rho_ * g * area * dl;
        const double fd = -(heave_lin_ * vz + heave_quad_ * std::abs(vz) * vz) * frac * dl;
        link_->AddForceAtWorldPosition(Vector3d(0, 0, fb + fd), pw);
      }
    }
    // Manoeuvring damping scales with how much of the hull is wet (approx. 18 % at rest).
    const double wet_factor = total > 0 ? std::clamp((wet / total) / 0.18, 0.0, 1.5) : 0.0;

    // ---- Manoeuvring damping in body frame, relative to the current ----
    const Vector3d v_body = link_->RelativeLinearVel() - rot.RotateVectorReverse(current_);
    const Vector3d w_body = link_->RelativeAngularVel();
    const double u = v_body.X(), v = v_body.Y();
    const double p = w_body.X(), q = w_body.Y(), r = w_body.Z();
    const Vector3d f_damp(-(xu_ + xuu_ * std::abs(u)) * u, -(yv_ + yvv_ * std::abs(v)) * v, 0.0);
    const Vector3d t_damp(-kp_ * p, -mq_ * q, -(nr_ + nrr_ * std::abs(r)) * r);
    link_->AddRelativeForce(f_damp * wet_factor);
    link_->AddRelativeTorque(t_damp * wet_factor);

    // ---- Wind with Ornstein-Uhlenbeck gusts ----
    gust_ += -gust_ / gust_tau_ * dt + gust_sigma_ * std::sqrt(2.0 * dt / gust_tau_) * normal_(rng_);
    const double ws = std::max(0.0, wind_speed_ + gust_);
    const Vector3d wind_world(ws * std::cos(wind_dir_), ws * std::sin(wind_dir_), 0.0);
    Vector3d v_world = link_->WorldLinearVel();
    v_world.Z(0.0);
    const Vector3d rel = rot.RotateVectorReverse(wind_world - v_world);
    const double rel_speed = std::hypot(rel.X(), rel.Y());
    const double gamma = std::atan2(rel.Y(), rel.X());  // apparent wind angle
    link_->AddRelativeForce(
      Vector3d(wind_cx_ * rel_speed * rel.X(), wind_cy_ * rel_speed * rel.Y(), 0.0));
    link_->AddRelativeTorque(Vector3d(0, 0, wind_cn_ * rel_speed * rel_speed * std::sin(2.0 * gamma)));

    // ---- Thrusters ----
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = ros_->now();
    std_msgs::msg::Float64MultiArray fb;
    for (auto & th : thrusters_) {
      double cmd = th->cmd;
      if (!th->have_cmd || (now - th->last_cmd).seconds() > cmd_timeout_) {cmd = 0.0;}
      const double target = cmd >= 0.0 ? cmd * th->max_forward : cmd * th->max_reverse;
      th->thrust += (target - th->thrust) * std::min(1.0, dt / th->tau);
      const Vector3d prop_w = pose.Pos() + rot.RotateVector(th->position);
      const double eta = waves_.Height(prop_w.X(), prop_w.Y(), t);
      // Smooth loss of thrust as the propeller ventilates (within 15 cm of the surface).
      const double immersion = std::clamp((eta - prop_w.Z()) / 0.15, 0.0, 1.0);
      const double f = th->thrust * immersion;
      link_->AddForceAtWorldPosition(rot.RotateVector(Vector3d(f, 0, 0)), prop_w);
      if (th->joint) {
        th->joint->SetParam("fmax", 0, 5.0);
        th->joint->SetParam("vel", 0, 80.0 * th->thrust / th->max_forward);
      }
      fb.data.push_back(f);
    }
    if (++pub_counter_ % 50 == 0) {thrust_pub_->publish(fb);}
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::LinkPtr link_;
  gazebo::event::ConnectionPtr update_;
  gazebo_ros::Node::SharedPtr ros_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr thrust_pub_;
  std::mutex mutex_;

  WaveField waves_;
  bool waves_loaded_ = false;
  std::string ocean_name_;
  std::vector<Hull> hulls_;
  std::vector<std::shared_ptr<Thruster>> thrusters_;

  double rho_, heave_lin_, heave_quad_;
  double xu_, xuu_, yv_, yvv_, nr_, nrr_, kp_, mq_;
  Vector3d current_;
  double wind_speed_, wind_dir_, gust_sigma_, gust_tau_, wind_cx_, wind_cy_, wind_cn_;
  double gust_ = 0.0;
  double cmd_timeout_;
  double last_time_ = 0.0;
  unsigned pub_counter_ = 0;
  std::mt19937 rng_{42};
  std::normal_distribution<double> normal_{0.0, 1.0};
};

GZ_REGISTER_MODEL_PLUGIN(UsvDynamicsPlugin)

}  // namespace usv_gazebo
