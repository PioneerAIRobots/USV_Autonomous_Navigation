// Drives the GLSL ocean shader: feeds it simulation time and the wave spectrum, and keeps the
// high-resolution water mesh centred under the active camera (snapped to the grid spacing so
// the surface never "swims").
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/rendering/rendering.hh>

#include "usv_gazebo/wave_model.hpp"

namespace usv_gazebo
{

// Vetoes drawing the water for selected Ogre cameras. GPU LiDARs (gpu_ray) rasterise visuals,
// so without this they would return the whole sea surface; real LiDARs get almost no water
// returns. Gazebo names a sensor's Ogre camera "<scene>::<sensor name>(<n>)".
class HideFromCameras : public Ogre::MovableObject::Listener
{
public:
  explicit HideFromCameras(std::vector<std::string> sensors)
  : sensors_(std::move(sensors)) {}

  bool objectRendering(const Ogre::MovableObject *, const Ogre::Camera * cam) override
  {
    if (!cam) {return true;}
    const std::string & name = cam->getName();
    for (const auto & s : sensors_) {
      if (name.find("::" + s + "(") != std::string::npos) {return false;}
    }
    return true;
  }

private:
  std::vector<std::string> sensors_;
};

class WaterVisualPlugin : public gazebo::VisualPlugin
{
public:
  ~WaterVisualPlugin() override
  {
    for (auto * obj : hooked_) {obj->setListener(nullptr);}
  }

  void Load(gazebo::rendering::VisualPtr visual, sdf::ElementPtr sdf) override
  {
    visual_ = visual;
    if (sdf->HasElement("wave")) {waves_.Load(sdf->GetElement("wave"));}
    grid_snap_ = sdf->Get<double>("grid_snap", 2.0).first;
    follow_camera_ = sdf->Get<bool>("follow_camera", true).first;
    std::istringstream hidden(sdf->Get<std::string>("hidden_from_sensors", "lidar").first);
    std::vector<std::string> names;
    for (std::string s; hidden >> s; ) {names.push_back(s);}
    hider_ = std::make_unique<HideFromCameras>(names);
    update_ = gazebo::event::Events::ConnectPreRender(
      std::bind(&WaterVisualPlugin::OnPreRender, this));
  }

private:
  static std::string Vec4(const std::array<double, WaveField::N> & a, double s = 1.0)
  {
    std::ostringstream ss;
    ss << a[0] * s << " " << a[1] * s << " " << a[2] * s << " " << a[3] * s;
    return ss.str();
  }

  void OnPreRender()
  {
    auto scene = visual_->GetScene();
    if (!scene) {return;}
    if (hooked_.empty()) {HookEntities(visual_->GetSceneNode());}

    // Re-applied every frame: cheap, and robust to the material being (re)created late.
    visual_->SetMaterialShaderParam("amplitude", "vertex", Vec4(waves_.amplitude, waves_.scale));
    visual_->SetMaterialShaderParam("wavelength", "vertex", Vec4(waves_.wavelength));
    visual_->SetMaterialShaderParam("direction", "vertex", Vec4(waves_.direction));
    visual_->SetMaterialShaderParam("phase", "vertex", Vec4(waves_.phase));
    visual_->SetMaterialShaderParam("steepness", "vertex", std::to_string(waves_.steepness));
    const double t = scene->SimTime().Double();
    visual_->SetMaterialShaderParam("time", "vertex", std::to_string(t));
    visual_->SetMaterialShaderParam("time", "fragment", std::to_string(t));

    if (!follow_camera_) {return;}
    ignition::math::Vector3d cam;
    bool have = false;
    if (scene->UserCameraCount() > 0) {
      cam = scene->GetUserCamera(0)->WorldPosition();
      have = true;
    } else if (scene->CameraCount() > 0) {
      cam = scene->GetCamera(0)->WorldPosition();
      have = true;
    }
    if (have) {
      const double sx = std::round(cam.X() / grid_snap_) * grid_snap_;
      const double sy = std::round(cam.Y() / grid_snap_) * grid_snap_;
      visual_->SetWorldPosition(ignition::math::Vector3d(sx, sy, 0.0));
    }
  }

  void HookEntities(Ogre::SceneNode * node)
  {
    if (!node) {return;}
    for (unsigned i = 0; i < node->numAttachedObjects(); ++i) {
      auto * obj = node->getAttachedObject(i);
      obj->setListener(hider_.get());
      hooked_.push_back(obj);
    }
    for (unsigned i = 0; i < node->numChildren(); ++i) {
      HookEntities(dynamic_cast<Ogre::SceneNode *>(node->getChild(i)));
    }
  }

  gazebo::rendering::VisualPtr visual_;
  gazebo::event::ConnectionPtr update_;
  std::unique_ptr<HideFromCameras> hider_;
  std::vector<Ogre::MovableObject *> hooked_;
  WaveField waves_;
  double grid_snap_ = 2.0;
  bool follow_camera_ = true;
};

GZ_REGISTER_VISUAL_PLUGIN(WaterVisualPlugin)

}  // namespace usv_gazebo
