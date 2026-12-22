// Gerstner (trochoidal) wave field shared by the physics plugins and the GLSL water shader.
// The shader (models/ocean/materials/programs/usv_water.vert) implements exactly the same
// forward displacement, so what the camera sees is what the hull floats on.
#pragma once

#include <array>
#include <cmath>
#include <sstream>
#include <string>

#include <gazebo/physics/physics.hh>
#include <sdf/sdf.hh>

namespace usv_gazebo
{

struct WaveField
{
  static constexpr int N = 4;
  static constexpr double G = 9.81;

  std::array<double, N> amplitude{{0.30, 0.15, 0.07, 0.03}};
  std::array<double, N> wavelength{{60.0, 31.0, 16.5, 8.7}};
  std::array<double, N> direction{{0.0, 0.45, -0.35, 0.9}};  // rad, ENU, direction of travel
  std::array<double, N> phase{{0.0, 1.3, 2.1, 4.0}};
  double steepness = 0.6;  // horizontal (choppiness) factor, 0 = pure sine waves
  double scale = 1.0;      // global amplitude multiplier ("sea state" knob)

  static bool ParseVec4(const std::string & s, std::array<double, N> & out)
  {
    std::istringstream ss(s);
    std::array<double, N> v{};
    for (int i = 0; i < N; ++i) {
      if (!(ss >> v[i])) {return false;}
    }
    out = v;
    return true;
  }

  // Reads a <wave> element: <amplitude>, <wavelength>, <direction>, <phase> (4 values each),
  // <steepness>, <scale>.
  void Load(const sdf::ElementPtr & wave)
  {
    if (!wave) {return;}
    auto str = [&wave](const std::string & key) -> std::string {
        if (!wave->HasElement(key)) {return "";}
        return wave->GetElement(key)->GetValue()->GetAsString();
      };
    ParseVec4(str("amplitude"), amplitude);
    ParseVec4(str("wavelength"), wavelength);
    ParseVec4(str("direction"), direction);
    ParseVec4(str("phase"), phase);
    if (!str("steepness").empty()) {steepness = std::stod(str("steepness"));}
    if (!str("scale").empty()) {scale = std::stod(str("scale"));}
  }

  // Finds the <wave> element inside the plugin of model `ocean_name` (the single source of truth).
  bool LoadFromWorld(const gazebo::physics::WorldPtr & world, const std::string & ocean_name)
  {
    auto model = world->ModelByName(ocean_name);
    if (!model) {return false;}
    sdf::ElementPtr m = model->GetSDF();
    for (auto link = m->HasElement("link") ? m->GetElement("link") : nullptr; link;
      link = link->GetNextElement("link"))
    {
      for (auto vis = link->HasElement("visual") ? link->GetElement("visual") : nullptr; vis;
        vis = vis->GetNextElement("visual"))
      {
        for (auto pl = vis->HasElement("plugin") ? vis->GetElement("plugin") : nullptr; pl;
          pl = pl->GetNextElement("plugin"))
        {
          if (pl->HasElement("wave")) {
            Load(pl->GetElement("wave"));
            return true;
          }
        }
      }
    }
    return false;
  }

  double K(int i) const {return 2.0 * M_PI / wavelength[i];}
  double Omega(int i) const {return std::sqrt(G * K(i));}

  // Surface elevation at world (x, y). Gerstner waves move vertices horizontally, so we invert the
  // horizontal displacement with a few fixed-point iterations before evaluating the height.
  double Height(double x, double y, double t) const
  {
    double x0 = x, y0 = y;
    for (int it = 0; it < 3; ++it) {
      double dx = 0.0, dy = 0.0;
      for (int i = 0; i < N; ++i) {
        const double a = amplitude[i] * scale;
        const double cd = std::cos(direction[i]), sd = std::sin(direction[i]);
        const double th = K(i) * (cd * x0 + sd * y0) - Omega(i) * t + phase[i];
        const double c = std::cos(th);
        dx += steepness * a * cd * c;
        dy += steepness * a * sd * c;
      }
      x0 = x - dx;
      y0 = y - dy;
    }
    double z = 0.0;
    for (int i = 0; i < N; ++i) {
      const double cd = std::cos(direction[i]), sd = std::sin(direction[i]);
      const double th = K(i) * (cd * x0 + sd * y0) - Omega(i) * t + phase[i];
      z += amplitude[i] * scale * std::sin(th);
    }
    return z;
  }

  double VerticalVelocity(double x, double y, double t) const
  {
    const double e = 0.02;
    return (Height(x, y, t + e) - Height(x, y, t - e)) / (2.0 * e);
  }

  // Unit surface normal (finite differences), used for small wave-induced attitude of kinematic boats.
  void Slope(double x, double y, double t, double & dzdx, double & dzdy) const
  {
    const double e = 0.5;
    dzdx = (Height(x + e, y, t) - Height(x - e, y, t)) / (2.0 * e);
    dzdy = (Height(x, y + e, t) - Height(x, y - e, t)) / (2.0 * e);
  }
};

// Submerged cross-section area of a horizontal circular cylinder of radius r whose axis lies
// `depth` metres below the free surface (negative depth = axis above water).
inline double CircleSubmergedArea(double depth, double r)
{
  const double d = std::min(std::max(depth + r, 0.0), 2.0 * r);  // wetted height
  if (d <= 0.0) {return 0.0;}
  if (d >= 2.0 * r) {return M_PI * r * r;}
  const double h = r - d;
  return r * r * std::acos(h / r) - h * std::sqrt(std::max(2.0 * r * d - d * d, 0.0));
}

}  // namespace usv_gazebo
