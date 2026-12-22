#version 120
// Gerstner wave displacement; identical to usv_gazebo::WaveField (wave_model.hpp).

uniform mat4 world_matrix;
uniform mat4 viewproj_matrix;
uniform vec3 camera_position;   // world space
uniform float time;
uniform vec4 amplitude;
uniform vec4 wavelength;
uniform vec4 direction;
uniform vec4 phase;
uniform float steepness;
uniform float fade_start;       // distance from mesh centre where displacement starts fading
uniform float fade_end;

varying vec3 v_world;
varying vec3 v_normal;
varying vec3 v_to_eye;
varying float v_height;
varying float v_fade;

const float PI = 3.14159265;
const float G = 9.81;

void gerstner(float A, float L, float dirAngle, float ph, vec2 p0, float fade,
              inout vec3 disp, inout vec3 n)
{
  float k = 2.0 * PI / L;
  float w = sqrt(G * k);
  vec2 d = vec2(cos(dirAngle), sin(dirAngle));
  float a = A * fade;
  float th = k * dot(d, p0) - w * time + ph;
  float s = sin(th);
  float c = cos(th);
  disp.x += steepness * a * d.x * c;
  disp.y += steepness * a * d.y * c;
  disp.z += a * s;
  n.x -= d.x * k * a * c;
  n.y -= d.y * k * a * c;
  n.z -= steepness * k * a * s;
}

void main()
{
  vec4 wp = world_matrix * gl_Vertex;
  vec2 p0 = wp.xy;
  float r = length(gl_Vertex.xy);
  float fade = 1.0 - smoothstep(fade_start, fade_end, r);

  vec3 disp = vec3(0.0);
  vec3 n = vec3(0.0, 0.0, 1.0);
  gerstner(amplitude.x, wavelength.x, direction.x, phase.x, p0, fade, disp, n);
  gerstner(amplitude.y, wavelength.y, direction.y, phase.y, p0, fade, disp, n);
  gerstner(amplitude.z, wavelength.z, direction.z, phase.z, p0, fade, disp, n);
  gerstner(amplitude.w, wavelength.w, direction.w, phase.w, p0, fade, disp, n);

  vec3 p = vec3(p0, wp.z) + disp;
  v_world = p;
  v_normal = n;
  v_to_eye = camera_position - p;
  v_height = disp.z;
  v_fade = fade;
  gl_Position = viewproj_matrix * vec4(p, 1.0);
}
