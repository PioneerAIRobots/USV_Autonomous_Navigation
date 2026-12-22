#version 120
// Ocean shading: Fresnel sky reflection, sub-surface scattering tint, sun glitter,
// procedural capillary ripples, crest foam and aerial perspective towards the horizon.

uniform float time;
uniform vec3 sun_direction;     // towards the sun, world space
uniform vec3 deep_color;
uniform vec3 shallow_color;
uniform vec3 sky_zenith;
uniform vec3 sky_horizon;
uniform float foam_height;
uniform float haze_density;

varying vec3 v_world;
varying vec3 v_normal;
varying vec3 v_to_eye;
varying float v_height;
varying float v_fade;

float hash(vec2 p)
{
  return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

float noise(vec2 p)
{
  vec2 i = floor(p);
  vec2 f = fract(p);
  vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(hash(i), hash(i + vec2(1.0, 0.0)), u.x),
             mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), u.x), u.y);
}

// Gradient of a sum of short travelling waves (capillary / wind ripples).
vec2 ripples(vec2 p, float t)
{
  vec2 g = vec2(0.0);
  vec2 d1 = normalize(vec2(1.0, 0.3));
  vec2 d2 = normalize(vec2(0.6, -1.0));
  vec2 d3 = normalize(vec2(-0.4, 1.0));
  vec2 d4 = normalize(vec2(1.0, 0.9));
  vec2 d5 = normalize(vec2(-1.0, -0.2));
  g += d1 * cos(dot(d1, p) * 2.10 - t * 4.5) * 0.10;
  g += d2 * cos(dot(d2, p) * 3.70 - t * 6.0) * 0.07;
  g += d3 * cos(dot(d3, p) * 5.30 - t * 7.2) * 0.05;
  g += d4 * cos(dot(d4, p) * 8.90 - t * 9.3) * 0.035;
  g += d5 * cos(dot(d5, p) * 13.1 - t * 11.0) * 0.025;
  float n = noise(p * 0.35 + t * 0.05);
  return g * (0.6 + 0.8 * n);
}

void main()
{
  float dist = length(v_to_eye);
  vec3 V = v_to_eye / max(dist, 1e-3);

  vec3 N = normalize(v_normal);
  float detail = 1.0 - smoothstep(20.0, 250.0, dist);
  vec2 rg = ripples(v_world.xy, time) * detail;
  N = normalize(N + vec3(-rg.x, -rg.y, 0.0) * 0.6);
  if (dot(N, V) < 0.0) {
    N = normalize(N + V * (0.05 - dot(N, V)));
  }

  float ndv = clamp(dot(N, V), 0.0, 1.0);
  float fresnel = 0.02 + 0.98 * pow(1.0 - ndv, 5.0);

  vec3 R = reflect(-V, N);
  float up = clamp(R.z, 0.0, 1.0);
  vec3 sky = mix(sky_horizon, sky_zenith, pow(up, 0.45));

  vec3 L = normalize(sun_direction);
  // Light scattered inside the wave crests (back-lit crests glow green-blue).
  float sss = pow(clamp(dot(V, -L) * 0.5 + 0.5, 0.0, 1.0), 3.0) * clamp(v_height, 0.0, 1.0);
  float lambert = clamp(dot(N, L), 0.0, 1.0);
  vec3 water = deep_color * (0.55 + 0.45 * lambert) + shallow_color * (sss * 1.2 + 0.12);

  vec3 col = mix(water, sky, fresnel);

  // Sun glitter.
  vec3 H = normalize(L + V);
  float spec = pow(clamp(dot(N, H), 0.0, 1.0), 600.0) * 6.0 +
               pow(clamp(dot(N, H), 0.0, 1.0), 60.0) * 0.25;
  col += vec3(1.0, 0.96, 0.88) * spec;

  // Foam on steep crests, broken up by noise.
  float crest = smoothstep(foam_height, foam_height + 0.18, v_height * max(v_fade, 0.0));
  float fn = noise(v_world.xy * 1.7 + time * 0.3) * noise(v_world.xy * 0.45 - time * 0.1);
  float foam = crest * smoothstep(0.15, 0.45, fn);
  col = mix(col, vec3(0.92, 0.95, 0.97), foam * 0.85);

  // Aerial perspective.
  float haze = 1.0 - exp(-dist * haze_density);
  col = mix(col, sky_horizon, clamp(haze, 0.0, 1.0));

  gl_FragColor = vec4(col, 1.0);
}
