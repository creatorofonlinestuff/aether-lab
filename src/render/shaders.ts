export const NOISE_GLSL = /* glsl */ `
float aetherHash(vec2 p) {
  return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}
float aetherNoise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  float a = aetherHash(i);
  float b = aetherHash(i + vec2(1.0, 0.0));
  float c = aetherHash(i + vec2(0.0, 1.0));
  float d = aetherHash(i + vec2(1.0, 1.0));
  return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}
float aetherFbm(vec2 p) {
  float v = 0.0;
  float amp = 0.5;
  for (int k = 0; k < 5; k++) {
    v += amp * aetherNoise(p);
    p *= 2.03;
    amp *= 0.5;
  }
  return v;
}
`;

const SURFACE_VERTEX = /* glsl */ `
varying vec3 vObjPos;
varying vec3 vWorldNormal;
varying vec3 vViewDir;
void main() {
  vObjPos = position;
  vec4 worldPos = modelMatrix * vec4(position, 1.0);
  vWorldNormal = normalize(mat3(modelMatrix) * normal);
  vViewDir = normalize(cameraPosition - worldPos.xyz);
  gl_Position = projectionMatrix * viewMatrix * worldPos;
}
`;

export const EARTH_VERTEX = SURFACE_VERTEX;

export const EARTH_FRAGMENT = /* glsl */ `
precision highp float;
uniform sampler2D uLand;
uniform sampler2D uCities;
uniform vec3 uSunDir;
uniform float uTime;
varying vec3 vObjPos;
varying vec3 vWorldNormal;
varying vec3 vViewDir;
${NOISE_GLSL}
const float PI = 3.141592653589793;

void main() {
  vec3 n = normalize(vObjPos);
  float lat = asin(clamp(n.y, -1.0, 1.0));
  float lon = atan(-n.z, n.x);
  vec2 uv = vec2((lon + PI) / (2.0 * PI), 0.5 - lat / PI);

  float land = texture2D(uLand, uv).r;
  float cityMap = texture2D(uCities, uv).r;

  float dayDot = dot(normalize(vWorldNormal), normalize(uSunDir));
  float day = smoothstep(-0.14, 0.22, dayDot);
  float night = 1.0 - day;

  vec3 ocean = mix(vec3(0.010, 0.045, 0.085), vec3(0.028, 0.125, 0.21), aetherFbm(uv * 42.0));
  float variation = aetherFbm(uv * vec2(64.0, 32.0));
  vec3 landCol = mix(vec3(0.055, 0.13, 0.07), vec3(0.30, 0.24, 0.13), variation);
  landCol = mix(landCol, vec3(0.36, 0.30, 0.19), smoothstep(0.42, 0.75, aetherFbm(uv * 16.0 + 3.0)));
  float ice = smoothstep(0.76, 0.94, abs(sin(lat)));
  vec3 base = mix(ocean, landCol, land);
  base = mix(base, vec3(0.72, 0.80, 0.86), ice * (0.25 + 0.75 * land));

  vec3 color = base * (0.05 + 1.2 * day);

  vec3 cityGlow = vec3(1.0, 0.70, 0.34) * cityMap * smoothstep(0.08, 0.55, night) * 1.6;
  color += cityGlow;

  float cloud = aetherFbm(uv * vec2(9.0, 4.5) + vec2(uTime * 0.0022, uTime * 0.0004));
  cloud = smoothstep(0.54, 0.80, cloud) * (0.25 + 0.75 * smoothstep(-0.25, 0.4, dayDot));
  color = mix(color, vec3(0.80, 0.87, 0.94) * (0.10 + 0.95 * day), cloud * 0.52);

  float terminator = exp(-pow(dayDot / 0.10, 2.0));
  color += vec3(0.95, 0.44, 0.10) * terminator * 0.075;

  float fresnel = pow(1.0 - max(dot(normalize(vWorldNormal), normalize(vViewDir)), 0.0), 2.5);
  color += vec3(0.15, 0.42, 0.90) * fresnel * (0.22 + 0.78 * day) * 0.85;

  gl_FragColor = vec4(color, 1.0);
}
`;

export const CLOUD_VERTEX = SURFACE_VERTEX;

export const CLOUD_FRAGMENT = /* glsl */ `
precision highp float;
uniform vec3 uSunDir;
uniform float uTime;
varying vec3 vObjPos;
varying vec3 vWorldNormal;
varying vec3 vViewDir;
${NOISE_GLSL}
const float PI = 3.141592653589793;

void main() {
  vec3 n = normalize(vObjPos);
  float lat = asin(clamp(n.y, -1.0, 1.0));
  float lon = atan(-n.z, n.x);
  vec2 uv = vec2((lon + PI) / (2.0 * PI), 0.5 - lat / PI);
  float c = aetherFbm(uv * vec2(11.0, 5.5) + vec2(uTime * 0.0035, uTime * 0.0007));
  c = smoothstep(0.56, 0.82, c);
  float dayDot = dot(normalize(vWorldNormal), normalize(uSunDir));
  float light = smoothstep(-0.18, 0.35, dayDot);
  float limb = pow(1.0 - abs(dot(normalize(vWorldNormal), normalize(vViewDir))), 1.2);
  gl_FragColor = vec4(vec3(0.78, 0.85, 0.94) * (0.12 + 0.88 * light), c * (0.22 + 0.18 * limb));
}
`;

export const ATMOSPHERE_VERTEX = /* glsl */ `
varying vec3 vNormal;
void main() {
  vNormal = normalize(normalMatrix * normal);
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
}
`;

export const ATMOSPHERE_FRAGMENT = /* glsl */ `
precision mediump float;
varying vec3 vNormal;
void main() {
  float intensity = pow(0.62 - dot(vNormal, vec3(0.0, 0.0, 1.0)), 4.0);
  intensity = clamp(intensity, 0.0, 1.0);
  gl_FragColor = vec4(vec3(0.20, 0.50, 1.0) * intensity, intensity * 0.85);
}
`;
