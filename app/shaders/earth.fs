#version 330
// Earth (render_earth.cpp): the WGS84 ellipsoid ray-cast per pixel, so that the surface is
// exact at any distance (the rocket stands on it at lift-off) and writes its own depth. In
// a space whose z is scaled by a/b the ellipsoid is a sphere of radius a.
//   centerS   Earth's centre, camera-relative, z scaled by a/b [1,000 km]
//   surfaceC  |centerS|^2 - a^2, from double on the CPU (> 0: the camera is outside)
//   zScale    a/b
//   sunDir    unit vector to the Sun (ECI)
//   earthAngle  Earth rotation angle [rad]: ECI -> Earth-fixed for the grid
in vec3 fragPos;

uniform mat4 matView;
uniform mat4 matProjection;
uniform vec3 centerS;
uniform float surfaceC;
uniform float zScale;
uniform vec3 sunDir;
uniform float earthAngle;

out vec4 finalColor;

const float kGridDeg = 15.0;

// Coverage of the grid lines of an angle [deg] changing by `perPx` deg per pixel: about one
// pixel wide, faded where a pixel spans a good part of a grid cell (towards the horizon and
// the poles), so that no moire appears.
float gridLine(float deg, float perPx) {
  float px = abs(fract(deg / kGridDeg + 0.5) - 0.5) * kGridDeg / max(perPx, 1e-6);
  return (1.0 - smoothstep(0.4, 1.4, px)) * (1.0 - smoothstep(0.15, 0.4, perPx / kGridDeg));
}

void main() {
  vec3 ds = vec3(fragPos.xy, fragPos.z * zScale);
  float dc = dot(ds, centerS);
  float dd = dot(ds, ds);
  float disc = dc * dc - dd * surfaceC;
  // A pixel off the Earth is discarded only after the derivatives (fwidth) below: derivatives
  // after a discard are undefined, and some drivers (Intel) then leave dots on the limb. Off
  // the Earth the hit is continued as the tangent point (disc clamped to 0), so a quad on the
  // limb still sees smooth neighbours.
  bool outside = disc < 0.0 || dc <= 0.0;
  float t = surfaceC / (max(dc, 1e-6) + sqrt(max(disc, 0.0)));  // the nearer hit, without cancellation
  vec3 hit = t * fragPos;                  // camera-relative

  vec4 clip = matProjection * matView * vec4(hit, 1.0);
  gl_FragDepth = clamp(clip.z / clip.w * 0.5 + 0.5, 0.0, 1.0);

  vec3 q = t * ds - centerS;                         // from the centre, scaled space
  vec3 n = normalize(vec3(q.xy, q.z * zScale));      // ellipsoid normal (geodetic vertical)
  float ca = cos(earthAngle), sa = sin(earthAngle);
  vec3 e = vec3(ca * n.x + sa * n.y, -sa * n.x + ca * n.y, n.z);  // Earth-fixed

  float lat = degrees(asin(clamp(e.z, -1.0, 1.0)));
  float lon = degrees(atan(e.y, e.x));
  float lonShifted = degrees(atan(-e.y, -e.x));  // the same lines, its seam on the other side
  float grid = max(gridLine(lat, fwidth(lat)), gridLine(lon, min(fwidth(lon), fwidth(lonShifted))));
  if (outside) discard;

  float sunCos = dot(n, sunDir);
  float day = smoothstep(-0.06, 0.06, sunCos);  // a soft terminator
  vec3 dayColor = mix(vec3(0.10, 0.27, 0.52), vec3(0.22, 0.48, 0.80), clamp(sunCos, 0.0, 1.0));
  vec3 nightColor = vec3(0.025, 0.04, 0.10);
  vec3 color = mix(nightColor, dayColor, day);
  vec3 gridColor = mix(vec3(0.22, 0.30, 0.45), vec3(0.80, 0.88, 0.96), day);
  finalColor = vec4(mix(color, gridColor, 0.75 * grid), 1.0);
}
