#version 330
// Earth (render_earth.cpp): a proxy ellipsoid slightly larger than the Earth; the fragment
// shader finds the real surface along each pixel's ray. The camera is at the origin of the
// drawing coordinates (camera-relative, 1 unit = 1,000 km).
in vec3 vertexPosition;

uniform mat4 mvp;
uniform mat4 matModel;

out vec3 fragPos;  // proxy point, camera-relative: the direction of the pixel's ray

void main() {
  fragPos = (matModel * vec4(vertexPosition, 1.0)).xyz;
  gl_Position = mvp * vec4(vertexPosition, 1.0);
}
