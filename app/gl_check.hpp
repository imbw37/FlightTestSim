#pragma once
// Pre-check that an OpenGL 3.3 context can be made, before raylib's InitWindow (raylib 5.5
// does not stop when its window cannot be made and then crashes in rlglInit). Kept in its own
// translation unit: the GLFW header must not meet raylib.h or windows.h in another file.
#include <string>

namespace fts::app {

struct GlCheck {
  bool ok = false;
  std::string reason;  // GLFW's last error description when !ok (may be empty)
};

// Makes and destroys a tiny hidden window with the context raylib asks for (OpenGL 3.3 core,
// 4x MSAA hint) through raylib's bundled GLFW; GLFW is terminated again afterwards.
GlCheck check_opengl33();

}  // namespace fts::app
