#include "gl_check.hpp"

#define GLFW_INCLUDE_NONE  // no OpenGL headers: only the window and context calls are used
#include <GLFW/glfw3.h>

namespace fts::app {

namespace {
std::string g_last_error;  // only touched on the main thread, before InitWindow
void on_error(int, const char* description) { g_last_error = description ? description : ""; }
}  // namespace

GlCheck check_opengl33() {
  g_last_error.clear();
  GLFWerrorfun previous = glfwSetErrorCallback(on_error);
  GlCheck result;
  if (glfwInit() == GLFW_TRUE) {
    // The hints raylib 5.5 sets for OpenGL 3.3 on desktop (platforms/rcore_desktop_glfw.c).
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#else
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_FALSE);
#endif
    if (GLFWwindow* w = glfwCreateWindow(64, 64, "FlightTestSim", nullptr, nullptr)) {
      result.ok = true;
      glfwDestroyWindow(w);
    }
    glfwTerminate();
  }
  glfwSetErrorCallback(previous);
  if (!result.ok) result.reason = g_last_error;
  return result;
}

}  // namespace fts::app
