# Demo app dependencies (FTS_BUILD_APP), pinned to commits (plan Global Constraints):
#   raylib 5.5, Dear ImGui v1.91.9, rlImGui, ImPlot (master).
# rlImGui: the plan's 118221c (tag Raylib_5_5, 2026-04-30) is written for the ImGui 1.92
# texture API and does not compile with ImGui 1.91.9. ceceffd (2025-07-17) is the last commit
# before rlImGui moved to ImGui 1.92 (dc7479b "update to ImGui 1.92.1 and new font system").
# Third-party targets keep their own compile flags; our warning flags are not added to them.
include(FetchContent)

FetchContent_Declare(raylib
  GIT_REPOSITORY https://github.com/raysan5/raylib
  GIT_TAG c1ab645ca298a2801097931d1079b10ff7eb9df8)  # 5.5
FetchContent_Declare(imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui
  GIT_TAG 97428e8ac99e339ce05eee531cf55b77b29ea709)  # v1.91.9
FetchContent_Declare(rlimgui
  GIT_REPOSITORY https://github.com/raylib-extras/rlImGui
  GIT_TAG ceceffd5e8148d4781f5f58cffe1641cf50f8f68)  # last ImGui 1.91 commit, see above
FetchContent_Declare(implot
  GIT_REPOSITORY https://github.com/epezent/implot
  GIT_TAG 72de27832d1e6299bcc930ce01073d899d420392)  # master

# raylib: the library only (desktop GLFW, OpenGL 3.3).
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
# Static MSVC runtime (top-level CMakeLists.txt) also for raylib and its GLFW: raylib's
# cmake_minimum_required(3.5) leaves CMP0091 unset, which would ignore
# CMAKE_MSVC_RUNTIME_LIBRARY; GLFW picks the DLL runtime unless told otherwise.
set(CMAKE_POLICY_DEFAULT_CMP0091 NEW)
set(USE_MSVC_RUNTIME_LIBRARY_DLL OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(raylib)
# raylib.h and rlgl.h as system headers for our targets (no warnings from them under /W4).
get_target_property(_fts_raylib_includes raylib INTERFACE_INCLUDE_DIRECTORIES)
set_target_properties(raylib PROPERTIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_fts_raylib_includes}")

# ImGui, rlImGui and ImPlot have no CMake build of their own: static libraries from their sources.
FetchContent_MakeAvailable(imgui rlimgui implot)

add_library(fts_imgui STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp)
target_include_directories(fts_imgui SYSTEM PUBLIC ${imgui_SOURCE_DIR})

add_library(fts_implot STATIC
  ${implot_SOURCE_DIR}/implot.cpp
  ${implot_SOURCE_DIR}/implot_items.cpp)
target_include_directories(fts_implot SYSTEM PUBLIC ${implot_SOURCE_DIR})
target_link_libraries(fts_implot PUBLIC fts_imgui)

add_library(fts_rlimgui STATIC ${rlimgui_SOURCE_DIR}/rlImGui.cpp)
target_include_directories(fts_rlimgui SYSTEM PUBLIC ${rlimgui_SOURCE_DIR})
# The app loads its own Korean font; rlImGui's Font Awesome icon font is not used.
target_compile_definitions(fts_rlimgui PUBLIC NO_FONT_AWESOME)
target_link_libraries(fts_rlimgui PUBLIC fts_imgui raylib)
