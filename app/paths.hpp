#pragma once
// Location of the running program. Kept apart from raylib.h: windows.h and raylib clash on
// names (CloseWindow, ShowCursor, Rectangle).
#include <filesystem>

namespace fts::app {

// Folder of the running executable (Windows GetModuleFileNameW, Linux /proc/self/exe), as a
// path that keeps non-ASCII (Hangul) names; empty when it cannot be found.
std::filesystem::path executable_dir();

}  // namespace fts::app
