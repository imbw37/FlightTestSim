#pragma once
// Location of the running program and the start-up error report. Kept apart from raylib.h:
// windows.h and raylib clash on names (CloseWindow, ShowCursor, Rectangle).
#include <filesystem>
#include <string>

namespace fts::app {

// Folder of the running executable (Windows GetModuleFileNameW, Linux /proc/self/exe), as a
// path that keeps non-ASCII (Hangul) names; empty when it cannot be found.
std::filesystem::path executable_dir();

// A start-up error the user must see (`text` in UTF-8): a message box on Windows, where the
// windowed program has no console; stderr elsewhere.
void report_fatal(const std::string& text);

}  // namespace fts::app
