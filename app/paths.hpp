#pragma once
// Location of the running program and the start-up error report. Kept apart from raylib.h:
// windows.h and raylib clash on names (CloseWindow, ShowCursor, Rectangle).
#include <filesystem>
#include <string>
#include <vector>

namespace fts::app {

// Folder of the running executable (Windows GetModuleFileNameW, Linux /proc/self/exe), as a
// path that keeps non-ASCII (Hangul) names; empty when it cannot be found.
std::filesystem::path executable_dir();

// The program's arguments in UTF-8, argv[0] first. On Windows from the wide command line
// (GetCommandLineW): main's narrow argv loses characters outside the ANSI code page (a Hangul
// folder for --auto-demo); elsewhere argv as it is.
std::vector<std::string> command_line_utf8(int argc, char** argv);

// A start-up error the user must see (`text` in UTF-8): a message box on Windows, where the
// windowed program has no console; stderr elsewhere.
void report_fatal(const std::string& text);

}  // namespace fts::app
