#include "paths.hpp"

#include <cstdio>
#include <string>
#include <system_error>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace fts::app {

std::filesystem::path executable_dir() {
#ifdef _WIN32
  // Wide API: the path may hold characters outside the ANSI code page.
  std::wstring buf(MAX_PATH, L'\0');
  while (buf.size() <= 32768) {
    const DWORD n = GetModuleFileNameW(nullptr, buf.data(), static_cast<DWORD>(buf.size()));
    if (n == 0) return {};
    if (n < buf.size()) {
      buf.resize(n);
      return std::filesystem::path(buf).parent_path();
    }
    buf.resize(buf.size() * 2);  // truncated: try a larger buffer
  }
  return {};
#else
  std::error_code ec;
  const std::filesystem::path exe = std::filesystem::read_symlink("/proc/self/exe", ec);
  return ec ? std::filesystem::path{} : exe.parent_path();
#endif
}

void report_fatal(const std::string& text) {
#ifdef _WIN32
  const int n = MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), nullptr, 0);
  std::wstring wide(static_cast<size_t>(n > 0 ? n : 0), L'\0');
  if (n > 0) MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), wide.data(), n);
  MessageBoxW(nullptr, wide.c_str(), L"FlightTestSim", MB_OK | MB_ICONERROR);
#else
  std::fprintf(stderr, "FlightTestSim: %s\n", text.c_str());
#endif
}

}  // namespace fts::app
