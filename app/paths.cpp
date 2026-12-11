#include "paths.hpp"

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

}  // namespace fts::app
