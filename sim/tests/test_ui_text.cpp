// The screen texts use only glyphs the app checks its font for (kUiSymbols, Hangul): scans the
// string literals of app/*.cpp, app/*.hpp and sim/src/*.cpp for other code points.
#include <doctest/doctest.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "fts/sim/app_logic.hpp"

namespace fs = std::filesystem;
using namespace fts::sim;

namespace {

struct Found {
  char32_t cp;
  std::string where;  // "file:line"
};

// UTF-8 sequence at s[i] (advances i); U+FFFD for a malformed one.
char32_t decode(const std::string& s, std::size_t& i) {
  const unsigned char b = static_cast<unsigned char>(s[i++]);
  int extra = b >= 0xF0 ? 3 : b >= 0xE0 ? 2 : b >= 0xC0 ? 1 : 0;
  if (b < 0x80) return b;
  char32_t cp = b & (0x3F >> extra);
  if (b < 0xC0) return 0xFFFD;
  for (; extra > 0; --extra) {
    if (i >= s.size() || (static_cast<unsigned char>(s[i]) & 0xC0) != 0x80) return 0xFFFD;
    cp = (cp << 6) | (static_cast<unsigned char>(s[i++]) & 0x3F);
  }
  return cp;
}

// The non-ASCII code points inside the string literals of a C++ source. A small scanner: it
// skips // and /* */ comments and character literals ('x', '\''), and treats a ' between two
// alphanumerics as a digit separator (1'000). It does not handle raw strings (R"(...)"):
// a literal that starts with R" is reported as U+0000 so that the test fails instead of
// misreading it. A character literal with a digit-ending prefix (u8'x') would be misread; the
// sources use none. A universal character name (\u00B0, \U0001F600) counts as its character.
std::vector<Found> literal_code_points(const std::string& s, const std::string& name) {
  std::vector<Found> out;
  int line = 1;
  const auto at = [&] { return name + ":" + std::to_string(line); };
  const auto alnum = [](char c) { return std::isalnum(static_cast<unsigned char>(c)) != 0; };
  std::size_t i = 0;
  while (i < s.size()) {
    const char c = s[i];
    if (c == '\n') {
      ++line;
      ++i;
    } else if (s.compare(i, 2, "//") == 0) {
      while (i < s.size() && s[i] != '\n') ++i;
    } else if (s.compare(i, 2, "/*") == 0) {
      i += 2;
      while (i < s.size() && s.compare(i, 2, "*/") != 0) line += s[i++] == '\n';
      i += 2;
    } else if (c == '\'' && i > 0 && alnum(s[i - 1]) && i + 1 < s.size() && alnum(s[i + 1])) {
      ++i;  // digit separator
    } else if (c == '\'' || c == '"') {
      if (c == '"' && i > 0 && s[i - 1] == 'R') out.push_back({0, at() + " (raw string, not scanned)"});
      for (++i; i < s.size() && s[i] != c && s[i] != '\n';) {
        if (s[i] == '\\' && i + 1 < s.size() && (s[i + 1] == 'u' || s[i + 1] == 'U')) {
          // a universal character name: \uXXXX or \UXXXXXXXX names the character itself
          const std::size_t n = s[i + 1] == 'u' ? 4 : 8;
          const char32_t cp = static_cast<char32_t>(std::stoul(s.substr(i + 2, n), nullptr, 16));
          if (c == '"' && cp >= 0x80) out.push_back({cp, at()});
          i += 2 + n;
        } else if (s[i] == '\\') {
          i += 2;
        } else if (static_cast<unsigned char>(s[i]) >= 0x80) {
          const char32_t cp = decode(s, i);
          if (c == '"') out.push_back({cp, at()});
        } else {
          ++i;
        }
      }
      ++i;
    } else {
      ++i;
    }
  }
  return out;
}

std::string hex(char32_t cp) {
  char buf[16];
  std::snprintf(buf, sizeof buf, "U+%04X", static_cast<unsigned>(cp));
  return buf;
}

}  // namespace

TEST_CASE("scanner reads string literals only") {
  const std::string src =
      "// — in a comment\n/* … */ int x = 1'000; char c = '\\''; const char* s = \"a°b\\\"·\";\n"
      "const char* t = \"한\";";
  const std::vector<Found> f = literal_code_points(src, "t.cpp");
  REQUIRE(f.size() == 3);
  CHECK(f[0].cp == 0x00B0);
  CHECK(f[1].cp == 0x00B7);
  CHECK(f[2].cp == 0xD55C);
  CHECK(f[2].where == "t.cpp:3");
  CHECK(literal_code_points("auto r = R\"(x)\";", "r.cpp").size() == 1);

  // universal character names count as the characters they name; ASCII ones and other escapes do not
  const std::vector<Found> u = literal_code_points("auto a = \"x\\u00B0y\\U0001F600\\u0041\\n\\\\u2014\";", "u.cpp");
  REQUIRE(u.size() == 2);
  CHECK(u[0].cp == 0x00B0);
  CHECK(u[1].cp == 0x1F600);  // "\\u2014" is a backslash and the letters u2014
}

TEST_CASE("screen texts use only listed symbols") {
  const fs::path root = FTS_SOURCE_DIR;
  std::vector<fs::path> files;
  for (const char* dir : {"app", "sim/src"})
    for (const fs::directory_entry& e : fs::directory_iterator(root / dir)) {
      const fs::path ext = e.path().extension();
      if (e.is_regular_file() && (ext == ".cpp" || (ext == ".hpp" && std::string(dir) == "app")))
        files.push_back(e.path());
    }
  REQUIRE(files.size() >= 15);  // the folders were found

  std::set<char32_t> seen;
  for (const fs::path& file : files) {
    std::ifstream in(file, std::ios::binary);
    REQUIRE(in);
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    for (const Found& f : literal_code_points(text, file.lexically_relative(root).generic_string())) {
      seen.insert(f.cp);
      const bool listed = std::find(std::begin(kUiSymbols), std::end(kUiSymbols), f.cp) != std::end(kUiSymbols);
      CHECK_MESSAGE((listed || is_ui_hangul(f.cp)),
                    hex(f.cp) << " in " << f.where << " is not in kUiSymbols (fts/sim/app_logic.hpp)");
    }
  }
  CHECK(seen.count(0x00B0) == 1);  // the scan found the texts
  CHECK(seen.count(0xD55C) == 1);  // 한
}
