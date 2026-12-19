#include "ui_common.hpp"

#include <algorithm>
#include <climits>
#include <cstdio>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <system_error>
#include <vector>

#include "app_state.hpp"
#include "fts/sim/app_logic.hpp"

namespace fts::app {

namespace fs = std::filesystem;

namespace {

constexpr const char* kBanner = "FlightTestSim — 프로그램 안에서 일관된 계산값이며 실제 로켓의 성능을 보증하지 않습니다";
constexpr const char* kNrlmsiseNotice =
    "미국 정부가 작성한 자료(NRLMSISE-00)가 포함되어 있으며, 이 자료는 저작권 보호 대상이 아님";

const ImVec4 kBannerBg{0.96f, 0.72f, 0.10f, 1.0f};
const ImVec4 kBannerText{0.10f, 0.08f, 0.02f, 1.0f};
const ImVec4 kErrorText{1.0f, 0.42f, 0.42f, 1.0f};

// Glyphs of the screen text: the Korean set, plus the blocks that hold the symbols the texts
// use (sim::kUiSymbols in fts/sim/app_logic.hpp: — … ≥ ∞ ▶, θ τ ζ κ;
// the Latin-1 ones ° ² · × ÷ are in the Korean set). Glyphs a font lacks show as its fallback;
// the --auto-demo mode checks them (font_missing_glyphs).
const ImWchar* glyph_ranges() {
  static ImVector<ImWchar> ranges;  // must outlive the atlas build
  if (ranges.empty()) {
    static const ImWchar extra[] = {
        0x0370, 0x03FF,  // Greek and Coptic
        0x2000, 0x206F,  // General Punctuation
        0x2190, 0x21FF,  // Arrows
        0x2200, 0x22FF,  // Mathematical Operators
        0x25A0, 0x25FF,  // Geometric Shapes
        0x2700, 0x27BF,  // Dingbats
        0x3000, 0x303F,  // CJK Symbols and Punctuation
        0,
    };
    ImFontGlyphRangesBuilder builder;
    builder.AddRanges(ImGui::GetIO().Fonts->GetGlyphRangesKorean());
    builder.AddRanges(extra);
    builder.BuildRanges(&ranges);
  }
  return ranges.Data;
}

// The whole file, read through the path (no narrow-string round trip), into an ImGui
// allocation that the atlas owns once the font is added.
void* read_font_file(const fs::path& file, int& size) {
  std::ifstream in(file, std::ios::binary | std::ios::ate);
  if (!in) return nullptr;
  const std::streamoff n = in.tellg();
  if (n <= 0 || n > INT_MAX) return nullptr;
  void* data = IM_ALLOC(static_cast<size_t>(n));
  in.seekg(0);
  if (!in.read(static_cast<char*>(data), n)) {
    IM_FREE(data);
    return nullptr;
  }
  size = static_cast<int>(n);
  return data;
}

// Replaces the atlas's fonts with face `face` of the file; false (atlas empty) when the file
// is missing or does not build.
bool try_font(const fs::path& file, int face, float size_px) {
  std::error_code ec;
  if (!fs::is_regular_file(file, ec)) return false;
  int size = 0;
  void* data = read_font_file(file, size);
  if (!data) return false;
  ImFontAtlas& atlas = *ImGui::GetIO().Fonts;
  atlas.Clear();
  ImFontConfig cfg;
  cfg.FontNo = face;
  cfg.OversampleH = 1;  // about 11,000 Hangul glyphs: keep the atlas small
  cfg.OversampleV = 1;
  cfg.PixelSnapH = true;
  if (atlas.AddFontFromMemoryTTF(data, size, size_px, &cfg, glyph_ranges()) && atlas.Build()) return true;
  atlas.Clear();  // also frees the font data
  return false;
}

}  // namespace

std::string load_fonts(const std::optional<fs::path>& data_dir, float size_px) {
  struct Candidate {
    fs::path file;
    int face;
    const char* name;
  };
  std::vector<Candidate> candidates;
  if (data_dir) candidates.push_back({*data_dir / "fonts" / "NotoSansKR-Regular.otf", 0, "Noto Sans KR"});
#ifdef _WIN32
  candidates.push_back({fs::path(L"C:\\Windows\\Fonts\\malgun.ttf"), 0, "맑은 고딕"});
#else
  candidates.push_back({"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 1, "Noto Sans CJK KR"});
#endif
  for (const Candidate& c : candidates)
    if (try_font(c.file, c.face, size_px)) return c.name;

  std::fprintf(stderr, "FlightTestSim: no Korean font found, using ImGui's default font\n");
  ImFontAtlas& atlas = *ImGui::GetIO().Fonts;
  atlas.Clear();
  atlas.AddFontDefault();
  return "ImGui 기본 글꼴 (한글 없음)";
}

std::vector<char32_t> font_missing_glyphs() {
  std::vector<char32_t> missing;
  ImFontAtlas& atlas = *ImGui::GetIO().Fonts;
  ImFont* font = atlas.Fonts.empty() ? nullptr : atlas.Fonts[0];
  std::vector<char32_t> wanted(std::begin(sim::kUiSymbols), std::end(sim::kUiSymbols));
  wanted.insert(wanted.end(), {0xAC00, 0xD55C, 0xAE00, 0xD7A3});  // 가 한 글 힣
  for (const char32_t c : wanted)
    if (!font || !font->FindGlyphNoFallback(static_cast<ImWchar>(c))) missing.push_back(c);
  return missing;
}

float draw_banner(AppState& app) {
  const ImGuiIO& io = ImGui::GetIO();
  const ImGuiStyle& style = ImGui::GetStyle();
  const float height = ImGui::GetFrameHeight() + 2 * style.WindowPadding.y;
  ImGui::SetNextWindowPos({0, 0});
  ImGui::SetNextWindowSize({io.DisplaySize.x, height});
  ImGui::PushStyleColor(ImGuiCol_WindowBg, kBannerBg);
  ImGui::PushStyleColor(ImGuiCol_Text, kBannerText);
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.0f, 0.0f, 0.0f, 0.12f});
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4{0.0f, 0.0f, 0.0f, 0.22f});
  ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4{0.0f, 0.0f, 0.0f, 0.32f});
  ImGui::Begin("##banner", nullptr,
               ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                   ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoBringToFrontOnFocus);
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted(kBanner);
  const char* info = app.show_info ? "정보 닫기" : "정보";
  const float button_w = ImGui::CalcTextSize(info).x + 2 * style.FramePadding.x;
  ImGui::SameLine();
  ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(), ImGui::GetWindowWidth() - button_w - style.WindowPadding.x));
  if (ImGui::Button(info)) app.show_info = !app.show_info;
  ImGui::End();
  ImGui::PopStyleColor(5);
  return height;
}

void draw_info_window(AppState& app) {
  if (!app.show_info) return;
  const ImGuiIO& io = ImGui::GetIO();
  ImGui::SetNextWindowSize({io.DisplaySize.x * 0.6f, io.DisplaySize.y * 0.6f}, ImGuiCond_Appearing);
  ImGui::SetNextWindowPos({io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f}, ImGuiCond_Appearing, {0.5f, 0.5f});
  ImGui::SetNextWindowBgAlpha(1.0f);
  if (ImGui::Begin("정보", &app.show_info, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoCollapse)) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(
        "예시 로켓 A·B를 6자유도로 발사해 위성을 궤도에 넣고, 그 궤도를 최대 20년 또는 재진입까지 계산합니다. "
        "자동 유도는 결정 0007, 자세 제어는 결정 0006(결정 0007에서 두 군데 개정)의 방법과 값을 씁니다. "
        "정해 둔 목표들에서 마지막 엔진 정지 순간의 궤도가 기준(반장축 1 km, 이심률 0.001, 경사각 0.01°) 안임을 "
        "확인했습니다. 결과는 프로그램 안에서 일관된 계산값이며, 실제 로켓과 같은 정확도를 보증하지 않습니다.");
    ImGui::PopTextWrapPos();

    ImGui::SeparatorText("고지");
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(kNrlmsiseNotice);
    ImGui::PopTextWrapPos();
    ImGui::Text("화면 글꼴: %s", app.font_name.c_str());
  }
  ImGui::End();
}

bool begin_screen(const char* id, float top) {
  const ImGuiIO& io = ImGui::GetIO();
  ImGui::SetNextWindowPos({0, top});
  ImGui::SetNextWindowSize({io.DisplaySize.x, std::max(0.0f, io.DisplaySize.y - top)});
  return ImGui::Begin(id, nullptr,
                      ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                          ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings |
                          ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_HorizontalScrollbar);
}

void end_screen() { ImGui::End(); }

void error_text(const std::string& text) {
  ImGui::PushStyleColor(ImGuiCol_Text, kErrorText);
  ImGui::PushTextWrapPos(0.0f);
  ImGui::TextUnformatted(text.c_str());
  ImGui::PopTextWrapPos();
  ImGui::PopStyleColor();
}

}  // namespace fts::app
