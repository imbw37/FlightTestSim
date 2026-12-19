# 미룬 일 계획: 작은 제품 기능 묶음, 그다음 제품 구조 정리

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

- 상태: **제안** (2026-12-19, 사용자 승인 전)
- 목표: 20시간 계획(`2026-12-14-finish-in-20h.md`)에서 미룬 일 가운데 사용자가 고른 두 묶음을 한다. 먼저 작은 제품 기능 묶음(외란 선택, 위성만 계산 모드, 설정 저장·불러오기, 그래프 이미지 저장, 작은 미해결 항목), 그다음 제품 구조 정리(실험 코드를 제품 구조로 옮기기).
- 하지 않는 것(사용자 선택, 2026-12-19): 직접 설계 로켓과 단 줄이기 경계 문제, 유도 설정 비교 실험(D4 명세 9.2–9.10). 계속 미룬다.
- 사용자 조건: 일 하나의 소요 시간은 3시간 미만이다.
- 설계 문서: `docs/superpowers/specs/2026-12-07-flighttestsim-design.md`(4.1 설정 화면, 4.5 결과 화면, 7.3 프로그램 구조). 외란의 종류와 범위는 결정 0006 2.8절.
- 기술: C++20, CMake, Dear ImGui, ImPlot, raylib, doctest, nlohmann/json(이미 `fts_physics`가 링크), GitHub Actions.
- 작업 가지: `claude/product-integration`(병합된 `main`의 c08619d에서 다시 시작). 끝나면 `main`으로 보내는 새 PR을 만든다(사용자 확인 뒤).

## 전체에 걸리는 조건
- 같은 입력이면 같은 결과다. 외란을 끈 비행은 지금과 17자리까지 같아야 한다(느린 시험의 기준 비행 4개가 지킨다).
- 화면 글자는 글꼴 검사에 든 기호만 쓴다(`sim/tests/test_ui_text.cpp`).
- 실행에 인터넷이 필요 없다. Windows 실행 파일은 VC++ 런타임 DLL 없이 돈다.
- 한글이 든 폴더에서도 읽고 쓴다(`path_utf8`).
- 문서만 바꾼 커밋은 `[skip ci]`. 자동 빌드가 끝나기 전에는 다음 푸시를 하지 않는다.

## 정할 것 (사용자 확인이 필요한 것, 권장안 먼저)
1. **외란 입력이 결정 0006에서 합격을 확인한 범위 밖일 때**(결정 0006 5절이 화면 설계에 넘긴 질문): **막는다(권장)**. 범위는 비정렬 0.40° 이하, 분리 각속도 축당 2°/s 이하, 돌풍 바닥 고도 2–14 km, 고전 돌풍 두께 60–300 m, 1997 모형 반폭 150 또는 300 m다. 다른 안: 알리고 허용한다(결과가 검증 범위 밖임을 결과 요약에 적는다).
2. **설정 파일을 어디에 어떻게 저장하나**: **실행 파일 옆 `settings` 폴더에 이름을 적어 저장하고, 그 폴더의 목록에서 골라 불러온다(권장)**. Windows와 Linux가 같은 코드이고 자동 시험이 된다. 다른 안: Windows 파일 선택 창(어디든 저장, Windows 전용 코드, 자동 시험이 어렵다).
3. **그래프 이미지**: **"결과 저장"을 누르면 상승 그래프와 궤도 그래프 두 장을 결과 폴더에 PNG로 함께 저장한다(권장)**. 현재 시각 선은 빼고, 크기는 그때의 그래프 창 크기다. 다른 안: 그래프 창에 따로 "그래프 저장" 단추를 두고 지금 보이는 그래프 한 장만 저장한다.
4. **구조 정리의 범위**: **파일을 제품 구조로 옮기고 이름공간과 함수 이름은 그대로 둔다(권장)**. 실험 프로그램은 계속 빌드되고 같은 숫자를 낸다. 다른 안: 이름공간(`fts::d3`, `fts::d4`)과 대상 이름까지 제품 이름(`control`, `guidance`)으로 바꾼다. 바뀌는 줄이 몇 배이고 6–8시간이 더 든다.
5. **진행 방식**: **제가 직접 구현하고, 묶음이 끝날 때마다 독립 검토를 한 번 한다(권장, S11과 R6)**. 물리 계산이 바뀌는 S1·S3는 진행자가 핵심 수치를 따로 대조한다. 다른 안: 일마다 작업자와 검토자를 따로 둔다(더 꼼꼼하고, 시간과 사용량이 약 1.5배).

## 시간 규칙
- 일마다 배정 시간이 있다(모두 3시간 미만). 일 하나가 배정의 1.3배나 3시간 가운데 먼저 오는 때에 이르면 멈추고, 쪼개는 안을 들고 묻는다.
- 일이 끝날 때마다 쓴 시간을 시간 기록에 적고, 묶음이 끝날 때 쓴 시간과 남은 시간을 보고한다.
- 작업 시간은 지난 계획과 같이 센다(작업자·검토자·진행자가 실제로 일한 시간과 계산 시간. 사용자를 기다린 시간과 사용량 제한으로 멈춘 시간은 넣지 않는다).

## 일과 배정 시간

| 일 | 할 일 | 끝났다고 보는 기준 | 시간 |
|---|---|---|---|
| S1 | 외란: 계산 연결 | 외란을 넣은 제품 비행이 실험 기록과 17자리까지 같음 | 2.0 |
| S2 | 외란: 설정 화면과 결과 표시 | 화면에서 켜고 끈 값이 계산과 결과 파일에 그대로 쓰임 | 2.0 |
| S3 | 위성만 계산: 계산 경로 | 같은 입력에서 명령줄 도구 `fts_orbit`과 모든 자리가 같은 궤도 | 2.5 |
| S4 | 위성만 계산: 설정 화면 | 모드를 바꾸면 입력 묶음이 바뀌고 계산이 시작됨 | 1.5 |
| S5 | 위성만 계산: 재생 화면과 자동 시연 | 로켓 없는 결과를 재생·저장. 자동 빌드에서 화면 그림과 파일 확인 | 2.5 |
| S6 | 설정 저장·불러오기 | 모든 입력이 저장 → 불러오기에서 비트까지 같음. 틀린 파일은 한국어로 거절 | 2.5 |
| S7 | 그래프 이미지 저장 | 결과 저장 때 PNG 두 장(위성만 계산은 한 장). 자동 빌드에서 확인 | 2.0 |
| S8 | 작은 미해결: 계산 쪽 | 항목마다 고침 또는 그대로 두는 까닭을 기록 | 2.0 |
| S9 | 작은 미해결: 화면 쪽 | 같음 | 2.5 |
| S10 | 작은 미해결: 자동 빌드와 명령줄 | 같음 | 2.0 |
| S11 | 묶음의 독립 검토와 반영 | 지적 반영, 전체 시험 통과 | 2.0 |
| S12 | 사용자의 Windows 실행 확인과 수정 | 사용자 PC에서 정상 동작 | 2.0 |
| R1 | 구조 정리: 옮길 파일 목록과 목표 구조 | 제품이 쓰는 파일과 실험만 쓰는 파일의 목록, 옮길 곳 | 1.0 |
| R2 | 공기 힘(d2) 옮기기 | 빌드와 시험 통과, 실험 프로그램 빌드 | 1.5 |
| R3 | 비행·자세 제어(d3) 옮기기 | 같음 | 2.5 |
| R4 | 유도(d4) 옮기기 | 같음 | 2.5 |
| R5 | 실험 재현 확인과 문서의 경로 | 실험 기준 비행이 기록과 같은 숫자. 문서의 파일 경로가 맞음 | 2.0 |
| R6 | 구조 정리의 독립 검토와 반영 | 지적 반영, 전체 시험 통과, 자동 빌드 성공 | 2.0 |
| 예비 | 검토와 사용자 확인에서 나오는 재작업 | – | 3.0 |
| 합계 | 작은 제품 기능 25.5, 구조 정리 11.5, 예비 3.0 | | 40.0 |

- 처음에 말씀드린 어림(작은 제품 기능 15–23시간, 구조 정리 6–12시간)보다 크다. 일을 3시간 아래로 나누면서 검토(S11, R6), 사용자 확인 뒤의 수정(S12), 자동 빌드 검사를 따로 셌기 때문이다.
- 사용자가 할 일: 정할 것 다섯 가지 확인(지금), Windows 실행 확인 한 번(S12, 구조 정리 뒤에는 화면이 바뀌지 않으므로 자동 빌드로 확인한다), 마지막에 PR 병합.

## 사용자에게 가장 걸리기 쉬운 경우 (검토 초점)
1. 손으로 고쳤거나 다른 판에서 만든 설정 파일(빠진 키, 모르는 키, 범위 밖 값, 한글 파일 이름): 불러오지 않고 무엇이 틀렸는지 한국어로 알린다. 화면의 입력은 바뀌지 않는다. → S6 시험
2. 위성만 계산에서 근지점이 너무 낮거나(120 km 아래) 원지점이 근지점보다 낮은 입력: 계산 전에 막는다. 120 km 이상이면 계산하고 재진입하면 일찍 끝낸다. → S3 시험
3. 외란을 켠 비행이 목표에 못 미침: 결과 요약에 외란이 켜져 있었음과 미달 사유가 함께 보인다. → S2 시험
4. 결과 저장 중 창을 최소화하거나 아주 작게 줄임: 그래프 이미지가 빈 그림이 되지 않게, 그릴 수 없으면 이미지만 건너뛰고 그 사실을 알린다. CSV 저장은 그대로 된다. → S7 시험
5. 구조 정리 뒤 실험 프로그램이 다른 숫자를 냄: 결정 문서의 재현 방법이 깨진다. 기준 비행을 실험 프로그램으로 다시 날려 기록과 대조한다. → R5

---

### S1: 외란 계산 연결 (2.0 h)

**파일**
- 고침: `sim/include/fts/sim/mission_types.hpp`, `sim/src/ascent.cpp`, `sim/src/input_check.cpp`, `sim/include/fts/sim/input_check.hpp`
- 시험: `sim/tests/test_mission.cpp`

**인터페이스 (다음 일이 쓰는 것)**
```cpp
enum class GustModel { None, Classical, Model1997 };
struct DisturbanceInputs {                    // decision 0006 section 2.8; all off by default
  bool misalign_on = false;  double misalign_deg = 0.40, misalign_az_deg = 90;
  bool sep_rate_on = false;  double sep_pitch_dps = 2.0, sep_yaw_dps = 2.0;
  GustModel gust = GustModel::None;
  double gust_size_m = 300;      // classical: thickness 60..300; 1997 model: half-width 150 or 300
  double gust_base_km = 8;       // 2..14 (the setup screen proposes A 8, B 6)
  double gust_dir_deg = 90;      // where it blows to, from the launch azimuth
};
// MissionInputs gains: DisturbanceInputs dist;
d3::Disturbances flight_disturbances(const DisturbanceInputs& d);   // degrees -> radians, gust spec
std::string check_disturbances(const DisturbanceInputs& d);         // empty or the first problem (Korean)
```
- 계획기(3자유도)는 외란을 모른다(실험과 같다). 외란은 6자유도 비행에만 들어간다.

**단계**
- [ ] 시험 먼저: 빠른 시험 `disturbance inputs map to the flight's disturbances`(각도 변환, 끈 항목은 0, 돌풍 모형과 크기·바닥·방향), `disturbance input ranges (decision 0006 2.8)`(0.40°·2°/s·2–14 km·60–300 m·150/300 m의 경계 안팎), 느린 시험 `A 500 km with disturbances equals the experiment`(실험 기록 `results/coast_attitude/ca60.csv`의 `F3_A500_gust`와 `F3_A500_sep`, 마지막 정지 상태의 값 17자리)
- [ ] 실패 확인 → 구현 → 빠른 시험·느린 시험 전체 통과
- [ ] 진행자 대조: 외란을 켠 비행의 핵심 값을 실험 실행 파일(`d4_guidance --run`)로 따로 날려 견준다
- [ ] 커밋

### S2: 외란 설정 화면과 결과 표시 (2.0 h)

**파일**: `app/ui_setup.cpp`, `sim/src/result_csv.cpp`, `sim/src/result_summary.cpp`, `app/README-demo.txt`, 시험 `sim/tests/test_result.cpp`
- 설정 화면에 "외란 (선택, 기본 꺼짐)" 묶음: 세 가지를 켜고 끄는 칸과 값. 로켓을 바꾸면 돌풍 바닥 고도의 제안값이 A 8 km, B 6 km로 바뀐다. 범위 밖 값은 정할 것 1대로 다룬다.
- `summary.csv`에 외란 설정 줄들, 결과 요약에 "외란: 꺼짐" 또는 켠 것의 목록.
- [ ] 시험 먼저: 결과 파일 시험에 외란 줄(꺼짐/켬 두 경우), 결과 요약 문장 시험(목표 미달 + 외란 켬 → 두 사실이 함께 보임). 글꼴 기호 시험 통과
- [ ] 구현, 자동 시연(외란 꺼짐)이 이전과 같은 결과 파일을 내는지 확인, 커밋

### S3: 위성만 계산의 계산 경로 (2.5 h)

**파일**: `sim/include/fts/sim/mission_types.hpp`, `sim/src/mission.cpp`, `sim/src/input_check.cpp`, `sim/src/result_csv.cpp`, `sim/src/playback.cpp`(타임라인), 시험 `sim/tests/test_mission.cpp`, `sim/tests/test_result.cpp`

**인터페이스**
```cpp
enum class MissionMode { Launch, SatelliteOnly };
struct SatelliteOrbitInputs {   // design 4.1: altitudes from the equatorial radius, angles in degrees
  double perigee_km = 500, apogee_km = 500, incl_deg = 51.6, raan_deg = 0, argp_deg = 0, mean_anomaly_deg = 0;
};
// MissionInputs gains: MissionMode mode = MissionMode::Launch; SatelliteOrbitInputs sat;
// In SatelliteOnly mode month/day/local_solar_hour are the Greenwich local solar time (design 4.1),
// as fts_orbit's "satellite_only" scenario reads them.
```
- `run_mission`이 이 모드에서는 상승 없이 궤도 계산만 한다. 궤도 시나리오는 `fts_orbit`이 같은 값의 JSON에서 만드는 것과 같아야 한다(같은 함수를 쓰게 나눈다).
- 결과: `ascent` 비어 있음, 사건은 "궤도 계산 시작"과(재진입하면) "재진입", 타임라인은 `t_launch = t_sep = 0`. 결과 파일은 `ascent.csv` 없이 네 개.
- [ ] 시험 먼저: `satellite-only mission equals fts_orbit`(같은 입력의 1일 계산, 순간 상태 모든 자리), `satellite-only inputs are checked`(근지점 120 km 아래, 원지점 < 근지점, 각도 범위, 날짜), `satellite-only result files`(네 파일, 요약의 모드 줄), `timeline of a result without ascent`
- [ ] 구현 → 시험 통과 → 진행자 대조(명령줄 도구로 같은 시나리오를 따로 돌려 견줌) → 커밋

### S4: 위성만 계산의 설정 화면 (1.5 h)

**파일**: `app/ui_setup.cpp`, `app/app_state.cpp`
- 맨 위에 "로켓 발사 / 위성만 계산" 선택. 위성만 계산에서는 로켓·발사장·목표 묶음 대신 궤도요소 여섯 칸을 보이고, 날짜·시각 이름을 "그리니치 기준 지방 태양시"로 바꾼다. 외란 묶음은 숨긴다.
- [ ] 글꼴 기호 시험, 입력 검사 문장 시험(`app_fast`) → 구현 → 커밋

### S5: 위성만 계산의 재생 화면과 자동 시연 (2.5 h)

**파일**: `app/scene.cpp`, `app/render_paths.cpp`, `app/ui_panels.cpp`, `app/ui_playback.cpp`, `app/ui_progress.cpp`, `app/main.cpp`, `.github/workflows/ci.yml`, `app/README-demo.txt`
- 상승 장면, 비행 값 표, 상승 그래프, 진행 화면의 상승 단계를 이 모드에서 빼고 궤도 장면에서 시작한다.
- `--auto-demo <폴더> --satellite`를 더한다. 자동 빌드(Linux와 Windows의 Mesa 실행)가 이 모드의 화면 그림과 결과 파일 네 개를 확인한다.
- [ ] 시험 먼저: 상승이 없는 결과의 재생 상태(처음 단계가 궤도, 읽기값이 0으로 무너지지 않음) → 구현 → 자동 시연 두 모드 → 커밋, 자동 빌드 확인

### S6: 설정 저장·불러오기 (2.5 h)

**파일**: 새 `sim/include/fts/sim/settings_json.hpp`, `sim/src/settings_json.cpp`, `app/ui_setup.cpp`, `app/paths.cpp`, 시험 새 `sim/tests/test_settings.cpp`

**인터페이스**
```cpp
std::string settings_to_json(const MissionInputs& in);                     // "format": 1, every field
// nullopt and *error_ko set when the text is not valid JSON, the format is unknown, a key is missing
// or unknown, a type is wrong, or check_mission_inputs / check_disturbances rejects the values
std::optional<MissionInputs> settings_from_json(const std::string& text, std::string* error_ko);
```
- 숫자는 17자리로 써서 저장 → 불러오기가 비트까지 같다. 저장 위치는 정할 것 2대로.
- [ ] 시험 먼저: `settings round trip`(모든 필드, 두 모드, 외란 켬), `settings rejects`(깨진 JSON, 빠진 키, 모르는 키, 형식 번호, 범위 밖 값 → 각각 한국어 문장), `settings file in a Hangul folder` → 구현 → 커밋

### S7: 그래프 이미지 저장 (2.0 h)

**파일**: `app/app_state.cpp`, `app/ui_playback.cpp`, `app/ui_panels.cpp`, `app/main.cpp`, `.github/workflows/ci.yml`
- "결과 저장"의 저장 순서에 두 프레임을 더해, 그래프 창을 현재 시각 선 없이 그리고 그 영역을 잘라 `graphs_ascent.png`, `graphs_orbit.png`로 쓴다(정할 것 3). 창이 최소화됐거나 그래프 창이 너무 작으면 이미지는 건너뛰고 알린다.
- [ ] 시험 먼저: 저장 순서를 정하는 순수 함수의 시험(프레임 순서, 모드별 장수, 건너뛸 조건) → 구현 → 자동 빌드가 PNG 존재와 크기(20 kB 이상)를 확인 → 커밋

### S8–S10: 작은 미해결 항목 (2.0 + 2.5 + 2.0 h)

시연판 기록 `2026-12-08-demo-prototype-open-items.md` 4절의 항목들이다. 일마다 첫 단계에서 각 항목이 아직 있는지 다시 본다(범위 표와 잠정 로켓 구성 항목은 2단계에서 이미 없어졌다). 있는 항목은 고치거나, 고치지 않는 까닭을 그 문서에 적는다. 고치는 항목은 그 동작을 잡는 시험을 먼저 쓴다.
- S8 계산 쪽: `run_orbit` 시작 시각 검사, 취소 시험의 단정, 마지막 표본의 추력 가속도, 마지막 단이 내려가면 끝내는 규칙, 비행 반복문의 겹침(R3에서 함께 정리할 수 있으면 넘긴다), `kepler_propagate`의 설명
- S9 화면 쪽: 진행 화면의 한 프레임 어긋남, 분리 순간의 머리말, 같은 시각 사건의 강조, 마지막 부분일의 그래프 위치, 실패 비행의 큰 음수 근지점, 지구 셰이더의 `fwidth`, 좁은 창, 입력 칸 6자리, 글꼴 기호 검사의 범위
- S10 자동 빌드와 명령줄: `--auto-demo` 폴더의 한글 이름(Windows 넓은 문자 인자), 자동 시연에서 명령줄이 틀릴 때 안내 창 대신 오류 출력과 종료 코드, 종료 코드를 보는 방법(`start /wait`) 안내, `Format-Table` 출력 줄

### S11: 묶음의 독립 검토와 반영 (2.0 h)
- 독립 검토자에게 S1–S10의 변경을 맡긴다(물리 계산이 바뀐 S1·S3는 실험·명령줄 도구와의 대조를 다시 하게 한다). 지적을 진행자가 확인하고 반영한다. 빠른·느린 시험 전체와 자동 빌드.

### S12: 사용자의 Windows 실행 확인과 수정 (2.0 h)
- 사용자가 새 빌드로 외란, 위성만 계산, 설정 저장·불러오기, 그래프 이미지를 확인한다. 나온 문제를 고치고 다시 확인한다.

### R1: 구조 정리 계획 (1.0 h)
- 제품(`fts_sim`, 앱)이 실제로 쓰는 실험 라이브러리 파일과 실험만 쓰는 파일(보고서, 감도 사례, 단계별 실험 함수)을 링크 결과로 가른다.
- 목표 구조는 설계 문서 7.3을 따른다: `physics/rocket/`(단 구성, 질량, 공기 힘), `physics/control/`(비행, 자세 제어), `physics/guidance/`(유도, 계획). 정할 것 4의 권장안이면 이름공간과 이름은 그대로 둔다.
- 결과: 옮길 파일과 남길 파일의 표를 이 문서에 덧붙인다. 코드는 바꾸지 않는다.

### R2–R4: 옮기기 (1.5 + 2.5 + 2.5 h)
- 일마다 한 라이브러리(`fts_d2_aero`, `fts_d3_control`, `fts_d4_guidance`)를 `git mv`로 옮기고 CMake 대상과 `#include` 경로를 고친다. 실험만 쓰는 파일은 실험 폴더에 남아 옮긴 라이브러리를 링크한다.
- 일마다 끝 기준: 앱 포함 빌드와 실험 포함 빌드가 경고 없이 되고, 빠른 시험 전체와 느린 시험 전체가 통과한다(느린 시험의 17자리 기준값이 옮기기 전후로 같다는 뜻이다).

### R5: 실험 재현 확인과 문서의 경로 (2.0 h)
- 실험 실행 파일로 기준 비행을 다시 날려 기록과 견준다: D4 `--run` 기준 임무 4개(`results/coast_attitude/ca60.csv`), D3 기준 비행 하나, D2 요약.
- 결정 문서, 실험 README, 안내 문서에서 옮긴 파일을 가리키는 경로를 고친다.

### R6: 구조 정리의 독립 검토와 반영 (2.0 h)
- 독립 검토자가 옮기기 전후로 바뀐 것이 경로와 빌드 설정뿐인지(내용 변경 없음), 빠진 파일이나 두 번 링크되는 파일이 없는지 본다. 반영 뒤 자동 빌드(느린 시험 포함 수동 실행 한 번).

## 시간 기록
작업을 시작하고 멈출 때마다 적는다(UTC).

| 시작 | 끝 | 시간 | 한 일 |
|---|---|---|---|
| 12-19 09:10 | 09:22 | 0.2 | 계획: 미룬 일 여섯 가지의 범위 확인(코드와 문서), 이 계획 작성 |
