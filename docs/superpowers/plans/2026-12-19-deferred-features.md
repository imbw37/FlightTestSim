# 미룬 일 계획 (개정 1): 작은 제품 기능 5시간 미만, 제품 구조 정리 5시간 미만

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

- 상태: **완료** (2026-12-19. 사용자 승인: "계획대로 시작". 사용자의 Windows 확인: "문제없이 보임")
- 개정 1 (2026-12-19, 사용자 요청): 처음 제안(작은 제품 기능 25.5시간, 구조 정리 11.5시간, 예비 3시간)을 사용자가 줄이라고 했다. 묶음마다 5시간 미만이 되게 중요한 일만 남기고, 독립 검토와 재검토를 뺐다.
- 목표: 20시간 계획(`2026-12-14-finish-in-20h.md`)에서 미룬 일 가운데 사용자가 고른 두 묶음을 한다. 먼저 작은 제품 기능, 그다음 제품 구조 정리.
- 설계 문서: `docs/superpowers/specs/2026-12-07-flighttestsim-design.md`(4.1 설정 화면, 4.4 궤도 장면, 7.3 프로그램 구조). 외란의 종류와 범위는 결정 0006 2.8절.
- 작업 가지: `claude/product-integration`(병합된 `main`의 c08619d에서 다시 시작). 끝나면 `main`으로 보내는 새 PR을 만든다(사용자 확인 뒤).

## 중요한 일과 사소한 일

| 일 | 판단 | 까닭 |
|---|---|---|
| 위성만 계산 모드 | **함** | 설계 문서에서 사용자가 정한 두 모드 가운데 하나다. 정지궤도 직접 투입을 하지 않는 대신 주기로 한 기능이다 |
| 외란 선택 | **함** | 사용자가 정한 선택 기능이다(2026-12-08). 계산 코드는 실험에서 검증을 마쳤고 제품에 연결만 안 돼 있다 |
| 설정 저장·불러오기 | **함** | 같은 입력을 다시 쓰는 기본 기능이다 |
| 실험 라이브러리를 제품 폴더로 옮기기 | **함** | 제품이 `experiments/` 폴더에 기대는 것을 없앤다. 구조 정리의 핵심이다 |
| 그래프 이미지 저장 | 미룸 | CSV가 이미 저장되고, 화면 그림은 운영체제 기능으로도 저장할 수 있다 |
| 작은 미해결 항목 약 25개 | 미룸 | 시연판 최종 검토에서 "사용자에게 틀린 값을 보이는 것은 없다"고 판단한 항목들이다 |
| 라이브러리 안의 실험 전용 코드 분리, 이름공간·대상 이름 바꾸기 | 미룸 | 동작이 바뀌지 않고 바뀌는 줄만 많다 |
| 독립 검토(묶음마다), 일마다의 재검토 | 뺌 | 아래 시험이 대신한다. 외란을 넣은 비행은 실험 기록과, 위성만 계산은 명령줄 도구와 모든 자리가 같은지 보고, 구조 정리는 17자리 기준 시험이 옮기기 전후를 견준다 |

## 정해 둔 것 (처음 제안의 권장안 가운데 남은 것)
1. 외란 입력이 결정 0006에서 합격을 확인한 범위 밖이면 막는다. 범위는 비정렬 0.40° 이하, 분리 각속도 축당 2°/s 이하, 돌풍 바닥 고도 2–14 km, 고전 돌풍 두께 60–300 m, 1997 모형 반폭 150 또는 300 m다.
2. 설정 파일은 실행 파일 옆 `settings` 폴더에 이름을 적어 저장하고, 그 폴더의 목록에서 골라 불러온다.
3. 구조 정리는 파일만 옮기고 이름공간과 함수 이름은 그대로 둔다. 실험 프로그램은 계속 빌드되고 같은 숫자를 낸다.
4. 진행자가 직접 구현한다. 독립 검토는 하지 않는다.

## 전체에 걸리는 조건
- 외란을 끈 비행은 지금과 17자리까지 같다(느린 시험의 기준 비행 4개가 지킨다).
- 화면 글자는 글꼴 검사에 든 기호만 쓴다(`sim/tests/test_ui_text.cpp`). 한글이 든 폴더에서도 읽고 쓴다(`path_utf8`).
- 문서만 바꾼 커밋은 `[skip ci]`. 자동 빌드가 끝나기 전에는 다음 푸시를 하지 않는다.

## 시간 규칙
- 묶음마다 5시간 미만. 일 하나가 배정의 1.3배에 이르면 멈추고 무엇을 뺄지 묻는다.
- 묶음이 끝날 때 쓴 시간을 보고한다. 계획에 쓴 시간은 묶음 시간에 넣지 않고 따로 적는다.

## 묶음 1: 작은 제품 기능 (4.9시간)

| 일 | 할 일 | 끝났다고 보는 기준 | 시간 |
|---|---|---|---|
| A1 | 외란: 계산 연결, 설정 화면, 결과 요약 | 외란을 넣은 제품 비행이 실험 기록과 17자리까지 같음. 화면에서 켠 값이 결과 파일에 적힘 | 1.2 |
| A2 | 위성만 계산: 계산 경로, 설정 화면, 로켓 없는 재생, 자동 시연 | 같은 입력에서 명령줄 도구 `fts_orbit`과 모든 자리가 같은 궤도. 자동 빌드의 Linux·Windows 화면 그림 | 1.9 |
| A3 | 설정 저장·불러오기 | 모든 입력이 저장 → 불러오기에서 비트까지 같음. 틀린 파일은 한국어로 거절 | 1.0 |
| A4 | 마무리: 전체 시험, 자동 시연, 안내 문서, 자동 빌드 | 빠른·느린 시험 전체 통과, 자동 빌드 성공 | 0.5 |
| A5 | 사용자의 Windows 확인 뒤 수정 | 사용자 PC에서 정상 동작 | 0.3 |

### A1: 외란 (1.2 h)
- 파일: `sim/include/fts/sim/mission_types.hpp`, `sim/src/ascent.cpp`, `sim/src/input_check.cpp`, `sim/src/result_csv.cpp`, `sim/src/result_summary.cpp`, `app/ui_setup.cpp`, 시험 `sim/tests/test_mission.cpp`
- 인터페이스
```cpp
enum class GustModel { None, Classical, Model1997 };
struct DisturbanceInputs {                    // decision 0006 section 2.8; all off by default
  bool misalign_on = false;  double misalign_deg = 0.40, misalign_az_deg = 90;
  bool sep_rate_on = false;  double sep_pitch_dps = 2.0, sep_yaw_dps = 2.0;
  GustModel gust = GustModel::None;
  double gust_size_m = 300;   // classical: thickness 60..300; 1997 model: half-width 150 or 300
  double gust_base_km = 8;    // 2..14 (the setup screen proposes A 8, B 6)
  double gust_dir_deg = 90;   // where it blows to, from the launch azimuth
};
// MissionInputs gains: DisturbanceInputs dist;
d3::Disturbances flight_disturbances(const DisturbanceInputs& d);
std::string check_disturbances(const DisturbanceInputs& d);   // empty or the first problem (Korean)
```
- 계획기(3자유도)는 외란을 모른다(실험과 같다). 외란은 6자유도 비행에만 들어간다.
- [ ] 시험 먼저: 빠른 시험 `disturbance inputs map and ranges`(각도 변환, 끈 항목은 0, 범위 경계 안팎), 느린 시험 `A 500 km with disturbances equals the experiment`(`experiments/rocket/d4_guidance/results/coast_attitude/ca60.csv`의 `F3_A500_gust`, `F3_A500_sep`의 마지막 정지 상태 값 17자리)
- [ ] 실패 확인 → 구현(계산 연결, 설정 화면의 켜고 끄는 칸과 값, `summary.csv`의 외란 줄, 결과 요약의 "외란: 꺼짐" 또는 켠 것) → 시험 통과 → 커밋

### A2: 위성만 계산 (1.9 h)
- 파일: `sim/include/fts/sim/mission_types.hpp`, `sim/src/mission.cpp`, `sim/src/input_check.cpp`, `sim/src/result_csv.cpp`, `sim/src/playback.cpp`, `app/ui_setup.cpp`, `app/scene.cpp`, `app/render_paths.cpp`, `app/ui_panels.cpp`, `app/ui_progress.cpp`, `app/main.cpp`, `.github/workflows/ci.yml`, 시험 `sim/tests/test_mission.cpp`
- 인터페이스
```cpp
enum class MissionMode { Launch, SatelliteOnly };
struct SatelliteOrbitInputs {   // design 4.1: altitudes from the equatorial radius, angles in degrees
  double perigee_km = 500, apogee_km = 500, incl_deg = 51.6, raan_deg = 0, argp_deg = 0, mean_anomaly_deg = 0;
};
// MissionInputs gains: MissionMode mode = MissionMode::Launch; SatelliteOrbitInputs sat;
// SatelliteOnly: month/day/local_solar_hour are the Greenwich local solar time (design 4.1)
```
- 궤도 시나리오는 입력으로 `fts_orbit`의 `satellite_only` JSON을 만들어 같은 함수(`scenario_from_json`)로 만든다. 그래서 명령줄 도구와 같은 계산이 된다.
- 결과: 상승 기록 없음, 타임라인 `t_launch = t_sep = 0`, 결과 파일은 `ascent.csv` 없이 네 개. 재생은 궤도 장면에서 시작하고, 상승 장면·비행 값 표·상승 그래프·진행 화면의 상승 단계를 이 모드에서 뺀다.
- 설정 화면: 맨 위 "로켓 발사 / 위성만 계산". 위성만 계산에서는 로켓·발사장·목표·외란 대신 궤도요소 여섯 칸, 시각 이름은 "그리니치 기준 지방 태양시".
- 자동 시연 `--satellite`를 더하고, 자동 빌드(Linux, Windows의 Mesa 실행)가 화면 그림과 결과 파일 네 개를 확인한다.
- [ ] 시험 먼저: `satellite-only mission equals fts_orbit`(1일, 순간 상태 모든 자리), `satellite-only inputs are checked`(근지점 120 km 아래, 원지점 < 근지점, 각도와 날짜)
- [ ] 구현 → 시험 통과 → 자동 시연 화면 그림을 진행자가 본다 → 커밋

### A3: 설정 저장·불러오기 (1.0 h)
- 파일: 새 `sim/include/fts/sim/settings_json.hpp`, `sim/src/settings_json.cpp`, `app/ui_setup.cpp`, `app/paths.cpp`, 시험 새 `sim/tests/test_settings.cpp`
- 인터페이스
```cpp
std::string settings_to_json(const MissionInputs& in);   // "format": 1, every field, numbers to 17 digits
// nullopt and *error_ko set when the text is not valid JSON, the format is unknown, a key is missing
// or unknown, a type is wrong, or the input checks reject the values
std::optional<MissionInputs> settings_from_json(const std::string& text, std::string* error_ko);
```
- [ ] 시험 먼저: `settings round trip`(두 모드, 외란 켬, 모든 필드 비트까지), `settings rejects`(깨진 JSON, 빠진 키, 모르는 키, 형식 번호, 범위 밖 값)
- [ ] 구현(설정 화면의 이름 칸과 "저장", 목록과 "불러오기", 한글 이름) → 시험 통과 → 커밋

### A4: 마무리 (0.5 h)
- 빠른·느린 시험 전체, 자동 시연(로켓 A, B, 위성만 계산), `app/README-demo.txt`의 세 기능 설명, 이 문서의 시간 기록, 푸시와 자동 빌드 확인.
- 사용자에게 새 Windows 빌드로 세 기능을 확인해 달라고 한다. 사용자가 확인하는 동안 묶음 2를 시작한다.

## 묶음 2: 제품 구조 정리 (4.2시간)

| 일 | 할 일 | 끝났다고 보는 기준 | 시간 |
|---|---|---|---|
| B1 | 옮길 곳 정하기 | 옮길 파일 목록과 목표 폴더 | 0.3 |
| B2 | 공기 힘(`fts_d2_aero`) 옮기기 | 빌드, 빠른·느린 시험 통과, 실험 프로그램 빌드 | 0.5 |
| B3 | 비행·자세 제어(`fts_d3_control`) 옮기기 | 같음 | 0.9 |
| B4 | 유도(`fts_d4_guidance`) 옮기기 | 같음 | 0.9 |
| B5 | 실험 재현 확인 | 실험 실행 파일로 기준 비행을 날려 기록과 같은 숫자 | 0.5 |
| B6 | 문서의 파일 경로, 자동 빌드 | 옮긴 파일을 가리키는 경로가 맞음. 자동 빌드 성공 | 0.6 |
| B7 | 예비 | – | 0.5 |

- 규칙: 라이브러리마다 CMake의 `add_library`에 적힌 소스와 그 헤더를 통째로 `git mv`로 옮긴다. 실험 실행 파일의 소스(`*_main.cpp`, 실험 함수, 결과, 문서)는 `experiments/`에 남고 옮긴 라이브러리를 링크한다. 옮긴 파일의 내용은 바꾸지 않는다(그 파일들에 대해 `git diff -M`이 이름 바꾸기만 보여야 한다). 바뀌는 것은 CMake 파일뿐이다.
- 목표 폴더(설계 문서 7.3): `physics/rocket/aero/`(d2), `physics/rocket/control/`(d3), `physics/rocket/guidance/`(d4). 대상 이름 `fts_d2_aero` 등은 그대로 둔다.
- B5: `d4_guidance --run`으로 기준 임무 4개(`ca60.csv`와 대조), `d3_control`의 기준 비행 하나, `d2_aero` 요약. 계산 시간이 대부분이다.
- B6: 결정 문서와 실험 README에서 옮긴 소스 파일을 가리키는 경로만 고친다(실험 결과·명세·문서의 경로는 그대로다).

## 미룬 것 (이번에도 하지 않음)
- 그래프 이미지 저장, 작은 미해결 항목(시연판 기록 4절), 라이브러리 안의 실험 전용 코드 분리, 이름공간 바꾸기
- 직접 설계 로켓과 단 줄이기 경계 문제, 유도 설정 비교 실험(D4 명세 9.2–9.10)

## 시간 기록
작업을 시작하고 멈출 때마다 적는다(UTC). 계획에 쓴 시간은 묶음 시간에 넣지 않는다.

| 시작 | 끝 | 시간 | 한 일 |
|---|---|---|---|
| 12-19 09:10 | 09:22 | 0.2 | 계획: 미룬 일 여섯 가지의 범위 확인(코드와 문서), 처음 제안(40시간) |
| 12-19 09:23 | 09:30 | 0.1 | 계획 개정 1: 묶음마다 5시간 미만으로 줄임 |
| 12-19 09:26 | 09:27 | – | 사용자 승인을 기다림(세지 않음). 사용자가 "계획대로 시작" |
| 12-19 09:27 | 09:33 | 0.1 | A1 외란: 시험 먼저(대응·범위·실험 기록과 17자리 대조), 구현, 설정 화면, 결과 요약, 자동 시연 대조 |
| 12-19 09:33 | 09:41 | 0.15 | A2 위성만 계산: 시험 먼저(명령줄 도구와 비트 대조, 입력 검사, 결과 파일), 계산 경로, 설정·진행·재생 화면, 자동 시연, 자동 빌드 단계 |
| 12-19 09:41 | 09:49 | 0.15 | A3 설정 저장·불러오기: 시험 먼저(왕복, 거절 사유, 이름·폴더), 구현, 설정 화면. 느린 시험 14개 통과(외란 비행 2개 포함), A1 자동 빌드 성공 확인, 안내 문서 |
| 12-19 09:49 | 09:51 | 0.05 | B1–B4: 옮길 파일 목록(라이브러리 소스와 그 헤더, 실험 전용 파일은 섞여 있지 않음), 세 라이브러리를 `physics/rocket/aero`, `control`, `guidance`로 옮김(50개 파일, 모두 내용 그대로), 빌드 파일 나눔, 빠른 시험 |
| 12-19 09:51 | 10:04 | 0.2 | B5–B6: 실험 재현(D4 기준 비행 5개의 기록 값 1,054개 모두 같음, D2 결과 파일 모두 같음(시간 측정 둘 제외), D3 명목 비행 같음(계산 시간 칸 제외)), 문서의 코드 위치, 느린 시험 14개 통과 |
| 12-19 10:04 | 10:16 | 0.2 | 자동 빌드 확인: 묶음 1(실행 50472691340)과 묶음 2(실행 50474047382) 모두 Linux·Windows 성공. Windows(MSVC 빌드, Mesa)에서 받음각 검사와 위성만 계산(결과 파일 4개) 통과 |
| 12-19 10:16 | 11:24 | – | 사용자의 Windows 확인을 기다림(세지 않음). 사용자가 "문제없이 보임" |
| 12-19 11:24 | 11:35 | 0.2 | 확인 기록, PR 만들기, 자동 빌드 확인 |

- **12-19 10:16 기준 합계**: 계획 0.3(묶음에 넣지 않음), 묶음 1 약 0.5(배정 4.9), 묶음 2 약 0.35(배정 4.2), 자동 빌드 확인 0.2를 반씩 나눔. 배정보다 훨씬 적게 들었다. 배정은 일마다 시험 설계와 문제 해결에 넉넉히 잡은 어림이었고, 실제로는 기존 코드(실험의 외란 설정, 명령줄 도구의 시나리오 읽기, 실험 기록)를 그대로 다시 쓸 수 있었다.
- 남은 일: A5(사용자의 Windows 확인과 그 뒤 수정), PR(사용자 확인 뒤).
- 12-19: 사용자가 실행 50474047382의 Windows 묶음으로 세 기능(위성만 계산, 외란, 설정 저장·불러오기)을 확인했다("문제없이 보임"). 고칠 것이 없어 A5의 수정 시간은 쓰지 않았다. 계획대로 `main`으로 보내는 PR을 만든다.

## 묶음 3: 그래프 이미지 저장, 작은 미해결 항목 (2026-12-19, 사용자 요청)

- 사용자 요청(PR 2 병합 뒤): "남은 미룬 일들 중에, 그래프 이미지 저장, 작은 미해결 항목 작업을 시작해줘". 지난 묶음과 같이 5시간 미만, 독립 검토 없이 진행했다.
- 그래프 이미지: 사용자 선택 "결과 저장 때 함께". 결과 저장이 CSV와 함께 `graphs_ascent.png`, `graphs_orbit.png`(위성만 계산은 궤도 한 장)를 결과 폴더에 쓴다. 현재 시각 선과 겹친 창 없이 그래프 창을 한 번씩 다시 그려 뜬다. 최소화했거나 그래프 창이 너무 작으면 그림을 빼고 알린다. 자동 시연이 Linux·Windows에서 그림을 확인한다.
- 작은 미해결 항목: 시연판 기록(`2026-12-08-demo-prototype-open-items.md`) 4절의 21개. 고침 15, 없어짐 3, 그대로 둠 3(까닭을 그 문서에 적었다).

| 시작 | 끝 | 시간 | 한 일 |
|---|---|---|---|
| 12-19 11:45 | 11:47 | – | 사용자 선택을 기다림(세지 않음). 그래프 이미지 저장 방식 |
| 12-19 11:47 | 11:52 | 0.1 | 그래프 이미지: 시험 먼저(어떤 그림을 저장하나), 캡처와 저장, 자동 시연 검사. 첫 실행에서 raylib `ImageCrop`의 버퍼 넘침을 찾아 정수 좌표로 고침, 겹친 창을 빼고 다시 확인 |
| 12-19 11:52 | 12:04 | 0.2 | 작은 미해결 항목 21개: 계산 쪽(시작 시각 검사, 취소 시험, 설명), 화면 쪽(머리말 시간, 같은 시각 사건, 부분일 평균, 지표 아래 근지점, 셰이더, 입력 자릿수, 글꼴 검사), 명령줄(한글 폴더, 안내 창, 종료 코드 안내, 로그 줄). 시험 먼저, 빠른 시험 전체, 자동 시연 셋 |
| 12-19 12:04 | 12:40 | 0.25 | 느린 시험 14개 통과, 커밋·푸시, 자동 빌드 두 번(실행 50485743936: Windows에서 빈칸 든 폴더 인자를 PowerShell이 나눠 실패 → 따옴표로 고침, 실행 50486606127: Linux·Windows 모두 성공) |

- **12-19 12:40 묶음 3 합계**: 약 0.55시간(그래프 이미지 0.1, 작은 항목 0.2, 시험과 자동 빌드 0.25). 남은 일: 사용자의 Windows 확인(원하면), PR(사용자 요청 때).
- 12-19: 사용자가 실행 50486606127의 Windows 묶음으로 그래프 이미지 저장과 같은 시각 사건의 강조를 확인했다("2가지 모두 정상적으로 작동해"). 사용자의 요청("확인 뒤 PR 만들기")대로 `main`으로 보내는 PR을 만든다.

