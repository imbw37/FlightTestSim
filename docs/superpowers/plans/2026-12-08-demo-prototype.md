# 시연판(Windows 시제품) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 사용자가 Windows 노트북에서 압축만 풀어 실행하는 시연판을 만든다. 화면은 3개(설정, 계산 진행, 3D 재생)이고, 실제 엔진(계획 1 물리, 결정 0005 공기 힘, D3 6DOF 상승)에 임시 유도를 붙여 발사부터 궤도까지 계산하고 재생한다.

**Architecture:**
- `sim/`(라이브러리 `fts_sim`, 화면과 무관)이 입력 → 6DOF 상승(D3 `Flight` + 임시 유도) → 위성 분리 → `run_orbit` 흐름을 작업 스레드 하나에서 돌린다. 진행률과 취소를 지원한다.
- `app/`(실행 파일 `FlightTestSim`)은 raylib 창 위에 Dear ImGui 화면 3개를 그린다. 계산 결과는 메모리에서 재생한다.
- 계획 1 물리에는 `run_orbit`의 시작 시각과 취소만 더한다.

**Tech Stack:** C++20, CMake ≥ 3.20, raylib 5.5, Dear ImGui 1.91.9, rlImGui, ImPlot, doctest, GitHub Actions (MSVC 2022)

**Spec:** `docs/superpowers/specs/2026-12-08-demo-prototype-design.md` (승인됨). 상위 설계: `docs/superpowers/specs/2026-12-07-flighttestsim-design.md` 4·6·7절

## Global Constraints
- 브랜치: `claude/demo-prototype`. 커밋 메시지 끝에 다음 두 줄을 넣는다.
  ```
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_01SxbevwHUcDW16HKBZ29wrF
  ```
- 기본 빌드(`FTS_BUILD_APP=OFF`, `FTS_BUILD_EXPERIMENTS=OFF`)와 기존 시험(`ctest -R "fast|cli_smoke|cli_bad_out"`, 그리고 `slow`)의 결과는 바뀌지 않는다.
- 새 CMake 옵션 `FTS_BUILD_APP`의 기본값은 OFF다. ON이면 d2·d3 라이브러리, `fts_sim`, 앱, 앱 시험을 빌드한다.
- 의존성 판은 다음으로 고정한다(FetchContent, `GIT_TAG`에 커밋).
  - raylib 5.5 `c1ab645ca298a2801097931d1079b10ff7eb9df8`
  - Dear ImGui v1.91.9 `97428e8ac99e339ce05eee531cf55b77b29ea709`
  - rlImGui `ceceffd5e8148d4781f5f58cffe1641cf50f8f68` (ImGui 1.91용 마지막 커밋. 처음 적은 118221c(태그 Raylib_5_5)는 ImGui 1.92 텍스처 API를 써서 1.91.9와 빌드되지 않음, Task 6에서 확인)
  - ImPlot `72de27832d1e6299bcc930ce01073d899d420392` (master; v0.16은 ImGui 1.91과 맞지 않을 수 있음)
- 물리 계산(NRLMSISE-00 포함)은 작업 스레드 하나에서만 돈다. 화면 스레드는 물리 함수를 부르지 않는다.
- 화면 글은 한국어다. 모든 화면 위 띠의 문구는 정확히 `시연판 — 자세 제어 값 잠정, 유도는 임시(D4에서 교체)`다.
- 잠정 제어 값(설계 6절 2, D3 커밋 af8f9f1 + 작업 폴더의 탐색 기록)

  | 값 | A | B |
  |---|---|---|
  | 기울이기 각 θ_k | 1.6892° | 1.5160° |
  | 구동기 시정수 τ_a | 0.0729 s | 0.0669 s |
  | 짐벌 최대각 | 2.573° | 4.917° |
  | 짐벌 최대 각속도 | 12.52°/s | 18.93°/s |
  | 분사기 최대 토크 | 제한 없음(1e9 N m) | 같음 |
  | 제어 설계 | ζ 0.7, wn_min 2.0, κ 3.0, 적분 0.25, 분사기 wn 2.0 ζ 0.7 | 같음 |

- 설정 기본값(설계 8.1)
  - 발사장·시각: 위도 35.0°, 경도 127.0°, 3월 21일, 지방 태양시 12:00
  - 목표: 원궤도 500 km, 51.6°
  - 탑재: A 300 kg, B 5,000 kg(B로 바꾸고 타원을 고르면 1,500 kg)
  - 위성: 항력 0.022 m²/kg, 복사압 0.013 m²/kg
  - 태양활동: F10.7 70/180, Ap 15, 위상 0
  - 기간: 1년
- 기간 선택지는 1년(365일), 5년(1,826일), 10년(3,652일), 재진입까지(7,305일)이다.
- 재생 배속: 상승 ×1/×10/×100, 궤도 1일/초·10일/초·100일/초
- 목표 고도는 적도 반지름 기준이다: r_t = 6,378,137 m + h. 궤도요소는 `rv_to_elements(s, c::GM_EARTH)`의 2체 값이다.
- MSVC는 `/W4 /utf-8`, GCC는 `-Wall -Wextra`이고 경고 0으로 빌드한다(기존 관례).
- 앱에 NRLMSISE-00 고지 문구를 넣는다(결정 0002 2.6): `미국 정부가 작성한 자료(NRLMSISE-00)가 포함되어 있으며, 이 자료는 저작권 보호 대상이 아님`

## Review Focus
1. **상승 중 취소**: 궤도 계산뿐 아니라 6DOF 상승 중에 취소해도 1초 안에 멈추고 설정 화면으로 돌아가야 한다. → Task 4 `mission cancel during ascent stops quickly`
2. **궤도에 못 들어간 비행**(연료 부족·근지점 < 120 km): 궤도 스냅숏이 1개뿐이어도 재생 화면이 죽지 않고 "목표 미달·재진입"을 보여야 한다. → Task 4 `failed ascent yields playable result`, Task 7 `playback with single orbit snapshot`
3. **긴 계산(재진입까지 20년, 스냅숏 약 105만 개)**: 재생 위치 찾기가 매 프레임 빠르고(이분 탐색) 시간 막대가 정밀해야 한다. → Task 7 `timeline lookup over a million snapshots`
4. **data 폴더를 못 찾음**(다른 폴더에서 실행): 죽지 말고 설정 화면에 이유를 보여야 한다. → Task 6 `missing gravity file reports error`
5. **창 최소화·크기 바꿈**: 너비·높이 0에서 그리기를 건너뛰고, 3D 비율이 바뀐 창에 맞아야 한다. → Task 6 `zero-size window skips drawing`

---

### Task 1: `run_orbit` 시작 시각과 취소 (계획 1 물리)

**Files:**
- Modify: `physics/include/fts/orbit_mission.hpp`, `physics/src/orbit_mission.cpp`
- Modify: `physics/include/fts/time_frames.hpp`, `physics/src/time_frames.cpp` (`shift_epoch`)
- Modify: `physics/include/fts/atmosphere.hpp`, `physics/src/atmosphere.cpp` (`SolarCycle::shifted`)
- Test: `tests/test_orbit_mission.cpp`, `tests/test_time_frames.cpp`

**Interfaces:**
- Produces:
  - `OrbitScenario::t0` (double, 기본 0): `initial`이 성립하는 시각[s, 세계 시각 기준]
  - `run_orbit(const OrbitScenario&, const GravityField&, const Progress& = {}, const std::atomic<bool>* cancel = nullptr)`
  - `OrbitResult::cancelled` (bool)
  - 시각 기준
    - `Snapshot::t`와 `end_time`은 세계 시각이다.
    - 살아남으면 `end_time = t0 + max_days·DAY`, 시작부터 재진입 고도 아래면 `t0`다.
    - `DailyMean::day = floor((t − t0)/DAY) + 1`
    - 진행률 = (t − t0)/(max_days·DAY)
  - `WorldEpoch shift_epoch(const WorldEpoch& e, double dt)`
    - sun_lon0 += 2π·dt/(SIDEREAL_YEAR_DAYS·DAY)
    - theta0 += OMEGA_EARTH·dt
    - moon_days0 += dt/DAY
  - `SolarCycle SolarCycle::shifted(double dt) const`: phase0을 dt/(11·365.25·DAY)만큼 옮기고 [0,1)로 감는다.

- [ ] **Step 1: 실패하는 시험 쓰기**
  - `TEST_CASE("shift_epoch matches ephemeris at t")`: `make_world_epoch` 기본 날짜에서 T = 12345.6 s
    - `Ephemeris(shift_epoch(e,T)).sun_position(0)`은 `Ephemeris(e).sun_position(T)`와 상대 1e-12로 같다.
    - moon_position, earth_rotation_angle도 같은 기준으로 같다.
  - `TEST_CASE("SolarCycle shifted matches f107 at t")`: `s.shifted(T).f107(0) == s.f107(T)` (1e-9). T = 3 yr일 때도 본다.
  - `TEST_CASE("t0 equals shifted epoch")`: 400 km 원궤도 상태 S, T = 5,000 s, 1일 계산
    - 둘을 비교한다.
      - (가) epoch e, solar s, t0 = T
      - (나) shift_epoch(e,T), s.shifted(T), t0 = 0
    - 마지막 스냅숏 위치 차이 < 1 m
    - (가)의 첫 스냅숏 t == T, 일평균 개수가 같다.
  - `TEST_CASE("cancel stops run_orbit")`: 1년 시나리오에서 progress 콜백이 처음 불릴 때 cancel 표시를 켠다.
    - `cancelled == true`
    - `end_time < t0 + 365·DAY`
    - snapshots 비어 있지 않음
- [ ] **Step 2: 빌드 후 새 시험이 실패하는지 확인**
  - 실행: `cmake --build build -j && ./build/tests/fts_tests -tc="*shift*,*t0*,*cancel*"`
  - 기대: 컴파일 실패 또는 FAIL
- [ ] **Step 3: 위 인터페이스 구현**
  - 적분 구간을 [t0, t0 + max_days·DAY]로 바꾼다.
  - 취소 표시는 매 적분 걸음 끝에 확인한다.
- [ ] **Step 4: 전체 시험 확인**
  - 실행: `ctest --test-dir build -R "fast|cli_smoke|cli_bad_out" && ./build/tests/fts_tests -ts=slow`
  - 기대: 전부 통과. t0 = 0의 기존 결과는 비트 단위로 같아야 한다. 기존 시험의 기대값을 바꾸지 않는다.
- [ ] **Step 5: 커밋** `feat(physics): run_orbit start time and cancel (R15)`

### Task 2: D3 `Flight`에 바깥 유도 연결점과 재생용 기록 더하기

**Files:**
- Modify: `experiments/rocket/d3_control/flight.hpp`, `flight.cpp`, `command.hpp`, `command.cpp`

**Interfaces:**
- Produces (namespace `fts::d3`)
  - ```cpp
    struct UpperStageInputs { double t; Vec3 r, v; double mass; double prop_left; int stage; bool engine_on; };
    struct UpperStageDecision { bool engine_on = true; bool steer = false; Vec3 thrust_dir_eci; bool finished = false; };
    using UpperStageGuidance = std::function<UpperStageDecision(const UpperStageInputs&)>;
    ```
  - `FlightConfig::upper_guidance` (`UpperStageGuidance`, 기본 비어 있음)
    - 비어 있으면 지금 동작(재점화 시험 포함)과 같다.
    - 설정되어 있으면:
      - `restart_test`를 무시한다.
      - 마지막 단이 점화된 뒤 매 제어 프레임마다 부른다.
      - `engine_on`을 따른다. 연료가 없으면 꺼진 채로 둔다. 다시 켤 때는 "re-ignition" 사건을 기록한다.
      - `steer`가 참이면 명령 자세의 x축을 `thrust_dir_eci`로 둔다(롤 기준은 지금과 같고, 2°/s 제한을 거친다).
      - `finished`가 참이거나 마지막 단 연료가 바닥나고 엔진이 꺼진 뒤 1 s가 지나면 비행을 끝낸다. 사건은 "payload separation"이다.
  - `CommandGenerator::set_external_direction(const Vec3* x_dir_eci)`: nullptr이면 해제한다.
  - `LogRow`에 `Vec3 r_eci, v_eci; Quat q_body_to_eci;`를 더한다(재생용, log_dt마다).
  - `FlightConfig::cancel` (`const std::atomic<bool>*`, 기본 nullptr): `run()`은 1,000 프레임마다 확인하고 켜져 있으면 멈춘다.
  - `Flight::cancelled() const`

- [ ] **Step 1: 지금 동작의 기준값 저장**
  - 실행: `cmake -S . -B /tmp/claude-0/s/540253707824/scratchpad/demo-exp -DFTS_BUILD_EXPERIMENTS=ON -DCMAKE_BUILD_TYPE=Release && cmake --build /tmp/claude-0/s/540253707824/scratchpad/demo-exp -j --target d3_control`
  - 그 뒤 `d3_control --run A`와 `--run B`의 `METRICS` 줄을 파일로 저장한다.
- [ ] **Step 2: 위 인터페이스 구현**
  - 유도 연결점이 비어 있을 때의 실행 경로는 손대지 않는다.
- [ ] **Step 3: 회귀 확인**
  - 같은 명령을 다시 실행해 `METRICS` 줄을 비교한다.
  - 기대: `cpu_s`를 뺀 모든 값이 문자 단위로 같다.
- [ ] **Step 4: 커밋** `feat(d3): external upper-stage guidance hook, playback log fields, cancel`

### Task 3: 앱 빌드 뼈대와 `fts_sim` 잠정 설정

**Files:**
- Modify: `CMakeLists.txt`(옵션 `FTS_BUILD_APP`), `experiments/rocket/CMakeLists.txt`, `experiments/rocket/d2_aero/CMakeLists.txt`, `experiments/rocket/d3_control/CMakeLists.txt`
  - 앱만 켜면 라이브러리(`fts_d2_aero`, `fts_d3_control`)만 빌드하고, 실험 실행 파일은 `FTS_BUILD_EXPERIMENTS`일 때만 빌드한다.
- Create: `sim/CMakeLists.txt`, `sim/include/fts/sim/mission_types.hpp`, `sim/include/fts/sim/provisional.hpp`, `sim/src/provisional.cpp`
- Test: `sim/tests/test_main.cpp`, `sim/tests/test_provisional.cpp`
  - 실행 파일 `fts_sim_tests`, ctest 이름은 `app_fast`(`-tse=slow`)와 `app_slow`(`-ts=slow`)

**Interfaces:**
- Produces (namespace `fts::sim`, `mission_types.hpp`)
  ```cpp
  enum class RocketId { A, B };
  enum class TargetKind { Circular, Elliptical };
  struct MissionInputs {
    RocketId rocket = RocketId::A; double payload_kg = 300;
    double site_lat_deg = 35.0, site_lon_deg = 127.0; int month = 3, day = 21; double local_solar_hour = 12.0;
    TargetKind kind = TargetKind::Circular; double alt_km = 500, perigee_km = 250, apogee_km = 35786, incl_deg = 51.6;
    double drag_bc = 0.022, srp_bc = 0.013; SolarCycle solar{}; double orbit_days = 365;
  };
  ```
- Produces (`provisional.hpp`)
  - `d3::FlightConfig provisional_flight_config(const MissionInputs& in, const d3::World& world)`
    - 잠정 값 표(Global Constraints)를 쓴다.
    - 탑재 질량, 목표 고도·경사각(발사 방향용)을 넣는다.
    - 외란은 없다. `restart_test = false`다.
  - `d3::WorldConfig world_config(const MissionInputs& in, const std::string& gravity_file)`
  - `struct ProvisionalValue { std::string name, a, b; }; const std::vector<ProvisionalValue>& provisional_table();`: 앱 정보 화면용이다.

- [ ] **Step 1: 실패하는 시험 쓰기** (`test_provisional.cpp`)
  - `provisional values match the plan table`: A·B의 kick_angle, gimbal.tau·rate_max·angle_max가 표와 1e-9로 같다.
  - `payload and target flow into the config`: payload 400 kg이면 `vehicle.payload_mass == 400`, `restart_test == false`다.
  - `world config carries site and date`
- [ ] **Step 2: 실패 확인**
  - 실행: `cmake -S . -B build-app -DFTS_BUILD_APP=ON && cmake --build build-app -j --target fts_sim_tests`
  - 기대: 컴파일 실패
- [ ] **Step 3: 구현.** `FTS_DATA_DIR`을 시험에 넘긴다(계획 1 시험과 같은 방식).
- [ ] **Step 4: 통과와 기본 빌드 무변경 확인**
  - 실행: `ctest --test-dir build-app -R app_fast`, 그리고 기본 빌드에서 `ctest -R "fast|cli_smoke|cli_bad_out"`
  - 기대: 통과. 기본 빌드에는 새 대상이 생기지 않는다.
- [ ] **Step 5: 커밋** `build: FTS_BUILD_APP option, fts_sim provisional config`

### Task 4: 임시 유도와 임무 실행기

**Files:**
- Create: `sim/include/fts/sim/temp_guidance.hpp`, `sim/src/temp_guidance.cpp`, `sim/include/fts/sim/mission.hpp`, `sim/src/mission.cpp`
- Test: `sim/tests/test_temp_guidance.cpp`, `sim/tests/test_mission.cpp`

**Interfaces:**
- Consumes: Task 1 `run_orbit`(t0, cancel), Task 2 `UpperStageGuidance`, `LogRow` 확장, `FlightConfig::cancel`, Task 3 `provisional_flight_config`
- Produces
  - `d3::UpperStageGuidance make_temp_guidance(const MissionInputs& in, const d3::VehicleSpec& v)`
    - 원궤도 (r_t = 6,378,137 + h):
      1. 엔진 켬, steer 없음(관성 속도 방향 명령 그대로)
      2. 2체 원지점 반지름 ≥ r_t이면 끈다.
      3. 관성 비행 중에는 steer로 수평 진행 방향을 준다: 궤도면 안에서 r에 수직인 단위 벡터.
      4. 원지점 도달 예상 시각 − (원궤도화 Δv의 연소 시간)/2에 다시 켠다. Δv는 √(μ/r_a) − v_a다.
      5. 수평 진행 방향으로 밀다가 2체 반장축 ≥ r_t이면 끄고 `finished`를 낸다.
    - 타원 목표: 2단계에서 원지점 반지름 ≥ 6,378,137 + h_a이면 끄고 `finished`를 낸다.
  - ```cpp
    struct AscentSample { double t; Vec3 r, v; d3::Quat q; float alt_km, speed, mach, q_kpa, accel_g, alpha_deg, gimbal_deg, prop_kg; int stage; };
    struct MissionEvent { double t; std::string label_ko; };
    struct InsertionSummary { bool reached_orbit; bool target_met; double perigee_km, apogee_km, incl_deg, a_km, e; double sep_time; };
    struct MissionResult { std::vector<AscentSample> ascent; std::vector<MissionEvent> events; InsertionSummary insertion; OrbitResult orbit;
                           std::vector<std::pair<double, Vec3>> sun_dir;  // (세계 시각, ECI 태양 단위벡터), 1시간 간격 + 상승 구간 10 s 간격. 화면 스레드는 물리 함수를 부르지 않으므로 여기서 미리 만든다
                           double theta0;  // 발사 시각의 지구 자전각 (화면에서 θ0 + Ω t로 지구를 돌림)
                           bool cancelled; std::string error_ko; double ascent_cpu_s, orbit_cpu_s; };
    struct MissionProgress { std::atomic<int> stage{0}; std::atomic<double> fraction{0}, sim_time{0}, mean_alt_km{0}, f107{0}; };  // stage 0 대기, 1 상승, 2 궤도, 3 끝
    MissionResult run_mission(const MissionInputs&, const std::string& data_dir, MissionProgress&, const std::atomic<bool>& cancel);
    ```
  - `target_met`는 원궤도에서 근지점과 원지점이 모두 목표 ±50 km 안, 타원에서 원지점이 목표 ±100 km 안이다. 시연용 표시이고 합격 기준이 아니다.
  - 사건 이름은 한국어로 둔다: 이륙, 최대 동압, 1단 정지·분리, 페어링 분리, 2단 점화, 관성 비행, 재점화, 엔진 정지, 위성 분리, 재진입
  - 근지점 < 120 km이면 `run_orbit`는 바로 재진입으로 끝난다(계획 1 동작). 이 경우도 결과를 정상으로 돌려준다.
  - 입력이 잘못되었거나 data를 못 찾으면 예외를 던지지 않고 `error_ko`를 채운다.

- [ ] **Step 1: 실패하는 시험 쓰기**
  - `test_temp_guidance.cpp`
    - `apogee cutoff`: 손으로 만든 상태(원지점 < r_t)에서 engine_on이 참이다. 같은 상태에서 속도를 키워 원지점 > r_t로 만들면 다음 호출에서 거짓이다.
    - `horizontal steering in coast`: 관성 비행 중 thrust_dir·r̂ = 0 (1e-12)
    - `circularization finishes at a ≥ r_t`
  - `test_mission.cpp` (`slow`가 아닌 것은 짧게)
    - `mission A default reaches orbit` [slow]: 기본 입력, orbit_days 1
      - `reached_orbit`, 근지점 > 120 km
      - ascent 샘플이 10 Hz로 차 있음
      - 사건에 "위성 분리"가 있음
      - 투입 근지점·원지점·경사각을 MESSAGE로 출력
    - `mission B default reaches orbit` [slow]: 같은 기준으로 B 400 km, 5,000 kg
    - `mission cancel during ascent stops quickly` [slow]: 시작 0.5 s 뒤 취소를 켜면 1.5 s 안에 돌아오고 `cancelled`다.
    - `failed ascent yields playable result`: A를 탑재 3,000 kg로 띄운다(궤도 불가). `reached_orbit == false`, `orbit.snapshots.size() >= 1`, `error_ko` 비어 있음, 예외 없음
    - `missing data dir reports error`: 없는 폴더를 주면 `error_ko`가 비어 있지 않고 예외가 없다.
- [ ] **Step 2: 실패 확인.** `ctest --test-dir build-app -R "app_(fast|slow)"` → 실패
- [ ] **Step 3: 구현**
  - 상승: `provisional_flight_config` + `make_temp_guidance` → `Flight::run()`. 진행률은 비행 시각 / 예상 상승 시간(단별 연소 시간 합 + 관성 비행 여유)으로 근사한다.
  - 재생 기록은 `LogRow`(10 Hz)에서 `AscentSample`로 바꾼다.
  - 궤도: 위성 분리 순간 상태를 `OrbitScenario{initial, epoch(발사 기준), sat, solar, t0 = 분리 시각, max_days = orbit_days}`로 넘긴다.
- [ ] **Step 4: 통과 확인.** `ctest --test-dir build-app -R "app_(fast|slow)" --output-on-failure` → 통과. A·B 투입 결과(근지점·원지점·경사각)를 커밋 메시지에 적는다.
- [ ] **Step 5: 커밋** `feat(sim): temporary guidance and mission runner`

### Task 5: 목표 범위 표 (설계 6절 1)

**Files:**
- Create: `sim/tools/make_ranges.cpp` (실행 파일 `fts_make_ranges`, 앱 빌드 안에서만)
- Create: `sim/src/ranges_table.inc` (생성 결과, 커밋), `sim/include/fts/sim/ranges.hpp`, `sim/src/ranges.cpp`
- Test: `sim/tests/test_ranges.cpp`

**Interfaces:**
- Produces
  ```cpp
  struct TargetRange { double payload_min_kg, payload_max_kg; double alt_min_km, alt_max_km; };  // 원궤도
  struct ApogeeRange { double apo_min_km, apo_max_km; };                                           // 타원
  std::optional<TargetRange> circular_range(RocketId, double payload_kg);   // 격자 밖이면 nullopt
  std::optional<ApogeeRange> apogee_range(RocketId, double payload_kg);
  std::string validate_inputs(const MissionInputs&);  // 문제 없으면 "", 아니면 한국어 이유
  ```
- 측정 방법
  - 격자: A 탑재 100–600 kg(100 간격), B 1,000–6,000 kg(1,000 간격). 기본 발사 조건은 북위 35°, 경사각 51.6°다.
  - 각 점마다 상승을 마지막 단 첫 점화 직전까지 돌린다. 그 상태 (r0, v0, 질량 m0)와 마지막 단 Δv_avail = Isp·g₀·ln(m0/(m0 − m_prop))을 얻는다.
  - 아래 한계 = 그 순간의 2체 원지점 고도 + 20 km
  - 위 한계(원궤도)
    - Δv1(h) + Δv2(h) ≤ 0.9·Δv_avail을 만족하는 가장 큰 h를 이분법으로 찾는다.
      - Δv1: 비행경로각을 유지한 채 속력만 바꿔 원지점이 r_t가 되게 하는 순간 Δv. 속력에 대해 이분법으로 구한다.
      - Δv2: 그 원지점에서 원궤도 속도까지
    - 탑재 사이는 선형 보간한다.
  - 위 한계(타원): Δv1(h_a) ≤ 0.9·Δv_avail을 만족하는 가장 큰 h_a
- `validate_inputs`가 확인하는 것
  - 경사각 범위
  - 탑재 격자 범위
  - 목표 고도 또는 원지점 범위
  - 근지점 < 원지점
  - 근지점 ≥ 150 km

- [ ] **Step 1: 실패하는 시험 쓰기** (`test_ranges.cpp`)
  - `table covers defaults`: A 300 kg의 원궤도 범위에 500이 들어간다. B 5,000 kg에 400이, B 1,500 kg의 원지점 범위에 35,786이 들어간다.
  - `validate rejects low target`: A 300 kg에서 목표 200 km면 이유 문자열이 비어 있지 않다.
  - `validate rejects inclination below latitude`: 위도 35°, 경사각 30°
  - `validate rejects payload outside grid`
  - `range edge flies` [slow]: A 300 kg에서 (위 한계 − 10 km)로 임무를 돌리면 `reached_orbit`다.
- [ ] **Step 2: 실패 확인**
- [ ] **Step 3: `fts_make_ranges` 구현 후 실행**
  - 12회 상승, 수 분 걸린다. 뒤에서 돌려도 된다.
  - `ranges_table.inc`를 만든다. 측정 시각과 잠정 값 출처(af8f9f1)를 주석에 적는다.
- [ ] **Step 4: 시험 통과 확인** (`app_fast`, `app_slow`)
- [ ] **Step 5: 커밋** `feat(sim): target range table and input validation`

### Task 6: 앱 뼈대, 설정 화면, 계산 진행 화면, 자동 시연 모드

**Files:**
- Create: `app/CMakeLists.txt`, `cmake/AppDependencies.cmake`(FetchContent 4개, 고정 판), `app/main.cpp`, `app/app_state.hpp/.cpp`(화면 전환, 작업 스레드), `app/ui_setup.cpp`, `app/ui_progress.cpp`, `app/ui_common.hpp/.cpp`(띠, 글꼴, 정보 창), `app/paths.hpp/.cpp`(data 폴더 찾기)
- Test: `sim/tests/test_app_logic.cpp`
  - 화면과 무관한 함수만 시험한다: `find_data_dir`, `window_drawable`, 설정 기본값 바꿈

**Interfaces:**
- Consumes: Task 4 `run_mission`, `MissionProgress`, `MissionResult`; Task 5 `validate_inputs`, `circular_range`, `apogee_range`; Task 3 `provisional_table`
- Produces
  - `std::optional<std::filesystem::path> find_data_dir(const std::filesystem::path& exe_dir)`
    - 찾는 순서: `<exe>/data` → `<exe>/../data` → `./data`
    - `gravity/EGM2008_120.gfc`가 있어야 data 폴더로 인정한다.
  - `bool window_drawable(int w, int h)`: w > 0 && h > 0
  - `void apply_rocket_defaults(MissionInputs&, RocketId, TargetKind)`: 설계 8.1의 탑재 기본값을 바꾼다.
  - 화면 상태: `enum class Screen { Setup, Progress, Playback };`
  - 계산은 `std::jthread` 하나로 돌린다. 끝나면 `MissionResult`를 옮겨 받는다.
  - 명령줄 `--auto-demo <out_dir> [--rocket A|B] [--days N]`
    1. 기본 입력으로 설정 화면을 1 프레임 캡처한다 → `01_setup.png`
    2. 계산을 시작하고 진행 화면을 캡처한다 → `02_progress.png`
    3. 계산이 끝나면 재생 화면을 상승 중간 시각 → `03_ascent.png`, 궤도 1일 뒤 → `04_orbit.png`로 캡처하고 끝낸다.
    - 이 단계에서는 01·02만 동작해도 된다. 03·04는 Task 7·8에서 채운다.
- 글꼴은 다음 순서로 찾는다(설계의 "빌드 때 git으로 받음"을 바꿈: 큰 글꼴 저장소를 git으로 받지 않기 위해)
  1. `data/fonts/NotoSansKR-Regular.otf`(CI가 넣음, Task 9)
  2. `C:\Windows\Fonts\malgun.ttf`
  3. `/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc`(색인 1 = KR)
  4. ImGui 기본 글꼴
  - 한글 범위는 `GetGlyphRangesKorean()`이다.
- 설정 화면: 설계 8.1의 묶음과 기본값을 따른다.
  - 범위 표시: "이 로켓·탑재로 갈 수 있는 고도(추정): a ~ b km"
  - `validate_inputs`가 문자열을 돌려주면 시작 버튼을 막고 그 문구를 빨간 글씨로 보인다.
  - data 폴더가 없으면 "data 폴더를 찾지 못했습니다: <찾은 경로들>"을 보이고 시작을 막는다.
- 진행 화면: 설계 8.2를 따른다.
  - 단계별 진행 막대, 프로그램 시간, 평균 고도, F10.7, 지난 시간을 보인다.
  - 남은 시간(최대) = 지난 시간 × (1 − 진행률)/진행률
  - 취소
    - 상승 중이면 설정 화면으로 간다.
    - 궤도 계산 중이면 "지금까지 결과로 재생 / 설정으로" 중에서 묻는다.
- 정보 창(띠 옆 버튼): 잠정 값 표와 NRLMSISE-00 고지

- [ ] **Step 1: 실패하는 시험 쓰기** (`test_app_logic.cpp`)
  - `missing gravity file reports error`: 빈 임시 폴더를 exe_dir로 주면 nullopt
  - `data dir found next to exe`
  - `zero-size window skips drawing`: (0, 600)과 (800, 0)은 거짓이다.
  - `rocket defaults switch payload`: B + 타원이면 1,500 kg
- [ ] **Step 2: 실패 확인**
- [ ] **Step 3: 구현.** Linux에 필요한 꾸러미는 `libgl1-mesa-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev fonts-noto-cjk`다.
- [ ] **Step 4: 확인**
  - 시험: `ctest --test-dir build-app -R app_fast` 통과
  - 화면 캡처: `xvfb-run -s "-screen 0 1600x900x24" ./build-app/app/FlightTestSim --auto-demo /tmp/claude-0/s/540253707824/scratchpad/demo-shots --days 1`
  - `01_setup.png`, `02_progress.png`가 생긴다. 열어 보고 한글이 깨지지 않았는지, 띠 문구가 정확한지 확인한다.
- [ ] **Step 5: 커밋** `feat(app): window, setup and progress screens, auto-demo mode`

### Task 7: 재생 화면 — 3D 장면과 재생 시계

**Files:**
- Create: `app/playback.hpp/.cpp`(재생 시계, 시간 막대, 위치 찾기), `app/render_earth.cpp`, `app/render_paths.cpp`(궤적, 궤도 타원, 지상 궤적), `app/render_rocket.cpp`, `app/ui_playback.cpp`, `app/shaders/earth.vs`, `app/shaders/earth.fs`(빌드 때 문자열로 넣음)
- Test: `sim/tests/test_playback.cpp`

**Interfaces:**
- Consumes: Task 4 `MissionResult`
- Produces
  - ```cpp
    struct Timeline { double t_launch = 0, t_sep, t_end; };  // 세계 시각 [s]
    class PlaybackClock { public: void set_speed_ascent(double x); void set_speed_orbit_days_per_s(double d); void tick(double wall_dt); double t() const; void seek(double t); bool paused; };
    std::size_t find_index(const std::vector<double>& times, double t);  // 마지막 times[i] <= t, 이분 탐색
    State6 orbit_state_at(const OrbitResult&, double t);                 // 가장 가까운 앞 스냅숏에서 2체 전파(Kepler)
    ```
  - 시간 막대
    - 앞쪽 상승 구간이 막대의 20%를 차지한다(배율이 달라 따로 늘림) [구현 판단].
    - 단 분리, 위성 분리, 재진입에 표시를 둔다.
  - 3D
    - 거리 단위는 1 = 1,000 km로 그린다. 위치는 카메라 기준 상대 좌표로 빼고 float로 바꾼다(설계 7.4).
    - 지구: 반지름 6.378 구, 위·경도 15° 격자, 셰이더로 태양 방향 낮·밤을 그린다.
      - 태양 방향은 `MissionResult::sun_dir`를 시각으로 보간해 쓴다(Task 4). 지구 자전각은 `theta0 + c::OMEGA_EARTH·t`다.
    - 상승: 단별 색의 궤적 선, 단 분리 점, 로켓 모양
      - 로켓은 단별 원통 + 오자이브 앞부분이고, 가까운 장면이라 따로 깊이 구간을 쓴다.
      - 따라가기 카메라에서 실제 크기로 보인다.
    - 궤도: 현재 스냅숏의 2체 궤도 타원, 위성 점, 태양 방향 화살표, 지상 궤적(켜기·끄기, 최근 3바퀴)
    - 카메라: 로켓 따라가기 / 지구 전체 / 발사장. 마우스 끌기는 회전, 휠은 확대다.
  - 재생 조작: ▶/❚❚, 배속 단추, 시간 막대 끌기

- [ ] **Step 1: 실패하는 시험 쓰기** (`test_playback.cpp`)
  - `find_index basic`: {0,1,2}에서 t = 1.5 → 1, t = −1 → 0, t = 5 → 2
  - `timeline lookup over a million snapshots`: 1,050,000개에서 임의 시각 10만 번을 찾는다. 결과가 선형 탐색과 같고 0.2 s 안에 끝난다.
  - `orbit_state_at matches snapshot`: 스냅숏 시각에서 위치가 같다(1e-6 m). 600 s 뒤 값은 다음 스냅숏과 2체 전파 오차(LEO에서 < 5 km) 안이다.
  - `playback with single orbit snapshot`: 스냅숏 1개 결과에서 `orbit_state_at`이 그 상태를 돌려주고 시계가 t_end에서 멈춘다.
  - `clock speeds`: 상승 ×10에서 tick(1) → 10 s, 궤도 10일/초에서 tick(1) → 864,000 s
- [ ] **Step 2: 실패 확인**
- [ ] **Step 3: 구현.** `--auto-demo`의 03·04 캡처를 채운다.
- [ ] **Step 4: 확인**
  - `ctest -R app_fast` 통과
  - `xvfb-run ... --auto-demo ... --days 1`으로 03_ascent.png, 04_orbit.png를 만든다.
  - 열어 보고 지구·낮밤·궤적·로켓·궤도 타원이 보이는지 확인한다.
  - B로도 한 번 실행한다.
- [ ] **Step 5: 커밋** `feat(app): 3D playback scene, clock and timeline`

### Task 8: 재생 화면 — 정보 패널, 사건 목록, 그래프

**Files:**
- Create: `app/ui_panels.cpp` (정보·사건·그래프)
- Modify: `app/ui_playback.cpp`
- Test: `sim/tests/test_panels.cpp`(화면과 무관한 요약 계산만)

**Interfaces:**
- Consumes: Task 4 `MissionResult`, Task 7 `PlaybackClock`, `find_index`
- Produces
  - `struct FlightReadout { double t_flight, alt_km, speed, mach, q_kpa, accel_g, alpha_deg, gimbal_deg, prop_kg; int stage; }; FlightReadout ascent_readout(const MissionResult&, double t);`(샘플 사이 선형 보간)
  - `struct OrbitReadout { double days, mean_alt_km, perigee_km, apogee_km, incl_deg, raan_deg, f107; bool reentered; double reentry_day; }; OrbitReadout orbit_readout(const MissionResult&, double t);`(일평균 표 + 현재 스냅숏)
- 정보 패널
  - 상승 중: FlightReadout
  - 궤도 중: OrbitReadout + 투입 궤도와 목표 비교 표(`InsertionSummary`). `target_met`가 거짓이면 "목표 미달"을 강조한다.
- 사건 목록: 시각과 한국어 이름. 누르면 그 시각으로 이동한다.
- 그래프(ImPlot, 아래 접이식): 상승 고도·속도·동압 / 궤도 평균 고도와 F10.7(일평균). 현재 재생 시각에 세로선을 둔다.

- [ ] **Step 1: 실패하는 시험 쓰기** (`test_panels.cpp`)
  - `ascent_readout interpolates`
  - `orbit_readout picks the day`: day k의 평균 고도를 돌려준다.
  - `reentry reported`: 재진입한 결과에서 `reentered`, `reentry_day`가 맞다.
- [ ] **Step 2: 실패 확인**
- [ ] **Step 3: 구현**
- [ ] **Step 4: 확인.** `ctest -R app_fast` 통과. auto-demo 캡처 4장을 다시 만들어 패널·그래프가 보이는지 확인한다.
- [ ] **Step 5: 커밋** `feat(app): playback panels, events and graphs`

### Task 9: 자동 빌드(windows-app, linux-app)와 실행 안내

**Files:**
- Modify: `.github/workflows/ci.yml` (작업 2개 추가, 기존 작업은 그대로)
- Modify: `README.md` (시연판 받기·실행 절)

**Interfaces:**
- Produces
  - `linux-app` 작업 (ubuntu-24.04)
    1. Task 6의 Linux 꾸러미를 설치하고 `-DFTS_BUILD_APP=ON`으로 빌드한다.
    2. `ctest -R app_fast`를 돌린다.
    3. `xvfb-run`으로 `--auto-demo out --days 1`을 돌린다.
    4. PNG 4장을 산출물 `demo-screenshots`로 올린다.
  - `windows-app` 작업 (windows-2022, MSVC)
    1. `-DFTS_BUILD_APP=ON`으로 Release 빌드한다.
    2. `ctest -C Release -R app_fast`를 돌린다.
    3. 글꼴을 넣는다.
       - Noto Sans KR 정적 OTF를 GitHub `notofonts/noto-cjk` 릴리스의 한국어 묶음에서 받는다.
       - SHA256은 첫 실행 로그로 확인한 뒤 고정한다.
       - 실패하면 글꼴 없이 묶는다. 앱이 맑은 고딕으로 대체한다.
    4. `FlightTestSim-demo-windows.zip`을 만든다. 안의 구성은 `FlightTestSim.exe`, `data/gravity/EGM2008_120.gfc`, `data/fonts/`(있으면), `README-demo.txt`(한국어 실행 안내, OFL·NRLMSISE 고지)다.
    5. 산출물로 올린다.
  - 두 작업 모두 timeout-minutes는 45다.
- README 절: Actions → 최신 `CI` 실행 → `FlightTestSim-demo-windows` 내려받기 → 압축 풀기 → `FlightTestSim.exe` 실행 순서와 화면 3개 설명, 시연판 한계(임시 유도, 잠정 값, 목표 범위 제한)

- [ ] **Step 1: 작업 추가 후 브랜치에 올리기.** `git push`
- [ ] **Step 2: CI 결과 확인**
  - 실행: `gh run list --branch claude/demo-prototype --limit 1`, 그리고 `gh run watch <id>` 또는 `gh run view <id>`
  - 기대: linux, windows, linux-app, windows-app가 모두 성공하고 산출물 2개(`FlightTestSim-demo-windows`, `demo-screenshots`)가 있다.
  - 실패하면 로그를 보고 고친다.
- [ ] **Step 3: 스크린숏 산출물을 받아 확인한다.** `gh run download <id> -n demo-screenshots`
- [ ] **Step 4: 커밋** `ci: windows-app zip and linux-app screenshots`

## 자체 점검 메모
- 설계 대응
  - 2절 목표 → T4·T6–T9
  - 하지 않을 것 → 계획에 없음
  - 실패로 볼 것: 띠 → T6, 화면 멈춤 → T6 작업 스레드, 물리 시험 → T1·T3, 끝까지 계산 → T4
  - 3절 지구 모습·글꼴·브랜치 → T7·T6·Global
  - 5절 구성 → T2·T3
  - 6절 흐름 → T4·T5
  - 7절 물리 → T1
  - 8절 화면 → T6–T8
  - 9절 빌드 → T3·T6·T9
  - 10절 시험 → 각 작업
- 설계와 달라진 것: 글꼴을 git으로 받지 않고 CI 릴리스 내려받기 + 시스템 글꼴 대체로 바꿨다(T6). 구현 판단이며, 사용자에게 알린다.
