# 실측 자료 비교 검증 (궤도 단기·상승) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** LAGEOS-1 7일 정밀 궤도와 아폴로 17호 상승 기록을 프로그램 계산과 견주어, 차이의 크기와 주된 원인을 숫자로 남긴다.

**Architecture:** 계산은 계산 라이브러리를 직접 부르는 검증 프로그램 둘(C++, `FTS_BUILD_EXPERIMENTS`)이 한다. 기준 자료 읽기, 좌표·시간 변환, 비교, 그림은 Python 도구가 한다. 라이브러리 변경은 쓰지 않으면 지금과 같은 계산인 선택 입력 둘뿐이다.

**Tech Stack:** C++20, CMake, doctest, nlohmann/json, Python 3.13, astropy 8.0.3, pyerfa, numpy, matplotlib, spaceweather 0.4.2, pytest

**Spec:** `docs/superpowers/specs/2026-12-20-real-data-validation-design.md` (사례 1과 사례 4만). 사례 4의 입력값 규칙은 `docs/superpowers/specs/2026-12-20-apollo17-validation-design.md` 3.1절과 5.2절이다.

## Global Constraints

- 실제에 맞추려고 프로그램의 값이나 규칙을 고치지 않는다. 입력은 문서·자료 값만 쓰고, 값마다 출처(문서, 쪽)와 확인 수준([확인]/[검색]/[가정])을 적는다.
- 새 선택 입력은 쓰지 않을 때 기존 결과와 비트 단위로 같아야 한다. 기존 시험(`tests/fts_tests` 60개, `sim/fts_sim_tests` 빠른 58개)이 그대로 통과해야 한다.
- 앱(`app/`, `sim/` 제품 코드)의 동작은 바꾸지 않는다.
- 내려받은 파일은 신뢰하지 않는 자료다. `$SCRATCH/val_downloads/<이름>/`에 두고, 실행하지 않고, 읽는 Python은 `python -I`로 실행한다. 저장소에는 넣지 않고 주소·받은 날짜·sha256을 `experiments/validation/README.md`에 적는다.
- 사례마다 실행 전에 `EXPECTED.md`(예상 범위와 근거)를 커밋하고, 그 뒤에 계산한다.
- 비교 한 건마다 기록 일곱 항목(설계 5.1)을 `RESULTS.md`에 적는다. 합격·불합격 판정은 하지 않는다.
- 문서와 출력 문구는 한국어다. 사용자 이메일과 모델 이름은 어디에도 쓰지 않는다.
- 커밋은 경로를 지정해서 하고, 끝에 정해진 두 줄(Co-Authored-By, Claude-Session)을 붙인다. 중간 커밋은 `[skip ci]`, 묶음의 마지막 커밋은 붙이지 않는다. PR은 사용자가 요청할 때만 만든다.
- 묶음 1(작업 1~3) 약 4시간, 묶음 2(작업 4~5) 약 4시간, 묶음 3(작업 6) 약 1.5시간

`$SCRATCH` = `/tmp/claude-0/s/540253707824/scratchpad`, 빌드 폴더 = `$SCRATCH/integwork/build`, Python = `$SCRATCH/valenv/bin/python`

## Review Focus

1. SP3 단위와 시간 기준: 위치는 km, 속도는 dm/s, 시각은 머리말의 시간 기준(이 파일은 UTC)이다. 잘못 읽으면 시작 상태가 통째로 틀린다. → 작업 2의 `test_read_sp3_first_record`
2. 회전 방향: 프로그램의 `ecef_to_eci(r, θ) = rot_z(r, +θ)`와 astropy 변환의 부호가 어긋나면 거울상 궤도가 된다. → 작업 2의 `test_program_and_rigorous_agree_at_t0` (30 m 안)
3. 다시 날린 계획이 실제 계획과 다르면 시간별 상태가 엉뚱한 비행의 것이 된다. → 작업 5의 `replay reproduces the plan bit for bit`
4. 시각 원점과 타원체: 보잉 표는 range time과 Fischer 1960 타원체, 프로그램은 첫 움직임 0 s와 WGS84다. 섞으면 수십 m, 0.24 s 차이가 생긴다. → 작업 6의 `test_fischer_altitude_known_point`, `test_time_mapping`
5. 새턴 V 질량 합: 단별 건조·추진제·페어링·탑재체 합이 2,917,844 kg과 다르면 모든 비교가 틀어진다. → 작업 4의 `check_inputs.py` 질량 합 검사(1 kg 안)

---

## 묶음 1: 궤도 단기, LAGEOS-1 7일

### Task 1: 궤도 계산의 힘 끄기 입력과 궤도 검증 프로그램 (약 1시간)

**Files:**
- Modify: `physics/include/fts/orbit_mission.hpp`, `physics/src/orbit_mission.cpp`
- Test: `tests/test_orbit_mission.cpp`
- Modify: `CMakeLists.txt` (`FTS_BUILD_EXPERIMENTS` 안에 `add_subdirectory(experiments/validation)`)
- Create: `experiments/validation/CMakeLists.txt`, `experiments/validation/orbit_lageos/fts_validate_orbit.cpp`

**Interfaces:**
- Produces: `OrbitScenario::third_body` (bool, 기본 true), `OrbitScenario::srp` (bool, 기본 true). `run_orbit`이 `OrbitForceModel{..., third_body, srp, drag}`로 넘긴다.
- Produces: `fts_validate_orbit <case.json> --out <dir> [--data <dir>]`
  - case.json: `{"initial":{"r_m":[x,y,z],"v_mps":[vx,vy,vz]}, "epoch":{"sun_lon0_rad":..,"theta0_rad":..,"moon_days0":..}, "sat":{"drag_bc":0,"srp_bc":..}, "gravity_degree":36, "days":7, "interval_s":120, "forces":{"third_body":true,"srp":true}}`
  - `<dir>/orbit.csv` 열: `t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,theta_rad,sun_x_m,sun_y_m,sun_z_m,moon_x_m,moon_y_m,moon_z_m` (17자리, t0 = 0)
  - `<dir>/run.json`: `evaluations`, `accepted`, `rejected`, `wall_s`

- [ ] **Step 1: 실패하는 시험 작성** (`tests/test_orbit_mission.cpp`)
  - `TEST_CASE("force switches default on and change the orbit when off")`: 3일 GEO 시나리오(`geo(3)`)를 기본값으로 두 번 돌려 마지막 상태가 비트 단위로 같음, `third_body=false`면 마지막 위치 차이 > 1 km, `srp=false`면 > 1 m.
- [ ] **Step 2: 빌드해 실패 확인** — `cmake --build $SCRATCH/integwork/build -j4 --target fts_tests` → 컴파일 오류(`third_body` 없음)
- [ ] **Step 3: 두 필드를 더하고 `run_orbit`의 `model` 생성에 넘긴다.**
- [ ] **Step 4: 시험 통과 확인** — `$SCRATCH/integwork/build/tests/fts_tests` → 61개 모두 통과
- [ ] **Step 5: 검증 프로그램 작성.** `run_orbit`을 그대로 부르고(`snapshot_interval = interval_s`, `max_days = days`, `t0 = 0`), 행마다 `Ephemeris`로 θ, 태양, 달 위치를 쓴다. JSON 항목이 빠지면 항목 이름을 대며 끝낸다.
- [ ] **Step 6: 확인** — 400 km 원궤도(`r=(6778137,0,0)`, `v=(0,7668.6,0)`, epoch 0, 1일) case로 실행해 행 수 721, 첫 행이 입력과 같음
- [ ] **Step 7: 커밋** `궤도 계산의 힘 끄기 선택 입력과 궤도 검증 프로그램 [skip ci]`

### Task 2: SP3 읽기와 좌표·시간 변환 도구 (약 1.5시간)

**Files:**
- Create: `experiments/validation/requirements.txt` (설치해서 확인한 판 고정: astropy==8.0.3, astropy-iers-data==0.2026.12.14.0.39.43, pyerfa==2.0.1.5, numpy==2.5.5, matplotlib==3.11.2, spaceweather==0.4.2, pytest)
- Create: `experiments/validation/orbit_lageos/tools/frames.py`, `make_case.py`
- Test: `experiments/validation/orbit_lageos/tests/test_frames.py`
- Create: `experiments/validation/README.md` (자료 주소, sha256, 설치·실행 명령)

**Interfaces:**
- Produces (`frames.py`, 모든 함수는 SI 단위 numpy 배열):
  - `read_sp3(path) -> (t: astropy Time[N], r_itrs: (N,3) m, v_itrs: (N,3) m/s)` — gzip 허용, 위성 `L51`만, 시간 기준은 머리말 `%c` 줄에서 읽는다
  - `program_epoch(t0: Time) -> dict(sun_lon0_rad, theta0_rad, moon_days0)` — θ0 = 그리니치 겉보기 항성시(GAST), 태양 = `GeocentricTrueEcliptic` 겉보기 황경, moon_days0 = `t0.tt.jd - 2451545.0`
  - `itrs_to_rigorous(t, r, v, t0) -> (r_i, v_i)` — ITRS → GCRS(astropy, IERS 자료 사용) → 고정 행렬 `erfa.pnm06a(t0)`로 t0의 참 적도·춘분점 축에 맞춘다
  - `itrs_to_program(t, r, v, t0, theta0) -> (r_p, v_p)` — θ = θ0 + 7.292115e-5·(t−t0), `r_p = Rz(θ) r`, `v_p = Rz(θ)(v + ω ẑ × r)`
  - `rtn(r_ref, v_ref, dr) -> (N,3)` — 반지름·진행·궤도면 수직 성분
- `make_case.py <sp3> --out <case.json> [--third-body 0|1] [--srp 0|1] [--degree N] [--srp-bc X]` — 시작 상태는 첫 시각의 `itrs_to_rigorous` 값

- [ ] **Step 1: 실패하는 시험 작성** (`test_frames.py`)
  - `test_read_sp3_first_record`: 첫 행 t = 2020-11-22T00:00:00 UTC, r = (2346618.463, −6552725.325, −10161347.892) m, v = (−4951.0058015, 2217.7280588, −2552.9560523) m/s, 행 수 5040
  - `test_program_and_rigorous_agree_at_t0`: t0에서 두 변환의 위치 차이 < 30 m(극운동 몫만), 속도 차이 < 0.01 m/s
  - `test_rigorous_velocity_matches_finite_difference`: `[f(t+1 s, r+v) − f(t−1 s, r−v)]/2`와 `v_i` 차이 < 1e-3 m/s
  - `test_program_epoch_at_j2000`: 2000-01-01T12:00 TT에서 moon_days0 = 0 (1e-9 안), θ0가 astropy GAST와 1e-9 rad 안
  - `test_rtn_unit`: r=(1,0,0) m, v=(0,1,0)에서 dr=(1,2,3) → (1,2,3)
- [ ] **Step 2: 실패 확인** — `cd experiments/validation/orbit_lageos && $PY -I -m pytest tests -q` → ImportError
- [ ] **Step 3: `frames.py` 구현.** `iers.conf.auto_download = False`로 내장 IERS 자료만 쓴다.
- [ ] **Step 4: 통과 확인** — 같은 명령 → 5 passed
- [ ] **Step 5: 자료 받기와 기록.** SP3(`peanpod.s3.ap-southeast-2.amazonaws.com/aux/products/.../ilrsa.orb.lageos1.201128.v70.sp3.gz`, 조사 노트의 정확한 주소)를 `$SCRATCH/val_downloads/lageos_sp3/`에 받고 sha256을 README에 적는다.
- [ ] **Step 6: 커밋** `LAGEOS-1 정밀 궤도 읽기와 좌표·시간 변환 도구 [skip ci]`

### Task 3: 예상 범위, 계산, 비교, 결과 (약 1.5시간)

**Files:**
- Create: `experiments/validation/orbit_lageos/EXPECTED.md`, `inputs.md`, `tools/compare.py`, `RESULTS.md`, `results/` (요약 CSV와 그림 PNG만 커밋; `orbit.csv` 원본은 커밋하지 않음)

**Interfaces:**
- Consumes: 작업 1의 `fts_validate_orbit`, 작업 2의 `frames.py`
- `compare.py --sp3 <sp3> --runs <dir>... --out <results>` → `rtn_<run>.csv`(t, 두 방식의 R·T·N), `summary.csv`(run, 방식, 1·3·7일의 R·T·N, 최대 |dr|), `ephemeris.csv`(태양·달 각도 오차와 거리 오차의 최대·평균), 그림

- [ ] **Step 1: 입력값 표(`inputs.md`).** 질량 406.965 kg, 지름 0.60 m, Cr은 NTRS에서 찾은 LAGEOS 문서 값(못 찾으면 1.0 [가정]), `srp_bc = Cr·π·0.3²/m`, `drag_bc = 0`(고도 약 5,900 km). 값마다 출처와 확인 수준.
- [ ] **Step 2: `EXPECTED.md` 작성과 커밋 (계산 전).** 빠진 힘(고체 지구 조석, 해양 조석, 상대론, 지구 반사광, 열 복사), 달 평균 요소 오차, 태양 원궤도, 좌표 단순화(극운동, UT1, 세차·장동) 각각에 가속도 크기 × 시간의 어림으로 7일 위치 오차의 크기 범위를 적는다. 커밋 `LAGEOS-1 7일 비교의 예상 범위 (계산 전) [skip ci]`
- [ ] **Step 3: 계산 다섯 번.** R0 그대로(36차, 모두 켬), R1 달·태양 끔, R2 복사압 끔, R3 8차, R4 120차. 각 실행의 계산 시간을 기록한다.
- [ ] **Step 4: 비교 실행** — `compare.py` → `summary.csv`. R0의 (가) 프로그램 방식과 (나) 엄밀 방식, 그 차이(좌표 단순화 몫)를 모두 낸다.
- [ ] **Step 5: `RESULTS.md`.** 기록 일곱 항목, 결과표(R0~R4, 1·3·7일), 원인 나누기(R0−R1, R0−R2, R3·R4 대 R0, (가)−(나), 태양·달 위치 오차표), 예상 범위와의 비교, 고칠 곳 후보(몫이 큰 순서), 다시 실행하는 명령, 검증하지 않은 것
- [ ] **Step 6: 확인** — README의 명령을 새 셸에서 그대로 실행해 `summary.csv`가 같은 숫자로 나옴
- [ ] **Step 7: 커밋 (묶음 끝, `[skip ci]` 없음)과 push**

---

## 묶음 2: 상승, 아폴로 17호 기준 자료와 계산

### Task 4: 기준 자료 판독과 새턴 V 입력값 (약 2.5시간)

**Files:**
- Create: `experiments/validation/ascent_as512/data/events_fer.csv`, `masses_fer.csv`, `b3_20s.csv`, `transcription.md`
- Create: `experiments/validation/ascent_as512/inputs.md`, `saturn_v.json`, `tools/check_inputs.py`, `tools/check_b3.py`

**Interfaces:**
- Produces `saturn_v.json` (작업 5가 읽음):
  `{"vehicle":{"diameter_m":..,"fairing_length_m":..,"fairing_mass_kg":..,"payload_mass_kg":..,"stages":[{"name":"S-IC","length_m":..,"dry_mass_kg":..,"prop_mass_kg":..,"thrust_vac_N":..,"isp_vac_s":..,"isp_sl_s":..,"engine_section_m":..,"exit_radius_m":..},…3개]}, "site":{"lat_deg":28.608422,"lon_deg":-80.604133,"height_m":..}, "date":{"month":12,"day":7,"local_solar_hour":..}, "solar":{"f107":..,"ap":..}, "target":{"h_p_km":166.6,"h_a_km":167.2,"inc_deg":28.526}, "stage_coast_s":..,"azimuth_ref_deg":91.503, "range_time_offset_s":0.24}`
- Produces `b3_20s.csv` 열: `range_time_s,altitude_km,earth_fixed_speed_mps,space_fixed_speed_mps,earth_fixed_fpa_deg,space_fixed_fpa_deg,azimuth_deg,downrange_km,pdf_page` (보잉 Table B-III에 있는 열만, 없는 열은 빈칸)
- Produces `events_fer.csv` 열: `event,range_time_s,altitude_km,space_fixed_speed_mps,space_fixed_fpa_deg,source`

- [ ] **Step 1: 원문 받기.** NTRS 19760012111, 19730025089, 19750063889를 `$SCRATCH/val_downloads/<id>/`에 받고 sha256을 README에 적는다.
- [ ] **Step 2: 짧은 표 옮기기.** FER Table 2-1(사건 시각), 4-1~4-4(사건 상태, 진입 조건), 16-x(질량), 5·6·7절의 추력·비추력·연소 시간을 쪽 이미지(`pdftoppm -r 150`)에서 옮기고, 두 번째로 다시 읽어 대조한다.
- [ ] **Step 3: Table B-III를 20 s마다(0~700 s와 진입 줄) 쪽 이미지에서 두 번 옮긴다.** 두 판을 비교하는 `check_b3.py`가 차이를 보여 주고, 차이 나는 줄은 이미지를 다시 본다. 같은 스크립트로 고도 차이와 `속력·sin(비행경로각)`의 사다리꼴 적분이 20 s 구간마다 5% 또는 0.3 km 안인지 검사한다. 보잉 부록 A에서 각 열의 정의(기준 타원체, 비행경로각·하향 거리의 정의)를 `transcription.md`에 적는다.
- [ ] **Step 4: 입력값 규칙대로 `saturn_v.json`과 `inputs.md`를 만든다** (아폴로 17호 초안 5.2절).
  - 질량 유량 = 그 단의 주 연소에서 쓴 추진제 / 실제 연소 시간
  - 1단: `F_sl = ṁ g0 Isp_sl(문서 평균)`, `F_vac = F_sl + p0·A_e`(A_e = F-1 노즐 출구 면적 × 5), `isp_vac = F_vac/(ṁ g0)`, `exit_radius = sqrt(A_e/π)`
  - 2·3단: `F_vac = ṁ g0 Isp_vac(문서)`, `isp_sl = 0`
  - 3단 추진제는 3단 점화 때 실린 전부(유도가 끈다), 유량은 1차 연소에서 쓴 양 / 1차 연소 시간
  - 페어링 = 발사 탈출 시스템 4,129 kg + 1·2단 단간부 3,908 kg, 탑재체 = 우주선(SLA·LM·CSM), 계기부는 3단 건조 질량에 넣는다
  - `stage_coast_s` = 두 분리의 (분리 → 다음 점화) 시간의 평균, 각 값과 영향을 적는다
  - 지방 태양시 = 5.55 h + (−80.604133°)/15 = 0.1764 h를 다시 계산해 적는다. 태양 활동 = `spaceweather`의 1972-12-07 Ap와 81일 평균 F10.7
- [ ] **Step 5: `check_inputs.py`.** 질량 합이 2,917,844 kg과 1 kg 안, 단별 연소 시간(추진제/유량)이 문서 연소 시간과 0.1 s 안, 모든 값에 출처 칸이 있음 → `OK` 출력
- [ ] **Step 6: 커밋** `아폴로 17호 기준 자료 판독과 새턴 V 입력값 [skip ci]`

### Task 5: 발사 전 계획의 시간별 상태 기록과 상승 검증 프로그램 (약 1.5시간)

**Files:**
- Modify: `physics/rocket/guidance/planner.hpp`, `physics/rocket/guidance/planner.cpp`
- Create test: `sim/tests/test_planner_states.cpp` (`sim/CMakeLists.txt` 목록에 추가)
- Create: `experiments/validation/ascent_as512/fts_validate_ascent.cpp`, `EXPECTED.md`

**Interfaces:**
- Produces: `PlanConfig::record_states` (bool, 기본 false), `struct StateSample { double t; Vec3 r, v; double mass; int stage; };`, `PlanFlight::states` (`std::vector<StateSample>`). 켜면 시작과 RK4 한 걸음(사건 위치 맞춘 걸음 포함)이 끝날 때마다 한 행을 더하고, 마지막 행은 `(t_end, r_end, v_end)`다.
- Produces: `fts_validate_ascent <saturn_v.json> --out <dir> [--data <dir>]`
  - `product_settings()`와 `baseline_plan_config`를 쓰고, `stage_coast`만 json 값으로 바꾼다
  - 발사 방향: `south=false/true` 둘의 `launch_info`를 구해, 지구 고정 방위각이 `azimuth_ref_deg`에 가까운 쪽 하나만 계획한다
  - `plan_mission` 뒤 `theta_k`, `psi`, `apogee_bias`를 넣은 `fly_plan`을 `record_states=true`로 다시 날린다
  - `<dir>/plan.json`: ok, fail, theta_k_deg, psi_deg, 사건 시각 전부, q_max, t_q_max, mass_end, r_end, v_end, flights, cpu
  - `<dir>/states.csv`: `t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,mass_kg,stage,earth_angle_rad,alt_wgs84_m,mach,q_pa`

- [ ] **Step 1: 실패하는 시험 작성** (`test_planner_states.cpp`, 로켓 B와 400 km 51.6° 목표, `theta_k` 고정 한 비행)
  - `TEST_CASE("plan state record is off by default")`: `states.empty()`
  - `TEST_CASE("state record does not change the flight")`: 켬과 끔의 `r_end`, `v_end`, `t_end`, `mass_end`가 비트 단위로 같음
  - `TEST_CASE("state record spans the flight")`: 첫 행 t = 0, 마지막 행 = (t_end, r_end), t가 줄지 않음, 질량이 늘지 않음
- [ ] **Step 2: 실패 확인** — `cmake --build … --target fts_sim_tests` → 컴파일 오류
- [ ] **Step 3: 구현.** 기록은 `fly_plan`의 걸음 끝에서만 하고 계산에는 손대지 않는다.
- [ ] **Step 4: 통과 확인** — `sim/fts_sim_tests -tse=slow` → 61개 통과, `tests/fts_tests` 61개 통과
- [ ] **Step 5: 검증 프로그램 작성과 시험 계산.** `saturn_v.json`으로 실행한다. 시험 시: (a) 같은 설정의 `plan_mission` 결과 `best.r_end`와 다시 날린 비행의 `r_end`가 비트 단위로 같은지 프로그램이 검사해 `plan.json`에 `replay_identical`로 적는다. (b) 계획이 서지 않으면 값을 바꾸지 않고 `fail` 이유를 기록한다. 실패 이유가 기울이기 각 탐색 범위 끝이면, 탐색 범위만 넓힌 진단 계산 한 번을 따로 표시해 남긴다.
- [ ] **Step 6: `EXPECTED.md` 작성 (계산 결과를 견주기 전).** 사건 시각, 진입 상태, 진입 질량의 예상 차이와 근거(평균 추력, 단일 지름 외형, 바람 없음, 유도 방식 차이)
- [ ] **Step 7: 커밋** (묶음 끝, `[skip ci]` 없음) `발사 전 계획의 상태 기록과 상승 검증 프로그램`, push

---

## 묶음 3: 상승 비교와 종합

### Task 6: 상승 비교, 결과, 종합 (약 1.5시간)

**Files:**
- Create: `experiments/validation/ascent_as512/tools/compare.py`, `tests/test_compare.py`, `RESULTS.md`, `results/`
- Create: `experiments/validation/RESULTS.md` (두 사례 종합)

**Interfaces:**
- Consumes: 작업 4의 CSV와 json, 작업 5의 `plan.json`, `states.csv`
- `compare.py --data data --run <dir> --out results` → `events.csv`(사건별 실제·프로그램·차이), `series.csv`(20 s 격자의 열별 차이), `summary.csv`(구간별 최대·제곱평균), 그림

- [ ] **Step 1: 실패하는 시험 작성** (`test_compare.py`)
  - `test_fischer_altitude_known_point`: Fischer 1960(a = 6,378,166 m, f = 1/298.3) 위도 28.608422°, 경도 −80.604133°, 높이 111.65 m의 지구 고정 좌표를 만들어 되돌리면 높이 111.65 m(1 mm 안)
  - `test_time_mapping`: 프로그램 t = 0 → range time 0.24 s
  - `test_fpa_definitions`: r = (R,0,0), v = (v cos 10°, v sin 10° 방향 성분)에서 비행경로각 10°
- [ ] **Step 2: 실패 확인 → Step 3: 구현** (보잉 부록 A 정의, `transcription.md`에 적은 정의를 그대로 쓴다) **→ Step 4: 통과 확인** `$PY -I -m pytest tests -q`
- [ ] **Step 5: 비교 실행과 `RESULTS.md`.** 기록 일곱 항목, 사건표(마하 1, 최대 동압, 1단 끝, 2단 점화, 페어링, 2단 끝, 3단 점화, 3단 1차 끝), 20 s 격자 차이 그림, 진입 궤도(원지점, 근지점, 경사각)와 진입 질량, 기울이기 각·발사 방향, 기준 자료 오차(±70~±500 m, ±0.4~±1.0 m/s)를 같은 표에, 한계(유도 방식이 달라 물리와 유도의 몫이 섞임)
- [ ] **Step 6: 종합 `experiments/validation/RESULTS.md`.** 영역별로 "어떤 조건에서 얼마나 차이가 났고, 어디까지 믿을 수 있나" 한 문단, 고칠 곳 후보(몫이 큰 순서), 검증하지 않은 것(장기 궤도, 낙하, 6자유도, 다른 로켓), 다음 확장 후보
- [ ] **Step 7: 전체 시험** — `tests/fts_tests`, `sim/fts_sim_tests -tse=slow`, 두 Python 시험 모두 통과
- [ ] **Step 8: 커밋** (`[skip ci]` 없음)과 push
