# 물리 핵심과 위성 궤도 계산 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 그래픽에 의존하지 않는 물리 계산 라이브러리(`fts_physics`)와, '위성만 계산' 모드를 명령줄에서 돌려 최대 20년 궤도 결과를 CSV로 내는 도구(`fts_orbit`)를 만든다.

**Architecture:** C++20 정적 라이브러리 하나에 좌표·시간, 태양·달 위치, 중력(EGM2008), 대기(NRLMSISE-00), 힘 모델, DOP853 적분기, 궤도 실행기를 모듈별 파일로 둔다. 명령줄 도구와 시험은 이 라이브러리만 쓴다. 이후 계획(로켓, 화면)은 같은 라이브러리 위에 쌓는다.

**Tech Stack:** C++20, CMake ≥ 3.24, GCC 13(리눅스)·MSVC 2022(Windows), doctest 2.4.11, nlohmann/json 3.11.3, NRLMSISE-00 C 판(한 줄 수정본)

**Spec:** `docs/superpowers/specs/2026-12-07-flighttestsim-design.md` (승인됨). 물리 수치의 근거는 `docs/decisions/0001-gravity-model.md`, `docs/decisions/0002-atmosphere-model.md`.

## 계획 묶음 (전체 순서)

설계가 서로 독립적인 여러 부분으로 되어 있어 계획을 나눈다. 각 계획이 끝나면 따로 시험할 수 있는 결과물이 나온다.

1. **이 계획:** 물리 핵심 + 위성 궤도 계산(명령줄)
2. 로켓 기술 결정: 공기 힘 추정, 자동 유도, 자세 제어, 예시 로켓. 실험 후 결정 문서로 남기고 사용자 확인을 받는다.
3. 로켓 6DOF 구현과 상승 → 궤도 연결 (명령줄)
4. Windows 화면 프로그램: ImGui·ImPlot·raylib으로 설정, 진행, 재생, 결과
5. 배포: 지구 사진·글꼴 데이터, Windows 묶음, 릴리스

## Global Constraints

- 언어 C++20. 리눅스 GCC 13과 Windows MSVC 2022에서 모두 빌드되어야 한다(POSIX 전용 함수 금지).
- 물리 계산은 모두 SI 단위, `double`, 각도는 라디안. km·도 단위는 JSON·CSV 경계에서만 쓴다.
- 실행 중 네트워크 접근 금지. 데이터는 `data/` 폴더에서만 읽는다.
- 결정성: 난수와 현재 시각을 쓰지 않는다. 같은 입력이면 같은 결과가 비트 단위로 같아야 한다.
- NRLMSISE-00은 내부 정적 변수를 쓰므로 한 스레드에서만 호출한다. 고지 문구는 `README.md`에 이미 있다.
- 상수(정확한 값): GM_earth = 3.986004415e14 m³/s², R_egm = 6378136.3 m, ω = 7.292115e-5 rad/s, WGS84 a = 6378137.0 m, f = 1/298.257223563, GM_sun = 1.32712440018e20, GM_moon = 4.902800066e12, AU = 1.495978707e11 m, P_sun = 4.56e-6 N/m², 황도경사 ε = 23.4392911°, 태양 반지름 6.957e8 m, g0 = 9.80665 m/s².
- 기본값: 중력 차수 36(허용 2~120), DOP853 rtol 1e-13, 재진입 고도 120 km(측지), 최대 기간 7,305일(20년), 스냅숏 간격 600 s, F10.7 최저 70·최고 180, 태양주기 시작 위상 0, Ap 15, 복사압 값 0.013 m²/kg.
- 의존 라이브러리 판 고정: doctest 2.4.11, nlohmann/json 3.11.3. 리눅스에서는 `apt-get install -y doctest-dev nlohmann-json3-dev`로, 없으면 CMake FetchContent로 같은 판을 받는다.
- 코드 식별자는 영어, 문서·명령줄 출력 메시지는 한국어.
- 시험은 doctest 하나의 실행 파일 `fts_tests`. 오래 걸리는 시험은 `TEST_SUITE("slow")`에 넣는다. CTest 이름 `fast`는 `fts_tests -tse=slow`, `slow`는 `fts_tests -ts=slow`.

## Review Focus

1. **극을 지나는 궤도(경사각 90°)와 극 바로 위의 점:** 중력에서 NaN이 나오지 않아야 한다. → Task 4 `pole point is finite and matches finite difference`, Task 8 `polar orbit stays finite`
2. **시작부터 고도 120 km 아래인 입력:** 계산하지 않고 바로 '재진입'으로 끝나거나 입력 오류로 거절되어야 한다. 멈추거나 끝없이 돌면 안 된다. → Task 8 `start below reentry altitude ends immediately`, Task 9 `perigee below 120 km is rejected`
3. **정지궤도 이상의 높은 궤도:** 대기 모델이 50,000 km에서도 유한한 양수를 내고, 1년 계산이 정상적으로 끝나야 한다. → Task 5 `msis at 50000 km is finite and positive`, Task 8 `GEO one year inclination grows`
4. **잘못된 날짜·시각 입력(2월 29일, 13월, 24시 이상):** 어느 항목이 틀렸는지 알려 주는 오류로 거절해야 한다. → Task 2 `invalid dates and hours throw`
5. **지구 그림자 경계(반그림자) 통과:** 힘이 연속이어야 하고 적분기가 멈추듯 느려지면 안 된다. → Task 6 `shadow factor is continuous through penumbra`, Task 8 `eclipse season does not stall integrator`

---

## File Structure

```
CMakeLists.txt                     루트: 프로젝트, C++20, 하위 폴더, CTest
cmake/Dependencies.cmake           doctest, nlohmann_json 찾기/받기
third_party/nrlmsise00/            NRLMSISE-00 C 원본(한 줄 수정본), 고지 파일, CMakeLists.txt
data/gravity/EGM2008_120.gfc       중력 계수 (experiments/gravity에서 복사)
data/gravity/README.md             출처 기록
physics/CMakeLists.txt             정적 라이브러리 fts_physics
physics/include/fts/vec3.hpp       Vec3, State6
physics/include/fts/constants.hpp  상수
physics/include/fts/time_frames.hpp   + physics/src/time_frames.cpp   좌표 변환, 측지 좌표, 달력, 세계 초기 배치
physics/include/fts/ephemeris.hpp     + physics/src/ephemeris.cpp     태양·달 위치, 자전각, 대기용 날짜·세계시
physics/include/fts/gravity.hpp       + physics/src/gravity.cpp       구면조화 중력
physics/include/fts/atmosphere.hpp    + physics/src/atmosphere.cpp    태양주기, NRLMSISE-00 감싸기
physics/include/fts/forces.hpp        + physics/src/forces.cpp        제3체, 태양복사압·그림자, 항력, 궤도 힘 모델
physics/include/fts/elements.hpp      + physics/src/elements.cpp      궤도요소 ↔ 위치·속도
physics/include/fts/dop853.hpp        + physics/src/dop853.cpp        DOP853 적분기
physics/src/dop853_coefficients.hpp   계수 (experiments/gravity/dop853.h에서 옮김)
physics/include/fts/orbit_mission.hpp + physics/src/orbit_mission.cpp 궤도 실행기
physics/include/fts/results_csv.hpp   + physics/src/results_csv.cpp   CSV 쓰기
physics/include/fts/scenario_json.hpp + physics/src/scenario_json.cpp 시나리오 JSON 읽기·검사
tools/fts_orbit.cpp                명령줄 도구
tests/CMakeLists.txt, tests/test_main.cpp, tests/test_<모듈>.cpp, tests/data/
docs/decisions/0003-sun-moon-ephemeris.md
.github/workflows/ci.yml
```

---

### Task 1: 빌드 골격, Vec3, 상수, 시험 틀

**Files:**
- Create: `CMakeLists.txt`, `cmake/Dependencies.cmake`, `physics/CMakeLists.txt`, `physics/include/fts/vec3.hpp`, `physics/include/fts/constants.hpp`, `tests/CMakeLists.txt`, `tests/test_main.cpp`, `tests/test_vec3.cpp`
- Modify: `.gitignore` (`build/` 추가)

**Interfaces:**
- Produces: CMake 대상 `fts_physics`(정적 라이브러리, include 경로 `physics/include`), `fts_tests`, CTest `fast`·`slow`.
- Produces (`fts/vec3.hpp`, namespace `fts`): `struct Vec3 { double x, y, z; };` 연산자 `+ - (단항 -) += -=`, 스칼라 `*`(양쪽)·`/`, 함수 `double dot(Vec3, Vec3)`, `Vec3 cross(Vec3, Vec3)`, `double norm(Vec3)`, `Vec3 normalized(Vec3)`; `struct State6 { Vec3 r, v; };`
- Produces (`fts/constants.hpp`, namespace `fts::c`): `inline constexpr double` 로 Global Constraints의 상수 전부. 이름: `GM_EARTH, R_EGM, OMEGA_EARTH, WGS84_A, WGS84_F, GM_SUN, GM_MOON, AU, P_SUN, OBLIQUITY_RAD, R_SUN, G0, PI, DEG`(= π/180), `DAY = 86400.0`, `SIDEREAL_YEAR_DAYS = 365.256363`.

- [ ] **Step 1: 실패하는 시험 작성** — `tests/test_vec3.cpp`

```cpp
TEST_CASE("vec3 basics") {
  fts::Vec3 a{1, 2, 3}, b{4, 5, 6};
  CHECK(fts::dot(a, b) == 32.0);
  CHECK(fts::cross(a, b).x == -3.0);  CHECK(fts::cross(a, b).y == 6.0);  CHECK(fts::cross(a, b).z == -3.0);
  CHECK(fts::norm(fts::Vec3{3, 4, 0}) == 5.0);
  CHECK((2.0 * a - b).z == 0.0);
}
```

- [ ] **Step 2: 빌드가 실패하는지 확인** — `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j` → `fts/vec3.hpp` 없음 오류
- [ ] **Step 3: CMake 파일, `vec3.hpp`, `constants.hpp`, `test_main.cpp`(`#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN`) 작성.** `Dependencies.cmake`: `find_package(doctest 2.4.11 CONFIG QUIET)`, 없으면 `FetchContent_Declare(doctest GIT_REPOSITORY https://github.com/doctest/doctest GIT_TAG v2.4.11)`. nlohmann_json도 같은 방식(`GIT_TAG v3.11.3`). 리눅스 개발 환경에서는 먼저 `apt-get install -y doctest-dev nlohmann-json3-dev`.
- [ ] **Step 4: 통과 확인** — `cmake --build build -j && ctest --test-dir build -R fast --output-on-failure` → `100% tests passed`
- [ ] **Step 5: 커밋** — `git add -A && git commit -m "build: add CMake skeleton, Vec3, constants and doctest harness"`

---

### Task 2: 시간·좌표계

**Files:**
- Create: `physics/include/fts/time_frames.hpp`, `physics/src/time_frames.cpp`, `tests/test_time_frames.cpp`
- Modify: `docs/superpowers/specs/2026-12-07-flighttestsim-design.md` 5.1절 (아래 Step 3의 λ⊙(0) 식으로 고침)

**Interfaces:**
- Consumes: Task 1의 `Vec3`, `fts::c` 상수
- Produces (namespace `fts`):
  - `struct Geodetic { double lat, lon, h; };` (라디안, 라디안, m. lon은 (−π, π])
  - `Geodetic ecef_to_geodetic(const Vec3& r_ecef);` `Vec3 geodetic_to_ecef(const Geodetic&);`
  - `Vec3 rot_z(const Vec3& v, double angle);` `Vec3 eci_to_ecef(const Vec3& r, double theta);` (= `rot_z(r, -theta)`) `Vec3 ecef_to_eci(const Vec3& r, double theta);`
  - `int day_of_year(int month, int day);` 평년. 틀린 날짜(2월 29일 포함)는 `std::invalid_argument`
  - `double sun_ra_from_ecliptic_lon(double lambda);` = `atan2(cos ε · sin λ, cos λ)`
  - `struct LaunchTime { int month; int day; double local_solar_hour; double site_lon; };` (site_lon 라디안)
  - `struct WorldEpoch { double sun_lon0; double theta0; double moon_days0; };`
  - `WorldEpoch make_world_epoch(const LaunchTime&);` hour가 [0, 24)를 벗어나면 `std::invalid_argument`

- [ ] **Step 1: 실패하는 시험 작성** — `tests/test_time_frames.cpp`
  - `TEST_CASE("geodetic round trip")`: (35°, 127°, 500 km) → ECEF → 측지에서 위치 차이 < 1e-6 m
  - `TEST_CASE("geodetic special points")`: (WGS84_A, 0, 0) → lat 0, h 0 (|h| < 1e-6). 극 (0, 0, a(1−f)) → lat = π/2 (차이 < 1e-12), h 0 (|h| < 1e-6), NaN 없음
  - `TEST_CASE("day of year")`: `day_of_year(3,21) == 80`, `(1,1) == 1`, `(12,31) == 365`
  - `TEST_CASE("invalid dates and hours throw")`: `(2,29)`, `(13,1)`, `(4,31)`은 `CHECK_THROWS_AS(..., std::invalid_argument)`. hour 24.0과 −0.5도 `make_world_epoch`에서 던짐. 메시지에 `"month"`, `"day"`, `"hour"` 중 해당 낱말 포함
  - `TEST_CASE("world epoch")`: `{3,21,12.0,0}` → `sun_lon0 == π/365.25` (차이 < 1e-15), `moon_days0 == 445.0`. `{7,4,9.5,127°}` → θ0과 `sun_ra_from_ecliptic_lon(sun_lon0)`로 거꾸로 구한 발사장 지방 태양시 `((θ0 + lon − α⊙)/2π·24 + 12) mod 24`가 9.5 (차이 < 1e-9)
- [ ] **Step 2: 실패 확인** — `cmake --build build -j` → `fts/time_frames.hpp` 없음
- [ ] **Step 3: 구현.** 측지 변환은 반복식(6회)이고, 높이는 `p·cosφ + (z + e²N sinφ) sinφ − N`으로 계산해 극에서도 안정적이다. `make_world_epoch`의 식은 다음과 같다. UT0 = local_solar_hour − site_lon[도]/15 (시간 단위, 0~24를 벗어나도 그대로 연속값으로 씀).

```
sun_lon0   = 2π · (doy − 80 + UT0/24) / 365.25
theta0     = sun_ra_from_ecliptic_lon(sun_lon0) − site_lon + 2π · (local_solar_hour − 12) / 24
moon_days0 = 365.5 + (doy − 1) + UT0/24        // J2000.0부터의 일수, 가상 연도 2001년
```
  설계 문서 5.1의 λ⊙(0) 식을 위 `sun_lon0` 식(시각 포함)으로 고친다.
- [ ] **Step 4: 통과 확인** — `ctest --test-dir build -R fast --output-on-failure` → 통과
- [ ] **Step 5: 커밋** — `git add -A && git commit -m "feat(physics): add time, frames, geodetic and world epoch"`

---

### Task 3: 태양·달 위치 (결정 0003)

**Files:**
- Create: `docs/decisions/0003-sun-moon-ephemeris.md`, `physics/include/fts/ephemeris.hpp`, `physics/src/ephemeris.cpp`, `tests/test_ephemeris.cpp`
- Modify: `docs/decisions/0001-gravity-model.md` 4절 첫 항목("정밀도")에 "결정 0003에서 정함" 추가, 설계 문서 5.1절 달 초기 위치 줄에 "결정 0003" 연결

**결정 내용 (0003 문서에 그대로 적는다):**
- 태양: 황도 위 원궤도(결정 0001 실험과 같음). λ⊙(t) = sun_lon0 + 2π·t / (365.256363 일). 거리 1 AU.
- 달: J2000 평균궤도요소를 쓴 타원이고, 승교점 역행과 근지점 순행을 넣는다. d = moon_days0 + t/86400일 때 L = 218.3165° + 13.17639648°·d, Ω = 125.0446° − 0.05295376°·d, ϖ = 83.3532° + 0.11140353°·d, a = 384,748 km, e = 0.0549, 황도 기준 경사 i = 5.145°. 평균근점이각 M = L − ϖ, 근지점 인수 ω = ϖ − Ω. 케플러 방정식을 풀고 황도 → 적도는 ε으로 돌린다. 가상 연도는 2001년으로 고정한다(달 위상이 날짜만으로 정해짐).
- 이유: 20년 계산은 달 궤도면의 18.6년 세차 주기를 거의 다 덮으므로, 원궤도 달로는 GEO·HEO의 장기 변화(GEO 경사각 증가율이 연 0.75~0.95° 사이에서 변함)를 재현하지 못한다. 계산 비용은 무시할 수준이고 외부 자료가 필요 없다.
- 검증하지 않은 것: 실제 달 위치와의 일치(내부 일관성 기준이라 필요 없음).

**Interfaces:**
- Consumes: `WorldEpoch`, `sun_ra_from_ecliptic_lon`, 상수
- Produces (namespace `fts`): `class Ephemeris { public: explicit Ephemeris(const WorldEpoch&); double sun_ecliptic_lon(double t) const; Vec3 sun_position(double t) const; Vec3 moon_position(double t) const; double earth_rotation_angle(double t) const; double day_of_year(double t) const; double greenwich_solar_seconds(double t) const; const WorldEpoch& epoch() const; };`
  - `earth_rotation_angle` = θ0 + ω·t
  - `day_of_year` = 결정 0002 2.4 식 (79 + λ⊙/2π·365.25, 365.25로 나눈 나머지 + 1, 연속값)
  - `greenwich_solar_seconds` = ((θ − α⊙)/2π + 0.5)의 소수부 × 86400

- [ ] **Step 1: 실패하는 시험 작성** — `tests/test_ephemeris.cpp`
  - `TEST_CASE("sun position")`: 모든 t에서 |sun| = AU (상대 1e-12). sun_lon0 = 0, t = 0이면 방향 (1, 0, 0)
  - `TEST_CASE("epoch consistency")`: `make_world_epoch({3,21,12.0,0})`로 만든 Ephemeris에서 `day_of_year(0) == 80.5` (차이 < 1e-9), `greenwich_solar_seconds(0) == 43200` (차이 < 1e-6)
  - `TEST_CASE("moon orbit shape")`: 1년을 1시간 간격으로 훑어 거리가 [363,500, 406,000] km 안이고, 황도 위도의 최댓값이 [5.10°, 5.15°]
  - `TEST_CASE("moon sidereal period")`: 황경 λ(t)와 λ(t + 27.321661일)의 차이 < 1.5°
- [ ] **Step 2: 실패 확인** — 빌드 오류(`fts/ephemeris.hpp` 없음)
- [ ] **Step 3: 결정 문서 0003 작성, `Ephemeris` 구현, 0001·설계 문서 연결 수정.** 케플러 방정식은 뉴턴 반복으로 |ΔE| < 1e-15까지 푼다.
- [ ] **Step 4: 통과 확인** — `ctest --test-dir build -R fast --output-on-failure`
- [ ] **Step 5: 커밋** — `git add -A && git commit -m "feat(physics): add Sun/Moon ephemeris (decision 0003)"`

---

### Task 4: 중력장

**Files:**
- Create: `data/gravity/EGM2008_120.gfc` (`experiments/gravity/EGM2008_120.gfc` 복사), `data/gravity/README.md`, `physics/include/fts/gravity.hpp`, `physics/src/gravity.cpp`, `tests/test_gravity.cpp`

**Interfaces:**
- Consumes: `Vec3`, 상수
- Produces (namespace `fts`): `class GravityField { public: static GravityField load_gfc(const std::string& path, int nmax); static GravityField parse_gfc(std::istream&, int nmax); int max_degree() const; Vec3 accel_ecef(const Vec3& r_ecef, int degree) const; double potential(const Vec3& r_ecef, int degree) const; };` GM = `c::GM_EARTH`, R = `c::R_EGM`. `degree`가 2~`max_degree()`를 벗어나면 `std::invalid_argument`. 파일 형식은 `gfc n m C S sigmaC sigmaS` 줄이고, `d` 지수 표기(`1.0d0`)도 읽는다. n=0, n=1 항이 없으면 0으로 본다.
- 알고리즘(서명과 시험만으로는 정해지지 않으므로 지정): Montenbruck & Gill 『Satellite Orbits』 3.2.4절의 Cunningham V/W 재귀(직교 좌표, 극 특이점 없음). 읽을 때 정규화 계수를 비정규화로 바꾸고, 변환 계수 √((2−δ₀ₘ)(2n+1)(n−m)!/(n+m)!)는 `long double`과 `std::lgamma`로 계산한다. 최대 120차까지만 지원한다.

- [ ] **Step 1: 실패하는 시험 작성** — `tests/test_gravity.cpp`. 기준값은 검증된 실험 코드(`experiments/gravity/gravlib.h`)에서 뽑았다.

```cpp
// N=120, r=(-2.1e6, 5.3e6, 3.7e6) → (2.66437016947825, -6.7249213131241889, -4.7082046065951131), 성분별 |차이| < 1e-10
// N=36,  r=(4.0e6, 3.5e6, 3.9e6)  → (-5.558718693324928, -4.8641073133973123, -5.4361927661544938), |차이| < 1e-10
// N=2,   r=(4126882.2, -5502509.6, 0) → (-5.0623198744544675, 6.7498876873006717, -3.4555905099876634e-08), |차이| < 1e-12
```
  - `TEST_CASE("J2 only matches analytic")`: `parse_gfc`로 C00 = 1, C20 = −0.484165143790815e-3만 있는 장. 결정 0001 실험의 해석식(`prop.c`의 J2 식)과 상대오차 < 1e-14
  - `TEST_CASE("gradient of potential")`: N = 120, r = (−2.1e6, 5.3e6, 3.7e6)에서 간격 0.5 m 중앙차분이 가속도와 차이 < 1e-7 m/s² (결정 0001 시험 2)
  - `TEST_CASE("pole point is finite and matches finite difference")`: r = (0, 0, 7.0e6), N = 120. 모든 성분 유한, 중앙차분과 차이 < 1e-7
  - `TEST_CASE("degree out of range throws")`: degree 1, 121
- [ ] **Step 2: 실패 확인** — 빌드 오류
- [ ] **Step 3: 구현과 데이터 복사.** `data/gravity/README.md`에 출처(brahe 1.10.0 휠에서 추출, 공식 파일로 교체 예정, Task 11)와 GM·R 값을 적는다. CMake에서 시험 실행 시 데이터 경로를 `FTS_DATA_DIR` 정의로 넘긴다.
- [ ] **Step 4: 통과 확인** — `ctest --test-dir build -R fast --output-on-failure`
- [ ] **Step 5: 커밋** — `git add -A && git commit -m "feat(physics): add EGM2008 spherical-harmonic gravity"`

---

### Task 5: 대기

**Files:**
- Create: `third_party/nrlmsise00/` (`experiments/atmosphere/nrlmsise00_c/`의 6개 파일 복사, `CMakeLists.txt` 추가: C 정적 라이브러리 `nrlmsise00`), `physics/include/fts/atmosphere.hpp`, `physics/src/atmosphere.cpp`, `tests/test_atmosphere.cpp`, `tests/data/nrlmsise00_reference.txt`

**Interfaces:**
- Consumes: `Geodetic`, `ecef_to_geodetic`, `eci_to_ecef`, `Ephemeris`
- Produces (namespace `fts`):
  - `struct SolarCycle { double f_min = 70, f_max = 180, phase0 = 0, ap = 15; double f107(double t) const; };` 식은 결정 0002 2.3(주기 11 × 365.25일, r = 4/11, sin²/cos²)
  - `struct AtmosphereState { double rho, temperature, pressure, sound_speed; };`
  - `AtmosphereState msis(const Geodetic& g, double doy, double ut_seconds, double f107, double ap);` gtd7d, 스위치는 결정 0002 2.1. lst = ut/3600 + 경도[도]/15 (24로 나눈 나머지), 경도는 [0, 360)으로 넘김, 압력·음속은 결정 0002 2.2
  - `struct MsisInputs { double doy, ut_seconds, lst_hours; Geodetic g; };`
  - `class Atmosphere { public: Atmosphere(const Ephemeris&, const SolarCycle&); MsisInputs inputs(double t, const Vec3& r_eci) const; AtmosphereState at(double t, const Vec3& r_eci) const; };` (스레드 하나에서만 호출. 헤더 주석에 명시)

- [ ] **Step 1: 실패하는 시험 작성** — `tests/test_atmosphere.cpp`
  - `TEST_CASE("official NRLMSISE-00 test output")`: `nrlmsise-00_test.c`의 17개 입력을 그대로 옮겨 gtd7d를 부르고, `DOCUMENTATION` 7절의 187개 값(파일 `tests/data/nrlmsise00_reference.txt`로 옮김)과 상대오차 < 1e-6
  - `TEST_CASE("sea level")`: `msis({45°, 0, 0}, 80, 43200, 150, 4)` → rho 1.2360 (차이 < 1e-4), temperature 283.865 (차이 < 0.01)
  - `TEST_CASE("solar activity ratio at 400 km")`: 같은 조건에서 고도 400 km, F10.7 250과 70의 밀도 비가 13.802 (차이 < 0.01)
  - `TEST_CASE("msis at 50000 km is finite and positive")`: F10.7 150, Ap 15에서 rho = 4.048e-19 (상대 < 1e-3)
  - `TEST_CASE("day of year is continuous")`: 400 km, doy 1부터 365까지 0.001일 간격으로 이웃 밀도의 상대 변화 최댓값 < 1e-5
  - `TEST_SUITE("slow") TEST_CASE("altitude continuity")`: 0~1,000 km를 1 m 간격으로 |Δln ρ|를 본다. 72.5 km와 123.435 km 근처 ±2 m 안은 < 1e-2, 그 밖은 < 2e-4
  - `TEST_CASE("solar cycle shape")`: phase0 = 0일 때 f107(0) = 70, f107(4년) = 180, f107(11년) = 70. phase0 = 4/11이면 f107(0) = 180. 하루 간격 차이 < 0.2
  - `TEST_CASE("inputs follow the world")`: `make_world_epoch({3,21,12.0,0})`, 그리니치 적도 위 400 km 점, t = 0 → doy 80.5, ut 43200, lst 12.0 (각 차이 < 1e-6)
- [ ] **Step 2: 실패 확인** — 빌드 오류
- [ ] **Step 3: 파일 복사, CMake(C 언어 활성화), 감싸기 구현**
- [ ] **Step 4: 통과 확인** — `ctest --test-dir build -R fast --output-on-failure`, 그다음 `./build/tests/fts_tests -ts=slow -tc="altitude continuity"`
- [ ] **Step 5: 커밋** — `git add -A && git commit -m "feat(physics): add NRLMSISE-00 atmosphere and synthetic solar cycle"`

---

### Task 6: 힘 모델

**Files:**
- Create: `physics/include/fts/forces.hpp`, `physics/src/forces.cpp`, `tests/test_forces.cpp`

**Interfaces:**
- Consumes: `GravityField`, `Ephemeris`, `Atmosphere`, `eci_to_ecef`, `ecef_to_eci`
- Produces (namespace `fts`):
  - `struct SatelliteParams { double drag_bc; double srp_bc; };` (m²/kg, 각각 항력계수 × 단면적 ÷ 질량, 복사압 계수 × 단면적 ÷ 질량)
  - `Vec3 third_body_accel(const Vec3& r, const Vec3& r_body, double gm);` (간접항 포함)
  - `double shadow_factor(const Vec3& r_sat, const Vec3& r_sun);` 원뿔형 그림자. θs = asin(R_SUN/|r_sun − r|), θe = asin(WGS84_A/|r|), θ = −r와 (r_sun − r) 사이 각. θ ≥ θe + θs이면 1, θ ≤ θe − θs이면 0, 그 사이는 (θ − (θe − θs)) / (2θs)
  - `Vec3 srp_accel(const Vec3& r_sat, const Vec3& r_sun, double srp_bc);` = −P_SUN·srp_bc·(AU/|d|)²·d̂·ν, d = r_sun − r_sat
  - `Vec3 drag_accel(const Vec3& r, const Vec3& v, double rho, double drag_bc);` v_rel = v − ω ẑ × r, a = −½ρ·drag_bc·|v_rel|·v_rel
  - `struct OrbitForceModel { const GravityField* gravity; int degree; const Ephemeris* eph; const Atmosphere* atm; SatelliteParams sat; bool third_body = true, srp = true, drag = true; Vec3 accel(double t, const State6& s) const; };` (중력은 지구 고정 좌표계로 돌려 계산한 뒤 되돌린다)

- [ ] **Step 1: 실패하는 시험 작성** — `tests/test_forces.cpp`
  - `TEST_CASE("third body tidal")`: r = (6778137, 0, 0), 달 (3.844e8, 0, 0) → x 성분 = GM_MOON·(1/(d−r)² − 1/d²) (상대 1e-12), 크기는 1.17e-6의 2% 안
  - `TEST_CASE("shadow factor limits")`: 태양 (+AU, 0, 0). 위성 (−7e6, 0, 0) → 0, (+7e6, 0, 0) → 1
  - `TEST_CASE("shadow factor is continuous through penumbra")`: 위성 (−7e6, y, 0), y = 6.2e6~7.0e6을 1 m 간격으로 → ν가 줄지 않고, 이웃 값 차이 < 1e-3. 0과 1 사이 값이 적어도 하나 있음
  - `TEST_CASE("srp magnitude")`: 위성 (7e6, 0, 0), 태양 (AU, 0, 0), srp_bc 0.013 → |a| = 4.56e-6·0.013·(AU/(AU − 7e6))² (상대 1e-12), 방향 −x
  - `TEST_CASE("drag uses rotating atmosphere")`: r = (7e6, 0, 0), v = (0, 7500, 0), rho 1e-12, bc 0.022 → a_y = −0.5·1e-12·0.022·v_rel²(v_rel = 7500 − ω·7e6) (상대 1e-12)
  - `TEST_CASE("force model gravity only")`: 다른 힘을 끄면 `accel`이 `ecef_to_eci(gravity.accel_ecef(eci_to_ecef(r, θ), 36), θ)`와 같음
- [ ] **Step 2: 실패 확인** — 빌드 오류
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — `ctest --test-dir build -R fast --output-on-failure`
- [ ] **Step 5: 커밋** — `git add -A && git commit -m "feat(physics): add third-body, SRP with conical shadow, drag and force model"`

---

### Task 7: 궤도요소 변환과 DOP853

**Files:**
- Create: `physics/include/fts/elements.hpp`, `physics/src/elements.cpp`, `physics/include/fts/dop853.hpp`, `physics/src/dop853.cpp`, `physics/src/dop853_coefficients.hpp` (`experiments/gravity/dop853.h` 값을 `constexpr` 배열로 옮김), `tests/test_elements.cpp`, `tests/test_dop853.cpp`

**Interfaces:**
- Consumes: `Vec3`, `State6`, `GravityField`(Jacobi 시험)
- Produces (namespace `fts`):
  - `struct Elements { double a, e, i, raan, argp, mean_anomaly; };` `Elements rv_to_elements(const State6&, double gm);` `State6 elements_to_rv(const Elements&, double gm);` (타원만, e < 1)
  - `using Deriv = std::function<void(double t, const double* y, double* dy)>;` `using StepCallback = std::function<bool(double t, const double* y)>;` (false를 돌려주면 멈춤)
  - `struct Dop853Stats { long accepted = 0, rejected = 0, evaluations = 0; bool stopped = false; };`
  - `double dop853_integrate(const Deriv& f, double t0, double* y, double t1, double rtol, double& h, const StepCallback& cb, Dop853Stats& stats);` y는 6개 값이고 제자리에서 바뀐다. 반환값은 도달한 시각이다. h는 다음 호출로 이어 쓴다.
  - 오차 척도와 간격 조절은 실험(`experiments/gravity/prop5.c`의 `dop853`)과 같다: 위치는 rtol·|r|, 속도는 rtol·|v|, SAFETY 0.9, 최소 0.2배, 최대 10배, 지수 −1/8, 거절 직후에는 키우지 않음.

- [ ] **Step 1: 실패하는 시험 작성**
  - `TEST_CASE("elements round trip")`: a = 7000 km, e = 0.1, i = 0.9, raan = 0.3, argp = 0.5, M = 1.0 → rv → 요소, 각 차이 < 1e-10
  - `TEST_CASE("kepler orbit accuracy")` (결정 0001 시험 3): 같은 요소(M = 0), 점질량, 10일, rtol 1e-13 → 해석해와 위치 차이 < 0.1 m
  - `TEST_CASE("jacobi integral 10 days")`: 회전하는 36×36 장만, 300 km, e = 0.001, i = 51.6°, 10일, rtol 1e-13. H = ½|v|² − U − ω(x·v_y − y·v_x)의 변화를 δa = 2a²·δH/GM으로 바꿔 |δa| < 0.005 m
  - `TEST_SUITE("slow") TEST_CASE("jacobi integral 20 years")`: 같은 조건 7,305일 → |δa| < 3 m (결정 0001 시험 4)
  - `TEST_CASE("callback stops integration")`: t > 100 s에서 false를 돌려주면 `stats.stopped == true`, 반환 시각은 100보다 크고 100 + h보다 작음
- [ ] **Step 2: 실패 확인** — 빌드 오류
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — 빠른 시험, 그리고 `./build/tests/fts_tests -ts=slow -tc="jacobi integral 20 years"` (약 6분. 5년 실측 85 s × 4)
- [ ] **Step 5: 커밋** — `git add -A && git commit -m "feat(physics): add orbital elements and DOP853 integrator"`

---

### Task 8: 궤도 실행기

**Files:**
- Create: `physics/include/fts/orbit_mission.hpp`, `physics/src/orbit_mission.cpp`, `tests/test_orbit_mission.cpp`

**Interfaces:**
- Consumes: Task 2~7 전부
- Produces (namespace `fts`):
  - `struct OrbitScenario { State6 initial; WorldEpoch epoch; SatelliteParams sat; SolarCycle solar; int gravity_degree = 36; double rtol = 1e-13; double max_days = 7305; double snapshot_interval = 600; double reentry_altitude = 120e3; };` (`initial`은 관성 좌표계)
  - `struct Snapshot { double t; State6 s; };`
  - `struct DailyMean { int day; double mean_alt_km, perigee_alt_km, apogee_alt_km, a_km, e, i_deg, raan_deg, f107; };` (근지점·원지점 고도 = a(1∓e) − WGS84_A. raan은 끊기지 않게 이어 붙인 값. 평균은 적분 간격으로 가중)
  - `struct OrbitResult { std::vector<Snapshot> snapshots; std::vector<DailyMean> daily; bool reentered = false; double end_time = 0; Dop853Stats stats; };`
  - `using Progress = std::function<void(double fraction, double t)>;`
  - `OrbitResult run_orbit(const OrbitScenario&, const GravityField&, const Progress& progress = {});` 시나리오 값이 범위를 벗어나면 `std::invalid_argument`: degree 2~120, rtol 1e-15~1e-6, max_days (0, 7305], bc ≥ 0, snapshot_interval > 0
- 동작:
  - 시작 측지 고도가 재진입 고도보다 낮으면 적분하지 않고 `reentered = true`, `end_time = 0`, 스냅숏 1개로 끝낸다.
  - snapshot_interval 경계마다 `dop853_integrate`를 이어 부르고 h를 넘겨준다. t = 0과 각 경계에서 스냅숏을 남긴다.
  - 받아들인 걸음마다 측지 고도를 보고, 120 km 아래면 멈춘다. 그 시각을 `end_time`으로 하고 마지막 스냅숏을 남긴다.
  - 하루가 끝날 때마다 `DailyMean`을 하나 낸다. 마지막의 덜 찬 날도 낸다.
  - `progress`는 경계마다 t/(max_days·86400)으로 부른다.

- [ ] **Step 1: 실패하는 시험 작성** — 공통 조건은 결정 0002 실험과 같다: e = 0.0005, i = 51.6°, raan = 0.3, argp = 0.2, M = 0, epoch = {2.5, 0, 445.0}, drag_bc 0.022, srp_bc 0.013.
  - `TEST_CASE("snapshot and daily counts")`: 700 km, max_days 1 → 스냅숏 145개, 일평균 1행
  - `TEST_CASE("deterministic")`: 같은 시나리오(700 km, 1일)를 두 번 → 스냅숏이 비트 단위로 같음
  - `TEST_CASE("400 km at solar maximum reenters")`: phase0 = 4/11, max_days 400 → `reentered`, end_time/86400이 [88.0, 97.5] (실험값 92.7일의 ±5%)
  - `TEST_SUITE("slow") TEST_CASE("600 km lifetime from solar minimum")`: phase0 = 0, 7,305일 → 재진입, end_time/86400이 [4839, 5138] (실험값 4,988.7일의 ±3%)
  - `TEST_CASE("polar orbit stays finite")`: 700 km, i = 90°, 1일 → 모든 스냅숏 값이 유한
  - `TEST_CASE("start below reentry altitude ends immediately")`: 100 km 원궤도 → `reentered`, end_time 0, 스냅숏 1개
  - `TEST_CASE("GEO one year inclination grows")`: a = 42,164,170 m, e = 0.0002, i = 0.05°, epoch = `make_world_epoch({3,21,12.0,0})`, 365일 → 마지막 일평균 i_deg가 [0.6, 1.1], NaN 없음
  - `TEST_CASE("eclipse season does not stall integrator")`: 같은 GEO, 3일(춘분 근처라 매일 지구 그림자 통과) → `stats.rejected < stats.accepted / 10`
  - `TEST_SUITE("slow") TEST_CASE("GEO longitude librates")` (결정 0001 시험 5): 같은 GEO를 지구 고정 경도 0°에서 시작(초기 위치 = `ecef_to_eci((a, 0, 0), θ0)`, 속도는 원궤도 속도), 3년. 스냅숏에서 지구 고정 경도를 구하면 최댓값이 100°를 넘고, 그 뒤에 40° 아래로 돌아오는 값이 있다(결정 0001 3.2: 범위 −0.4°~141°, 주기 약 3년)
  - `TEST_CASE("invalid scenario throws")`: degree 1, rtol 1e-3, max_days 0, drag_bc −1 각각 `std::invalid_argument`
- [ ] **Step 2: 실패 확인** — 빌드 오류
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — 빠른 시험(1분 안팎), 그리고 `./build/tests/fts_tests -ts=slow -tc="600 km lifetime from solar minimum"` (약 8~10분)
- [ ] **Step 5: 커밋** — `git add -A && git commit -m "feat(physics): add orbit mission runner with reentry, snapshots and daily means"`

---

### Task 9: 시나리오 JSON, CSV, 명령줄 도구

**Files:**
- Create: `physics/include/fts/scenario_json.hpp`, `physics/src/scenario_json.cpp`, `physics/include/fts/results_csv.hpp`, `physics/src/results_csv.cpp`, `tools/CMakeLists.txt`, `tools/fts_orbit.cpp`, `tests/test_scenario_json.cpp`, `tests/test_results_csv.cpp`, `tests/data/scenario_1day.json` (예시 시나리오에서 `max_days`만 1), `tests/check_cli_output.cmake`
- Modify: 루트 `CMakeLists.txt` (`tools` 추가, 빌드 후 `data/`를 실행 파일 옆으로 복사), `README.md` ('현재 상태'에 명령줄 도구 사용법 3줄)

**Interfaces:**
- Consumes: `OrbitScenario`, `run_orbit`, `make_world_epoch`, `elements_to_rv`
- Produces (namespace `fts`):
  - `OrbitScenario scenario_from_json(const nlohmann::json&);` `nlohmann::json example_scenario_json();` 형식은 아래와 같다. 위성만 계산 모드라 발사장 경도는 0이다.

```json
{"mode":"satellite_only",
 "start":{"month":3,"day":21,"local_solar_hour":12.0},
 "orbit":{"perigee_alt_km":600,"apogee_alt_km":600,"inclination_deg":51.6,"raan_deg":0,"argp_deg":0,"mean_anomaly_deg":0},
 "satellite":{"drag_bc_m2_per_kg":0.022,"srp_bc_m2_per_kg":0.013},
 "environment":{"f107_min":70,"f107_max":180,"solar_phase0":0.0,"ap":15},
 "numerics":{"gravity_degree":36,"rtol":1e-13,"max_days":7305}}
```
  - 고도는 WGS84_A 기준이고, a = WGS84_A + (근지점 + 원지점)/2, e = (원지점 − 근지점)/(2a)로 바꾼다.
  - 검사(`std::invalid_argument`, 메시지에 JSON 항목 이름 포함): 원지점 < 근지점, 근지점 < 120 km, 경사각이 [0, 180] 밖, 날짜·시각 오류(Task 2), bc < 0, 빠진 필수 항목. `numerics`와 `environment`는 빠져도 기본값을 쓴다.
  - `void write_daily_csv(const std::vector<DailyMean>&, std::ostream&);` 머리줄 `day,mean_alt_km,perigee_alt_km,apogee_alt_km,a_km,e,i_deg,raan_deg,f107`
  - `void write_snapshots_csv(const std::vector<Snapshot>&, std::ostream&);` 머리줄 `t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps`. 숫자는 `%.17g`
- 명령줄: `fts_orbit <scenario.json> --out <폴더> [--data <폴더>]`. `--data`가 없으면 실행 파일 옆 `data/`를 쓴다. `daily.csv`, `snapshots.csv`, `summary.txt`를 쓴다. `summary.txt`에는 재진입 여부, 종료 일수, 계산 시간(초), 힘 계산 횟수를 한국어로 한 줄씩 적는다. 진행률은 1%마다 표준 출력에 낸다. 오류는 표준 오류에 한국어로 내고 종료 코드 1.

- [ ] **Step 1: 실패하는 시험 작성**
  - `TEST_CASE("example scenario parses")`: `scenario_from_json(example_scenario_json())`가 600 km 원궤도(|r| − WGS84_A가 600 km ± 1 m), degree 36, rtol 1e-13
  - `TEST_CASE("perigee below 120 km is rejected")`: 근지점 100 → 던짐, 메시지에 `"perigee_alt_km"`
  - `TEST_CASE("invalid scenario fields are named")`: 원지점 < 근지점(`"apogee_alt_km"`), 경사각 200(`"inclination_deg"`), 2월 29일(`"day"`), drag_bc −1(`"drag_bc_m2_per_kg"`)
  - `TEST_CASE("csv headers")`: 두 함수의 첫 줄이 위 머리줄과 정확히 같음
  - CTest `cli_smoke`: `fts_orbit tests/data/scenario_1day.json --out <빌드폴더>/cli_out` 실행 → 종료 코드 0, `daily.csv` 2줄, `snapshots.csv` 146줄 (`cmake -P`로 줄 수를 세는 작은 스크립트 `tests/check_cli_output.cmake`). `fast` 라벨에 넣는다.
- [ ] **Step 2: 실패 확인** — 빌드 오류
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — `ctest --test-dir build -R "fast|cli_smoke" --output-on-failure`, 그리고 손으로 `./build/tools/fts_orbit tests/data/scenario_1day.json --out /tmp/fts_out && cat /tmp/fts_out/summary.txt`
- [ ] **Step 5: 커밋** — `git add -A && git commit -m "feat: add scenario JSON, CSV output and fts_orbit command-line tool"`

---

### Task 10: 자동 빌드·시험 (GitHub Actions)

> 설계 문서 7.5에 따라 **시작 전에 사용자가 이 파일 추가를 허락했는지 확인**한다. 허락이 없으면 이 Task는 건너뛰고 보고한다.

**Files:**
- Create: `.github/workflows/ci.yml`

**내용:**
- 실행 조건: `push`와 `pull_request`
- `linux` 작업: `ubuntu-24.04`, `apt-get install -y doctest-dev nlohmann-json3-dev`, Release 구성·빌드, `ctest -R "fast|cli_smoke" --output-on-failure`
- `windows` 작업: `windows-2022`, `cmake -S . -B build -G "Visual Studio 17 2022"`(의존 라이브러리는 FetchContent로 받음), `cmake --build build --config Release`, `ctest --test-dir build -C Release -R "fast|cli_smoke" --output-on-failure`
- 느린 시험은 자동으로 돌리지 않는다.

- [ ] **Step 1: `ci.yml` 작성**
- [ ] **Step 2: 로컬에서 같은 명령으로 리눅스 단계를 재현해 통과 확인** — `rm -rf build && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j && ctest --test-dir build -R "fast|cli_smoke"`
- [ ] **Step 3: 커밋·푸시 후 GitHub에서 두 작업이 모두 초록인지 확인** — `gh api repos/imbw37/FlightTestSim/actions/runs --jq '.workflow_runs[0] | .status + " " + (.conclusion // "")'` → `completed success`. Windows에서 실패하면 원인(MSVC 전용 오류 등)을 고치고 다시 푸시한다.

---

### Task 11: EGM2008 공식 계수로 교체 (사용자 도움 필요)

> 이 환경에서는 NGA(`earth-info.nga.mil`)와 ICGEM 접속이 막혀 있다(2026-12-07 확인). **먼저 사용자에게 다음 중 하나를 요청하고 기다린다:** (가) 환경 설정에서 해당 주소 접속 허용, (나) 공식 EGM2008 tide-free 계수 파일을 직접 받아 저장소에 올려 주기.

**Files:**
- Modify: `data/gravity/EGM2008_120.gfc`(차이가 있을 때만), `data/gravity/README.md`, `docs/decisions/0001-gravity-model.md` 7절 마지막 줄

- [ ] **Step 1: 공식 파일 확보** (위 (가) 또는 (나))
- [ ] **Step 2: 비교 스크립트 실행** — 공식 파일의 n ≤ 120 계수 7,379쌍과 현재 파일을 비교해 C̄·S̄의 상대 차이 최댓값을 출력한다. 기준: < 1e-14
- [ ] **Step 3: 같으면 출처만 고침. 다르면 공식 값으로 바꾸고 Task 4 시험의 기준값을 다시 계산한 뒤, 무엇이 달랐는지 사용자에게 보고**
- [ ] **Step 4: 전체 빠른 시험 통과 확인 후 커밋** — `git commit -am "data: verify EGM2008 coefficients against official source"`
