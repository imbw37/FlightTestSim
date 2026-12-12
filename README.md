# FlightTestSim

지구에서 로켓을 발사해 인공위성을 궤도에 투입하고, 그 위성의 궤도를 계산하는 독립 실행형 가상 시뮬레이션 프로그램입니다.

- 로켓 상승 구간: 6자유도(6DOF)
- 위성 궤도 구간: 재진입까지 최대 20년(위성 수명)
- 3D 그래픽 화면
- 목표: 실제 위성 데이터와의 일치가 아니라, 프로그램 안에서 물리적으로 일관된 시뮬레이션

## 현재 상태

계획 1(물리 핵심·위성 궤도 명령줄 도구) 구현이 끝났고, 다음은 계획 2(로켓 기술 결정)입니다. 지구 환경 모델 두 가지가 확정되어 구현되었습니다.

| 결정 | 내용 | 문서 |
|---|---|---|
| 0001 중력 모델 | EGM2008 36×36차 + 태양·달 인력, 지구 등속 자전 | [docs/decisions/0001-gravity-model.md](docs/decisions/0001-gravity-model.md) |
| 0002 대기 모델 | NRLMSISE-00 (지상~전 고도), 11년 합성 태양주기 | [docs/decisions/0002-atmosphere-model.md](docs/decisions/0002-atmosphere-model.md) |

명령줄 도구(위성만 계산): `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j` 로 빌드합니다.
실행: `./build/tools/fts_orbit tests/data/scenario_1day.json --out out` (`--data <폴더>` 로 데이터 폴더 지정, 기본은 실행 파일 옆 `data/`).
결과는 출력 폴더의 `daily.csv`, `snapshots.csv`, `summary.txt` 에 저장됩니다.

## 시연판 받기와 실행 (Windows)

시연판(로켓 발사부터 위성 궤도까지 계산하고 3D로 재생하는 창 프로그램)은 GitHub Actions가 자동으로 빌드합니다. 내려받으려면 GitHub에 로그인해야 합니다.

1. 저장소의 **Actions** 탭에서 `CI` 작업 흐름의 최신 실행을 엽니다. 병합 전에는 브랜치 `claude/demo-prototype`의 실행을 고릅니다.
2. 실행 화면 아래 **Artifacts**에서 `FlightTestSim-demo-windows`를 내려받습니다(`FlightTestSim-demo-windows.zip`).
3. 압축을 풉니다. `FlightTestSim-demo` 폴더에 `FlightTestSim.exe`, `data/`, `README-demo.txt`가 있습니다.
4. `FlightTestSim.exe`를 실행합니다. 서명하지 않은 프로그램이라 SmartScreen 경고가 뜨면 "추가 정보" → "실행"을 누릅니다. 설치나 VC++ 런타임은 필요 없습니다.

Windows판은 CI(빌드 서버)에서 빌드·시험하고, 소프트웨어 OpenGL(Mesa)로 한글 이름 폴더에서 실제로 실행해 화면 5장을 찍어 확인합니다. 다만 실제 그래픽 드라이버와 화면이 있는 PC에서는 아직 실행해 보지 않았습니다. 처음 실행이 그 첫 확인입니다.

화면은 세 가지입니다.

- 설정: 예시 로켓(A 소형 2단, B 중형 3단)과 탑재 질량, 발사장·날짜·시각, 목표 궤도(원궤도·타원, 경사각), 위성 값, 계산 기간(1년·5년·10년·재진입까지(최대 20년))을 정하고 "계산 시작"을 누릅니다.
- 계산 진행: 상승 계산(6DOF)과 궤도 계산의 진행, 남은 시간(최대)을 보여 주고 취소할 수 있습니다. 기본값(A, 500 km, 1년)은 개발용 컴퓨터에서 상승 약 26초, 궤도 약 37초 걸렸습니다.
- 재생: 결과를 3D로 재생합니다(카메라 3종, 배속, 지상 궤적, 비행·궤도 값, 사건 목록, 그래프).

시연판의 한계는 다음과 같습니다.

- 마지막 단의 유도는 시연용 임시 규칙이고(정밀 유도는 D4), 자세 제어 값은 잠정 값입니다. 결과를 검증된 값으로 쓰지 않습니다.
- 목표 범위가 제한됩니다. 로켓·탑재마다 미리 잰 범위 밖의 목표는 "갈 수 없음(추정)"으로 표시되어 시작할 수 없습니다(예: A는 타원 목표 불가). 범위는 북위 35°, 경사각 51.6°에서 잰 값입니다.
- 타원 목표는 원지점만 맞춥니다. 마지막 단은 원지점 고도가 목표에 이르면 꺼지고 다시 점화하지 않으므로 근지점은 조정하지 않으며, 나온 근지점이 목표와 달라도 결과에 그대로 보입니다(재생 화면의 목표 근지점 칸에 "조정 안 함").
- 목표·투입·근지점·원지점 고도는 적도 반지름 6,378.137 km 기준이고, 평균 고도와 상승 중의 고도는 지표(타원체) 기준입니다. 경사각 51.6°에서는 평균 고도가 평균 약 6.6 km 크고, 순간 궤도 요소는 지구 편평 때문에 한 바퀴 동안 몇 km씩 오르내리므로, 목표 500 km에 평균 고도 약 510 km는 정상입니다.

자세한 실행 안내와 사용 허가 고지는 꾸러미 안의 `README-demo.txt`([app/README-demo.txt](app/README-demo.txt))에 있습니다. Linux에서는 `cmake -S . -B build-app -DFTS_BUILD_APP=ON && cmake --build build-app -j` 로 빌드하고 `./build-app/app/FlightTestSim` 으로 실행합니다(`--auto-demo <폴더> [--rocket A|B] [--days N]`: 정해진 입력으로 계산하고 화면 5장을 PNG로 저장한 뒤 끝남).

## 폴더

| 폴더 | 내용 |
|---|---|
| `docs/decisions/` | 확정된 설계 결정과 그 근거 |
| `physics/` | 물리 핵심 라이브러리 `fts_physics` (중력, 대기, 힘 모델, DOP853, 궤도 실행기) |
| `tools/` | 명령줄 도구 `fts_orbit` |
| `tests/` | 자동 시험(doctest)과 시험 자료 |
| `third_party/nrlmsise00/` | NRLMSISE-00 C 원본(수정본) |
| `data/` | 실행에 필요한 자료 (EGM2008 중력 계수) |
| `experiments/gravity/` | 중력 모델 결정의 근거가 된 실험 코드와 원자료 |
| `experiments/atmosphere/` | 대기 모델 결정의 근거가 된 실험 코드와 원자료 (NRLMSISE-00 C 원본 포함) |

## 고지

이 저장소에는 미국 정부가 작성한 자료(NRLMSISE-00)가 포함되어 있으며, 이 자료는 저작권 보호 대상이 아닙니다(`third_party/nrlmsise00/COPYING.NRLMSISE-00` 참조). 이 저장소는 미국 해군연구소(NRL)의 보증을 받거나 NRL과 관련된 것이 아닙니다.
