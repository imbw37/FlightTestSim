# FlightTestSim

지구에서 로켓을 발사해 인공위성을 궤도에 투입하고, 그 위성의 궤도를 계산하는 독립 실행형 가상 시뮬레이션 프로그램입니다.

- 로켓 상승 구간: 6자유도(6DOF)
- 위성 궤도 구간: 최대 5년(위성 수명)
- 3D 그래픽 화면
- 목표: 실제 위성 데이터와의 일치가 아니라, 프로그램 안에서 물리적으로 일관된 시뮬레이션

## 현재 상태

설계 단계입니다. 지구 환경 모델 두 가지가 확정되었습니다.

| 결정 | 내용 | 문서 |
|---|---|---|
| 0001 중력 모델 | EGM2008 36×36차 + 태양·달 인력, 지구 등속 자전 | [docs/decisions/0001-gravity-model.md](docs/decisions/0001-gravity-model.md) |
| 0002 대기 모델 | NRLMSISE-00 (지상~전 고도), 11년 합성 태양주기 | [docs/decisions/0002-atmosphere-model.md](docs/decisions/0002-atmosphere-model.md) |

명령줄 도구(위성만 계산): `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j` 로 빌드합니다.
실행: `./build/tools/fts_orbit tests/data/scenario_1day.json --out out` (`--data <폴더>` 로 데이터 폴더 지정, 기본은 실행 파일 옆 `data/`).
결과는 출력 폴더의 `daily.csv`, `snapshots.csv`, `summary.txt` 에 저장됩니다.

## 폴더

| 폴더 | 내용 |
|---|---|
| `docs/decisions/` | 확정된 설계 결정과 그 근거 |
| `experiments/gravity/` | 중력 모델 결정의 근거가 된 실험 코드와 원자료 |
| `experiments/atmosphere/` | 대기 모델 결정의 근거가 된 실험 코드와 원자료 (NRLMSISE-00 C 원본 포함) |

## 고지

이 저장소에는 미국 정부가 작성한 자료(NRLMSISE-00)가 포함되어 있으며, 이 자료는 저작권 보호 대상이 아닙니다(`experiments/atmosphere/nrlmsise00_c/COPYING.NRLMSISE-00` 참조). 이 저장소는 미국 해군연구소(NRL)의 보증을 받거나 NRL과 관련된 것이 아닙니다.
