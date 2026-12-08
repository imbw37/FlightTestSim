# D3 자세 제어 실험 결과 (결정 0006 판단 자료)

- 작성: 2026-12-08. 명세: `SPEC.md`. 원문 근거: `REFERENCES.md`(R§).
- 기준은 내부 일관성이다. 실제 발사체와의 비교는 하지 않는다. 원문 근거가 없는 선택은 **[가정]**으로 표시하고, 측정한 영향을 아래 "[가정] 목록과 영향"에 적었다.
- 실행:
  ```
  cmake -S . -B build-exp -DCMAKE_BUILD_TYPE=Release -DFTS_BUILD_EXPERIMENTS=ON
  cmake --build build-exp --target d3_control
  build-exp/experiments/rocket/d3_control/d3_control experiments/rocket/d3_control/results --only M1,J1,J2
  ```
  - 인자로 결과 폴더를 준다. 인자가 없으면 빌드 폴더 안의 `results`에 쓴다.
  - `--only`로 단계를 고른다: 시험 `M1 J1 J2 A0 A1 A2 C1 N1`, 결정 단계 `K Q D T G H R`, 비행 `F`(F1·F2와 감도 사례). 단계마다 `summary_<단계>.txt`가 생긴다.
  - 비행은 자식 프로세스로 병렬 실행한다(NRLMSISE-00이 한 스레드 전용이라서). 결정 단계는 4코어에서 단계마다 10–45분 걸린다.
  - 기본 빌드(`FTS_BUILD_EXPERIMENTS=OFF`)는 이 실험을 빌드하지 않는다.
{{BUILD_CHECK}}

## 코드 구성 (계획 3에서 옮길 단위)
| 파일 | 내용 |
|---|---|
| `vehicle.hpp/.cpp` | 결정 0004 제원, 단 배치, 노즐 출구 면적(결정 0005 2.1) |
| `mass_model.hpp/.cpp` | 질량 모델(SPEC 3): 질량, 질량중심, 관성, 연료 질량에 대한 해석적 미분 |
| `aero_dist.hpp/.cpp` | 몸통 길이 방향 분포 공기 힘(SPEC 4). `fts_d2_aero`의 CA, η, C_dn을 그대로 부른다 |
| `eom.hpp/.cpp` | 상태, 가변 질량 회전 방정식(SPEC 2), 사원수, RK4 |
| `world.hpp/.cpp` | 계획 1 `fts_physics`로 만든 환경(세계 시각, 태양·달, 중력 36×36, NRLMSISE-00) |
| `controller.hpp/.cpp` | 짐벌 구동기, 극배치 PID 이득, 분사기 PD |
| `command.hpp/.cpp` | D3 명령 자세(수직 상승, 기울이기, 받음각 0, 관성 속도 방향, 재점화 시험 회전) |
| `flight.hpp/.cpp` | 한 번의 상승(사건, 외란, 지표) |
| `experiment.*`, `flights.*`, `tests_*.cpp`, `d3_main.cpp` | 실험 프로그램(결정값, 병렬 실행, 시험) |

{{BODY}}
