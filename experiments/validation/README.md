# 실측 자료 비교 검증

설계: `docs/superpowers/specs/2026-12-20-real-data-validation-design.md`
계획: `docs/superpowers/plans/2026-12-20-real-data-validation.md`

| 사례 | 폴더 | 기준 자료 |
|---|---|---|
| 1. 궤도 단기 | `orbit_lageos/` | LAGEOS-1 ILRS 통합 정밀 궤도 7일 |
| 4. 상승 | `ascent_as512/` | 아폴로 17호(새턴 V AS-512) 비행 후 궤적·비행 평가 보고서 |

## 준비

빌드 (검증 프로그램은 `FTS_BUILD_EXPERIMENTS`에서만 만들어진다):

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFTS_BUILD_EXPERIMENTS=ON -DFTS_BUILD_APP=ON
cmake --build build -j4
```

Python 도구 (판을 고정한 목록):

```bash
python3 -m venv valenv
valenv/bin/pip install -r experiments/validation/requirements.txt
```

내려받은 자료는 저장소에 넣지 않는다. 신뢰하지 않는 자료이므로 따로 폴더에 두고, 읽는 Python은 `-I`로 실행한다.

## 내려받는 자료

| 자료 | 주소 | 받은 날 | sha256 |
|---|---|---|---|
| LAGEOS-1 정밀 궤도 2020-11-22~28 | https://peanpod.s3.ap-southeast-2.amazonaws.com/aux/products/ilrsa.orb.lageos1.201128.v70.sp3.gz | 2026-12-20 | `1f4834fef7c1919c622f4c8e70e62d0ef72be6f9988d9ca2c2b00b941d75768a` |
| The LAGEOS System (NTRS 19760006091) | https://ntrs.nasa.gov/api/citations/19760006091/downloads/19760006091.pdf | 2026-12-20 | `bfefedbc2e2dcee11a2b7290590215043a8db5553c6c3511fa86d71295496b0f` |
| Rubincam, On the secular decrease in the semimajor axis of Lageos's orbit (NTRS 19800022920) | https://ntrs.nasa.gov/api/citations/19800022920/downloads/19800022920.pdf | 2026-12-20 | `2c37324009437e0d38c2baf19ac68d32beab57068ed7836e28b1c9bc069b171d` |

정밀 궤도 파일은 ILRS 공식 사이트가 아니라 공개 S3 저장소의 사본이다. 머리말: `#cV2020 11 22 ... 5040 SLR SLR08 FIT COMB`, 시간 기준 UTC, 기준 좌표계 SLRF2008, 위치 km, 속도 dm/s.
