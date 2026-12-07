# 중력 모델 결정 실험 (결정 0001의 근거)

일회성 실험 코드입니다. 제품 코드가 아닙니다. 노트북에서 다시 돌려 계산 시간을 확인할 때 쓸 수 있습니다(gcc와 python3+numpy 필요).

## 파일

| 파일 | 내용 |
|---|---|
| `sh.c` | 구면조화 중력 1회 계산 비용 벤치마크 (C) |
| `py.py` | 같은 계산의 순수 Python 비용 |
| `prop.c` | 단기 절단 오차 비교 (600 s 상승 구간, LEO·SSO 1일, GEO 7일, RK4) + 자체 검증 |
| `gravlib.h` | `prop.c`에서 `main`을 뺀 라이브러리 |
| `dop853.h` | SciPy 1.18.1의 DOP853 계수를 그대로 변환한 것 |
| `prop5.c` | DOP853 적분기. 모드: `kepler`(해석해 검증), `jacobi N 일수 [rtol]`(에너지 보존), `cost rtol 일수`(5년 비용 추정) |
| `long.c` / `long_srp.c` | 5년 전파, 일평균 궤도요소 출력 (`long_srp.c`는 태양복사압만 따로 켜고 끄는 인자 추가) |
| `runlong.sh` | 5년 사례 17개를 4개씩 병렬 실행 |
| `compare.py` | `results/`의 5년 결과를 120×120 기준과 비교 |
| `EGM2008_120.gfc` | EGM2008 120차 계수. brahe 1.10.0 휠에서 추출한 것으로, 제품에는 공식 파일을 쓸 것 |
| `results/` | 측정 원자료 |

## 다시 돌리기

```bash
gcc -O2 -o sh sh.c -lm
```

```bash
./sh
```

```bash
gcc -O2 -o prop5 prop5.c -lm
```

```bash
./prop5 cost 1e-12 3
```

```bash
./prop5 jacobi 36 1826.25 1e-12
```

`gcc` 대신 `clang`을 써도 됩니다. Windows에서는 WSL이나 MSYS2의 gcc로 빌드하세요.

## 20년 확장 (개정)

- `results/20yr/long_o0_N36_z0_t1.txt`: SSO 561 km, 36×36 + 태양·달 + 태양복사압, 20년 일평균 궤도요소(계산 233 s). 120×120과의 20년 비교는 사용자 결정으로 생략했고, 결정 문서 0001의 3.6에 5년 측정에서 추정한 값을 적었습니다.

```bash
./long 0 36 0 1 20
```
