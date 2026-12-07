# 대기 모델 결정 실험

일회성 실험 코드입니다. 제품 코드가 아닙니다. gcc와 python3가 필요합니다.

## 파일

| 파일 | 내용 |
|---|---|
| `nrlmsise00_c/` | NRLMSISE-00 C 판 원본. PyPI `nrlmsise00` 0.1.2 소스 배포본의 `src/c_nrlmsise-00`에서 가져옴. 공개 도메인이며, 조건은 `COPYING.NRLMSISE-00` 참조 |
| `nrlmsise00_c/nrlmsise-00.h` | **한 줄 수정본.** `int doy` → `double doy`. 날짜가 연속값이 되어 매일 생기던 0.7% 계단이 사라짐. 수정 후에도 공식 시험 출력 187개 값과 완전히 일치 |
| `probe.c` | 해수면~86 km를 미국 표준대기 1976과 비교, F10.7·Ap 민감도, 0~1,000 km를 1 m 간격으로 훑는 연속성 검사, 호출 비용 측정 |
| `probe2.c` | 72.5 km와 123.4 km에서 생기는 값 점프의 크기, 고고도(50,000 km까지) 동작 |
| `dstep.c` | 날짜를 연속값으로 바꾼 뒤 매끄러운지 확인 |
| `lifetime.c` | 5년 수명 시뮬레이션. 중력 36×36 + 태양·달 + 태양복사압 + 항력(NRLMSISE-00, 11년 합성 태양주기), 120 km에서 종료. `../gravity/prop5.c`를 포함함 |
| `results/` | 수명 실험 원자료. 일평균 고도[km]와 그날의 F10.7 |

주의: `results/`의 수명 결과는 **수정 전(정수 날짜) 헤더**로 계산한 값입니다. 위 표의 다른 측정값도 수정 전 헤더로 얻었습니다.

## 다시 돌리기

```bash
gcc -O2 -Inrlmsise00_c -o probe probe.c nrlmsise00_c/nrlmsise-00.c nrlmsise00_c/nrlmsise-00_data.c -lm
```

```bash
./probe
```

```bash
gcc -O2 -Inrlmsise00_c -I../gravity -o lifetime lifetime.c nrlmsise00_c/nrlmsise-00.c nrlmsise00_c/nrlmsise-00_data.c -lm
```

`lifetime`은 실행하는 폴더에 `EGM2008_120.gfc`가 있어야 합니다(`../gravity/`에 있음). 인자는 고도[km], 궤도경사각[°], 시작 위상(0 = 태양 극소, 0.3636 = 극대), 기간[년]입니다.

```bash
cp ../gravity/EGM2008_120.gfc . && ./lifetime 500 51.6 0 5
```

## 20년 확장 (개정)

- `lifetime.c`는 이제 날짜를 **연속값**으로 넘깁니다(`nrlmsise00_c/nrlmsise-00.h`의 `double doy`와 짝). 위 "주의"의 정수 날짜 설명은 `results/` 바로 아래 5년 결과에만 해당합니다.
- `results/20yr/`: 20년 수명 계산 2건(600 km, 700 km, 태양활동 최저 시작, rtol 1e-12)과 실행 기록. 나머지 20년 검증은 사용자 결정으로 생략했습니다.

```bash
./lifetime 600 51.6 0 20
```
