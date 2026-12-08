# D2 공력 모델 — NTRS 원문 출처 검증 노트 (REFERENCES)

작성: 2026-12-08. 목적: 로켓 형상(직경 D, 전장 L, tangent-ogive/conical nose 길이 Ln, 선택적 4장 사다리꼴 핀)으로부터
CA, CN, 압력중심(Xcp)을 Mach 0–25, α 0–15° 범위에서 추정하는 공학 모델의 **모든 식과 계수를 NASA NTRS 원문에서 확인**한 결과.
모델 설계는 하지 않음 — 원문 식/데이터 추출만.

표기 규칙:
- "직접 읽음" = 원문 텍스트(또는 렌더링 이미지)에서 식/표를 그대로 읽음.
- "그림에서 읽음" = 원문 그림(차트)에서 눈으로 읽은 값. 그림 번호와 읽기 불확도를 함께 표기.
- "찾지 못함" = NTRS에서 접근 가능한 원문을 찾지 못함. 기억으로 채우지 않음.

## 요약표

| # | 주제 | 출처 (NTRS id) | 확인한 내용 | 신뢰도 |
|---|------|----------------|-------------|--------|
| 1 | 동체 CN·압력중심 (Jorgensen) | 19770026166 | CN/Cm/xac 식 2.10–2.15, 2.20–2.22, 5.1–5.4; CA≈CA0 cos²α (2.18); 탄젠트 오자이브 기하식 C1–C5 (수치검증); Cdn vs Mn (그림 1), η vs ℓ/d (그림 4), η·Cdn, η vs Mn (그림 5, 6); 핀은 TR 1307(N-K-P) 사용 | 식: 직접 읽음 / Cdn·η 값: 그림에서 읽음 (±0.01–0.03, 이론선으로 검증) |
| 2 | Allen & Perkins crossflow | 19930090962 | 원래 식 14, 15 (CL, CDF, CM), 합성 횡력 식, η = 0.755 / 0.692 (Body I/II, L/D' 기준, Goldstein), c_dc = 1.2 저속; Jorgensen과의 차이 정리 | 식·η: 직접 읽음 / 그림 9 값: 그림에서 읽음 |
| 3 | 핀 CNα, 간섭계수 Kw(b), Kb(w) | 20010047838 (Barrowman 1967), 19930091008 (NACA Rep. 1307) | 아음속 핀 CNα (Barrowman 3-6, 3-12), 초음속 Busemann 계수 (3-7), 핀 CP (3-24~3-30), K_W(B)·K_B(W) slender-body 식 (TR 1307 식 14, 21), K_B(W) 선택 규칙, 노즈 CP (57), 직사각형 날개 CP (63); TR 1307 Chart 8 디지타이즈. **Barrowman 3-96(π/4 누락)·3-90(체적 1/4) 인쇄 오류 발견** | 식: 직접 읽음 / Chart 8: 그림에서 읽음 (±0.02, Ackeret 4/β 및 선형이론으로 검증) |
| 4 | 난류 평판 마찰 + 압축성 보정 | 19930084096 (NACA TN 3391) | 비압축 Kármán–Schoenherr (C4), Prandtl–Schlichting (C5); T' 식 (1),(2), 절차 (C1)–(C6); 단열벽 C_F/C_Fi at M 0,1,2,3,5,10 재계산 + 그림 11 대조 | 식: 직접 읽음 / 비 값: 원문 식으로 재계산, 그림 11에서 읽어 ±0.01 일치 |
| 5 | 기저 항력 / 기저 압력 | 19930084517 (NACA TN 3819), 19930087048 (NACA RM L52E06) | 초음속 P_B vs M∞ 1–8 (Love 그림 18, 핀 없는 원통 후동체), 천음속 C_DB vs M 0.68–1.27 (Hart 그림 8, 세장비 11, 핀 유/무); M < 0.7 아음속은 찾지 못함 | 그림에서 읽음 (Love: 진공선 −2/(γM²)로 ±0.001 검증, ±0.005; Hart: ±0.005 + 측정오차 ±0.013–0.030) / 아음속: 찾지 못함 |
| 6 | 초음속 노즈 파동항력, 천음속 항력 상승 | 19930091059 (NACA Rep. 1135), 20030067331 (RM A51J25), 20010047838 (Barrowman §4.22), 19930087048 (RM L52E06) | 원뿔 C_p = C_D,wave (Chart 6, Taylor–Maccoll로 검증), 세장비 3 원뿔/탄젠트 오자이브 전방항력 M 2–4, M=1 노즈 압력항력 근사식 (Barrowman 4-42/4-43, 2차 출처), 오자이브-원통 천음속 전방항력 상승; **일반 탄젠트 오자이브 파동항력 차트·천음속 상관식은 찾지 못함** | 원뿔: 그림에서 읽음 ±0.004 (Taylor–Maccoll 재계산과 일치) / 오자이브·천음속: 그림에서 읽음 ±0.003–0.005 / 일반 오자이브: 찾지 못함 |

## 이미 내려받은 PDF 식별 (scratchpad/ntrs/)

| 파일 | 식별 결과 (첫 페이지 기준) |
|------|---------------------------|
| 19770026166.pdf | Leland H. Jorgensen, "Prediction of Static Aerodynamic Characteristics for Slender Bodies Alone and with Lifting Surfaces to Very High Angles of Attack", NASA TR R-474, Ames, Sept. 1977 (246 p.) |
| 19930084096.pdf | Simon C. Sommer & Barbara J. Short, "Free-Flight Measurements of Turbulent-Boundary-Layer Skin Friction in the Presence of Severe Aerodynamic Heating at Mach Numbers from 2.8 to 7.0", NACA TN 3391, March 1955 (49 p.) |
| 19930084517.pdf | Eugene S. Love, "Base Pressure at Supersonic Speeds on Two-Dimensional Airfoils and on Bodies of Revolution With and Without Fins Having Turbulent Boundary Layers", NACA TN 3819, Jan. 1957 (68 p.) |
| 19930090962.pdf | H. Julian Allen & Edward W. Perkins, "A Study of Effects of Viscosity on Flow over Slender Inclined Bodies of Revolution", NACA Report 1048, 1951 (16 p.) |
| 19930091008.pdf | W. C. Pitts, J. N. Nielsen & G. E. Kaattari, "Lift and Center of Pressure of Wing-Body-Tail Combinations at Subsonic, Transonic, and Supersonic Speeds", NACA Report 1307, 1959 (표지 연도 1959; 78 p.) |
| 20010047838.pdf | James S. Barrowman, "The Practical Calculation of the Aerodynamic Characteristics of Slender Finned Vehicles", M.S. thesis, Catholic University of America, March 1967 (NTRS 등록, 103 p.) |
| 19930087048.pdf (신규) | Roger G. Hart, NACA RM L52E06, 1952 — 천음속 자유비행 기저압력 (주제 5, 6) |
| 19880004917.pdf (신규) | Powers, Huffman & Fox, NASA TP-2638, 1986 — trailing disk 기저항력 (검토 후 미채택, 주제 5.C) |
| 20030067331.pdf (신규) | Seiff & Sandahl, NACA RM A51J25, 1951 — 노즈 형상과 항력 (주제 6) |
| 19930091022.pdf (신규) | Perkins, Jorgensen & Sommer, NACA Report 1386 — 세장비 3 노즈 항력 M 1.24–7.4 (내려받았으나 값 미추출) |
| 19930091059.pdf (신규) | Ames Research Staff, NACA Report 1135, 1953 — 압축성 유동 식·표·차트 (주제 6) |



---

## 1. 동체 법선력·압력중심 (Jorgensen, NASA TR R-474, 1977)

**출처**: Leland H. Jorgensen, "Prediction of Static Aerodynamic Characteristics for Slender Bodies Alone and with Lifting Surfaces to Very High Angles of Attack", NASA TR R-474, Ames Research Center, September 1977. **NTRS 19770026166**. (PDF 쪽 = 인쇄 쪽 + 10; 아래 "p."는 인쇄 쪽 번호.)

식은 모두 300/110 dpi 렌더링 이미지에서 직접 읽어 옮김(OCR 아님).

### 1.1 기본 개념 (p. 8–9, 식 2.1–2.9)
- Allen(1949, NACA RM A9I26)의 개념: 점성 crossflow 박리에 의한 횡력 + 포텐셜 이론(Munk 1923 slender-body) 횡력의 합.
- Munk 포텐셜 횡력 (식 2.1, p. 8): `f_p = (K2 − K1) q∞ sin 2α dA/dx`, K2−K1 = 횡/종 겉보기질량계수 차. 원문: "It has been customary to assume a value of unity for the factor K2 − K1, and it is assumed in this formulation."
- Ward(ref. 37): 포텐셜 단면력은 축 법선과 자유류 법선의 중간(α/2) 방향으로 작용 → 법선 성분에 cos(α/2)를 곱함. 원문: 고 α에서는 "it is of little practical consequence whether this low α multiplier [cos(α/2)] is retained or replaced with unity."
- 점성 단면력 (식 2.2): `f_v = 2 r Cdn (ρ Vn²/2)`; Cdn = 무한 원주(2차원)의 정상 crossflow 항력계수 (q_n, 직경, 단위길이 기준).
- crossflow 변수 (식 2.3–2.5): `Mn = Vn/a = M∞ sin α`, `Re_n = Re sin α`, `Vn = V∞ sin α`.
- 유한 길이 보정 (식 2.6): `f_v = 2 η r Cdn q∞ sin²α`. η = (유한 길이 원주의 Cdn)/(무한 길이 원주의 Cdn), "it is assumed that the ℓ/d of the cylinder is the same as that for the body of revolution being considered."
- 식 2.7: `q∞ = ½ρV∞² = ½ρVn² /sin²α = qn/sin²α`.
- 식 2.8–2.9: `f = f_p cos(α/2) + f_v`, `f/q∞ = sin 2α cos(α/2) dA/dx + 2 η Cdn (sin²α) r`.

### 1.2 회전체 CN, Cm (p. 9, 식 2.10–2.11; 직접 읽음)
```
CN = [sin 2α cos(α/2) / Ar] ∫0^ℓ (dA/dx) dx  +  [2 η Cdn sin²α / Ar] ∫0^ℓ r dx            (2.10)

Cm = [sin 2α cos(α/2) / (Ar X)] ∫0^ℓ (dA/dx)(xm − x) dx
     + [2 η Cdn sin²α / (Ar X)] ∫0^ℓ r (xm − x) dx                                         (2.11)
```
정의: CN = Fn/(q∞ Ar), Cm = pitching moment/(q∞ Ar X) = ∫ f (xm − x) dx /(q∞ Ar X).
기호: A = 노즈 정점에서 x 위치의 단면적, r = 국소 반경, Ar = 기준면적, X = 기준길이, ℓ = 동체 길이, xm = 노즈에서 모멘트 기준점까지의 축거리.
**기준 규약** (NOTATION, p. vii): "Ar reference area (taken as Ab for the comparisons…)", "X reference length (generally taken as d …)". 즉 비교 계산에서는 Ar = Ab(기저 단면적), X = d.

### 1.3 적분형 (α = 0–180°) (p. 10, 식 2.12–2.14; 직접 읽음)
```
CN = (Ab/Ar) sin 2α' cos(α'/2) + η Cdn (Ap/Ar) sin²α' ;            0° ≤ α ≤ 180°        (2.12)

Cm = [ (V − Ab(ℓ − xm)) / (Ar X) ] sin 2α' cos(α'/2)
     + η Cdn (Ap/Ar) ((xm − xc)/X) sin²α' ;                          0° ≤ α ≤ 90°         (2.13)

Cm = −( (V − Ab xm) / (Ar X) ) sin 2α' cos(α'/2)
     + η Cdn (Ap/Ar) ((xm − xc)/X) sin²α' ;                          90° ≤ α ≤ 180°       (2.14)
```
Ab = 기저 단면적, Ap = 평면투영(planform) 면적, V = 동체 체적, xc = 노즈 정점에서 planform 면적 도심까지 거리, α' = α (0–90°), α' = 180° − α (90–180°). (식 2.12–2.14는 원문이 "Jorgensen (ref. 9) has written"이라 밝힌 것: ref. 9 = NASA TN D-6996, 1973.)
- 주: 식 2.12의 포텐셜 항 (Ab/Ar) sin2α cos(α/2)는 ∫dA/dx dx = Ab (뾰족한 노즈, 기저까지 적분)에서 나옴 — 보트테일이 없는 원통 동체에서 성립.

### 1.4 압력중심 (p. 11, 식 2.15; 직접 읽음)
```
xac = (xm/X − Cm/CN) X                                                                    (2.15)
```
xac = 노즈 정점에서 법선력 중심(압력중심)까지 축거리. 기저 기준 형태 (식 4.3, p. 29 및 식 5.5, p. 38):
`(ℓ − xac)/d = Cm/CN + (ℓ − xm)/d` (기저에서 앞으로 d 단위로 측정).

### 1.5 축력 근사 및 변환 (p. 11, 식 2.16–2.19; 직접 읽음)
```
CL = CN cos α − CA sin α       (2.16)
CD = CN sin α + CA cos α       (2.17)
CA ≈ CA(α=0°) cos²α ;   0° ≤ α ≤ 90°      (2.18)
CA ≈ CA(α=180°) cos²α ; 90° ≤ α ≤ 180°    (2.19)
```
원문: "for rough engineering estimates"; "cos²α is merely the ratio of the dynamic pressure in the axial direction to the dynamic pressure in the free-stream direction." CA(α=0°) 계산법(원뿔/탄젠트 오자이브 노즈 + 평면 기저)은 ref. 9 (NASA TN D-6996, 1973)에 있다고만 언급 — **TN D-6996 자체는 이번에 읽지 않음**. 3장(p. 23)에서는 ref. 9로 계산한 CA(α=0)가 "fore pressure, base pressure, and the turbulent skin friction" 기여를 포함한다고 기술.

### 1.6 비원형 단면 일반화 (p. 12, 식 2.20–2.21; 직접 읽음)
```
CN = [sin 2α cos(α/2)/Ar] ∫0^ℓ (Cn/Cno)_SB (dA/dx) dx + [2 η Cdn sin²α/Ar] ∫0^ℓ (Cn/Cno)_Newt r dx     (2.20)
Cm = [sin 2α cos(α/2)/(Ar X)] ∫0^ℓ (Cn/Cno)_SB (dA/dx)(xm − x) dx
     + [2 η Cdn sin²α/(Ar X)] ∫0^ℓ (Cn/Cno)_Newt r (xm − x) dx                                            (2.21)
```
(Cn/Cno) = 같은 면적의 원형 단면 대비 국소 단면 법선력계수비 (SB: slender-body, Newt: Newtonian). 원문 제한: "the first terms (from slender-body theory) are not applicable as written for winged-body sections where the dA/dx values are zero or negative".
날개 달린 원형 단면 (반스팬 s, 동체 반경 r):
- `(Cn/Cno)_SB = s²/r² + r²/s² − 1` (식 2.23, p. 18)
- `(Cn/Cno)_Newt = (3/2)(s/r − 1/3)` (식 2.27, p. 20)

### 1.7 탄젠트 오자이브 기하식 (Appendix C, p. 67, 식 C1–C5; 직접 읽음, 수치적분으로 검증)
노즈 길이 ℓN, 기저 직경 d, R = ra/d (오자이브 원호 반경/직경):
```
R = ra/d = (ℓN/d)² + 1/4                                                         (C5)
Ap/d² = (ℓN/d) sqrt(R² − (ℓN/d)²) + R² sin⁻¹((ℓN/d)/R) − 2 (ℓN/d)(R − 1/2)        (C1)
V/d³ = π [ (2/3)(ℓN/d)³ − (Ap/d²)(R − 1/2) ]                                       (C2)
xc/d = ℓN/d − { (2/3)[R³ − (R² − (ℓN/d)²)^{3/2}] − (ℓN/d)² [R − (1/2)] } / (Ap/d²)  (C3)
As/d² = 2πR [ (R − 1/2) sin⁻¹( −(ℓN/d)/R ) + ℓN/d ]                                 (C4)
```
(As = 노즈 침수면적, xc = 노즈 정점에서 노즈 planform 도심까지.) **검증**: ℓN/d = 3에 대해 r(x) = sqrt(R² − (ℓN/d − x)²) − (R − 1/2)를 수치적분한 값과 C1–C4가 10자리까지 일치 (Ap/d² = 2.01107, V/d³ = 1.26656, xc/d = 1.87083, As/d² = 6.38722).

### 1.8 Crossflow 항력계수 Cdn vs Mn (Figure 1, p. 75; 그림에서 읽음)
그림 1: "Variation of crossflow drag coefficient with crossflow Mach number for circular cylinders." 데이터: Lindsey (ref. 44, NACA Rep. 619), Stack (ref. 45), Gowen & Perkins (ref. 46), Walter & Lange (ref. 47), Penland (ref. 48), Welsh 비행시험 (ref. 49, 파선), Ames 2×2 ft 천음속 풍동 외삽값(검은 원, d→0 외삽). 이론선: Newtonian Cdn = 4/3 (일점쇄선), modified Newtonian Cdn = (2/3)Cp_stag (파선).
본문 (p. 15): "Cdn = 1.2 for laminar boundary-layer flow and separation just before the critical Reynolds number of about Re_n = 2×10^5"; "For Mn less than about 0.5, if the crossflow Reynolds number Re_n exceeds the critical value of about 2×10^5, the value of Cdn decreases considerably" (그림 2: Re_n 효과, 초임계에서 Cdn 약 0.15–0.30까지 떨어졌다가 Re_n 증가에 따라 서서히 증가).

**읽는 방법**: 220 dpi 렌더링 → 90° 회전 → 격자선 픽셀 위치 검출(Mn 0.2 간격, Cdn 0.2 간격) → 각 Mn 열에서 곡선 픽셀 위치를 국소 격자선으로 선형보간. **검증**: 같은 그림의 modified Newtonian 이론선을 같은 방법으로 읽어 (2/3)Cp_stag (Rayleigh pitot 식, γ=1.4)와 비교: Mn 1.9: 읽음 1.092 / 계산 1.093; 2.5: 1.152/1.147; 3.1: 1.182/1.174; inset 5.15: 1.212/1.207; 7.3: 1.219/1.217 → 체계적 오차 ≤ +0.01. Newtonian 4/3 선은 1.332로 읽힘.

| Mn | 실선 (풍동자료 페어링) Cdn | 비고 / 불확도 |
|----|----------------|------|
| 0 – 0.25 | 1.20 | 아임계 Re_n; ±0.02 |
| 0.3 | ≈1.22 | ±0.03 |
| 0.4 | ≈1.28–1.29 | ±0.03 (기호 밀집) |
| 0.5 | ≈1.37 | ±0.03 |
| 0.6 | ≈1.49 | ±0.03 |
| 0.65 | ≈1.55–1.56 (실선 끝) | ±0.03 |
| 0.7 | Welsh 파선 ≈1.52 (국소 최대), Ames 검은 원 ≈1.55 | ±0.03 |
| 0.8–0.84 | Welsh 파선 ≈1.43–1.45 (국소 최소), 검은 원 ≈1.52 | ±0.03 |
| 0.9 | 파선 ≈1.55, 검은 원 ≈1.56 | ±0.03 |
| ≈0.96–0.97 | 파선 최대 ≈2.10–2.11 | ±0.03 |
| 1.0 | 검은 원 ≈1.97, 파선 ≈1.99 | ±0.03 |
| 1.1 | ≈1.79 | ±0.03 |
| 1.2 | ≈1.67–1.68 | ±0.03 |
| 1.3 | ≈1.55 (파선) | ±0.03 |
| 1.45 | 1.54 (실선 시작 ≈Mn 1.4, 1.56) | ±0.01 |
| 1.5 | 1.53 | ±0.01 |
| 1.7 | 1.46 | ±0.01 |
| 1.9 | 1.42 | ±0.01 |
| 2.1 | 1.40 | ±0.01 |
| 2.3 | 1.37 | ±0.01 |
| 2.5 | 1.36 | ±0.01 |
| 2.7 | 1.35 | ±0.01 |
| 2.9 | ≈1.34 | ±0.01 |
| 3.1 | 1.33 | ±0.01 |
| 3.5 | 1.315 | ±0.01 |
| 3.9 | 1.30 | ±0.01 |
| 4.3 | 1.28 | ±0.01 |
| 4.65 (inset) | 1.27 | ±0.01 |
| 5.15 (inset) | 1.26 | ±0.01 |
| 5.4 – 7.3 (inset, 실선 끝 ≈7.3) | 1.255 | ±0.01 |
| (이론) Mn ≥ 4 | modified Newtonian (2/3)Cp_stag ≈ 1.20–1.22; Newtonian 4/3 | 식으로 계산 가능 |

주의: 그림 1의 천음속(Mn 0.6–1.3) 부분은 실선이 아니라 Welsh 비행시험 파선과 Ames 외삽점뿐이며, 원문은 "Except for the transonic range, where data are very limited, the variation of Cdn with Mn is well documented in figure 1"이라고 함.
날개-동체 조합(5장, p. 38)에는 원주 Cdn 대신 상수 사용: "From modified Newtonian theory, Cdn = (2/3) Cp_stag = 1.2 for Cp_stag = 1.8. For Mn > about 4, Cp_stag ≈ 1.8 from perfect-gas relations … it is assumed that Cdn = 1.2 for all values of Mn (and hence, M∞)."

### 1.8.1 C_dn의 crossflow Reynolds 수 효과 (Figures 2, 3, p. 76–77; 본문 p. 14–16) — 2026-12-08 추가(D2 검토 반영)
**원문 지침 (직접 읽음)**
- p. 14: "Cdn is a function of both the Mach number and Reynolds number components normal to the cylinder longitudinal axis, and hence for a configuration at angle of attack it is a function of Mn = M∞ sin α and Re_n = Re sin α." 기호표: "Re free-stream Reynolds number, V∞d/ν". 따라서 Re_n = Re_d sin α = Re_L (d/ℓ) sin α다.
- p. 15: "As shown in figure 1, there is a critical crossflow Reynolds number effect that can drastically lower the values of Cdn at Mn below about 0.5. For Mn less than about 0.5, if the crossflow Reynolds number Re_n exceeds the critical value of about 2×10⁵, the value of Cdn decreases considerably."
- p. 15: "Figure 2 gives the variation of Cdn with Re_n for Mn less than about 0.4." 임계 직전 층류에서 "Cdn = 1.2", 임계 Re_n ≈ 2×10⁵. 약 5×10⁵에서 층류 박리 거품이 생긴다. "From the low Cdn value between about 0.15 and 0.30, Cdn increases gradually, at least for an increase in Re_n up to about 5×10⁶. The supercritical Reynolds number regime has only been investigated recently in any detail …, and there is still considerable uncertainty in the magnitude and trend of Cdn with Re_n and Mn. The shading in figure 2 indicates the approximate spread or uncertainty in Cdn based on known data."
- p. 15–16: 그림 3은 Jones, Cincotta & Walker(ref. 54)의 Mn 0.25–0.50 초임계 자료이고, "there is an effect of Mn on the variation of Cdn with Re_n"이라고 적었다.
- 그림 1: Stack(ref. 45)의 "Crossflow Reynolds number in critical Reynolds number range" 점들은 Mn 0.3–0.4에서 Cdn ≈ 0.3이고, Mn ≈ 0.5 근처에서 임계 이하 곡선으로 돌아온다(그림에서 읽음, 대략).
- **원문이 정하지 않은 것**: Mn에 따라 Re 효과가 사라지는 모양을 식으로 주지 않는다. 음영 안의 어느 곡선을 쓰라는 지침도 없다(음영은 불확도다). η(그림 4, Re_n = 88,000 임계 이하)를 초임계에서 바꾸라는 말도 없다.

**읽는 방법**: 300 dpi 회색조로 렌더링하고 90° 돌렸다. 가로축(로그) 보정: 10⁴ = 955 px, 10⁷ = 3083 px(709.3 px/decade). 첫 decade의 보조 격자선(2–9)이 계산 위치와 ±2 px 안에서 맞는 것을 확인했다. 세로축 보정: C_dn 0 = 1957.5 px, 1.4 = 458.5 px(1070 px/1.0). 0.1 간격 주 격자선이 모두 맞는다. 보정 격자를 겹친 확대 그림에서 눈으로 읽었다. 띠 경계는 빗금 밀도(13 px 상자 평균 > 0.4)로 자동 검출한 값과도 대조했다. 대조가 된 구간은 6×10⁵ 이하와 2×10⁶ 이상이고, 차이는 ±0.01–0.02였다. 1–2×10⁶은 빗금이 옅어 자동 검출이 실패해서 눈 판독만 했다.

그림 2 판독값(그림에서 읽음; 판독 ±0.02. 띠의 폭은 원문이 말하는 불확도다)

| Re_n | 임계 이하 → 급감 구간 C_dn | 비고 |
|---|---|---|
| 1×10⁵ – 1.6×10⁵ | 1.22 | Wieselsberger(ref. 39) 고원. 본문은 1.2 |
| 2.0×10⁵ | 1.14 | 하강 시작 ≈1.7×10⁵ |
| 2.5×10⁵ | 1.045 | |
| 3.0×10⁵ | 0.92 | |
| 3.25×10⁵ | 0.85 | |
| 3.5×10⁵ | 0.78 | |
| 3.78×10⁵ | 0.70 | Polhamus(ref. 43, 실선) 3.73×10⁵ / Stack(ref. 45, 파선) 3.83×10⁵의 로그 평균 |
| 3.96×10⁵ | 0.60 | 3.89 / 4.03×10⁵ |
| 4.11×10⁵ | 0.50 | 3.92 / 4.31×10⁵ |
| 4.25×10⁵ | 0.40 | 3.97 / 4.54×10⁵ |
| 4.36×10⁵ | 0.32 | 4.02 / 4.72×10⁵ (두 곡선의 바닥) |

| Re_n | 음영 아래 경계 | 음영 위 경계 | 중앙 |
|---|---|---|---|
| 4.6×10⁵ – 5×10⁵ | 0.16 | 0.315 | 0.24 (4.6×10⁵은 0.25) |
| 6×10⁵ | 0.155 | 0.33 | 0.24 |
| 7×10⁵ | 0.157 | 0.345 | 0.25 |
| 8×10⁵ | 0.165 | 0.36 | 0.26 |
| 1×10⁶ | 0.20 | 0.40 | 0.30 |
| 1.2×10⁶ | 0.29 | 0.45 | 0.37 |
| 1.5×10⁶ | 0.30 | 0.51 | 0.405 |
| 2×10⁶ | 0.335 | 0.585 | 0.46 |
| 3×10⁶ | 0.41 | 0.67 | 0.54 |
| 4×10⁶ | 0.46 | 0.70 | 0.58 |
| 5×10⁶ | 0.49 | 0.755 | 0.62 |
| 7×10⁶ | 0.525 | 0.75 | 0.64 |
| 1×10⁷ | 0.525 | 0.765 | 0.645 |

- 그림 2 안의 표시: 음영 위쪽에 "Jones et al., ref. 54, Mn ≤ 0.2", 1×10⁶ 근처 아래쪽에 "Mn ≈ 0.4"가 붙어 있다. 원문 본문은 이 차이를 Mn 의존으로 정량화하지 않았다.
- 원 자료 점: Stack 원 (3.8×10⁵, 0.46), (3.95×10⁵, 0.285). Roshko(ref. 52) 네모는 4–7×10⁶에서 0.68–0.76. Schmidt(ref. 53) 세모는 1–2×10⁶에서 0.15–0.35로 음영 아래까지 흩어져 있다.
- **검증**: (1) 축 보정은 보조 로그 격자선과 주 격자선으로 확인했다. (2) 본문과 대조했다. 최저 구간 음영 0.155–0.33은 본문 "between about 0.15 and 0.30"과 맞다. 2×10⁵에서 1.14로, 고원에서 막 벗어나는 위치가 본문 임계값 "about 2×10⁵"와 맞다. 고원 1.22는 본문 1.2와 0.02 차이다. (3) 그림 3(Jones, Mn 0.25–0.40)의 1×10⁷ 부근 값 ≈0.53–0.62가 음영(0.525–0.765) 안에 든다.

그림 3 판독값(그림에서 읽음, 대략 ±0.03; 250 dpi, 축 1×10⁶–1×10⁸ 로그, 0–1.2)
| Mn | 점 (Re_n, C_dn) |
|---|---|
| 0.25 | (1.2×10⁶, 0.27), (3.9×10⁶, 0.61), (1.07×10⁷, 0.54) |
| 0.30 | (1.45×10⁶, 0.33), (≈4.5×10⁶, 0.64), (1.3×10⁷, 0.54) |
| 0.40 | (1.85×10⁶, 0.55), (7.3×10⁶, 0.90 최대), (1.6×10⁷, 0.62) |
| 0.45 | (2.1×10⁶, 0.76) |
| 0.50 | (2.5×10⁶, 1.18), (7.7×10⁶, 1.03) |
- Mn 0.45–0.50의 값은 Mn ≤ 0.40의 같은 Re_n 값보다 크다. Re 효과가 Mn 0.4–0.5 사이에서 약해진다는 본문 서술과 맞는다. 다만 Mn 0.50의 1.03–1.18은 그림 1의 임계 이하 값(Mn 0.5에서 1.37)보다 작다. Jones 자료에서는 Mn 0.5에서도 효과가 완전히 사라지지 않았다.

### 1.9 Crossflow 항력 비례계수 η vs 세장비 (Figure 4, p. 77; 그림에서 읽음)
그림 4: "Ratio of crossflow drag coefficient for a finite-length cylinder (or flat plate) to that for an infinite-length cylinder (or flat plate) (from ref. 56)" — ref. 56 = Goldstein, *Modern Developments in Fluid Dynamics*, vol. 2, 1938, sec. 195. 원주 곡선: "Circular cylinder; Re_n = 88,000"(실선), 평판: "Flat plate; Re_n = 68,000 to 170,000"(파선, 가로축은 길이/폭 비). 본문(p. 17): 이 값은 "may be acceptable only for very low crossflow Mach numbers".
**읽는 방법**: 300 dpi 렌더링, 격자선(가로 l/d 2 간격, 세로 η 0.1 간격) 검출; 그림이 약 0.7° 기울어 있어 각 열마다 가장 가까운 격자선으로 국소 보정; 기호(○, □) 위치를 피한 열에서 곡선 판독. 불확도 ±0.01.

| ℓ/d | η 원주 (실선) | η 평판 (파선) |
|-----|------|------|
| 1 | ≈0.53–0.55 (기호; 곡선 시작부 불명확) | ≈0.55 (□) |
| 2 | 0.565 (○) | ≈0.57 |
| 3 | ≈0.59 | ≈0.58 |
| 5 | 0.62 (○ 0.616) | ≈0.595 |
| 6 | 0.63 | 0.60 |
| 7 | 0.645 | 0.615 |
| 9 | 0.67 | 0.63 |
| 10 | 0.68 (○) | ≈0.64 |
| 11 | 0.69 | 0.65 |
| 13 | 0.70 | 0.66 |
| 15 | 0.72 | 0.68 |
| 17 | 0.73 | ≈0.69 |
| 19 | 0.745 | ≈0.70 (곡선 끝 ≈ℓ/d 18–19) |
| 20 | 0.75 (○ ≈0.76) | – |
| 21 | 0.755 | – |
| 23 | 0.765 | – |
| 25 | 0.775 | – |
| 27 | 0.78 | – |
| 29 | 0.785 | – |
| 31 | 0.795 | – |
| 33 | 0.80 | – |
| 35 | 0.805 | – |
| 37 | 0.81 | – |
| 39–40 | 0.81–0.82 (○ at 40 ≈0.82) | – |

교차검증: 그림 6의 Mn=0 점 "η from figure 4 for ℓ/d = 10"(□) ≈0.68, "for ℓ/d = 12"(◇) ≈0.70 → 위 표(0.68, 0.695)와 일치.

### 1.10 η의 Mn 의존성 (Figures 5, 6, p. 78; 그림에서 읽음)
- 식 2.22 (p. 17): `η Cdn = [CN − sin 2α cos(α/2)(Ab/Ar)] / [(Ap/Ar) sin²α]` — ℓ/d = 10, 12 동체(N1C1, N3C1)의 CN 시험자료(ref. 16, NASA TM X-3128, α ≈ 45°–60°, M∞ 0.6–2.0)로부터 계산 (그림 5); η = (그림 5)/(그림 1)로 그림 6을 구함.
- 원문 (p. 17–18): "For most supersonic and hypersonic values of Mn, η probably can be assumed to be unity … The greatest uncertainty appears to be within the transonic Mn range … In this study, however, figures 5 and 6 are used in lieu of better information."

그림 6 (η vs Mn; 300 dpi 열 스캔, 불확도 ±0.015):

| Mn | 0 | 0.15 | 0.25 | 0.45 | 0.55 | 0.6 | 0.65 | 0.75 | 0.8 | 0.85 | 0.9 | 0.95 | 1.0 | 1.05 | 1.1 | 1.15 | 1.25 | 1.35–1.55 | 1.6 |
|----|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| η (ℓ/d=12 곡선) | 0.70 | 0.705 | 0.715 | 0.76 | 0.80 | ≈0.82 (합류) | 0.86 | 0.94 | ≈0.99 | 1.00 | ≈0.99 | 0.89 | ≈0.77 (최소) | 0.845 | ≈0.89 | 0.935 | 0.975 | 0.99–1.00 | ≈0.98 (○) |
| η (ℓ/d=10 곡선) | 0.68 | 0.687 | 0.696 | 0.74 | 0.79 | ≈0.82 (합류) | (이후 한 곡선) | | | | | | | | | | | | |

그림 5 (η·Cdn vs Mn, 불확도 Mn<0.9에서 ±0.04, 그 외 ±0.02): Mn 0.47: ≈1.05; 0.55: 1.16; 0.62: 1.23; 0.66: 1.27; 0.72: ≈1.33–1.36; 0.82: 1.55; 0.88: 1.60 (국소 최대); 0.93–0.97: 1.51–1.52; 1.03: 1.55; 1.07: 1.61; 1.13: 1.645 (최대); 1.22: 1.60; 1.25: 1.56; 1.35: 1.53; 1.42: 1.50; 1.55: 1.47; 1.65: 1.44; 1.78: 1.42. 교차검증: Mn 1.6에서 1.45/Cdn(1.47) = 0.99, Mn 1.0에서 1.53/1.97 = 0.78 → 그림 6과 일치.

### 1.11 양력면(핀/날개)의 처리 (5장, p. 36–38; 직접 읽음)
- 식 5.1–5.2 = 식 2.20–2.21을 그대로 적용하되, 원문: "The first terms are not applicable, as written, for body-wing sections where the body dA/dx values are zero or negative. Also, for body-wing and body-wing-tail configurations, more comprehensive methods from potential theory are available."
- 포텐셜 항은 **NACA Report 1307 (Pitts, Nielsen, Kaattari; ref. 38) = "N-K-P method"** 로 계산. 원문: "restricted to bodies of circular cross section with wings and tails that do not have swept-forward leading edges or swept-back trailing edges. It is further restricted to small angles of attack and small angles of wing and tail incidence in which the forces are linear with angle. To obtain the wing-body interference, certain factors are defined that are the ratios of the lift on the components in combination to the lift on the wing alone. These ratios are obtained primarily by slender-body theory, but the wing lift is obtained by linear potential theory. Wing-tail interference is treated by assuming one completely rolled-up vortex per wing panel and evaluating the tail load by strip theory." → 핀 CNα·간섭계수·핀 압력중심은 Jorgensen이 자체 식을 주지 않고 TR 1307을 그대로 사용 (주제 3 참조).
- 고 α 결합 (식 5.3–5.4, p. 37):
```
CN = (CN)_N-K-P · sin 2α/(2α) + [2 η Cdn sin²α / Ar] ∫0^ℓ (Cn/Cno)_Newt r dx        (5.3)
Cm = (Cm)_N-K-P · sin 2α/(2α) + [2 η Cdn sin²α / (Ar X)] ∫0^ℓ (Cn/Cno)_Newt r (xm − x) dx   (5.4)
```
  원문: N-K-P 항에 "(sin 2α)/2α to produce a more correct type of nonlinear behavior to these terms and to eliminate the potential contribution as α → 90°".
- 날개-동체 조합에서 Cdn = 1.2 상수 (1.8절 참조). CN 기준면적: "As for the bodies alone, the normal-force coefficients are based on body cross-sectional area at the body base" (p. 39).
- 검증 범위: 날개-동체 조합 비교는 M∞ = 0.6–2.0, α = 0–58°, Re_d ≈ 4×10^5 (Ames 6×6 ft). 원문 평가: 아음속에서 고 α CN은 과대예측(날개 상면 박리), "Not until the free-stream Mach numbers become supersonic do the modified N-K-P and combination methods give reasonable estimates of CN".

### 1.12 검증 범위 (원문이 비교한 조건)
- 회전체(3장): 원뿔-원통·오자이브-원통 7개 동체, M∞ ≈ 2.9 (2.86), α = −5° ~ 180°, Re_d ≈ 1.25×10^5 (Jernell, ref. 63) 및 추가 비교 (M∞ 0.6–2.0 등; ref. 16). 타원 단면(4장): M∞ 0.6–2.0, α 0–58°.
- Cdn 자료 범위: Mn 0–7.3 (그림 1 inset), η 자료 범위: Mn 0–1.6 (그림 6). Mn > 1.6에서 η = 1 가정은 원문의 "probably can be assumed" 진술에 근거.
- **본 프로젝트 범위(M∞ 0–25, α 0–15°)에 대해**: α ≤ 15°에서 Mn = M∞ sin α ≤ 0.26 M∞ 이므로 M∞ = 25에서 Mn ≈ 6.5 — 그림 1 inset 범위(≤ 7.3) 이내. 단 원문 검증은 M∞ ≤ 4 정도이며 고극초음속 검증 자료는 TR R-474에 없음.

---

## 2. Allen & Perkins, NACA Report 1048 (1951) — 원래의 crossflow 식

**출처**: H. Julian Allen & Edward W. Perkins, "A Study of Effects of Viscosity on Flow over Slender Inclined Bodies of Revolution", NACA Report 1048, 1951 (Supersedes NACA TN 2044, 1950; 원고 날짜 Dec. 28, 1949). **NTRS 19930090962**. (스캔 2단 조판 → OCR 불량; 식은 200 dpi 렌더링 이미지에서 직접 읽음. 쪽 번호는 보고서 인쇄 쪽.)

### 2.1 포텐셜 횡력 (p. 1, 식 1–2; p. 4 유도)
- Munk: `f = q0 (dS/dx) sin 2α` (식 1), Tsien(초음속, α 1차): `f = 2 q0 (dS/dx) α` (식 2). 원문 (p. 4): "these equations for the cross force are also correct to the second power of α for inviscid flow."

### 2.2 점성 횡력 및 합성 (p. 8; 직접 읽음)
- 점성 기여: `2 R c_d(α=90°) q0 sin²α dx`, R = x에서의 동체 반경, c_d(α=90°) = x에서의 국소 단면 항력계수, `R_c = R_0 sin α`, `M_c = M_0 sin α`.
- 합성: `f = q0 (dS/dx) sin 2α cos(α/2) + 2 R c_d(α=90°) q0 sin²α` — 각주 7: "From the work of Ward (reference 13), it may be shown that the potential cross force is directed midway between the normal to the axis of revolution and the normal to the wind direction."
- 원문 (p. 8): "For the limiting case of a slender body, the appropriate value of the cross-wise drag coefficient is, of course, the value of the drag for an infinite cylinder. As will be shown later, experiments indicate that for actual bodies of finite length a somewhat smaller value should be used."

### 2.3 계수식 (p. 9, 식 14; 직접 읽음)
```
CL  = (Sb/A) sin 2α cos(α/2) + C_d(α=90°) (Ap/A) sin²α cos α
CDF = CDF(α=0) cos³α + (Sb/A) sin 2α sin(α/2) + C_d(α=90°) (Ap/A) sin³α
CM  = [ (Q − Sb(L − xm)) / (A X) ] sin 2α cos(α/2) + C_d(α=90°) (Ap/A) ((xm − x_α=90°)/X) sin²α          (14)

C_d(α=90°) = ∫0^L c_d(α=90°) 2R dx / Ap ;   x_α=90° = ∫0^L c_d(α=90°) 2R x dx / (Ap C_d(α=90°))
```
Ap = planform 면적 (= ∫0^L 2R dx), Sb = 기저면적, Q = 체적, L = 동체 길이, A = 기준면적, X = 모멘트 기준길이, xm = 노즈에서 모멘트 중심까지. 각주 8: "In the expression for CL the contribution of the axial drag force −CDF(α=0) cos²α sin α is inconsequentially small and has been ignored."
- 소각 근사 (식 15, p. 9): `CL = 2(Sb/A) α + C_d(α=90°)(Ap/A) α²`, `ΔCDF = (Sb/A) α² + C_d(α=90°)(Ap/A) α³`, `CM = 2[(Q − Sb(L − xm))/(A X)] α + C_d(α=90°)(Ap/A)((xm − x_α=90°)/X) α²`.
- 기준 규약 (p. 9): "The reference area A for coefficient evaluation for these data is the base area and the reference length X for moment-coefficient evaluation is the base diameter."

### 2.4 η (유한 길이 보정) — 원문은 그림이 아닌 두 개의 값만 제시 (Appendix, p. 13; 직접 읽음)
- 가상 원주 직경 `D' = Ap/L`, `M_c = M_0 sin α`, `R_c' = (V0 D'/ν) sin α`; "correcting this drag coefficient for the effect of the finite fineness ratio, L/D'."
- 원문: "the circular-cylinder section drag coefficients, c_dc, … is 1.2 at low Mach numbers" (ref. 14 Lindsey, ref. 15 Stack).
- 원문: "From reference 16 [Goldstein, *Modern Developments in Fluid Dynamics*, vol. II, pp. 419–421], it is found that for a finite-length circular cylinder in the range of Reynolds numbers for which the cross-drag coefficient … is 1.2 at low Mach numbers, the ratio of the drag of the circular cylinder of finite length to that for the circular cylinder of infinite length is **0.755 for body I and 0.692 for body II**. Assuming that this ratio is independent of Mach number …"
- 원문: "The value of x_α=90° is logically assumed to be the distance from the bow to the centroid of plan-form area."
- 시험 동체 (그림 6, p. 9): 33⅓-caliber 오자이브 노즈(노즈 길이 4.314 in, 직경 0.750 in, 생성반경 25.000 in) + 원통; Body I 세장비 21.1, Body II 13.1. 시험: M = 1.98 (α 0 ~ 20° 이상), 90° 시험 M_c = 0.3–0.7 (Ames 1×3½ ft).

### 2.5 Jorgensen(TR R-474)과의 비교 / 차이
1. **식의 형태는 동일**: TR 1048 식 14의 CM과 Jorgensen 식 2.13이 같은 구조. Jorgensen은 CL 대신 **CN** (축 법선) 형태 (식 2.12)를 쓰고, A&P의 국소 c_d(x) 적분 대신 상수 `η Cdn`(Cdn = 무한 원주값)을 곱함. A&P의 `C_d(α=90°)`(평균값, 이미 η 포함)는 Jorgensen의 `η·Cdn`에 해당.
2. **포텐셜 항 방향**: 포텐셜 횡력이 축 법선과 풍 법선의 정확히 중간(α/2) 방향이므로 양력 방향 성분과 축 법선 성분이 모두 f_p cos(α/2) — 그래서 A&P의 CL 식과 Jorgensen의 CN 식 모두 포텐셜 항에 cos(α/2)가 붙음 (두 보고서 모두 Ward 근거). 점성 항은 축 법선 방향이므로 A&P CL에서는 cos α가 곱해지고 Jorgensen CN에서는 곱해지지 않음. 모순 없음.
3. **η의 정의 길이**: A&P는 세장비를 `L/D'` (D' = Ap/L, 평균 직경)로 정의; Jorgensen은 동체 ℓ/d (최대/기저 직경)를 사용 ("it is assumed that the ℓ/d of the cylinder is the same as that for the body of revolution"). 노즈 기하로 계산하면 Body I: L/d = 21.1, L/D' = 23.2; Body II: L/d = 13.1, L/D' = 15.3 (탄젠트 오자이브 식 C1로 계산, ℓN/d = 5.75, R = 33.3 calibers 확인).
   - A&P 값 η = 0.755 (Body I), 0.692 (Body II) vs. Jorgensen 그림 4 원주 곡선(그림에서 읽음): ℓ/d = 21.1 → ≈0.756, 13.1 → ≈0.70; L/D' = 23.2 → ≈0.768, 15.3 → ≈0.72. 즉 A&P의 수치는 L/D'가 아닌 L/d로 그림 4를 읽은 값과 더 가깝다 (Body I 0.001 차, Body II ≈0.01 차). **불일치(소)**: 같은 Goldstein 자료를 출처로 하지만 쪽 번호 인용이 다름 (A&P: vol. II pp. 419–421; Jorgensen ref. 56: vol. 2, sec. 195, pp. 439–440).
4. **Cdn의 Mach 의존**: A&P 그림 9(그림에서 읽음, 대략값): 원주 단면 c_dc (Lindsey ref. 14) ≈1.2 (M_c 0.1–0.3), 0.4에서 ≈1.27, 0.6에서 ≈1.45, 0.65에서 ≈1.55 — Jorgensen 그림 1의 아음속 실선과 일치. A&P는 η가 Mach에 무관하다고 가정; Jorgensen은 그림 6에서 η를 Mn의 함수로 줌 (Mn ≳ 0.8에서 ≈1).
5. A&P 그림 9의 90° 시험 실측 C_d(α=90°)는 계산값(η·1.2 ≈ 0.91, 0.83)보다 낮음 (M_c = 0.3에서 Body I ≈0.75, Body II ≈0.6, 그림에서 읽음 ±0.03) — 각주 10은 1×3½ ft 시험의 crossflow Re가 1×3 ft 시험의 약 2배였으나 "the drag characteristics of circular cylinders are insensitive to change in Reynolds number" 범위라고 기술.

---

## 3. 사다리꼴 핀 CNα, 핀 압력중심, 동체-핀 간섭계수

### 3.A Barrowman (1967) — NTRS에 있음
**출처**: James S. Barrowman, "The Practical Calculation of the Aerodynamic Characteristics of Slender Finned Vehicles", M.S. thesis, Catholic University of America, March 1967 (GSFC 지원). **NTRS 20010047838**. (PDF 쪽 = 인쇄 쪽 + 10; 식은 110–250 dpi 렌더링 이미지에서 직접 읽음.) 일반 가정 (§2.40): "The angle-of-attack is very near zero", 정상·비회전 흐름, 강체, 뾰족한 노즈.

**(a) 아음속 핀 1장의 CNα — Diederich 반경험식 (p. 3, 식 3-1 ~ 3-6)**
```
(CNα)1 = CNα0 · FD · (Af/Ar) · cos Γc / [ 2 + FD · sqrt(1 + 4/FD²) ]     (3-1)
FD = AR / ( (1/2π) CNα0 cos Γc )                                       (3-2)   Diederich planform correlation parameter
CNα0 = 2π  (thin airfoil, 3-3);   CNα0 = 2π/β  (Göthert 압축성 보정, 3-4)
FD = β AR / cos Γc                                                     (3-5)
(CNα)1 = 2π AR (Af/Ar) / [ 2 + sqrt( 4 + (β AR / cos Γc)² ) ]          (3-6)  "This is the value for one fin."
```
기호 (기호표 p. v–ix): Af = 핀 면적(1장), Ar = 기준면적, AR = "Aspect Ratio of Exposed Fin", Γc = "Midchord Line Sweep Angle", β = "Subsonic, sqrt(1 − M²)", N = 핀 수(3 또는 4).
- **AR의 정확한 정의식은 원문에서 찾지 못함** (기호표 문구뿐). 검증: 식 3-6에서 βAR → 0 극한은 (CNα)1 = (π/2)·AR·Af/Ar, 4핀(식 3-10, 유효 2장)이면 π·AR·Af/Ar. TR 1307의 정의("wing alone = exposed panels joined together")로 노출 패널 2장 날개의 slender-wing 값 (π/2)A_w·(2Af)/Ar와 같아지려면 AR = A_w = (2s)²/(2Af) = 2s²/Af 이어야 함 (s = 노출 반스팬). → 원문 식과 slender-wing 극한이 일관되려면 AR = 2s²/Af (**추론, 원문 명시 아님**).
- 다핀 (p. 4, 식 3-8 ~ 3-11; Mayo 메모 ref. 13): `(CNα)2 panels = 2 (CNα)1 cos²Λ` (Λ = 상반각), 3핀: `(CNα)T = (3/2)(CNα)1` (3-9), 4핀: `(CNα)T = (4/2)(CNα)1` (3-10), 일반: `(CNα)T = (N/2)(CNα)1` (3-11). 아음속 전체 (p. 6, 3-12): `(CNα)T = N π AR (Af/Ar) / [2 + sqrt(4 + (β AR / cos Γc)²)]`.

**(b) 초음속 핀 CNα (p. 3–4, 식 3-7; Appendix A)** — 닫힌 식 없음. 2차원 스트립에 Busemann 3차 전개를 적용해 스팬 방향으로 합산하고 핀 끝 Mach 원뿔 안 스트립에 보정(Appendix A: "A correction factor of 1/2 is applied to the local pressure coefficient for the region within the Mach cone"):
```
Cp_i = K1 η_i + K2 η_i² + K3 η_i³ + B3 η_L³          (3-7)
K1 = 2/β ;  K2 = [(γ+1)M⁴ − 4β²] / (4β⁴)
K3 = [(γ+1)M⁸ + (2γ² − 7γ − 5)M⁶ + 10(γ+1)M⁴ − 12M² + 8] / (6β⁷)
B3 = (γ+1)M⁴ [(5 − 3γ)M⁴ + 4(γ − 3)M² + 8] / 48
```
(η_i = 국소 표면 경사각, β = sqrt(M² − 1) 초음속.) 1차항 K1 = 2/β는 Ackeret 선형이론 — 얇은 평판 스트립의 양면 합 CNα = 4/β (유도값). 적용 조건 (Appendix A): 모든 표면이 초음속, 작은 각, 날카로운 앞전, 부착 충격파. 원문 방법은 FORTRAN 프로그램 FIN (ref. 1: NASA-GSFC X-721-66-162, 1966).

**(c) 핀 압력중심 (아음속, p. 6–10, 식 3-13 ~ 3-30)** — "the subsonic fin center of pressure is located at the intersection of the quarter chord line and the mean aerodynamic chord … considered to remain constant with mach number."
```
c_MA = (2/3) [ cr + ct − cr ct/(cr + ct) ]                              (3-24)
Y_MA = (s/3) (cr + 2ct)/(cr + ct)          (뿌리현에서 MAC까지 스팬거리)    (3-26)
Ȳ_T  = r_t + (s/3) (cr + 2ct)/(cr + ct)    (축에서 스팬방향 CP)             (3-27)
X̄_T  = l_T + (x_t/3) (cr + 2ct)/(cr + ct) + (1/6) [ cr + ct − cr ct/(cr + ct) ]   (3-30)
```
기호: cr = 뿌리현, ct = 끝현, s = 뿌리현에서 잰 노출 반스팬, r_t = 핀 위치 동체 반경, l_T = 노즈 끝에서 핀 뿌리 앞전까지, x_t = 뿌리 앞전에서 끝 앞전까지(뿌리에 평행) 거리, λ = ct/cr. (3-30)은 3-24, 3-26, 3-28(`X̄_T = l_T + l_MA + c_MA/4`), 3-29(`l_MA = Y_MA x_t/s`)의 조합 — 대수적으로 재확인함 (1/4·c_MA = (1/6)[…]). 초음속 핀 CP는 Appendix A 수치법.

**(d) 동체 CNα·CP (참고, p. 29–30)**: `X̄_B = l0 − V_B/A_B` (3-89, 아음속 slender-body); 식 3-87 `(Cmα)B = (2/(Ar Lr)) [l0 A(l0) − V_B]`.
- **원문 오식 1**: 탄젠트 오자이브 체적 식 3-90 `(V_B)ogive/(d_N A(L)) = f_N (f_N² + 1/4)² − (1/3) f_N³ − (f_N² − 1/4)(f_N² + 1/4)² sin⁻¹( f_N/(f_N² + 1/4) )` 는 A(L) = πd²/4로 읽으면 정확한 값(Jorgensen C2 및 수치적분)의 **정확히 1/4** (f_N = 1, 2, 3, 5에서 비율 4.000). 즉 인쇄된 우변은 V/(π d_N³)과 같음.

**(e) 간섭계수 (p. 30–32, 식 3-93 ~ 3-101; ref. 23 = NACA Report 1307)**
```
(CNα)T(B) = (CNα)T · K_T(B)          (3-93)
(CNα)B(T) = (CNα)T · K_B(T)          (3-94)
K_T(B) = 2/(π(1 − 1/τ)²) { (1 + 1/τ⁴)[ ½ tan⁻¹ ½(τ − 1/τ) ] − (1/τ²)[ (τ − 1/τ) + 2 tan⁻¹(1/τ) ] }   (3-96, 인쇄 그대로)
X̄_T(B) = X̄_T                         (3-97)
K_B(T) = (1 − 1/τ²)² / (1 − 1/τ)² − K_T(B)                                                       (3-98)
초음속에서 3-98은 핀 끝 Mach 원뿔이 동체에 닿기 전까지 유효: 조건 β AR (1 + λ)(1/(βm) + 1) > 4 이면 그림 3-9 사용   (3-99)
```
τ = (s + r_t)/r_t (기호표). **원문 오식 2**: 3-96은 TR 1307 식 (14)와 비교하면 첫 대괄호 안의 **"+ π/4"가 빠져 있음** (250 dpi 확대로 확인). 빠진 채로 계산하면 r/s → 0에서 0.5 (정답 1), r/s = 0.5에서 −0.67 — 물리적으로 불가능 → 인쇄 오류로 판단. TR 1307 식 (14)를 사용해야 함.

### 3.B Pitts, Nielsen & Kaattari, NACA Report 1307 (표지 1959) — NTRS에 있음
**출처**: William C. Pitts, Jack N. Nielsen, George E. Kaattari, "Lift and Center of Pressure of Wing-Body-Tail Combinations at Subsonic, Transonic, and Supersonic Speeds", NACA Report 1307, 1959 (과제문에는 1957로 적혀 있으나 NTRS 사본 표지 연도는 1959). **NTRS 19930091008**. (PDF 쪽 = 보고서 쪽 + 4; 식은 170–220 dpi 이미지에서 직접 읽음.)

규약: 각주 1 "The wing alone or tail alone is always defined to be the exposed panels of the wing or tail joined together." 양력계수는 wing-alone 면적 기준. s = "maximum semispan of wing or tail in combination with body"(축에서), r = 동체 반경, β = sqrt|M² − 1|, βA = effective aspect ratio, m = 앞전 sweep의 cotangent (식 22 문맥). 범위: "The lift theory as developed is for the angle-of-attack range over which the lift curves are linear and is equally applicable to subsonic and supersonic speeds unless otherwise noted." (p. 4)

```
K_N = L_N/L_W = (CLα)_N/(CLα)_W                                  (6)
C_L,W(B) = K_W(B) (CLα)_W α                                       (13)
K_W(B) = (2/π) { (1 + r⁴/s⁴)[ ½ tan⁻¹ ½(s/r − r/s) + π/4 ] − (r²/s²)[ (s/r − r/s) + 2 tan⁻¹(r/s) ] } / (1 − r/s)²      (14)
C_L,B(W) = K_B(W) (CLα)_W α                                       (20)
K_B(W) = { (1 − r²/s²)² − (2/π){ (1 + r⁴/s⁴)[ ½ tan⁻¹ ½(s/r − r/s) + π/4 ] − (r²/s²)[ (s/r − r/s) + 2 tan⁻¹(r/s) ] } } / (1 − r/s)²   (21)
L_N/q∞ = 2π r_N² α ;  K_N = 2π r_N² / (S_W (CLα)_W)               (10), (12)
l̄_N = l_s (1 − V_s/(π r_N² l_s))   (노즈 CP, slender-body)          (57)
(x̄/c_r)_W = (3βA − 2)/(6βA − 3)   (직사각형 날개 단독, βA > 1)     (63)
l̄_W(B)δ = l_W + (c_r)_W (x̄/c_r)_W(B)δ                              (65)
```
- 원문 (p. 5): "the slender-body-theory values of K_W(B) should be used for all combinations." K_W(B)는 r/s=0에서 1, r/s→1에서 2 (원문 p. 4). 식 (17)(upwash/strip 근사)도 있으나 원문은 slender-body 값을 권장.
- (21)과 (14)의 합: K_B(W) + K_W(B) = (1 + r/s)² — Barrowman 3-98과 일치.
- K_B(W) 선택 규칙 (p. 8): "If βA(1+λ)(1/(mβ) + 1) ≤ 4, use the slender-body theory K_B(W); and if βA(1+λ)(1/(mβ) + 1) > 4, use K_B(W) from chart 4." (초음속 고종횡비 K_B(W)는 식 24(초음속 앞전), 26(아음속 앞전) — 길어서 여기 전재하지 않음, p. 7.)
- 날개 단독 CLα: 원문 (p. 4) "The value of (CLα)_W from experiment should be used if available; otherwise the value from linear theory should be used." 초음속은 **Chart 8** ("Lift-curve slopes of wings as determined by linear theory for supersonic speeds", p. 59), 아음속 CP는 Chart 11 (lifting-line, DeYoung & Harper), 초음속 CP는 Chart 10. **아음속 날개 단독 CLα의 닫힌 식은 TR 1307에 없음** → 아음속은 Barrowman 3-6 사용.
- 날개 CP 결론 (p. 17): "wing-alone theory is the best for representing the center of pressure of the exposed wing panels throughout the aspect-ratio range."

**K_W(B) (식 14) 계산값** (원문 식으로 직접 계산; Barrowman 3-96 인쇄본과 대조):

| r/s | 0.1 | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 |
|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|
| K_W(B) (TR 1307 식 14) | 1.077 | 1.162 | 1.253 | 1.349 | 1.450 | 1.555 | 1.663 | 1.773 | 1.886 |
| K_B(W) = (1+r/s)² − K_W(B) | 0.133 | 0.278 | 0.437 | 0.611 | 0.800 | 1.005 | 1.227 | 1.467 | 1.724 |

**Chart 8 디지타이즈 (βCLα_W vs βA; 그림에서 읽음, 220 dpi 열 스캔)**:

| βA | 0.55 | 0.8 | 1.05 | 1.3 | 1.55 | 1.8 | 2.05 | 2.55 | 3.05 | 3.55 | 4.05 | 4.55 | 5.05 | 5.55 | 6.05 |
|----|------|-----|------|-----|------|-----|------|------|------|------|------|------|------|------|------|
| λ=0, Λ_LE 또는 Λ_TE=0 (삼각) | 0.83 | 1.18 | 1.52 | 1.83 | 2.11 | 2.39 | 2.64 | 3.07 | 3.44 | ≈3.75 | 4.00 | 4.00 | 4.00 | 4.00 | 4.00 |
| λ=0, Λ_MC=0 (βA ≥ 2만) | – | – | – | – | – | – | 3.42 | 3.56 | 3.65 | 3.71 | 3.76 | ≈3.80 | 3.82 | 3.84 | 3.86 |
| λ=½, Λ_LE/Λ_MC/Λ_TE=0 | 0.89 | 1.35 | 1.89 | 2.38 | ≈2.71 | 2.96 | 3.14 | 3.39 | 3.53 | 3.63 | 3.69 | 3.75 | 3.79 | 3.82 | 3.84 |
| λ=1 (직사각형) | 0.97* | 1.48* | 2.11 | 2.48 | ≈2.71 | 2.88 | 3.03 | 3.22 | 3.35 | 3.44 | 3.51 | 3.56 | 3.60 | 3.63 | 3.66 |
(* βA ≲ 1의 일부는 원문 범례상 "Extrapolation" 파선.)
**검증 방법**: (1) λ=0 삼각익 곡선의 βA ≥ 4 평탄부는 정확히 4.00 = Ackeret 2차원값 4/β (초음속 앞전 삼각익 선형이론과 동일; Barrowman K1 = 2/β에서 유도되는 4/β와 일치). (2) 같은 곡선을 표준 선형이론 βCLα = πβA/(2E(k)), k = sqrt(1 − (βA/4)²) (E = 제2종 완전타원적분)과 비교: 9개 점에서 차이 −0.003 ~ −0.018. (3) λ=1 곡선을 표준 직사각형 선형이론 βCLα = 4(1 − 1/(2βA)) (βA ≥ 1)과 비교: βA 1.05–6.05에서 차이 ≤ 0.012. (2)(3)의 닫힌 식은 이번에 읽은 NTRS 문서에 인쇄돼 있지 않은 표준 결과로, **판독 검증 용도로만** 사용. 판독 불확도 ±0.02 (곡선 교차부 ±0.04).

---

## 4. 난류 평판 마찰계수 + 압축성 보정

**출처**: Simon C. Sommer & Barbara J. Short, "Free-Flight Measurements of Turbulent-Boundary-Layer Skin Friction in the Presence of Severe Aerodynamic Heating at Mach Numbers from 2.8 to 7.0", NACA TN 3391, Ames, March 1955. **NTRS 19930084096**. (PDF 쪽 = 인쇄 쪽 + 2; 식은 130 dpi 이미지에서 직접 읽음 — 타자 원고라 판독 명확.)

### 4.1 비압축 난류 평균 마찰계수 (Appendix C, p. 28–29)
- Kármán–Schoenherr (원문 ref. 14 Schoenherr):
```
0.242 / sqrt(C_Fi) = log10(C_Fi · R1)          (C4)   (같은 형태가 (C2)에서 C_F', R'로 사용)
```
- Prandtl–Schlichting (원문 표기 "Prandtl-Schlicting"):
```
C_F = 0.46 / (log10 R)^2.6                     (C5)
```
원문: "the Prandtl-Schlicting equation fits the existing low-speed skin-friction data equally well." C_F = 평균(average) 마찰계수, R = 난류 구간 길이 기준 Reynolds 수 (기호표: "R Reynolds number based on model length"; 첨자 1 = 경계층 외연 조건).

### 4.2 압축성·열전달 보정 — T' (reference temperature) 방법 (p. 17, 식 1–2; Appendix C)
```
T'/T1 = 1 + 0.032 M1² + 0.58 (Tw/T1 − 1)       (1)  Rubesin & Johnson (층류, Crocco-Conforto 기반)
T'/T1 = 1 + 0.035 M1² + 0.45 (Tw/T1 − 1)       (2)  본 보고서가 M1 = 3.82 자료로 재결정한 난류용 계수
R'/R1 = 1 / [ (T'/T1)(μ'/μ1) ]                   (C1)  (경계층 내 압력 일정 → ρ'/ρ1 = T1/T')
μ'/μ1 = (T'/T1)^1.5 (T1 + S1)/(T' + S1)          Sutherland
C_F'/C_F = T'/T1                                 (C3)
C_F/C_Fi = (1/(T'/T1)) · [ log10 R1 / log10( R1 / ((T'/T1)(μ'/μ1)) ) ]^2.6      (C6)  (C5와 결합한 직접식)
```
절차: (2)로 T'/T1 → (C1)로 R' → (C2) K–S로 C_F' → (C3)로 C_F → (C4)로 C_Fi → 비 C_F/C_Fi.
원문: "It should be emphasized that only two experimental values were used to determine the constants, those at M1 = 3.82. The agreement at the other test conditions therefore represents a test of the method." 아음속(M = 0) 열전달 조건은 매끈한 관 자료(R_D = 10^5)와 비교해 "It appears probable that equation (2) can be used to predict skin-friction ratio at subsonic Mach numbers."
- 실험 범위: 자유비행 중공 원통, M1 = 2.8, 3.8, 5.6, 7.0, 자유류 Re 3×10^6 – 9×10^6, 큰 열전달 (Tw/T1 ≈ 1.03–1.05 등). 영열전달(단열) 비교 자료는 "fairly complete … at Mach numbers up to 4.5". 회복계수: 표 I의 Tr/T1는 "calculated using a recovery factor of 0.89".

### 4.3 단열벽 C_F/C_Fi vs M
**그림 11 (p. 44)**: "Effect of Mach number on skin-friction ratio at standard isothermal altitude, as determined by use of equation (2) at constant values of wall-temperature ratio" — 조건 R1 = 10^7, T1 = 392°R, S1 = 199°R, M1 = 0–8, Tw/T1 = 1.00–7.00 곡선과 **Tw = Tr (단열) 곡선** 포함.

아래 값은 원문 식 (2) + (C1)–(C4)를 그림 11의 조건(R1 = 10^7, T1 = 392°R, S1 = 199°R)과 Tw/T1 = Tr/T1 = 1 + 0.89·0.2·M1² (원문 회복계수 0.89, γ = 1.4)로 **재계산한 값**이며, 그림 11의 Tw = Tr 곡선을 읽은 값(그림에서 읽음, ±0.01)과 대조함:

| M1 | 0 | 1 | 2 | 3 | 5 | 10 |
|----|---|---|---|---|---|----|
| C_F/C_Fi (식 2 + K–S 재계산) | 1.000 | 0.927 | 0.767 | 0.608 | 0.389 | 0.177 |
| C_F/C_Fi (식 C6, Prandtl–Schlichting 직접식) | 1.000 | 0.926 | 0.766 | 0.606 | 0.386 | 0.174 |
| 그림 11 Tw = Tr 곡선 (그림에서 읽음) | 1.00 | ≈0.93 | ≈0.77 | ≈0.61 | ≈0.39 | (그림 범위 밖, M ≤ 8) |

(추가 재계산값: M 4: 0.482, 6: 0.320, 7: 0.269, 8: 0.231; 그림 11에서 M = 8 끝값 ≈0.24.)
- **주의**: M = 10은 원문 그림 범위(≤ 8)와 실험 범위(≤ 7)를 벗어난 외삽. 비는 Reynolds 수와 T1에 약하게 의존 (위 값은 R1 = 10^7, T1 = 392°R 고정).
- 원문은 그림 10(풍동 조건, 저수조 온도 일정)과 그림 11(비행 조건)의 단열 곡선이 M > 4에서 "significant difference"가 있다고 명시 — T1 선택이 결과에 영향.
- Peterson NASA TN D-1795는 이번에 검색·확인하지 않음 (Sommer & Short만으로 (a)(b) 모두 충족).

---

## 5. 기저 항력 / 기저 압력 (power-off, 난류 경계층)

### 5.A 초음속 (M∞ ≈ 1 – 8.6): Love, NACA TN 3819 (1957)
**출처**: Eugene S. Love, "Base Pressure at Supersonic Speeds on Two-Dimensional Airfoils and on Bodies of Revolution With and Without Fins Having Turbulent Boundary Layers", NACA TN 3819, Langley, January 1957 (supersedes RM L53C02, 1953). **NTRS 19930084517**. (그림 18 = PDF 49쪽, 인쇄 47쪽.)
- 범위 (Summary/Introduction): "restricted to turbulent boundary layers"; "once a fully turbulent boundary layer exists ahead of the base, the variation in base pressure with increasing Reynolds number is small." 반경험법: 2차원 기저 ↔ 경계층 박리 압력상승 유사성, 축대칭에도 적용 (유효 2차원 팽창각 δe ≈ 0.85 θ, θ = 자유류와 축대칭 수렴 후류 경계 사이 각; 원문 p. 13: "In all instances δe was approximately 85 percent of θ" — OCR상 기호가 깨져 기호표(p. 4)로 대조).
- **그림 18**: "Base pressure on bodies of revolution having cylindrical afterbodies (no fins)". 원문 주석: "All of the above experimental data are for M0 ≈ M∞ and cylindrical afterbodies (no fins)"; 자료의 동체 세장비 ≥ 5, 원통 후동체 세장비 ≥ 3, 보트테일 0. 곡선: "Compilation by Chapman", "Basic curve of present analysis based upon wake measurements", Gabeaud 예측, "Limiting base pressure (vacuum)", 자유비행 자료 (Langley, R = 30–35×10^6).
- 기호 (p. 4, 직접 읽음): "P_B base pressure coefficient, (p_B − p∞)/q∞" (자유류 기준).
- **읽는 방법/검증**: 250 dpi, 격자(ΔM = 0.2, ΔP_B = 0.02) 검출 후 좁은 창에서 곡선 픽셀 위치 판독. 같은 방법으로 읽은 진공한계선이 닫힌 식 P_B,vac = −2/(γM∞²) (γ = 1.4)와 M 3.5: −0.1153/−0.1166, 4.1: −0.0854/−0.0850, 4.5: −0.0710/−0.0705, 6.5: −0.0343/−0.0338, 7.5: −0.0263/−0.0254 로 ±0.001 이내 일치.

그림 18 판독값 (그림에서 읽음; Chapman 편집곡선과 본 해석 기본곡선은 거의 겹침 — 두 곡선의 범위로 표기, 불확도 ±0.005):

| M∞ | 1.0 | 1.2 | 1.4 | 1.6 | 1.8 | 2.0 | 2.2 | 2.4 | 2.6 | 2.8 | 3.0 | 3.4 | 4.0 | 4.4 | 5.0 | 5.6 | 6.1 | 7.0 | 8.0 |
|----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|-----|
| −P_B | 0.183–0.188 | 0.182–0.186 | 0.177–0.180 | 0.166–0.168 | 0.156–0.160 | 0.143–0.146 | 0.132–0.134 | 0.121–0.122 | ≈0.112 | ≈0.103 | 0.095–0.099 | 0.077–0.081 | 0.062–0.066 | 0.055–0.058 | 0.046–0.049 | 0.037–0.039 | 0.030–0.033 | ≈0.025–0.028 | ≈0.018–0.020 |

- 핀 효과 (원문 p. 18 이후, 그림 28–33): 핀 위치(x/c), 두께비, 후퇴각, 스팬에 의존하며 일반적으로 초음속에서 기저 흡입 증가 가능 — 원문 결론 "there is still a need for experimental information … particularly those associated with fin effects". 정량식은 여기 옮기지 않음.

### 5.B 천음속 (M 0.7 – 1.3): Hart, NACA RM L52E06 (1952) — 이번에 새로 내려받음
**출처**: Roger G. Hart, "Effects of Stabilizing Fins and a Rear-Support Sting on the Base Pressures of a Body of Revolution in Free Flight at Mach Numbers from 0.7 to 1.3", NACA RM L52E06, Langley, Sept. 22, 1952. **NTRS 19930087048** (scratchpad/ntrs/19930087048.pdf).
- 형상: 세장비 11 오자이브-원통 (세장비 3.5 오자이브 노즈 + 원통, 직경 5.0 in, 길이 55.06 in; 표 I), 보트테일 없음. 구성 A = 핀 없음, 구성 C = 4핀 (앞전 후퇴 45°, 뿌리현 8.38 in, 끝현 1.38 in, 노출 종횡비 1.43, 두께 0.091 in 직사각 단면). 자유비행 (Wallops), R = 15×10^6 – 45×10^6 (동체 길이 기준), 경계층 상태 명시 없음 (원문 p. 6: 아음속 전방항력이 낮아 "laminar flow existed over a significant part of the body" 가능성 언급).
- 정확도 (p. 5): 기저압력계수 최대오차 "±0.030 at Mach number 0.8 and ±0.013 at Mach number 1.25".
- **그림 8** "Base-drag coefficients for configurations A and C for which measured rim- and center-base pressures are assumed to act over the entire respective areas" (C_DB, 동체 전면적 기준; 원통 기저이므로 C_DB ≈ −P_B 평균). 220 dpi 열 스캔으로 읽음 (그림에서 읽음, 불확도 ±0.005 + 원문 측정오차):

| M | 0.68 | 0.72 | 0.78 | 0.87 | 0.92 | 0.94 | 0.96 | 0.98 | 1.02 | 1.04–1.06 | 1.08 | 1.12 | 1.17 | 1.22 | 1.27 |
|---|------|------|------|------|------|------|------|------|------|-----------|------|------|------|------|------|
| C_DB 구성 A (핀 없음) | 0.156 | 0.156 | 0.155 | 0.153 | 0.157 | 0.163 | 0.173 | 0.193 | 0.233 | 0.239 (최대) | 0.231 | 0.223 | 0.222 | 0.223 | 0.221 |
| C_DB 구성 C (4핀) | 0.118 | ≈0.12 | ≈0.12 | ≈0.12 | 0.127 | – | ≈0.15 | 0.18 | 0.215 | 0.214 | ≈0.21 (곡선 끝 ≈1.1) | – | – | – | – |

- 원문 결론: "the fins reduced the base drag" (이 핀은 직사각 단면이라 핀 후연 저압 영역이 작다고 해석); 후방 지지 sting은 "reduce base suction by 40 percent at subsonic speeds, but … little effect at Mach numbers above 1.15".
- **출처 간 차이**: M ≈ 1.1–1.3에서 Hart 구성 A의 −P_B ≈ 0.22 vs. Love 그림 18 곡선 ≈ 0.18–0.19 (Love 그림 18에 표시된 자유비행 점은 M ≈ 1.0–1.1에서 ≈0.20). 형상(후동체 길이, 노즈), Re, 판독 범위 차이로 보이며 원문들이 직접 비교하지는 않음.

### 5.C 아음속 (M < 0.7)
- **NTRS에서 신뢰할 만한 power-off 원통 기저압력 자료를 찾지 못함.** 검토했으나 채택하지 않은 것: NASA TP-2638 (Powers, Huffman, Fox 1986; NTRS 19880004917, M 0.30–0.93) — 원문 스스로 "The magnitude of the subsonic base drag coefficients for the blunt base … was lower than those usually obtained for nonboattailed BORs … believed to be caused by the recompression region on the aft portions of the vertical tail that was the support structure" 라고 기술 → 설치 간섭으로 일반값으로 부적합. Hart RM L52E06의 최저 Mach 0.68 값(C_DB ≈ 0.156, 핀 없음)이 이번 자료 중 아음속 최저점.

---

## 6. 초음속 노즈 압력(파동)항력 및 천음속 항력 상승

### 6.A 원뿔: NACA Report 1135 (Ames Research Staff, 1953) — Chart 6 (그림에서 읽음 + Taylor–Maccoll로 검증)
**출처**: Ames Research Staff, "Equations, Tables, and Charts for Compressible Flow", NACA Report 1135, 1953. **NTRS 19930091059** (이번에 내려받음). Chart 6 (PDF 51–52쪽, 보고서 p. 662–663): "Variation of surface pressure coefficient with cone semivertex angle for various upstream Mach numbers. Perfect gas, γ = 1.405." 세로축 (p_c − p1)/q1, 가로축 σ = 0–32° (p. 662), 26–58° (p. 663, 계속), 곡선 M1 = 1.05 … 10, ∞ (각 곡선은 부착충격파 한계에서 끝남).
- 원뿔 단독의 압력(파동) 전방항력은 표면압력이 일정하고 투영면적이 기저면적과 같으므로 C_D,wave(기저면적 기준) = C_p,cone (유도: D = ∫(p − p∞) dA_proj = C_p q∞ A_b).
- **읽는 방법/검증**: 250 dpi, 축·격자(σ 0.5° 간격, C_p 0.01 간격)로 보정 후 σ = 10.25°, 15.25°, 20.25° 열에서 곡선을 아래(M = ∞)부터 순서대로 대응. 같은 열에서 읽힌 격자선이 체계적으로 −0.005 치우쳐 있어 +0.005 보정. 보정 후, 자체 작성한 Taylor–Maccoll 수치해(원문과 같은 γ = 1.405; 경사충격 → Taylor–Maccoll ODE RK4 적분 → 등엔트로피 표면압)와의 차이: M ≥ 1.7(σ=20.25°), M ≥ 1.8(15.25°), M ≥ 2.4(10.25°) 곡선에서 −0.001 ~ −0.004. (σ = 10.25°의 M ≤ 2.0 곡선은 밀집으로 대응 불확실.) → 아래 표는 **Taylor–Maccoll 재계산값**이며 Chart 6과 ±0.004 내 일치를 확인한 것.

| C_p,cone = C_D,wave (γ = 1.405) | σ = 5° | 7.5° | 10° | 12.5° | 15° | 20° |
|------|------|------|------|------|------|------|
| M = 1.5 | 0.040 | 0.077 | 0.124 | 0.178 | 0.240 | 0.387 |
| M = 2 | 0.034 | 0.066 | 0.105 | 0.150 | 0.202 | 0.326 |
| M = 3 | 0.028 | 0.055 | 0.088 | 0.127 | 0.173 | 0.284 |
| M = 5 | 0.023 | 0.046 | 0.075 | 0.111 | 0.154 | 0.261 |
| M = 10 | 0.019 | 0.039 | 0.067 | 0.102 | 0.144 | 0.249 |
| M → ∞ (M=200로 계산) | 0.016 | 0.036 | 0.063 | 0.098 | 0.140 | 0.245 |

(세장비 f_N인 원뿔은 σ = arctan(1/(2 f_N)): f_N = 2 → 14.0°, 3 → 9.46°, 5 → 5.71°.)

### 6.B 원뿔 vs 탄젠트 오자이브 (세장비 3): Seiff & Sandahl, NACA RM A51J25 (1951)
**출처**: Alvin Seiff & Carl A. Sandahl, "The Effect of Nose Shape on the Drag of Bodies of Revolution at Zero Angle of Attack", NACA RM A51J25 (1951 NACA Conference on Aerodynamic Design Problems of Supersonic Guided Missiles 재수록). **NTRS 20030067331** (이번에 내려받음; 텍스트층 없는 스캔 → 160 dpi 이미지에서 읽음).
- 그림 3 (p. 9): "Foredrag coefficients of two optimum shapes compared with a cone and tangent ogive of the same length and base diameter" — 본문(p. 3): 세장비 3 노즈, C_DF는 전면적 기준 전방항력(실험; 마찰 포함). 그림에서 읽음 (±0.003):

| M | 2.0 | 2.75 | 3.5 | 4.0 |
|---|-----|------|-----|-----|
| 원뿔 (f_N = 3) C_DF | 0.099 | 0.089 | 0.083 | 0.080 |
| 탄젠트 오자이브 (f_N = 3) C_DF | – | 0.116 | 0.103 | 0.097 |

  검증: 원뿔값에서 Taylor–Maccoll 파동항력(σ = 9.46°, γ = 1.4: 0.0955, 0.0826, 0.0755, 0.0723)을 빼면 +0.0035 ~ +0.008 — 세장비 3 원뿔의 마찰항력 크기로 일관.
- 원문 본문 (p. 2): 근사이론 정확도는 hypersonic similarity parameter K = M/(l/d)의 함수 (그림 2): 2차 이론(Van Dyke)은 오자이브에 대해 K ≈ 1.2까지 ~2% 이내; shock-expansion은 높은 K에서 유효; 선형이론은 "underestimates the drag by 5 percent or less for values of K above 1.2"(오자이브), 원뿔은 "errors of 10 to 47 percent". (정량 그림 2는 옮기지 않음.)
- **일반 세장비·Mach의 탄젠트 오자이브 파동항력 차트/식은 NTRS 원문에서 찾지 못함** (TR 1386 [NTRS 19930091022, 세장비 3 노즈들, M 1.24–7.4]은 반구-원뿔·Haack·멱급수 노즈 중심이라 이번에 값을 추출하지 않음; Syvertson & Dennis TR 1328 [NTRS 19930091011, 2차 shock-expansion법]은 검색만 하고 읽지 않음).

### 6.C M = 1에서의 노즈 압력항력 (Barrowman 1967 — 2차 출처)
NTRS 20010047838, §4.22, p. 57–58 (직접 읽음), 원 자료는 비-NASA (ref. 19: D. N. Morris, "A Summary of the Supersonic Pressure Drag of Bodies of Revolution", J. Aero. Sci., July 1961):
```
(C*_Dp)cone  = 0.88 / (f_N + 0.7)^1.29        (4-42)
(C*_Dp)ogive = 0.88 / (f_N + 1)^2.22          (4-43)      "In the range of values that are of interest, 1 ≤ f_B ≤ 10"
```
그림 4-7 "Nose Pressure Drag at Mach One"과 대조: f_N = 2에서 원뿔 0.244/그림 ≈0.24, 오자이브 0.077/그림 ≈0.077; f_N = 3에서 0.163/≈0.16, 0.041/≈0.04 (그림에서 읽음). "ogive"의 종류(탄젠트 여부)는 원문에 명시 없음. 같은 절(p. 60)은 Love TN 3819 근거로 M = 1 기저압력 "P_B = 0.185"(핀 없음 또는 두께 0 핀)를 사용 — 5.A의 Love 그림 18 판독(M = 1: −0.183 ~ −0.188)과 일치.

### 6.D 천음속 항력 상승 (자유비행): Hart, NACA RM L52E06 — 그림 12
(출처는 5.B와 동일, NTRS 19930087048.) 그림 12: "Coefficients of fore drag and its estimated components for configuration A" (세장비 11 오자이브-원통, 노즈 세장비 3.5, 핀 없음; 전면적 기준). 200 dpi 열 스캔, 그림이 약간 기울어 각 열의 0.10 격자선으로 보정 (그림에서 읽음, ±0.005; 원문 항력 확률오차 < 4%):

| M | 0.68 | 0.78 | 0.88 | 0.92–0.94 | 0.96 | 0.98 | 1.02 | 1.04 | 1.06 | 1.08–1.16 | 1.22–1.24 |
|---|------|------|------|-----------|------|------|------|------|------|-----------|-----------|
| 측정 C_D − C_DB | 0.072 | 0.075 | 0.077 | ≈0.081 | 0.078 | 0.091 | 0.124 | 0.133 | 0.142 | ≈0.15 (최대) | ≈0.147 |
| 점성성분 추정 (전 난류) | ≈0.098 | 0.097 | 0.093 | 0.090 | – | ≈0.089 | – | 0.087 | 0.086 | ≈0.083 | 0.082 |

- 원문 (p. 6): "pressure drag on the nose is negligible at Mach numbers below 0.9 … the fore drag consists almost entirely of viscous drag at these Mach numbers. The low level of the subsonic fore-drag coefficient indicates that laminar flow existed over a significant part of the body." 초음속 압력항력은 von Kármán–Moore (ref. 8)와 Thompson 도식법 (ref. 9)으로 추정 — 추정 총 전방항력 ≈0.19 (M 1.05) → ≈0.17 (M 1.25)로 측정보다 높음; 원문은 차이의 상당 부분을 전 난류 가정 탓으로 봄. → 측정 전방항력 상승량 (M 0.96 → 1.1) ≈ +0.07 (전면적 기준).
- 같은 시리즈의 다른 천음속 자유비행 자료로 Hart & Katz, NACA RM L9I30 (NTRS 20050019251, 핀 안정 포물선 동체 세장비 12.5/8.91/6.04)이 검색되었으나 **읽지 않음**.

### 6.E 찾지 못한 것
- 탄젠트 오자이브의 일반 (세장비, Mach) 파동항력 차트/식 (6.B 참조).
- 세장비별 천음속 항력 상승 상관식 (M ≈ 0.8–1.2)의 NASA 원문 — 이번에 찾은 것은 특정 형상의 자유비행 자료(Hart)뿐.

---

## 7. 출처 간 불일치 및 주의사항 요약

1. **Barrowman (1967) 식 3-96 인쇄 오류**: K_T(B) 식의 첫 대괄호에 "+ π/4" 누락 (TR 1307 식 14와 대조, 250 dpi로 확인). 그대로 쓰면 r/s → 0에서 0.5, r/s = 0.5에서 음수. → TR 1307 식 (14) 사용.
2. **Barrowman (1967) 식 3-90 인쇄 오류**: 탄젠트 오자이브 체적식이 정확값의 정확히 1/4 (Jorgensen C2 및 수치적분과 비교).
3. **η 정의 길이**: Allen & Perkins는 L/D' (D' = Ap/L 평균직경), Jorgensen은 ℓ/d. A&P 수치(0.755, 0.692)는 Jorgensen 그림 4를 ℓ/d로 읽은 값(0.756, ≈0.70)에 더 가까움. Goldstein 인용 쪽도 다름 (A&P pp. 419–421 vs Jorgensen pp. 439–440).
4. **η의 Mach 의존**: A&P는 Mach 무관 가정; Jorgensen 그림 6은 Mn ≈ 0.8–0.9 및 ≥ 1.3에서 η ≈ 1, Mn = 1.0에서 ≈ 0.77의 국소 최소.
5. **Cdn 상수 vs 함수**: Jorgensen은 동체 단독에는 그림 1의 Cdn(Mn)을, 날개-동체 조합에는 Cdn = 1.2 상수(modified Newtonian, Cp_stag = 1.8)를 사용.
6. **기저압력 M ≈ 1.1–1.3**: Hart(자유비행, 세장비 11) −P_B ≈ 0.22 vs Love 그림 18 곡선 ≈ 0.18–0.19. M = 1에서는 Love 판독 ≈0.185 = Barrowman이 Love에서 인용한 0.185와 일치.
7. **TR 1307 연도**: 과제문 1957, NTRS 사본 표지 1959.
8. Barrowman 아음속 CNα 식의 AR 정의는 원문에 수식으로 없음 — slender-wing 극한과의 일관성으로 AR = 2s²/Af로 추론(원문 명시 아님).
9. Mach > 8 (기저압력), > 7 (마찰 실험), > 7.3 (Cdn), > 4 (Jorgensen 검증), > 1.6 (η)는 원문 자료 범위 밖 — 본 프로젝트의 M 25까지는 외삽 필요.
