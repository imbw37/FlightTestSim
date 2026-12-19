# D3 연구 노트: 피치/요 감쇠와 가변질량 회전 방정식

작성: 2026-12-08. 모든 PDF는 `pdf/` 폴더에 있다. 페이지 번호는 "보고서 쪽(p.)"과 "PDF 쪽(pdf)"를 함께 적는다. 5–8절은 2026-12-12에 추가했다. 5–8절의 PDF는 저장소에 두지 않았다(맨 끝 "문서 목록 (5–8절)"의 NTRS id로 ntrs.nasa.gov에서 다시 받을 수 있다). 5–8절의 쪽 표기와 라벨 한정어("이미지 확인", "텍스트층", "그림 판독" 등)는 각 절 머리에 적은 대로 근거 노트의 표기를 따른다.
라벨: **직접 읽음** = 원문 페이지를 이미지로 렌더링하여 직접 확인함. **2차 출처** = 다른 문헌의 인용/요약에 의존함.
**유도** = 원문 식을 내가 대수적으로 정리한 것(원문에는 그 형태로 없음).

### 요약
- (1) Sacks TN 3283: 회전체의 국소 하중은 N'(x) = ρV·∂(S w)/∂x + ρS·∂w/∂t, w = Vα + q(x − x_m). 끝이 원통이면 C_Nq = 2S_b(l−x_m)/(S_r l_r), C_mq = −(2/(S_r l_r²))[S_b(l−x_m)² − V(x_V−x_m)], C_mα̇ = −(2/(S_r l_r²))V(x_V−x_m), 합 = −2(S_b/S_r)((l−x_m)/l_r)². 무차원 각속도는 q·l_r/V (2 없음). q와 α̇를 분리한다.
- (2) Allen–Perkins 항을 국소 받음각으로 회전체에 적용한 NTRS 문서는 찾지 못했다. 같은 준정상 국소 받음각 구조는 Ericsson & Reding (NASA CR-76912)와 Bartels (AIAA 2011-1114)에 있다. 유도식: C_mq,visc = −(4ηC_dc|sin α|/(S_r l_r²))∫r(x−x_m)²dx.
- (3) 리드의 가변질량 회전식은 Eke (NASA/CR-1998-208246), Buglia 외 (NASA TR R-110), Meirovitch (NASA CR-1528)와 **일치**한다. İω + ṁl_e²ω는 내부 가스 유동의 코리올리 모멘트다 (Eke 3.18). 유일한 차이: 유한 출구면 항 ṁR_e²/4 (피치), ṁR_e²/2 (롤).
- (4) 검증 데이터: NASA TN D-859 (L/D = 10 포물선 노즈-원통, α = 0, M 1.1–2.4, b/l = 0.4–0.6), −(C_mq+C_mα̇) 측정값 20–90, 판독 ±1. M ≥ 1.6에서 세장체 이론보다 40–120% 크다.
- (5) 대기 구간 명령: Saturn V, Shuttle, Ares I, SLS 모두 발사 전에 만든 개루프 자세 표(무양력 중력선회, 바람 편향도 발사 전)를 따랐다. 제어 루프는 자세·자세율(+가속도계)만 쓰고 순간 돌풍을 모른다. AS-503 실측 최대 받음각 2.0°(피치)·2.5°(요), 자세 오차 최대 1.2°·1.3°.
- (6) 설계 돌풍: TM-2008-215633의 classical 돌풍은 30 m 1−cos 가장자리 + 고원, 두께 60–300 m, 진폭 9 m/s(Hb > 1,000 m), 시어와 합치면 ×0.85 = 7.65 m/s. SP-8035는 1−cos 7.65 m/s, 파장 30–275 m. KSC 11 km 95 % 정상풍 73 m/s, 99 % 빌드업 시어(기준 70 m/s, 1,000 m) 31.2 m/s. 우리 20 m/s·3 s 돌풍은 크기로 NASA "시어"에 해당한다(유도).
- (7) 안정 여유: Ares I·SLS 강체 명목 6 dB/30°, 분산 3 dB/20°. MSFC 1964 6 dB/30°, SP-8036 시작값 6 dB/40°. Saturn V 1단 제어 주파수 0.08–0.2 Hz, 감쇠비 0.4–0.8. 지연 여유 요구값과 ω_n/√μ_α 규칙은 없다(원문 예 1.19, 1.25, 유도).
- (8) 짐벌: 액체 엔진 ±3–8°, 5–15°/s. Saturn 구동기는 2차(ωn 3.9–4.8 Hz, 유도), S-IC 요구는 1 Hz 위상 지연 ≤25°. 필요 편향 = 정상 바람 트림 + RSS(3σ 돌풍, 비정렬, 추력·중량), 예 1.68°. 비정렬 3σ 0.25°, 실측 분리 각속도 0.5–3.11°/s.

---

## 1. Sacks, NACA TN 3283 (1954) — 세장체 이론의 회전 미계수

- 출처: Sacks, A. H., "Aerodynamic Forces, Moments, and Stability Derivatives for Slender Bodies of General Cross Section", NACA TN 3283, Nov. 1954. NTRS 19930083872. 파일: `pdf/sacks_tn3283.pdf` (76 pdf 쪽, 스캔본).
- PDF 쪽 = 보고서 쪽 + 2. Table I의 C_L 열은 p.55 (pdf 57), C_m 열은 p.57 (pdf 59). p.56 (pdf 58)은 스캔이 비어 있다(내용 없음 또는 누락).

### 1.1 좌표와 부호 (직접 읽음, p.4, p.7–8, p.9–10)
- 축 xyz는 기체 고정. **x는 기수에서 후방(rearward)**, y는 우현, z는 위(up). (p.4 기호표)
- 원점은 기수. 회전 중심(pivot)은 x = c1 (기수로부터 거리). (p.8, "x1 = x − c1")
- 기체 속도: W = W0 − q(x − c1), W0 = −U0·α (p.8 및 p.23). 따라서 q > 0이면 pivot 뒤쪽 점이 아래로 움직인다 → **q > 0 = 기수 들림(nose-up)**.
- 국소 상향 횡류(crossflow) 속도(물체 기준): w(x) = −W = U0·α + q·(x − c1). pivot 뒤에서는 q가 국소 받음각을 키운다.
- L = z 방향 힘(위, "approximately lift"). M = pivot x = c1에 대한 피칭 모멘트. 식 (11): d²N − i d²M = −(d²Y − i d²L)(x − c1) → dM = −(x − c1) dL. pivot 뒤의 양(+)의 L은 음(−)의 M(기수 숙임)을 준다. 즉 **M > 0 = nose-up**. 표준 규약과 같다.
- 계수화 (p.5): C_L = L/(½ρU0²S_r), C_m = M/(½ρU0²S_r l_r).
- **무차원 각속도: q·l_r/U0 (2로 나누지 않음!)**, α̇·l_r/U0, q̇·l_r²/U0². (p.5 "Stability derivatives" 정의.) 현대 관례 q·l/(2V)와 2배 차이가 난다.
- 모든 미계수는 α = β = p = q = r = α̇ = … = 0에서 평가 (p.5, p.24).
- 가정 (p.6, p.8): 세장체, 작은 각, 느린 기동(slow maneuvers), 압축성 유체이지만 횡단면 내 라플라스 방정식 (식 5). 기저부(base)와 모든 날개 뒷전은 기체 축에 수직한 한 평면 안에 있어야 한다 (p.6). 항력은 다루지 않는다. 점성 없음 → 마하수 무관(세장체 이론).

### 1.2 q와 α̇의 정의 (직접 읽음, p.23–24, 식 54)
- 기동 정의: R̄ = V − iW = U0β + iU0α − (r − iq)(x − c1), 그리고
  ∂R̄/∂t = U0β̇ + iU0α̇ − ip(U0β + iU0α) − (ṙ − iq̇)(x − c1)   (식 54, p.23)
- "pure pitching and yawing motions (q, r ≠ 0) are performed at constant angles of attack and sideslip, so that for such maneuvers the airplane follows a curved flight path" (p.23). → **C_mq는 α 일정(곡선 비행경로)에서의 q 효과**, **C_mα̇는 q = 0에서의 α̇(=수직 가속, plunging) 효과**. Sacks는 두 효과를 **분리한다** (질문 1(c)의 답: 예).

### 1.3 일반식 (직접 읽음)
- 힘: 식 (45), p.19. 피칭/요잉 모멘트: 식 (47), p.20:
  N − iM = −2πρU0∫(x−c1)(∂Ā1/∂x)dx − ρU0∫(x−c1)∂/∂x[S(R̄ + 2ipζ̄c) + U0 d(Sζ̄c)/dx]dx − 2πρ∫(x−c1)(∂Ā1/∂t)dx − ρ∫(x−c1)S(∂R̄/∂t)dx − 2πiρp∫(x−c1)Ā1dx − iρp∫(x−c1)(R̄ + ipζ̄c)S dx   (식 47)
- Table I (p.55 C_L 열, p.57 C_m 열)의 해당 항 (직접 읽음; 괄호 [ ]는 B(x) ≡ 2π·Re(ā1 + r0²) − S):
  - C_Lα = (2/S_r)·[B]_{x=l}
  - C_Lq = (2(l − c1)/(S_r l_r))·[B]_{x=l}
  - C_Lα̇ = (2/(S_r l_r))·∫₀ˡ B dx   (표의 인쇄에서 "=" 뒤 부호가 흐릿하다. p.27의 부분적분 C_mα = −C_Lq + C_Lα̇ 가 성립하려면 **양(+)**이어야 한다. 물리적으로도 +.)
  - C_Lq̇ = (2/(S_r l_r²))·∫₀ˡ (x − c1) B dx
  - C_mα = −(2/(S_r l_r))·∫₀ˡ (x − c1)(∂B/∂x) dx
  - **C_mq = −(2/(S_r l_r²))·{ ∫₀ˡ (x − c1)² (∂B/∂x) dx + ∫₀ˡ (x − c1) B dx }**
  - **C_mα̇ = −(2/(S_r l_r²))·∫₀ˡ (x − c1) B dx**
  - C_mq̇ = −(2/(S_r l_r³))·∫₀ˡ (x − c1)² B dx
- 식 (58), p.28 (직접 읽음): **C_mq + C_mα̇ = −((l − c1)/l_r)²·C_Lα**. Sacks: "the damping in pitch is proportional to the lift-curve slope", 구성/축 선택과 무관, Bryson(ref. 12)이 이미 얻은 결과. 결론부 p.47: 감쇠는 "depend only on the base cross section".
- p.29–30: B(x)·ρ = 단면의 z방향 부가질량 m33. 식 (60): L_α = U0²(m33)_{x=l}. 식 (62), p.31 (Miles ref. 11 기반): L_α̇ = (U0²/l_r)∫₀ˡ m33 dx.

### 1.4 회전체(원형 단면)에 대한 적용 (유도, 원문 식으로부터)
- 원형 단면 반지름 a(x): 사상함수 ζ = σ (a_n = 0), r0 = a → B(x) = 2πa² − πa² = πa² = **S(x)**. (p.29의 부가질량 해석 m33 = ρπa²와 일치.)
- 식 (47)에서 원형 단면의 Ā1 = −R̄ r0² (식 55, p.24, a1 = 0, p = 0)를 넣으면 두 항이 합쳐져 (유도):
  M = −∫₀ˡ (x − c1)·N'(x) dx,
  **N'(x) = ρU0·∂/∂x[ S(x)·w(x,t) ] + ρ S(x)·∂w/∂t**,  w(x,t) = U0α + q(x − c1)
  즉 N'(x) = (∂/∂t + U0∂/∂x)[ρ S w] (Munk/Bryson 운동량 형태).
  → **질문 1(a)의 답: 예.** 정상(quasi-steady) 부분은 정확히 N'(x) = ρU0·d/dx[S(x)·w(x)]이다 (부호: w는 물체가 보는 상향 횡류, x는 후방). 여기에 비정상 항 ρS·∂w/∂t (α̇, q̇)가 더해진다. 이 형태는 Table I의 C_Lq, C_mq, C_mα̇, C_mq̇ 네 식을 모두 재현함을 확인했다.
- 국소 힘 분해: ρU0·d/dx[S w] = ρU0·S'(x)·w(x) + ρU0·S(x)·q. 둘째 항(ρU0 S q)은 **원통부에서도 0이 아니다**.

### 1.5 닫힌 형태 (유도; 물체 끝이 원통, S(l) = S_b)
정의: V = ∫₀ˡ S dx (부피), x_V = (1/V)∫₀ˡ x S dx (부피 중심, 기수로부터), x_m = c1 (모멘트 기준점), 무차원 q̂ = q l_r/U0, α̂̇ = α̇ l_r/U0.
- C_Nα = C_Lα = 2 S_b/S_r   [1/rad]
- C_mα = −(2/(S_r l_r))·[S_b(l − x_m) − V]  → 압력중심 x_cp = l − V/S_b (Jorgensen 1항의 작용점과 같다).
- **C_Nq = 2 S_b (l − x_m)/(S_r l_r)**
- **C_mq = −(2/(S_r l_r²))·[ S_b (l − x_m)² − V (x_V − x_m) ]**
- **C_Nα̇ = 2V/(S_r l_r)**
- **C_mα̇ = −(2/(S_r l_r²))·V·(x_V − x_m)**
- **C_mq + C_mα̇ = −(2 S_b/S_r)·((l − x_m)/l_r)²**   (식 58과 일치)
- S_r = S_b, l_r = D로 두면: C_mq + C_mα̇ = −2((l − x_m)/D)² (rad⁻¹, q̂ = qD/V 기준). q̂ = qD/(2V) 기준이면 4배 → −8((l − x_m)/D)².
- 원통부 기여(질문 1(b)): 총 C_Nq는 기저 면적에만 의존한다. 그러나 **국소 하중은 원통부에도 존재한다**: q로 인한 ρU0·S_b·q (단위 길이당, 균일), α̇로 인한 ρ·S_b·U0·α̇ (= ρS·∂w/∂t, 부가질량 항, 균일). C_mq 단독값에는 V(x_V − x_m) 항으로 원통부가 들어간다. C_mq + C_mα̇ 합에서는 원통부의 내부 기여가 상쇄되어 기저 단면만 남는다.
- 주의: Sacks의 C_mq는 "α 일정" q 효과다. 진동 시험(풍동)이 재는 값은 C_mq + C_mα̇이다. 6DOF에서 q와 α̇를 따로 넣으려면 두 항을 각각 쓴다. α̇ 항은 부가질량(가속도) 효과다. α̇를 모델링하지 않을 때의 선택은 '미해결 문제 2' 참고.

### 1.6 우리 모델에 대한 의미
- Jorgensen 1항(세장체 항)과 같은 이론이므로, 회전 효과는 국소 횡류 w(x) = Vα + q(x − x_cg)를 넣은 N'(x) = ρV·d/dx[S w]로 일관되게 얻을 수 있다.
- 그 결과 피치 감쇠의 세장체 부분은 C_mq = −(2/(S_r l_r²))[S_b(l − x_cg)² − V(x_V − x_cg)] (q̂ = q l_r/V). x_cg가 시간에 따라 변하므로 매 스텝 다시 계산한다.
- L/D ≈ 13, x_cg ≈ 0.55L, S_r = S_b, l_r = D이면 C_mq + C_mα̇ ≈ −2·(5.85)² ≈ −68 /rad (q̂ = qD/V). 값이 크다. 점성 항(섹션 2)이 추가된다.
- 세장체 이론은 점성/박리를 포함하지 않으며 마하수 의존성도 없다. 원통부가 긴 물체에서 실험값과 차이가 날 수 있다(섹션 4 참고).

---

## 2. 회전하는 물체의 점성 횡류(viscous crossflow) — 피치 감쇠의 점성 기여

### 2.0 결론 먼저
- **Allen–Perkins 점성 횡류 항을 "국소 받음각"으로 회전 물체에 적용하고 그 결과를 C_mq로 정리한 NACA/NASA 문서는 NTRS에서 찾지 못했다.** (검색어: crossflow/cross-flow drag + damping/pitch/rotary/coning, viscous crossflow dynamic, quasi-steady crossflow, body pitch damping prediction 등. Barrowman 학위논문 NASA/TM-2001-209983의 C_mq는 핀만 다룬다 (3.41절, 식 3-108~3-115) — 직접 확인. Jorgensen TR R-474는 정적 해석뿐이다 — 직접 확인 (텍스트 검색).)
- 대신 같은 구조(국소 순간 횡류각 α_local(x) = α + ż(x)/U, 회전 시 α − (x − x_cg)θ̇/U)를 쓰는 **준정상(quasi-steady) NASA 문서 2건**을 직접 읽었다 (2.1, 2.2). 아래 2.3은 그 구조에 Allen–Perkins 항을 넣어 내가 유도한 식이다.

### 2.1 Ericsson & Reding, NASA CR-76912 (1965) (NTRS 19660023391) — 직접 읽음
- Ericsson, L. E., Reding, J. P., "Dynamics of Separated Flow over Blunt Bodies", Technical Summary Report, LMSC 2-80-65-1, NASA CR-76912, Dec. 1965. 파일 `pdf/ericsson_cr76912.pdf`.
- p.4-1 (pdf 14), 식 (4.1)–(4.2): C_N,Q.S. = C_N,static + C̃_N = C_N(α0) + C_Nα·α̃, "In classical quasi-steady theory, α0 + α̃ is the **local instantaneous cross flow angle**": α0 + α̃ = α0 + θ + ż/U. "This formulation is valid for aerodynamic forces only dependent upon local conditions."
- 부록 C, p.C-2~C-3 (pdf 75–76), 식 (C-1)–(C-5): 박리 영역 안 물체 요소의 힘 N_s(t) = (ρU²/2)S{∂C_Ns/∂α_s·α_s(t) + ∂C_Ns/∂α_N·α_N(t − Δt) − ∂C_Ns/∂z·[z_N(t − Δt) − z_s(t)]}, α_s = θ_s + ż_s/U. 피치 진동(x_CG 중심): z = −(x − x_CG)θ (C.5) → **α_local(x) = θ − (x − x_CG)θ̇/U** (p.4-3, pdf 16; 원문 표기 α_s(t) = θ(t) − (x_s − x̄)θ̇(t)/U, x̄ = 진동축). x 방향 규약은 스케치 C-1을 따르며, 물리적 의미는 Sacks와 같다: 피치업 각속도는 회전축 앞에서 국소 받음각을 줄이고 뒤에서 키운다 (내 해석).
- 성격: **준정상**. 국소 힘은 그 순간 국소 횡류각의 정적 함수다. 박리 유도 하중에만 시간지연 Δt (박리원에서 하류 요소까지 전달 시간)를 준다. 정적 풍동 하중 데이터를 입력으로 쓴다 (점성 효과는 정적 데이터에 포함됨). Allen–Perkins 식 자체는 쓰지 않는다.

### 2.2 Bartels, NASA LaRC, AIAA 2011-1114 (NTRS 20110005488) — 직접 읽음
- Bartels, R. E., "A Quasi-Steady Flexible Launch Vehicle Stability Analysis Using Steady CFD with Unsteady Aerodynamic Enhancement", AIAA Paper 2011-1114, NF1676L-11852. 파일 `pdf/bartels_2011_quasisteady.pdf`.
- p.2–3: "quasi-steady method of line loads": 정상 강체 해석(풍동 압력, 세장체 이론 또는 CFD)의 선하중을 **국소 받음각**에서 조립한다. "assumes that each station along the body is influenced only by local angle of attack".
- p.5, 식 (7)–(10): [M]g̈ + [Δ]ġ + [Ω]g = 0; 준정상에서는 부가질량 Q_m = 0, 감쇠 Q_ζ = (SΔx/2Dia)[φ]ᵀ[B]ᵀ{∂ĉ/∂α [Ŝ][T_z] + ∂ĉ/∂β [Ŝ][T_y]}[B][φ] (식 9). 즉 국소 선하중 기울기 ∂ĉ/∂α (점성 RANS FUN3D 결과)에 국소 횡속도/U∞를 곱해 감쇠를 만든다.
- 결과 (p.3, 그림 1): Ares I, M = 1, α = 0에서 **준정상법은 1차 굽힘 모드 감쇠를 양(+)으로 예측했지만 비정상 FUN3D는 음(−)** → 천음속에서 준정상은 비보수적. 강체 피치 모드에 대한 별도 수치는 이 논문에 없다.

### 2.3 Allen–Perkins 항의 국소 받음각 확장 (유도 — 원문에 이 형태로 없음)
- Jorgensen 2항을 단위 길이 힘으로 쓰면 N'_v(x) = η C_dc ρ r(x) w|w| (정적일 때 w = V sin α → N_v = ½ρV² η C_dc sin²α ∫2r dx = Jorgensen 2항과 같다).
- 회전 시 국소 횡류 (섹션 1과 같은 부호, x 후방, x_m 기준점): w(x) = V sin α + q(x − x_m). 3차원이면 횡류 벡터 w⃗(x) = (V sinβ' + r(x − x_m)·(부호), V sin α + q(x − x_m))를 쓰고 힘 방향 = w⃗/|w⃗|, 크기 ∝ |w⃗|².
- 모멘트 M_v = −∫(x − x_m) N'_v dx. q = 0에서 미분:
  **C_mq,visc = −(4 η C_dc |sin α| /(S_r l_r²)) ∫₀ᴸ r(x)(x − x_m)² dx**,  **C_Nq,visc = (4 η C_dc |sin α| /(S_r l_r)) ∫₀ᴸ r(x)(x − x_m) dx**  (q̂ = q l_r/V).
- α = 0에서는 선형 미계수가 0이다. 대신 비선형 항 C_m = −(2ηC_dc/(S_r l_r³))∫ r|x − x_m|³dx · q̂|q̂| 가 남는다.
- 크기 (원통 근사, L/D = 13, x_m = 0.55L, S_r = πr², l_r = D): ∫r(x − x_m)²dx/(S_r D²) ≈ 0.0547(L/D)³ ≈ 120 → C_mq,visc ≈ −480 η C_dc |sin α|. η ≈ 0.7, C_dc ≈ 1.2이면 α = 1°: ≈ −7, 2°: ≈ −14, 5°: ≈ −35 (세장체 C_mq + C_mα̇ ≈ −68과 비교).
- 성격: 준정상, 시간지연·와류 이력 없음. η, C_dc는 정적 값을 국소 조건에 그대로 쓴다 (크로스플로 마하수 M sin α, Re_c도 원래는 x에 따라 변함).
- 위 굵은 식은 η·C_dc를 상수로 두고 작은 각에서 얻은 것이다. η·C_dc를 국소 횡류의 함수로 두면 q 미분은 C_mq,visc = −(2 f′(α) cos α/(S_r l_r²)) ∫ r(x − x_m)² dx, f = η C_dc sin²α 이다 (유도: α_local = atan[(V sin α + q(x − x_m))/(V cos α)], ∂α_local/∂q = (x − x_m) cos α / V). 상수 계수이면 위 식 × cos²α가 된다. D3 명세 4.3절 확인 A2는 이 일반식으로 판정한다 (2026-12-13 추가).

### 2.4 기타 (직접 읽음, 정성적)
- Tobak & Lessing, "Estimation of Rotary Stability Derivatives at Subsonic and Transonic Speeds" (NTRS 20150018562, 1961), p.16 및 그림 11 (pdf 30): Ames의 아음속 회전체 진동 데이터에서 C_mq + C_mα̇가 평균 받음각과 진폭(1.5°, 2°, 2.5°)에 따라 비선형으로 변하고, 유효 정적 안정성 C_mαe와 선형 상관된다. **그림에 눈금이 없어 수치는 읽을 수 없다.** 형상도 제시되지 않았다.

### 2.5 우리 모델에 대한 의미
- 회전 효과를 Jorgensen 모델에 넣는 일관된 방법은 **두 항 모두 국소 횡류 w(x) = Vα + q(x − x_cg)로 단위길이 힘을 계산하고 적분**하는 것이다: 1항 ρV d(Sw)/dx (+ ρS ∂w/∂t, 섹션 1) 와 2항 η C_dc ρ r w|w|. 이것은 Ericsson/Bartels와 같은 준정상 국소 받음각 가정이다.
- α < 5°에서는 점성 항이 감쇠를 0~50% 더한다. α → 0에서는 사라지므로, 작은 α에서는 세장체 항이 지배한다. 그러나 섹션 4의 데이터(α = 0)는 M ≥ 1.6에서 세장체보다 40~120% 큰 감쇠를 보인다 → 이 차이는 점성 항이 아니라 압축성(선형 초음속 이론) 효과다. 점성 항은 이 차이를 메우지 못한다.
- 천음속에서는 준정상법이 감쇠를 과대평가할 수 있다 (Bartels 그림 1, Ericsson의 박리 시간지연). 불확도 범위를 크게 잡아야 한다.

---

## 3. 가변질량 로켓의 회전 방정식 (jet damping)

### 3.1 리드의 식 (검증 대상)
I·ω̇ = M_ext − ω×(I·ω) − İ·ω − ṁ·r_e×(ω×r_e),  ṁ > 0 = 유출률, r_e = C→노즐 출구, İ = 기체축에서 본 C 기준 관성 텐서 변화율, 추력 모멘트는 M_ext에 포함.
피치(축대칭): I_t·q̇ = M − (İ_t + ṁ·l_e²)·q.
(검산: r_e = −l_e·b_x, ω = q·b_y → r_e×(ω×r_e) = q·l_e²·b_y. 따라서 −ṁ r_e×(ω×r_e) = −ṁ l_e² q b_y. 감쇠 방향 맞음.)

### 3.2 Eke, NASA/CR-1998-208246 (NTRS 19980210404) — 직접 읽음
- Eke, F. O., "Dynamics of Variable Mass Systems", NASA/CR-1998-208246, NASA grant NAG-2-4003 (UC Davis), 1998. 파일 `pdf/eke_cr1998-208246.pdf`. 보고서 쪽 = pdf 쪽 − 5.
- 일반식 (2.45), p.27 (pdf 32) (Kane 방법; Meirovitch 1970, Wang 1993의 Newton-Euler 결과와 동일하다고 명시):
  Ĩ·α + ω×Ĩ·ω + 2∫_B ρ[p×(ω×v_r)]dV + (ᴿd/dt)∫_B ρ(p×v_r)dV + ∫_S ρ(p×v_r)(v_r·n)dS = M
  (p = 질량중심에서의 위치, v_r = 물체 기준 상대속도, Ĩ = 그 순간 경계 B 안 물질의 중심 관성 다이애딕.)
- RTT로 바꾼 대안식 (2.52), p.30 (pdf 35) = (3.11), p.35:
  Ĩ·α + ω×Ĩ·ω + (ᴿdĨ/dt)·ω + ∫_S ρ[p×(ω×p)](v_r·n)dS + ∫_B ρ[ω×(p×v_r)]dV + (ᴿd/dt)∫_B ρ(p×v_r)dV + ∫_S ρ(p×v_r)(v_r·n)dS = M
  (ᴿd/dt = 기체 고정 기준계 R에서의 시간미분.)
- 항의 의미 (p.35–37, 식 3.12–3.18): M_C = −2∫ρ p×(ω×v_r)dV = **코리올리 모멘트**(3.13), M_H = 상대 각운동량 변화(3.14), M_T = −∫ρ(p×v_r)(v_r·n)dS = **추력 모멘트**(3.15).
  **식 (3.18), p.37: M_C = −[ (ᴿdĨ/dt)·ω + ∫ρ[p×(ω×p)](v_r·n)dS + ∫ρ[ω×(p×v_r)]dV ].**
  즉 **İ·ω 항과 jet damping 항은 내부 유동의 코리올리 모멘트를 RTT로 다시 쓴 것**이다. 마지막 항은 축대칭 유동이거나 내부 유동이 무시될 때 0. 둘째 항을 "jet damping moment"라 부른다 (Dryer 1963 인용). 첫째 항은 "inertia variation" 기여. p.37–38: "jet damping moment and the moment due to inertia variation are the dominant moments … should be included in any dynamic studies".
- 축대칭 + 소용돌이(whirl) 없음이면 M_H = M_T(축 방향 추력의 모멘트) = 0 (3.16–3.17, p.36).
- 원통 로켓 적용 (4.1), p.41 (pdf 46): M = Ĩ·α + ω×Ĩ·ω + (ᴮdĨ/dt)·ω + ∫_B ρ[p×(ω×p)](v_r·n)dS. 가정: (a) 미연소 고체가 축대칭, (b) 연소 생성물이 축대칭으로 움직임, (c) whirl 무시.
- 출구(반지름 R, 균일 유출속도 u) 적분 (4.10), p.43 (pdf 48):
  ∫ρ[p×(ω×p)](v_r·n)dS = −ṁ[(ℓ² + R²/4)(ω_x b1 + ω_y b2) + (R²/2)ω_z b3]
  여기서 ṁ는 질량 m의 시간미분으로 쓰였다 (p.43 "m is the instantaneous mass"). 좌변 적분은 유출(v_r·n > 0) 시 양수이므로 **ṁ = dm/dt < 0** 이어야 부호가 맞는다 (내가 디스크 적분으로 확인: 횡방향 평균 |p|²−(p·ê)² = ℓ² + R²/4). ℓ(t) = 질량중심~출구면 거리, b3 = 축.
- 스칼라식 (4.11)–(4.13), p.43:
  I ω̇_x + (I_z − I) ω_y ω_z + {İ − ṁ(ℓ² + R²/4)} ω_x = 0
  I_z ω̇_z + {İ_z − ṁR²/2} ω_z = 0
  (토크 없음 경우). ṁ_out = −ṁ_Eke > 0로 바꾸면: **I q̇ = M − (İ + ṁ_out(ℓ² + R²/4)) q**.
- 리드 식과 비교: **일치.** 차이는 출구면 유한 반지름 항 R²/4 (피치) 하나뿐이다. 리드 식은 노즐을 점으로 보므로 이 항이 없다. 롤에는 Eke가 ṁ_out R²/2 · p (롤 jet damping)을 준다. 점 노즐 모델에서는 롤 jet damping이 0이다.

### 3.3 Meirovitch, NASA CR-1528 (NTRS 19700010018) — 직접 읽음
- Meirovitch, L., "The General Motion of a Variable-Mass Flexible Rocket with Internal Flow", NASA CR-1528, 1970. 파일 `pdf/meirovitch_cr1528.pdf`. 보고서 쪽 = pdf 쪽 − 4.
- 제어체적 식 (6)–(7), p.6–7: N_S + N_B + N_C + N_U + N_R = ∫_M r×[a0 + ω̇×r + ω×(ω×r)]dM,
  N_C = −2∫_{M_f} r×(ω×v)dM (코리올리), N_U = −∂/∂t∫ r×v dM (비정상), N_R = −∫_A (r×v)(ρv·dA) (반작용).
- 강체 로켓 (p.8–9): **가정: 질량중심이 기체축에 대해 고정**(연소가 균일하면 이동 없음, ref. 13 p.15 인용). 식 (11): N_S + N_B + N_C + N_U + N_R = L̇' + ω×L, 여기서 **L̇'은 ω̇만 바꾼 것(= I·ω̇)**. 즉 **좌변에 İ·ω 항이 없다.**
- 1차원 축방향 내부 유동으로 계산한 코리올리 토크 (25), p.12 (pdf 16):
  N_C = −2(ω_y j + ω_z k)∫_L x(∫_x^b ṁ dξ)dx,  N_U = 0,  N_T = −a|Ṁ|v(x_e,t)(ℓ_zR j − ℓ_yR k) (짐벌 추력 모멘트).
  (x: 질량중심 원점, 전방; b = 질량중심~닫힌 앞끝; a = 질량중심~출구; ṁ = 단위길이당 질량 변화율 (<0); Ṁ = 전체 질량 변화율 (<0), p.10–11 식 (17)–(21).)
- **유도 (내가 부분적분으로 확인):** Q(x) = −∫_x^b ṁ dξ (x를 지나는 유량, ≥0), Q(b) = 0, Q(−a) = ṁ_out. 그러면
  N_C = 2ω_⊥∫_{−a}^{b} x Q dx = −ṁ_out a² ω_⊥ + ω_⊥∫ x²|ṁ(x)|dx = −(ṁ_out a² + İ_⊥) ω_⊥,
  (İ_⊥ = −∫x²|ṁ(x)|dx: 질량중심 고정, 1차원 모델의 횡관성 변화율.)
  → Meirovitch 식은 **I ω̇ + ω×Iω = M_ext − (İ + ṁ_out a²) ω_⊥** 과 같다. **리드 식과 일치.**
- 두 문헌의 "차이"의 정체: Meirovitch는 İ·ω를 따로 쓰지 않고 내부 유동의 코리올리 토크 N_C에 포함시켰다. Eke (3.18)는 그 코리올리 모멘트가 −(İ·ω + jet damping + whirl항)임을 보였다. 같은 물리량을 다르게 묶은 것이다.

### 3.4 Buglia, Young, Timmons, NASA TR R-110 (1961) (NTRS 19980228448) — 직접 읽음
- "Analytical Method of Approximating the Motion of a Spinning Vehicle with Variable Mass and Inertia Properties Acted Upon by Several Disturbing Parameters", NASA TR R-110. 파일 `pdf/buglia_trr110.pdf`. 보고서 쪽 = pdf 쪽 − 6.
- 식 (4), p.5: dH_T/dt = dH_c/dt + ω_c×H_c + ṁ r_e×(ω_c×r_e − V_e). (jet 효과 포함 각운동량 변화율.)
- 식 (9)–(10), p.5: (I_X ṗ + İ_X p) i + (I ω̇_Y + İ ω_Y + I_X p ω_Z + ṁ r_e² ω_Y) j + … = M.
  **I ω̇_Y + I_X p ω_Z + c' ω_Y = M_Y,  c' = ṁ r_e² + İ** ("pitch and yaw damping coefficient", 기호표 p.2).
- 부록 식 (A5), p.18 (pdf 24): I_Y q̇ + (I_X − I_Z) r p + I_XZ(p² − r²) + İ_Y q + ṁ r_{e,X}² q = ΣM_Y. "moment equations including jet damping".
- ṁ의 부호는 기호표에서 찾지 못했다. c'가 감쇠계수이고 İ < 0 (Table I: I = 34.15 − 0.88t)이므로 **ṁ는 양의 유출률**로 해석된다. 롤 식에는 jet damping이 없다 (점 노즐).
- 리드 식과 **완전히 같은 형태**다 (I·q̇ = M − (İ + ṁ l_e²) q).

### 3.5 결론 (질문 3)
- **리드의 식은 세 NASA 문헌과 일치한다.** İ·ω 항을 포함하는 것이 맞다 (Eke 4.11, TR R-110 A5). Meirovitch는 İ를 명시하지 않지만, 그의 코리올리 토크를 적분하면 같은 −(İ + ṁ a²)ω가 나온다.
- 내부 유동 처리: 리드의 "내부 상대유동 무시"라는 표현은 정확하지 않다. İ·ω와 ṁ l_e² 항은 **바로 내부 가스 유동의 코리올리 모멘트**다 (Eke 3.18). 실제로 무시되는 것은 (1) whirl 항 ∫ρ ω×(p×v_r)dV (축대칭이면 0), (2) 비정상 상대 각운동량 M_H (정상 연소면 0), (3) 출구면 유한 크기 (R_e²/4 항)이다. 문서에는 "축대칭·정상 내부유동, whirl 무시, 점 노즐"이라고 쓰는 것이 정확하다.
- 질량중심 이동: Meirovitch는 CM 고정을 가정한다. Eke는 Ĩ를 그 순간의 중심 관성으로 두고 기체 고정 기준계 미분을 쓴다 (리드의 정의와 같다). CM이 크게 움직이는 경우의 추가 항은 Eke 식 체계 안에 들어 있다 (병진식 (3.1)–(3.9)의 r*, F_C1, F_C2).
- 크기 감각: İ ≈ −ṁ_out (k_p² + d_p²) (소모 추진제의 회전반경과 CM 거리). 따라서 순 감쇠 ≈ ṁ_out (l_e² − k_p² − d_p²). 노즐이 가장 멀리 있으므로 보통 양(감쇠)이다.
- 병진식 참고 (Eke 3.8–3.9, p.33–34): F_C2 = −2ω×∫ρ r (v_r·n)dS ≈ −2ṁ_out ω×r_e (코리올리 힘). 회전 질문 범위 밖이지만 6DOF 병진식 정의(a°가 무엇의 가속도인지)에 따라 필요할 수 있다.

### 3.6 우리 모델에 대한 의미
- 피치/요: I_t q̇ = M_aero + M_thrust − (İ_t + ṁ l_e²) q 를 그대로 쓴다. 롤은 I_x ṗ = M_x − (İ_x + ṁ R_e²/2) p (Eke 4.13 형태; R_e = 노즐 출구 반지름)를 원하면 추가한다.
- İ_t는 질량 특성 테이블을 시간 미분해서 얻는다 (CM 기준, 기체축). 피치 감쇠 크기 비교: 공력 감쇠 ½ρV²SD·(D/V)·|C_mq| vs jet 감쇠 ṁ l_e². 고고도에서는 jet damping이 지배적이 된다.

---

## 4. 검증 데이터: 핀 없는 세장 회전체의 측정 피치 감쇠

### 4.1 Bond & Packard, NASA TN D-859 (1961) (NTRS 20040006386) — 직접 읽음
- Bond, R., Packard, B. B., "Unsteady Aerodynamic Forces on a Slender Body of Revolution in Supersonic Flow", NASA TN D-859, Ames, 1961. 파일 `pdf/bond_tnd859.pdf`. 보고서 쪽 = pdf 쪽 − 1.
- **형상 (p.8, 직접 읽음):** 포물선 원호(parabolic arc) 노즈 + 원통, 세장비 10.
  R(x) = (x/90)(30 − x) [in], 0 ≤ x ≤ 15 in;  R(x) = 2.5 in, 15 ≤ x ≤ 50 in.
  → L = 50 in, D = c̄ = 5 in, 노즈 길이 3D, 끝에서 기울기 0 (접선 노즈). 기저 면적 S = 19.635 in².
- **시험 (p.8):** Ames 14-Foot Transonic Wind Tunnel과 Unitary Plan Wind Tunnels. α = 0°, 진동수 10 cps (M = 1.1에서 k = ωl/a = 5π/72). 회전축 b/l = 0.4, 0.5, 0.6 (b = 기수로부터 회전축까지 거리). **진폭, 레이놀즈수, 천이 조건은 보고서에 없다.** 실험 데이터의 원 보고서도 인용되지 않았다.
- **계수 정의 (p.2–3):** C_m = M/(q∞ S c̄), S = 기저 면적, c̄ = 기저 직경. C_mα̇ + C_mq = ∂C_m/∂(α̇c̄/V) + ∂C_m/∂(qc̄/V) (**V로 나눔, 2V 아님**). C_mq+C_mα̇ < 0 이 감쇠. C_mα > 0 이 불안정 (그림 3의 양수 값이 세장체식 2v/(Sc̄) − 2(l−b)/c̄와 일치함을 확인).
- **이론식 (p.7, 식 12–13):** C_mα = 2v/(Sc̄) − (2/c̄)(l − b) + ω²I/(q∞Sc̄);  **C_mα̇ + C_mq = −(2/c̄²)(l − b)²** ("independent of Mach number and frequency"). Sacks 식 (58)과 같다 (S_r = S_b, l_r = c̄).
- **측정값 (직접 읽음, 그림을 300 dpi로 렌더링해 기호 중심 픽셀을 격자선으로 보정).**
  그림 4 (pdf 27, p.26) "Effect of increasing Mach number on C_mα̇ + C_mq", 값은 −(C_mq + C_mα̇):

  | M | b/l = 0.4 | b/l = 0.5 | b/l = 0.6 |
  |---|---|---|---|
  | 1.1 | 64.5 | 48.1 | 30.0 |
  | 1.2 | 58.3 | 40.3 | 20.1 (축 하한선 위에 그려짐) |
  | 1.6 | – | 68.5 | 62.3 |
  | 2.0 | – | 76.6 | 60.4 |
  | 2.4 | – | 89.6 | 71.5 |

  그림 2 (pdf 25, p.24) M = 1.1, 1.2 값: 1.1 → 64.3 / 48.9 / 30.0; 1.2 → 58.0 / 40.1 / 20.0. 그림 2와 4의 차이는 최대 0.8 (M=1.1, b/l=0.5).
  **판독 불확도:** 픽셀 판독 자체 ±0.3, 그림 간 불일치 포함 **±1** (계수 단위). 실험 자체의 불확도는 보고서에 없다.
- 정적 C_mα (그림 3, pdf 26, p.25; 같은 방법으로 판독, ±0.05):

  | M | b/l = 0.4 | 0.5 | 0.6 |
  |---|---|---|---|
  | 1.1 | 5.40 | 7.37 | 9.22 |
  | 1.2 | 5.28 | 7.48 | 9.50 |
  | 1.6 | – | 8.09 | 11.80 |
  | 2.0 | – | 8.79 | 12.51 |
  | 2.4 | – | 9.18 | 12.49 |

- **세장체(Sacks/부가질량) 예측 (유도; 내가 계산):** V = 844.30 in³, x_V = 28.372 in, x_cp = l − V/S = 7.000 in.

  | b/l | C_mα | C_mq | C_mα̇ | C_mq + C_mα̇ |
  |---|---|---|---|---|
  | 0.4 | +5.2 | −43.2 | −28.8 | −72.0 |
  | 0.5 | +7.2 | −38.4 | −11.6 | −50.0 |
  | 0.6 | +9.2 | −37.6 | +5.6 | −32.0 |

  (C_Nq = 2(l−b)/c̄, C_Nα̇ = 2V/(S c̄) = 17.2; 모두 q c̄/V 기준.)
- **비교:** M = 1.1–1.2에서는 측정값이 세장체 예측보다 약간 작다 (b/l = 0.4: 64.5 vs 72; 0.6, M=1.2: 20 vs 32). M ≥ 1.6에서는 측정값이 **훨씬 크다** (b/l = 0.5: 68.5/76.6/89.6 vs 50, 즉 +37%/+53%/+79%; b/l = 0.6: 62.3/60.4/71.5 vs 32, 즉 약 +90~120%). 저자: 선형화 세장체 이론(마하수 의존)이 고마하에서 경향을 더 잘 따른다 (p.8–9).
- **우리 모델에 대한 의미:** (1) 순수 세장체 감쇠는 M ≥ 1.6에서 감쇠를 크게 과소평가한다 (보수적이지만 오차가 큼). (2) 검증 케이스로 이 물체 (L/D = 10, 접선형 포물선 노즈 3D)를 그대로 쓸 수 있다: α = 0, 회전축 b/l = 0.4–0.6, M = 1.1–2.4. 기준길이 c̄, 기준면적 기저면적, q̂ = qc̄/V (2V 아님) 를 맞춰야 한다. (3) α = 0 진동 데이터이므로 점성 횡류 항(α² 차수)은 거의 기여하지 않는다. 즉 이 차이는 (내 해석으로는) 비점성 압축성 효과(및 경계층/기저 효과)이고 섹션 2의 점성 횡류 항으로는 설명되지 않는다.
- 참고: 다른 후보로 Lessing & Butler, NASA Memo 6-5-59A (NTRS 19980228050, 직접 확인)의 "body alone" 감쇠 데이터가 있으나 F-104형 동체(캐노피, 흡입구 포함, 회전체 아님)이고 날개 면적/MAC로 무차원화되어 있어 **부적합**하다.

---

## 5. 대기 구간 자세 명령과 바람 처리

- 근거: 조사 노트 "대기 구간 자세 명령과 바람·돌풍 처리" (2026-12-12). 모든 출처는 ntrs.nasa.gov에서 받아 직접 열었다. 이 절에서는 2차 출처를 쓰지 않았다.
- 쪽 표기: "원문 p.X / PDF p.Y". 라벨 "이미지 확인"은 식·표를 PNG로 렌더링해 확인했다는 뜻이다. "(판단)"은 노트에 적힌 판단 표시를 그대로 옮긴 것이다.
- D4 REFERENCES.md 3절(Hanson 1995, Picka & Glenn 2011, Dukeman & Hill 2008)의 내용은 반복하지 않는다.

### 5.0 결론 먼저
- **명령은 발사 전에 만든 개루프 자세 표다.** 조사한 모든 기체(Saturn V, Shuttle, Ares I, SLS)가 그렇다. 표는 "바람 없는(또는 예측 바람) 대기에서 받음각 0(무양력) 중력선회"가 되도록 설계된다. Saturn V는 시간 함수 피치 틸트 프로그램을 발사 월의 평균 바람으로 편향했다(수개월 전에 프로그램). Shuttle과 SLS는 발사 당일 풍선 측정 바람으로 피치·요 표를 다시 설계해 발사 약 2시간 전에 올렸다. 어느 기체도 비행 중 순간 바람으로 명령을 만들지 않았다. (5.1절)
- **유도가 순간 바람·돌풍을 안다고 가정하면 안 된다.** Saturn V 제어 루프 입력은 플랫폼 자세 오차와 자세율 자이로뿐이었다. Q-ball(받음각 압력계)은 승무원 표시·중단 판단과 원격측정용이었다. Shuttle·Ares I·SLS는 동체 가속도계로 외란을 간접 추정하는 하중 경감을 썼다. 이 경감은 대역이 낮아(시상수 약 5 s, 굽힘 모드 약 1 Hz) 짧은 돌풍에는 거의 반응하지 못한다(Orr & Russell 2022). Orr는 직접 받음각 감지가 발사체에서 "feasible and reliable"하다고 입증된 적이 없다고 쓴다. (5.2절)
- **제어 법칙과 비용** (Greensite, NASA CR-826의 강체 식, 5.3절).
  - 자세 제어(Saturn V가 비행한 방식): 돌풍 각을 그대로 받는다. 불안정 기체에서는 오히려 α > α_w다(CR-826 표 1 기체: α/α_w ≈ 1.70, 자세 편차 0.70 α_w, **유도**). 준정상 짐벌은 δ = −(μ_α/μ_c)·α다(**유도**). 경로는 바람과 함께 흐른다.
  - drift-minimum: 횡가속 0, 짐벌·α는 중간 정도.
  - load-minimum(자세 기준 없이 α 또는 가속도 피드백만): α와 δ의 준정상값이 0이다. 대신 기체가 바람 쪽으로 돌고 drift가 발산한다.
- **비행 실적.** Saturn V는 자세+자세율(가속도계 하중 경감은 AS-501 전에 삭제). Saturn IB는 drift-minimum/가속도계 피드백(비행 시험). Shuttle은 25–95 s 동안 가속도계 하중 경감. Ares I는 Anti-Drift/load relief(평균 q̄α_T 약 7% 감소). SLS는 가속도계 기반 DCA. (5.2, 5.3절)
- **수치.** AS-503(Apollo 8) S-IC 실측: 받음각 최대 피치 2.0°(74.6 s), 요 2.5°(51.4 s). qα 최대 7.1 deg·N/cm²(≈71 kPa·deg). 자세 오차 최대 1.2°(피치)·1.3°(요). 평균 짐벌 최대 0.5°. Q-ball 중단 한계 2.2 N/cm²(3.2 psid), 실측 최대 0.48 N/cm². Shuttle은 Mach별 (α, β, q̄) 허용 영역("squatcheloid")을 쓰고 α 목표 −4°, β 목표 0°였다. (5.4절)
- **명령 각속도 제한.** Shuttle 롤 명령: 9°/s 램프 → 1/(0.5s+1) 필터 → ±10°/s 제한(그림 판독). Saturn IGM: "LIMIT RATE OF THE STEERING COMMANDS" 블록. Saturn V는 tilt-arrest로 S-IC 말기 피치 자세를 고정했다(엔진 고장 시 chi-freeze 일정도 있음). 하중 경감 이득은 시간에 따라 램프로 켜고 끈다(Shuttle 25→30 s, 70→95 s; S-IC AGE 제안 55→60 s, 100→105 s). (5.5절)
- **해석에서 돌풍은 모르는 외란으로 둔다.** 준정상 바람 프로파일(합성 95% 프로파일 또는 측정 바람)에 1−cos 돌풍을 겹치거나(Shuttle 1972 Type I 프로파일: "buildup shear; superimposed gust") 따로 해석해 하중을 더한다. SP-8035의 권장 설계 돌풍(7.65 m/s, 파장 30–275 m)과 MSFC의 0.85 계수는 6.2절 참조. (5.6절)

### 5.1 대기 구간 명령은 발사 전에 만든 개루프 표다
요점: 대기 구간 명령은 모든 대상 기체에서 사전 계산한 개루프 표(시간 또는 속도의 함수)다. 설계 목표는 무양력(α≈0) 중력선회다. 바람은 월별 통계(Saturn) 또는 발사 당일 측정(Shuttle·SLS)으로 발사 전에 반영한다. 비행 중 측정 바람으로 명령을 만드는 기체는 없었다.

- **Saturn V** — Haeussermann, NASA TN D-5869 (NTRS 19700023342), 원문 p.1 / PDF p.9, **직접 읽음**: "Structural loads from aerodynamic forces are kept as small as possible by controlling the vehicle with a minimum angle of attack; therefore, in this first stage flight, a standard tilt program is used and guidance corrections are not introduced before the early part of the second stage flight."
- **Saturn V** — TN D-5869, 원문 p.10 / PDF p.18, **직접 읽음(이미지 확인)**: "An attitude/attitude-rate control scheme is used for the Saturn V. This control technique in conjunction with a wind-biased tilt program has proven adequate in maintaining structural loads within acceptable limits."
- **Saturn V 비행 순서** — Saturn V Flight Manual SA-503 (MSFC-MAN-503, NASA-TM-X-72151, NTRS 19750063889), 원문 p.2-1 / PDF p.24, **직접 읽음**.
  - 수직 상승(약 450 ft) 중 타워 회피 요 기동 → "a tilt and roll maneuver is initiated to achieve the flight attitude and proper orientation for the selected flight azimuth"
  - "From the end of the tilt maneuver to tilt-arrest, the vehicle flies a pitch program (biased for winds of the launch month) to provide a near zero-lift (gravity-turn) trajectory. Tilt-arrest freezes the pitch attitude to dampen out pitch rates prior to S-IC/S-II separation."
  - 최대 동압 약 740 psf, 이륙 후 1분 16초.
- **Saturn V 사건 시각** — 같은 문서, 원문 p.2-3 / PDF p.26(그림 2-1), **직접 읽음**: Begin Tower Clearance Yaw 1.4 s, End Yaw 9.4 s, Pitch and Roll Initiation 10.0 s, End Roll 29.0 s, Mach 1 60.3 s, Max q 76.0 s, Begin Tilt Arrest 147.0 s. 원문 p.3-5 / PDF p.47: "The roll program is terminated when flight azimuth is reached, and the pitch program continues to tilt-arrest."
- **Saturn V AS-503 비행 평가** — MPR-SAT-FE-69-1 (NASA-TM-X-61651, NTRS 19690015314), 원문 p.11-2 / PDF p.284, **직접 읽음**: "During S-IC stage burn, attitude steering commands are the result of the preprogrammed yaw and roll maneuvers and the time tilt pitch program. At the initiation of IGM during S-II burn, attitude steering commands become the result of guidance system computations."
- **Saturn 바람 편향은 수개월 전에 정함** — Sharp, NASA CR-61375 (1971/72, NTRS 19720011005), 원문 p.1-2 / PDF p.11, **직접 읽음**: "Pitch plane wind biasing now used on Saturn/Apollo flights ... the wind biasing depends on accurate statistical prediction of the expected wind, since current launch rules require the biasing program to be programmed several months before the flight."
- **Saturn V 편향의 효과** — SA-503 Flight Manual, 원문 p.2-16 부근 / PDF p.39, **직접 읽음**: "Trajectory wind biasing reduces flight loads. Wind biased trajectories are used for launch months with predictable wind speed magnitude and direction."
- **Space Shuttle** — Minott, Peller, Cox, "Space Shuttle Digital Flight Control System" (1976, NTRS 19760024058), 원문 p.272 / PDF p.2, **직접 읽음**: "Five seconds after lift-off, commands are issued to accomplish the pitch-over and roll-to-flight-azimuth maneuvers. ... The guidance system commands an open loop pitch program versus time. The trajectory is shaped to minimize gimbal angle requirements and to balance the weight penalties associated with positive and negative airloads due to winds and gusts." 2단은 "predicted dynamic pressure of 25 psf"에 해당하는 시각에 유도 루프를 닫고 선형 탄젠트 조향을 한다.
- **Shuttle 운용기 DOLILU** — Harrington, "Space Shuttle Day-of-Launch Trajectory Design Operations" (JSC-CN-24725, NTRS 20110003654), 원문 p.2 / PDF p.3, **직접 읽음**: 1단 조향·스로틀 명령을 발사 당일 풍선 측정 바람으로 다시 설계한다. "About two hours before lift-off, the design is frozen and I-loads are uplinked to the Space Shuttle."
- **Shuttle DOLILU 설계 목표** — 같은 문서, 원문 p.7 / PDF p.8, **직접 읽음**.
  - "The DOLILU design targets an optimal angle-of-attack (Alpha) schedule to negative four degrees which reduces wing loading during ascent, targets angle-of-sideslip (Beta) to zero degrees"
  - 1단계 3DOF 설계에는 약 15,000 ft 저역 통과(Martin-Graham)한 바람을 쓴다("removes wind features which are not considered to be persistent").
  - 2단계 6DOF는 필터하지 않은 바람으로 "centering the trajectory on the induced Alpha and Beta spikes".
  - "The resultant pitch and yaw I-Load tables are referenced to thirty specific velocities."
- **Shuttle 기내 바람 표** — 같은 문서, 원문 p.7 / PDF p.8, **직접 읽음**: "an eight point table represented by north and east components of the wind. The wind points from the surface to 70,000 ft are used to approximate the wind velocity and therefore mach." 이 표는 발사 전 측정값이다. 비행 중 측정이 아니다.
- **Ares I** — Jang, Hall 외, "Ares I Flight Control System Design" (M10-0788, NTRS 20100035660), 원문 p.3 / PDF p.3, **직접 읽음**: "Moments after lift-off, an open-loop optimal guidance command steers Ares I to fly a gravitational turn to aim zero total angle of attack in a nominal trajectory." 그 앞에 타워 회피용 "optimal fly away guidance command"가 있다.
- **SLS** — Wall, Orr, VanZwieten, "SLS Ascent Flight Control Design" (AAS 14-038, NTRS 20140008731), 원문 p.3 / PDF p.3, **직접 읽음**: "Guidance is open loop during the boost phase, with steering commands stored as lookup tables in the flight computer prior to launch." "open loop guidance initiates pitch and yaw steering to begin a zero load factor (gravity turn) trajectory while simultaneously rolling the vehicle to a crew heads-down orientation. During the period of maximum dynamic pressure, the vehicle is commanded to steer to zero angle of attack in accordance with the day-of-launch trajectory design that is based upon prelaunch wind measurements."
- **중력선회 명령의 일반형** — Orr & Russell, "A Modern Load Relief Guidance Scheme for Space Launch Vehicles" (AAS 22-111, NTRS 20220000587), 원문 p.1–2 / PDF p.1–2, **직접 읽음**.
  - χ̇ = (g/V)·sin χ. "This profile, designed offline and determined from a lookup table or polynomial approximation ... For most launch vehicles, the turning rate χ̇ is on the order of one to two degrees per second."
  - 바람을 미리 알면 "wind biasing"으로 궤적 모양을 발사 전에 바꾼다.
  - 원문 p.9 / PDF p.9: Saturn은 "mean monthly winds were used to shape the first-stage open-loop attitude command profile", Shuttle은 월평균 + 당일 갱신.
  - 주의: 저자는 Mclaurin Aerospace 소속이다. NTRS에 실린 NASA 지원 논문이다.
- **Atlas/Centaur** — NASA SP-8035 (NTRS 19700027637), 원문 p.11 / PDF p.17, **직접 읽음(SP-8035 본문만)**: "reference 17 describes a biased pitch program to decrease the wind-induced angle of attack". 참고문헌 17은 원문 PDF p.34의 "White, M.E.: Surveyor Mission Launch Wind Constraints at AMR for Month of March" 1964이다. 참고문헌 17 원문은 읽지 않았다.

### 5.2 제어 루프는 자세·자세율(+가속도계)만 쓰고 바람을 재지 않는다
요점: 제어 루프 입력은 관성 플랫폼(IMU) 자세와 자세율 자이로다. 하중 경감이 있는 기체는 여기에 동체 횡가속도계를 더했다. 순간 바람을 직접 재는 센서는 제어에 쓰이지 않았다. Saturn V의 Q-ball은 표시·중단 판단용이었다. 가속도계 하중 경감과 SLS·Ares의 외란 관측기는 바람이 만든 힘을 사후에 저대역으로 추정할 뿐이다.

- **Saturn V 제어 입력** — AS-503 평가, 원문 p.11-2 / PDF p.284, **직접 읽음**: FCC는 "processes and combines attitude error signals from the LVDA and angular velocity signals from the Control-EDS Rate Gyros". TN D-5869 원문 p.1 / PDF p.9: "Rate gyroscopes provide attitude stabilization; some vehicle configurations require additional accelerometer control to reduce wind loads."
- **Saturn 가속도계 제어 법칙 (조건부)** — TN D-5869 원문 p.10 / PDF p.18, **직접 읽음(이미지 확인)**.
  - 식 (3) "β = a₀Δφ + a₁φ̇ + [g₂ÿ]". ÿ는 "lateral acceleration measured by a body-mounted accelerometer".
  - "a₀, a₁, and g₂ are gain factors which must be properly selected to produce the drift-minimum or load-minimum condition."
  - 식 (4) "ÿ = (N'/m)α + (R'/m)β + l_a φ̈".
  - "Should a structural load relief become necessary ..., accelerometer control will be added". 즉 Saturn V 기본 비행형에는 가속도계 항이 없었다.
  - Saturn V 이득 표(TN D-5869 표 3)와 제어 주파수 0.08–0.2 Hz는 7.2, 7.3절 참조.
- **Saturn V 하중 경감 삭제** — Orr & Russell 2022 원문 p.5 / PDF p.5, **직접 읽음**: "despite being baselined for the Saturn V, load relief was eventually deleted prior to the launch of AS-501 in 1967". 이유는 "analog filter hardware limitations, late changes in the definition of the winds environments, and concerns that the critical bending moments for Saturn V were dominated by the thrust vectoring loads". (Orr가 인용한 원 보고서 9, 10은 읽지 않았다.)
- **Saturn V Q-ball 용도** — AS-503 평가 15.3.4절 / PDF p.373, **직접 읽음**: "The angle-of-attack dynamic pressure is sensed by a Q-Ball with redundant outputs. One output is displayed in and telemetered from the spacecraft; the other is telemetered from the Instrument Unit (IU). The angle-of-attack abort limit was 2.2 N/cm² (3.2 psid) on AS-503. The maximum delta pressure recorded on the flight was 0.48 N/cm² (0.7 psid) at approximately 75 seconds." SA-503 Flight Manual 원문 p.3-5 / PDF p.47: qα 계기는 "effective as an abort parameter only during the high q flight region from +50 seconds to +1 minute 40 seconds".
- **Shuttle 센서와 하중 경감** — Shuttle DFCS 1976 원문 p.276 / PDF p.6, **직접 읽음**: "The system uses both rate gyros and lateral accelerometers as basic stabilization sensors; inertial measuring unit (IMU) gimbal data are used for certain attitude hold and attitude command modes." 가속도계는 두 세트(오비터 앞·뒤)다. 원문 p.272 / PDF p.2: "During regions of high dynamic pressure, a load relief system in both pitch and yaw minimizes airloads ... accomplished by lateral and normal accelerometer feedbacks blended into the attitude command system starting at 25 seconds into the flight. After the region of high dynamic pressure passes, the load relief function is blended out (95 seconds)."
- **Shuttle 피치 축 구성** — Shuttle DFCS 1976 원문 p.282 / PDF p.12, 그림 3 "Mated-Ascent Pitch Axis Control", **직접 읽음(이미지 확인)**. 그림 판독값이다.
  - 피치 프로그램 θ_c − IMU θ → KAQ.
  - 앞·뒤 법선 가속도(N_z)를 섞어(그림의 1.2, 0.2) "ACCEL REF"(V의 함수)와 비교 → K_z/(τs+1)(τ 판독 불확실).
  - SRB 자이로 율 피드백.
  - K_z 일정은 25 s부터 올라 30–70 s 약 0.03, 95 s에 0. KAQ는 1.0 → 0.6(25–30 s), 70–95 s에 복귀.
- **Shuttle 가속도계 피드백의 성격** — Orr & Russell 2022 원문 p.5 / PDF p.5, **직접 읽음**: "A reference acceleration function provided an error signal that drove the vehicle normal acceleration to its pre-launch design profile." STS-1에서 "the vehicle's load relief law closely tracked the reference angle of attack profile"(원문 p.6).
- **Ares I** — M10-0788 원문 p.7 / PDF p.7, **직접 읽음**: AD 알고리즘은 "force and moment balance feedbacks using input data from rate gyros and accelerometers". 외부 힘·모멘트는 "aerodynamics, TVC offsets, gusts, winds, etc."에서 온다. "The actual implementation includes low-pass filtering to keep noise from causing undesired results, and to keep the response frequencies of the AD low to avoid coupling with the structural vibrations."
- **SLS** — AAS 14-038 원문 p.5 / PDF p.5, **직접 읽음**: DCA는 "constructing estimates of unmeasurable dynamical variables, like angular acceleration. These estimates are used to deduce the magnitude of external disturbances". 원문 p.9 / PDF p.9: "The primary function of the lateral force balance action is to provide load relief by reducing vehicle angle of attack using measured acceleration." 슬라이드 p.11 / PDF p.25: "We take quantities we know ... and estimate quantities we don't know and can't measure ... similar (linear) implementations were used on Ares, Shuttle, etc."
- **직접 받음각 감지의 한계** — Orr & Russell 2022 원문 p.5 / PDF p.5, **직접 읽음**: 압력식 센서는 "none have been shown reliable and accurate enough in the critical transonic regime". 원문 p.2 / PDF p.2: "the ability of a control scheme to respond to short-period gusts (e.g., gust penetration) is limited when typical large rocket flight control system bandwidths have time constants on the order of 5 seconds and the lowest vehicle bending modes are near 1 Hz. As such, designers tend to focus on mitigating quasi-steady winds."
- **관성 추정 받음각(바람 제외)** — Orr & Russell 2022 원문 p.7–8 / PDF p.7–8, **직접 읽음**: GPS 보조 INS로 "angle-of-attack estimates (excluding wind) with errors on the order of a few tenths of a degree". 발사 전 바람 표를 더한 합성 α 추정을 제안한다. 당일 바람 표 오차는 "an additional 1-2 degrees of angle of attack error"를 더한다(원문 p.18 / PDF p.18). 즉 이 제안 방식도 순간 돌풍은 모른다.
- Saturn IB 하중 경감 비행 시험은 Orr 2022의 요약만 읽었다: "In the case of the Saturn IB, load relief was flight tested and shown to provide measurable reductions in transient loads"(원문 p.5). 원 보고서는 찾지 못했다(미해결 문제 참조).

### 5.3 바람 응답 제어 원리: 자세 제어, drift-minimum, load-minimum
요점: 강체 피치면의 고전 결과는 Greensite(NASA CR-826)에 식으로 나온다. 자세 이득 K_θ와 받음각(또는 가속도) 이득 K_α의 배분이 결과를 정한다. 자세 제어는 α를 그대로 받는다. drift-minimum은 횡가속을 0으로 만든다. load-minimum(K_θ=0)은 α와 짐벌을 0으로 만드는 대신 기체가 바람으로 돌고 경로가 발산한다. 준정상에서는 어느 법칙이든 짐벌이 α에 비례한다(δ = −(μ_α/μ_c)α, 유도). 그래서 α를 줄이는 법칙은 짐벌도 줄인다.

- **Greensite 모델** — Greensite, "Analysis and Design of Space Vehicle Flight Control Systems, Vol. VII – Attitude Control During Launch", NASA CR-826 (1967, NTRS 19670024702), 원문 p.9 / PDF p.15, **직접 읽음(이미지 확인)**.
  - 식 (2) z̈ = −((T_T−D)/m)θ − (L_α/m)α + (T_c/m)δ
  - 식 (3) θ̈ = μ_α α + μ_c δ
  - 식 (4) α = θ + ż/V + α_w
  - "α_w = gust angle of attack = −V_w/V", μ_α = L_α ℓ_α/I, μ_c = T_c ℓ_c/I
  - 식 (5) "δ = −K_A(K_R θ̇ + K_θ θ + K_α α)". 원문 p.10 / PDF p.16: "In an attitude control system, K_θ = 1. ... One may also sense normal acceleration rather than angle of attack for use as a feedback control variable. This will generally lead to the same type of autopilot properties."
  - 주: θ는 기준 궤적에 대한 자세 편차이고, 명령은 0이다. 즉 명령은 바람을 모른다.
- **계단 돌풍의 최종값** — CR-826 원문 p.11 / PDF p.17, **직접 읽음(이미지 확인)**: 극이 모두 안정이면 "in the steady state, θ, δ, and α are all zero and the vehicle drifts in the negative z_I direction with a velocity ż = V_w."
- **준정상 식** — CR-826 원문 p.12 / PDF p.18, **직접 읽음(이미지 확인)**: drift가 회전보다 훨씬 느리므로 θ의 도함수를 0으로 둔다.
  - (12) θ_ss = −(μ_c K_A K_α − μ_α)/[μ_c K_A(K_θ+K_α) − μ_α] · (ż_ss/V + α_w)
  - (13) α_ss = K_A K_θ μ_c/[μ_c K_A(K_θ+K_α) − μ_α] · (ż_ss/V + α_w)
  - (14) δ_ss = −K_A K_θ μ_α/[μ_c K_A(K_θ+K_α) − μ_α] · (ż_ss/V + α_w)
  - (15) z̈_ss/V = −V a₀/[…] · (ż_ss/V + α_w)
- **Drift Minimum** — CR-826 원문 p.13 / PDF p.19, **직접 읽음(이미지 확인)**.
  - "This shows that z̈_ss = 0 whenever B₀ = 0, regardless of the wind input. Hoelker(4) calls this the Drift Minimum condition."
  - 조건 식 (17): (μ_c K_A K_α − μ_α)/(μ_c K_A K_θ) = L_α/(T_T−D) · (1 + ℓ_α/ℓ_c).
  - 표 1 기체에서 K_α = 1.80이면 B₀ = 0이고 drift가 "reduced by a factor of 50".
  - "an aerodynamically unstable vehicle will generally require some finite value for K_α in order that the drift minimum condition (17) be satisfied."
  - K_α를 더 키우면 "the vehicle will drift into the wind", 운동은 불안정.
- **Load Minimum** — CR-826 원문 p.14 / PDF p.20, **직접 읽음(이미지 확인)**.
  - "the quasi steady-state values of α and δ are zero if K_θ = 0, regardless of the gust magnitudes. The condition K_θ = 0 is called the Load Minimum(4) condition."
  - 식 (18) θ_ss = −(ż/V + α_w), 식 (19) z̈/V = ((T_T−D)/mV)(ż/V + α_w).
  - "This indicates that the vehicle will turn into the wind and the lateral drift will be opposite to the direction of wind velocity. The motion is unstable, since B₀ < 0. However, this may not be objectionable for short periods".
  - 표 1(max q 대표값): μ_α = 3.75, μ_c = 4.54, K_A = 2, K_R = 0.4, V = 1320 ft/s. K_R의 단위는 원문 표에 "sec⁻¹"로 인쇄되어 있다(PDF p.20, 진행자가 직접 확인). 그러나 식 (5)에서 K_R θ̇가 각도여야 하므로 차원은 s이고, 이 문서의 계산은 0.4 s로 쓴다.
  - 원문 p.15 / PDF p.21: 0.10 rad 계단 돌풍 아날로그 모의에서 회전 과도는 "damp out in less then 2 seconds". 자세 제어(K_α=1)는 결국 ż = V_w = 132 ft/s로 drift.
- **Greensite의 설계 상충** — CR-826 원문 p.7 / PDF p.13, **직접 읽음**: "the induced angle of attack in response to winds ... must be limited, to avoid loss of control. ... On the other hand, it is necessary to minimize deviations from the nominal trajectory, since excessive guidance corrections result in payload penalty. These are conflicting requirements." 제어 능력 조건 T_c δ_max ℓ_c > L_α α_max ℓ_α와 "reduce α_max by 30-50 percent"는 7.7절 참조.
- **현대 표기와 세 번째 조건** — Orr & Russell 2022 원문 p.2–4 / PDF p.2–4, **직접 읽음**.
  - 식 (2) β_c = −k_p φ_y − k_d ω_y − k_z z̈_B
  - 식 (7) k_p = (I_yy ω_c² + N_α X_cp)/(−X_G F_R), 식 (8) k_d = I_yy 2ζ_c ω_c/(−X_G F_R)
  - PD만 쓰면 drift root는 "neutrally stable"이다. 식 (9) 공력 이득여유 GM_a = 20 log₁₀(X_G F_R k_p/(N_α X_cp)), "typical to select ω_c ... GM_a ≥ 6 dB".
  - 가속도계를 α 피드백으로 바꾼 식 (12) β_c = −k_p′ φ_y − k_d′ ω_y − k_α α
  - drift-minimum은 식 (13) β_c = −(1−κ)k_p′ φ_y − k_d ω_y − κ k_p′ α에서 "κ ≈ 0.4 for a typical launch vehicle near maximum dynamic pressure"
  - load-minimum은 k_p′ = 0
  - 셋째 조건: "Attitude-error minimum control ... While transient loads due to wind are reduced, the vehicle will reach a drift velocity equal to the lateral wind velocity ... In the ideal case, the attitude response to a wind input is identically zero due to pole-zero cancellation."
  - 경고: "time constants for 'steady state' may be on the order of the entire launch trajectory! ... useful loads reductions are difficult to realize in practice, particularly due to stability concerns with the use of accelerometer feedback".
- **법칙 비교 수치** — Sharp, NASA CR-61375 (Northrop-Huntsville, MSFC 계약), **직접 읽음**.
  - 원문 p.1-1 / PDF p.10: 불안정 기체는 "they tend to head away from the wind with simple attitude control systems, a situation that increases bending moments and reduces controllability".
  - 원문 p.1-2 / PDF p.11: 가속도계와 받음각계는 "give equivalent rigid body responses".
  - 원문 p.1-3 / PDF p.12: drift minimum은 "originally designed to reduce drift on the Saturn I-B, a by-product being reduced loads".
  - 원문 p.1-4 / PDF p.13(이미지 확인), 그림 1-3: AGE 법칙은 자세율 a₁, 가속도계 g₂, e₁의 세 피드백이고 자세 기준이 없다. "the success of AGE stems from the lack of any attitude reference at all".
  - Saturn V(원문 p.3-1 / PDF p.19): "The Saturn V does not have a load problem with the current AC system ... only about one degree of gimbal angle required to trim the vehicle in the worst case synthetic wind". frozen-time 해석에서 AGE는 AC 대비 굽힘 모멘트 약 23% 감소, DM은 약 4.5%(원문 p.3-4 / PDF p.21). 가변 시간 해석에서는 17–33% 감소.
  - Skylab 기체(원문 p.3-18–3-19 / PDF p.36–37), 표 3-2와 표 3-3:

    | 법칙 | 표 3-2 말단 drift 속도 (m/s) | 표 3-3 최대 굽힘 모멘트, 돌풍 때 (10⁶ N·m) | 표 3-3 최대 굽힘 모멘트, 후반 비행(램프 아웃) 때 (10⁶ N·m) |
    |---|---|---|---|
    | AC | 50.0 | 41.0 | 과도 없음 |
    | AGE | −17.0 | 16.0 | 13.0 |
    | Load Minimum | −100.0 | 14.0 | 23.0 |

    (표 3-3은 합성 피치 바람, STA 26 m의 값이다.) Load minimum은 "allowed sizable trajectory and attitude divergence"(원문 p.3-17 / PDF p.35). 이 연구에서 load minimum은 탈락했다.
  - 결론(원문 p.4-1 / PDF p.50): AGE는 AC 대비 "reductions are typically 10-30 percent with measured winds and 30-60 percent with synthetic winds"이고 "AGE is less effective in reducing loads caused by measured winds".
- **Ares I 실효** — Orr & Russell 2022 원문 p.6 / PDF p.6, **직접 읽음**: Ares I load relief는 "mean rigid-body q̄α_T could be reduced about 7% ... a reduction of 5%-15% is typical". 1차 굽힘 모드의 위상 안정화 때문에 load relief가 굽힘 감쇠를 줄여 "actually increasing bending loads" 위험이 있었다.
- **Orr 제안 방식 예(가상 SSTV급 기체, 실제 NASA 기체 아님)** — Orr & Russell 2022 원문 p.18 / PDF p.18, 표 1(2000회 MC), **직접 읽음**.

  | 항목 | 하중 경감 전 | 하중 경감 후 | 변화 |
  |---|---|---|---|
  | 평균 q̄α_T | 108.7 kPa·deg | 78.9 kPa·deg | −38% |
  | 99.865% 분위 q̄α_T | 216.5 kPa·deg | 188.5 kPa·deg | −15% |
  | Mach 1 α | 3.3° | 1.3° | – |
  | 피치율 | 2.2 deg/s | 3.0 deg/s | +36% |

  - 피치율 증가가 load relief의 비용 중 하나다. 결론(p.18): 다단 기체에서는 "a reduction of the load relief bandwidth may be required ... to reduce the drift effects of what is, in essence, a load-minimum feedback scheme".
- **Shuttle 1972 개념 연구** — Patha, Noess, Lines (Boeing), "Space Shuttle Atmospheric Ascent Flight Dynamics" (1972, NTRS 19720013232; 운용기 설계 아님), PDF p.8, **직접 읽음**: 비선형 이득 하중 경감 — "For small values of qα ... λ₃ is set equal to 1.0. As qα becomes larger, λ₃ ... is reduced in magnitude and can result in pure weathercock control". "load relief is used only if the load exceeds a preselected level". 전환 시 "vehicle maximum rates ... < 3 deg/sec".
- **(유도) 준정상 짐벌과 받음각의 관계.** 식 (3)에서 θ̈ = 0으로 두면 μ_α α + μ_c δ = 0이다. 따라서 δ_ss = −(μ_α/μ_c)·α_ss = −(M_α/M_δ)·α_ss이고, 제어 법칙과 무관하다. 식 (13)/(14)의 비로도 같은 결과가 나온다. 같은 돌풍에서 짐벌 요구는 α에 정비례한다.
- **(유도) 순수 자세 제어(K_α=0, K_θ=1)에서 drift가 쌓이기 전(ż≈0).**
  - α/α_w = μ_c K_A/(μ_c K_A − μ_α), θ/α_w = μ_α/(μ_c K_A − μ_α), δ/α_w = −K_A μ_α/(μ_c K_A − μ_α).
  - CR-826 표 1 값(μ_c K_A = 9.08, μ_α = 3.75)이면 α ≈ 1.70 α_w, θ ≈ 0.70 α_w, δ ≈ −1.41 α_w다.
  - 즉 불안정 기체는 바람에서 "고개를 돌려" α가 돌풍 각보다 커진다(CR-61375의 "head away from the wind"와 같다).
  - 고이득 극한(μ_c K_A ≫ μ_α)에서는 α → α_w, δ → −(μ_α/μ_c)α_w다.
- **(판단) 비행 실적 정리 (max-q 구간).**
  - Saturn V: 자세+자세율(AC) + 월별 바람 편향 틸트 프로그램. 하중 경감 없음.
  - Saturn IB: drift-minimum형 가속도계 피드백(설계 목적은 drift 감소, 비행 시험).
  - Shuttle: 자세 명령 + 법선·횡 가속도계 피드백(25–95 s), 당일 바람 설계.
  - Ares I: PID + AD/load relief(가속도계·율 자이로, 저역 통과).
  - SLS: PID + 가속도계 기반 DCA.

### 5.4 하중·자세 요구는 qα 또는 (α, β, q̄) 영역으로 표현하고, 실측 자세 오차는 1° 안팎이다
요점: 하중 요구는 qα(동압 × 받음각) 또는 Mach별 (α, β, q̄) 허용 영역으로 표현했다. 실측 예는 AS-503의 최대 받음각 2.0–2.5°와 qα 7.1 deg·N/cm²다. 자세 오차는 1° 안팎이었다(AS-503 최대 1.2–1.3°).

- **AS-503 S-IC 실측 (표 11-3)** — AS-503 평가, 원문 p.11-9 / PDF p.291, **직접 읽음(이미지 확인)**:

  | 항목 | 피치(시각) | 요(시각) | 롤(시각) |
  |---|---|---|---|
  | 자세 오차 | +1.2° (76.4 s) | −1.3° (3.1 s) | +0.7° (32.3 s) |
  | 각속도 | −1.0°/s (83.0 s) | ±0.6°/s (4–13 s) | +1.3°/s (14.2 s) |
  | 평균 짐벌 | −0.5° (112.8 s) | −0.5° (3.1 s) | +0.2° (31.9 s) |
  | 받음각 | +2.0° (74.6 s) | +2.5° (51.4 s) | — |
  | qα | 7.1 deg·N/cm² (10.3 deg·lbf/in²) | 5.05 (7.32) | — |
  | 법선 가속도 | < 0.4 m/s² | < 0.4 m/s² | — |

  본문: "maximum dynamics were caused by the pitch tilt program, the wind, and wind shears"; "Maximum pitch error was 1.2 degrees at 76 seconds." 원문 p.11-3 / PDF p.285: "The maximum average pitch engine deflection was -0.5 degree due to a wind shear".
- **Saturn V 중단 한계** — **직접 읽음**. Q-ball 2.2 N/cm²(3.2 psid)(AS-503 15.3.4, PDF p.373; 5.2절 인용). LV RATE 한계("LV rates exceed 4 degrees per second ...")는 8.4절 참조(이 절의 근거 노트는 SA-503 Flight Manual 원문 p.3-5/3-6, PDF p.47로 적음). AS-503 ladder 한계: "attitude errors had all reached their 6.0-degree ladder limit"(궤도 단계 기술, 원문 p.11-2 / PDF p.284).
- **Saturn V 설계 바람** — SA-503 Flight Manual 원문 p.1-2 / PDF p.9, **직접 읽음**: "vehicle is designed to withstand 99.9% winds during the strongest wind month" (지상 직립 조건 문맥).
- **Shuttle squatcheloid** — Harrington 원문 p.8 / PDF p.9, **직접 읽음**: "a pre-verified 'Q-plane' or 'Squatchaloid' constraint. This four dimensional space uses Mach as the independent variable ... Alpha and Beta on the horizontal plane and Qbar in the vertical ... Qbar can be traded for Alpha and Beta." 원문 p.9 / PDF p.10, E 규칙: "attitude errors, angular accelerations, SSME and SRB thrust vector steering commanded positions, Orbiter elevon hinge moments, the pitch and yaw steering tables, and the updated on-board wind table". 이 쪽에는 수치 한계가 없다.
- **Shuttle 개념 연구 수치 (1972, 비운용)** — Patha 1972 PDF p.2–3, **직접 읽음**: 설계 제약 "95 percentile wind disturbances", max q 31,200 N/m²(652 psf), "±5.15 deg TVC deflection", "±5 deg/sec nozzle deflection rate limit". PDF p.12: 기준 조건(10 km 돌풍 Type I 바람) "maximum qβ of 201,000 N/m²·deg (4200 psf deg)". 6 km 돌풍에서 하중 경감 0%는 약 180,000(3750 psf·deg).
- **기타** — Orr 2022의 rigid-body load indicator q̄α_T(kPa·deg)는 5.3절 참조. SP-8035 원문 p.15 / PDF p.21, **직접 읽음**: 예비 하중 해석은 "the maximum qα flight condition, which usually produces the critical design loads"에서 시작한다.
- **(유도) 단위 환산.** AS-503 7.1 deg·N/cm² = 71 kPa·deg ≈ 1.24 MPa·rad ≈ 1,480 psf·deg다.

### 5.5 명령 각속도는 램프·필터·율 제한으로 다듬고, 분리 전에는 자세를 고정한다
요점: 명령에는 시간 램프, 1차 필터, 율 제한이 붙었다. 하중 경감 이득도 램프로 켜고 껐다. 단 분리 전에는 자세를 고정했다(Saturn tilt-arrest, chi-freeze).

- **Shuttle 롤 명령** — Shuttle DFCS 1976 원문 p.282 / PDF p.12, 그림 4, **직접 읽음(이미지 확인)**: "RAMP AT 9°/SEC TO 180°" → 1/(0.5s+1) → K_φ = 1.0 → 율 제한 "±10°/SEC". 그림 3: 하중 경감 이득 K_z는 25→30 s 램프 인, 70→95 s 램프 아웃.
- **Saturn IGM 조향 명령 율 제한** — TN D-5869 원문 p.4 / PDF p.12, 표 1a 흐름도, **직접 읽음**: "LIMIT RATE OF THE STEERING COMMANDS". 수치는 이 쪽에 없다. 원문 p.3: 컷오프 근처 "freezing the command angles at approximately 8 sec before cutoff", chi tilde 모드.
- **Saturn tilt-arrest와 chi-freeze** — **직접 읽음**.
  - SA-503 Flight Manual 원문 p.2-1 / PDF p.24: "Tilt-arrest freezes the pitch attitude to dampen out pitch rates prior to S-IC/S-II separation. The pitch attitude remains constant until initiation of the Iterative Guidance Mode".
  - 원문 p.2-16 / PDF p.39: 엔진 고장 시 "The 'Chi-Freeze' schedule ... holds the pitch attitude command constant, thereby providing a higher altitude trajectory."
  - CR-61375 원문 p.1-5 / PDF p.14: "Near the end of first stage flight the Saturn I-C has an attitude freeze ... Any load relief system would be unsuitable for this attitude freeze." 그림 1-4: AGE 이득 55→60 s 램프 인, 100→105 s 램프 아웃. "The gains are ramped in and out to avoid large artificial transients in the control system."
- **SLS 적분 이득 일정** — 7.3절 참조(이륙 flyaway 직후까지 0, 부스터 추력 감소 구간에서 0으로 줄임, 적분 전 이득으로 wind-up 방지).
- **회전율 규모** — Orr 2022 원문 p.2: 중력선회 χ̇는 "on the order of one to two degrees per second"(5.1절 인용).

### 5.6 해석에서 돌풍은 유도가 모르는 외란이다
요점: 설계 해석에서는 (1) 준정상 바람·shear 프로파일과 (2) 1−cos 이산 돌풍을 겹치거나 따로 해석해 하중을 더한다. 측정 바람(Jimsphere)은 돌풍을 포함하므로 따로 더하지 않는다. SP-8035의 해당 규칙(측정 바람, 0.85 계수, 1−cos 돌풍, unity-control, 20% 탄성 증가)은 6.2절에 모았다.

- **Shuttle 1972 설계 바람** — Patha 1972 PDF p.6–7, 그림 3, **직접 읽음**: "TYPE I PROFILE: BUILDUP SHEAR; SUPERIMPOSED GUST AND THEN FOLLOWS THE 95% ENVELOPE". Type II는 back-off shear를 추가한다. 돌풍 고도를 훑었다: 궤적 성능은 약 1 km, 노즐 편향은 6 km 측풍, 하중은 10 km 측풍에서 가장 민감하다.
- **Saturn V 비교 해석** — CR-61375 원문 p.3-4 / PDF p.21, **직접 읽음**: "three 95-percentile profiles with 99-percentile shears and gusts occurring at different flight times", reverse shear 1개, 측정 바람 5개.
- **Greensite** — CR-826 원문 p.3 / PDF p.9, **직접 읽음**: 시변 시뮬레이션의 "major input here (in addition to guidance commands) is the wind profile -- more specifically, a series of wind profiles". 원문 p.15: 0.10 rad 계단 돌풍은 "not a physically realistic gust".
- **Shuttle 운용 설계** — Harrington 원문 p.7 / PDF p.8, **직접 읽음**: 당일 설계 1단계는 바람을 약 15,000 ft로 평활해 지속되지 않는 성분을 제거했다. 2단계는 원 바람으로 α·β 스파이크에 궤적을 맞췄다(5.1절 인용).
- TM-2008-215633이 돌풍 응답을 "prelaunch-programmed vehicle guidance commands"로부터의 받음각 편차로 계산한다는 문장은 6.7절 참조.
- **(판단)** 어느 문서도 돌풍을 유도 명령에 넣지 않았다. Shuttle 당일 설계조차 지속성 없는 성분을 걸러 냈다.

### 5.7 우리 모델에 대한 의미
아래는 모두 근거 노트의 **유도** 또는 (판단)이다.
- **(유도/판단) 명령의 형태.** "바람 없는 기준 대기에서 α=0이 되도록 만든 명령"을 쓰는 것이 실제 방식과 같다. D3의 "공기 상대속도(돌풍 제외)를 따르는 명령"은 이것의 단순 대용이다. 다만 실제 기체는 명령을 표로 고정했다. 비행 중 자기 속도로 명령을 다시 계산하지 않았다. D3 명령은 돌풍 때문에 생긴 경로 편차(drift)를 명령에 다시 넣는다. 그 결과 drift가 클 때 명령이 조금 바뀐다. 이 차이는 돌풍 3 s 동안은 작다(drift 시상수가 길다, CR-826 p.12).
- **(판단) 롤 명령.** 실제 롤 명령은 "방위각 정렬까지 롤 프로그램 후 고정"(Saturn), "발사 5 s 뒤 롤-투-방위각"(Shuttle), "heads-down까지 롤"(SLS)이다. 우리 무날개 축대칭 기체에서는 롤 0 유지가 단순하고 타당하다(롤은 병진 궤적에 영향 없음, D4 REFERENCES 3.3).
- **(판단) 시뮬레이터가 쓸 수 있는 측정값.** 6DOF 시뮬레이터의 유도·제어는 순간 바람·돌풍을 몰라야 한다. 관성 자세, 자세율, 그리고 원하면 동체 가속도계까지만 쓸 수 있다. 가속도계 출력은 시뮬레이터 안에서 계산되는 실제 비력(공기력 포함)이다. 따라서 "돌풍을 아는 것"과 다르다. 가속도계 하중 경감은 돌풍을 힘으로 간접 감지하는 정당한 방법이다.
- **(판단) 발사 전 바람.** 발사 전 측정 바람(정상 성분)을 명령에 넣는 것은 허용된다(Shuttle, SLS의 당일 설계). 1−cos 돌풍 같은 짧은 성분은 Shuttle도 설계 바람에서 걸러 냈다(15,000 ft 필터).
- **(유도) 짐벌과 α의 비례.** D3에서 "명령에서 돌풍을 빼면 α가 0.7°→3°, 짐벌이 약 60% 증가"한 것은 δ_ss = −(μ_α/μ_c)·α_ss 관계(5.3절)에 맞다. 남은 짐벌 일부는 명령 추종(기체를 돌리는 데 드는 과도 짐벌)이 차지한다. 그래서 α가 4배 커져도 짐벌은 4배가 아니다.
- **(유도) 돌풍 각의 크기.** 우리 돌풍 20 m/s를 max-q 속도 V로 나누면 α_w ≈ 20/V(rad)다. V ≈ 400 m/s이면 약 2.9°다. D3 측정 3.09°는 이 범위에 있다. (같은 양을 6.9절은 대기 상대 속도 430 m/s로 2.7°로 적는다.)
- **(유도) D3 1차 구현의 정체.**
  - 명령이 돌풍을 포함한 공기 상대속도 방향이면 θ_c = −(ż/V + α_w)다. 자세 오차는 θ − θ_c = θ + ż/V + α_w = α다.
  - 그러면 PD 법칙은 δ = −K_A(K_R θ̇ + K_θ α)가 된다. 이것은 Greensite 식 (5)에서 "자세 이득 0, α 이득 K_θ"인 load-minimum 법칙에 지연·잡음 없는 이상적 받음각 센서를 단 것과 같다.
  - 따라서 α≈0, 짐벌 준정상≈0, 기체는 바람 쪽으로 돌고, drift 극이 불안정하다(식 18, 19).
  - 실제 기체는 이런 센서가 없었고(5.2절), load-minimum은 drift·램프아웃 과도 때문에 채택되지 않았다(CR-61375). 그러므로 1차 결과는 짐벌 크기를 정하는 기준으로 쓰면 안 된다. 수정 명세(돌풍은 외란)가 출처와 맞다.
- **(판단) 기준선.** D3 기준선은 Saturn V처럼 "AC, 돌풍은 외란"이 출처와 가장 단순하게 맞는다. 하중 경감(가속도계)은 선택 변형으로 둘 수 있다. 그 비용은 drift, 자세율 증가, 굽힘 감쇠 저하다.
- **(판단) 합격 기준.** D3 합격 기준 "max-q 받음각 5° 이하, 자세 오차 1° 이하"는 Saturn V 실측(α 2–2.5°, 오차 1.2–1.3°)과 같은 수준이다. 자세 오차 1°는 AS-503 실측보다 약간 엄하다.
- **(판단) 명령 각속도.** D3 명세의 "명령 각속도 2°/s 이하" [가정]은 Orr의 1–2°/s 규모와 맞는다. Shuttle 롤 명령 제한 10°/s는 롤 기동용이므로 피치·요에 그대로 쓸 근거는 아니다. 단 분리 전 자세 고정(tilt-arrest)은 우리 "분리 후 2 s 관성 비행"과 같은 목적이다(분리 시 각속도 감쇠).

---

## 6. 설계 바람과 돌풍 기준

- 근거: 조사 노트 "NASA 비행 중 바람·바람 시어·이산 돌풍 설계 기준 (D3 시험 돌풍 대체용)" (2026-12-12). 6.2절만 5절의 근거 노트(SP-8035)에서 왔다. 이 절에서는 2차 출처를 쓰지 않았다.
- 약칭과 쪽 표기:
  - **TM-2008-215633** = NASA/TM-2008-215633 (MSFC-1247), "Terrestrial Environment (Climatic) Criteria Guidelines for Use in Aerospace Vehicle Development, 2008 Revision", NTRS 20090022159. PDF 쪽 = 보고서 쪽 2-n + 64 (예: 2-77 → PDF 141).
  - **TM-4511** = NASA-TM-4511, 같은 제목 1993 Revision, NTRS 19940010351 (스캔본). PDF 쪽 = 보고서 쪽 2-n + 17 (예: 2-84 → PDF 101).
  - **Leahy 2008** = F. B. Leahy, "Discrete Gust Model for Launch Vehicle Assessments", AMS 2008 학회 초록·논문, NTRS 20080014847.
  - **SP-8035** = NASA SP-8035, "Wind Loads During Ascent" (1970), NTRS 19700027637. 쪽 표기 "원문 p.X / PDF p.Y".
- 라벨: **직접 읽음**에는 표·식을 PNG로 렌더링해 확인한 것("PNG 확인")이 포함된다. "텍스트로 읽음"은 텍스트 층으로 읽었다는 뜻이다.

### 6.0 결론 먼저
- **표준 이산 돌풍("classical NASA" 돌풍).** 1−cos 앞·뒤 가장자리 각 30 m + 평평한 고원(0–240 m), 전체 두께 λ = 60–300 m(고도 기준), 진폭 A = 9 m/s(1 % 위험, 기저 높이 Hb > 1,000 m; 300 m 미만은 6 m/s, 그 사이는 선형). 시어 포락선과 합칠 때는 앞(또는 뒤) 가장자리를 특수식으로 바꾸고 진폭과 시어를 모두 0.85배(→ 7.65 m/s). [TM-2008-215633 2-77, 2-78, 2-132, 2-133, 2-137, 2-138] **직접 읽음**. 순수 1−cos(고원 없음)가 아니다. 9 m/s는 확인됨. (6.1절)
- **SP-8035 (1970)의 권장 설계 돌풍은 1−cos 모양, 진폭 7.65 m/s, 파장 30–275 m다.** TM-2008-215633의 두께 60–300 m와 다르다. 두 값을 각 출처대로 둔다. (6.2절)
- **판 차이.** 1993판(TM-4511)에서는 이 돌풍과 합성 프로파일이 본문 설계 기준(2.3.8.1, 2.3.9)이다. 2008판에서는 같은 내용이 "2.4 Historical In-Flight Wind Profile Information"으로 옮겨져 "preliminary design analyses"용 정보가 되었다. 대신 2.3.7에 classical 모델과 1997 모델(MIL-F-8785B식 1−cos, 진폭이 고도·반파장에 따라 변함, 표 2-63)을 둘 다 권고한다. 1963년 원형은 9 m/s 평탄 돌풍, 폭 50–300 m, 앞뒤 25 m 경사였고 뒤에 30 m 코사인 가장자리로 바뀌었다(2-75쪽). (6.1절)
- **정상풍 포락선(11–13 km).** KSC 11 km에서 50/75/90/95/99 % = 43/55/66/73/88 m/s, 12 km 45/57/68/75/92 m/s. VAFB 11 km 31/43/53/60/73 m/s [표 2-72, 2-73, 2-123쪽]. 1993판 표 2-49와 값이 같다. (6.3절)
- **시어(풍속 변화) 포락선.** 99 % 조건부 값만 있다(다른 백분위는 이 두 판에 없음). 기준 고도 1–80 km, 간격 100–5,000 m. 예: KSC 빌드업, 기준 풍속 70 m/s, 1,000 m 간격 31.2 m/s, 400 m 16.4, 100 m 6.2 m/s [표 2-77]. 1,000 m 이하는 Δu = Δu₁₀₀₀(ΔH/1000)^0.7 [식 2.134]. (6.3절)
- **합성 프로파일.** 95 % 정상풍 포락선 위 기준 고도에서 99 % 빌드업 시어(×0.85)를 아래로 빼서 시어 포락선을 그리고, 포락선 교점에 0.85×A 돌풍을 얹고, 위쪽은 포락선 또는 back-off 시어를 따른다. 비수직 비행은 시어에 cos(수직과 비행경로 사이 각)을 곱하고 돌풍은 그대로 쓴다 [2-136–2-138쪽]. 쓰임: 구조·제어 설계값과 성능 산출, 초기 설계. 최종 검증은 측정된 상세(Jimsphere) 프로파일 [2-38, 2-39쪽]. (6.4절)
- **방향.** 스칼라 포락선은 "normally applied without regard to flight directions"(2-119). 초기 설계에서는 방향성 바람을 쓰지 말 것(2-39). 돌풍은 응답 해석에서 "applied perpendicular to the launch vehicle longitudinal axis"(2-75). 1997 모델 진폭은 평균풍 방향 성분(longitudinal)이다(2-80). "가장 나쁜 방향" 규칙을 명시한 문장은 찾지 못했다. (6.5절)
- **이산 돌풍 대 스펙트럼.** 둘 중 하나를 쓰고, 결과를 더하거나 RSS 하지 말고 각각 계산해 포락한다(2-4, TM-4511 동일). 스펙트럼을 쓰면 이산 돌풍은 버리고 시어 0.85만 쓴다(2-138). "보편적 돌풍 표현은 없다"(2-74). 제어 연구에 어느 쪽을 권한다는 명시 문장은 찾지 못했다. 비행경로가 수직에서 30° 이내면 수직 상승용 모델을 쓴다(2-118). (6.6절)
- **유도는 바람을 아는가.** 피치 프로그램 wind biasing(월 중앙값·벡터 평균, 발사 몇 시간 전 관측 프로파일)과 그동안의 변화 분산을 고려하라는 문장이 있다(2-42, 2-45). 하중은 "Departures From the Planned Wind Profiles"에서 생긴다(그림 2-9, 2-38). 돌풍 응답은 "prelaunch-programmed vehicle guidance commands"로부터의 받음각 편차로 계산한다(2-75). 즉 돌풍은 유도가 모르는 외란이다. (6.7절)
- **시간으로 바꾸면 (유도).** 수직 상승 속도 355–423 m/s에서 표준 돌풍은 0.14–0.85 s, 30 m 가장자리는 0.07–0.08 s다. 우리 시험 돌풍(20 m/s, 3 s, 1−cos)은 크기로는 NASA "돌풍"이 아니라 "시어"에 해당한다. (6.8, 6.9절)

### 6.1 TM-2008-215633의 표준 이산 돌풍: 모양, 진폭, 두께, 0.85, 판별 변화
요점: NASA 수직 상승 비행체용 "classical" 이산 돌풍은 30 m 1−cos 상승 + 0–240 m 평탄부 + 30 m 1−cos 하강, 전체 60–300 m, 진폭 9 m/s(고도 1 km 이상)인 준사각파다. 시어 포락선과 함께 쓰면 진폭을 0.85배(7.65 m/s)한다. 2008판은 이것을 "historical/preliminary design"으로 낮추고 1997 1−cos 모델을 함께 권한다.

- **모양·두께** — TM-2008-215633 2-77쪽(PDF 141), 식 (2.73), **직접 읽음(PNG 확인)**: "the classical NASA model defines an associated discrete gust of variable length from 60 to 300 m. The leading and trailing edges conform to a 1-cos buildup and decay within an altitude interval of 30 m ... The plateau region of the gust can vary in thickness from zero to 240 m." 식:
  - u_g = (A/2)[1 − cos(π(H − Hb)/30)], Hb ≤ H ≤ Hb + 30 m
  - u_g = A, Hb + 30 m ≤ H ≤ Hb + λ − 30 m
  - u_g = (A/2)[1 − cos(π(H − Hb − λ)/30)], Hb + λ − 30 m ≤ H ≤ Hb + λ; "λ is the gust thickness (60 ≤ λ ≤ 300 m)".
  - 같은 식이 2.4.4절 2-132쪽(PDF 196) 식 (2.135)에 다시 나온다(**직접 읽음**).
- **진폭과 고도** — 2-77쪽, 식 (2.74), **직접 읽음(PNG 확인)**: "for design purposes, the 1-percent risk gust amplitude is given by A = 6 m/s, Hb < 300 m; A = (3/700)(Hb − 300) + 6, 300 m ≤ Hb ≤ 1,000 m; A = 9 m/s, Hb > 1,000 m." 상한 고도는 적혀 있지 않다.
- **시어와 결합 시 앞 가장자리 수정** — 2-77쪽 식 (2.75), **직접 읽음(PNG)**: u_g = 10A[((H − Hb)/30)^0.9 − 0.9 (H − Hb)/30], Hb ≤ H ≤ Hb + 30 m. "the height of the gust base, Hb, corresponds to the point where the design wind speed profile envelope intersects the design buildup shear envelope." back-off 시어와는 뒤 가장자리를 같은 꼴로 바꾼다(식 2.76, 2-78쪽 PDF 142).
- **0.85** — **직접 읽음**. 2-78쪽(PDF 142): "This merging reduces the gust amplitude to 0.85 of its original value to account for the non-perfect correlation between wind shear and gust". 2-75쪽(PDF 139): "The gust amplitude was reduced to 7.65 m/s (0.85 of its value) for the Shuttle ascent design when this discrete gust model was used in conjunction with synthetic wind and wind shear models".
- **9 m/s의 기원** — **직접 읽음**. 2-75쪽(PDF 139): "The original NASA quasi-square wave 'flat-top' gust, having an amplitude of 9 m/s with a variable gust width from 50 to 300 m, had an absolute gust gradient of 0.36 s–1 for the first and last 25 m (or 9 m/s per 25 m), first appeared in 1963 (ref. 2-55) and was revised (ref. 2-56) with a cosine leading and trailing edge of a 30-m interval". 2-76쪽(PDF 140) 표 2-61: 뇌우 난류(1–14 kft) 돌풍 99 백분위 9.10 m/s(항공기 측정 기반).
- **보수성** — **직접 읽음**. 2-75쪽: "The classical NASA 9-m/s discrete gust model is considered to be the most conservative because of its quasi-square wave form". 2-76쪽(PDF 140): Titan·Delta는 "a 1-cos gust shape with a 9-m/s amplitude and 304-m gust width"; classical 평탄 돌풍이 같은 파장·진폭의 1−cos보다 하중을 "as much as 40-percent larger for the heavy-lift vehicle" 만들었다. 가진 폭은 "as small as 60 m ... for a spacecraft and as large as 450 m ... for a heavy-lift launch vehicle".
- **1997 모델** — **직접 읽음(PNG)**.
  - 2-78쪽 식 (2.77): V = (Vm/2)(1 − cos(πd/dm)), 0 ≤ d ≤ 2dm (dm = 반파장).
  - 2-80쪽(PDF 144) 식 (2.82): Vm/σ = 2.8·sqrt(1 − (2/π)·tan⁻¹(1/(π dm/L))).
  - 2-79쪽(PDF 143) 표 2-62(심한 난류): 10 km σh 7.72 m/s, Lh 1.230 km, 확률 0.0043; 12 km 7.89 m/s, 1.800 km, 0.0034.
  - 2-81쪽(PDF 145) 표 2-63(dm 30…300 m): 10 km 4.60, 6.49, 7.91, 9.07, 10.06, 10.92, 11.67, 12.33, 12.92, 13.45 m/s; 12 km 3.89 … 11.80 m/s.
  - "the smallest gust half-width, dm, associated with a 9-m/s gust is ≈100 m at 8 km".
  - 표 2-63 전체(진행자가 2026-12-12에 2-81쪽 PDF 145의 텍스트층으로 **직접 읽음**; 10 km 행과 12 km 행의 양 끝은 위 PNG 확인 값과 같다). "Discrete longitudinal gust magnitude (m/s) as a function of altitude (km) and gust half-width, dm (m) for severe turbulence":

    | 고도 km | dm 30 | 60 | 90 | 120 | 150 | 180 | 210 | 240 | 270 | 300 m |
    |---|---|---|---|---|---|---|---|---|---|---|
    | 1 | 4.12 | 5.80 | 7.03 | 8.01 | 8.82 | 9.49 | 10.05 | 10.54 | 10.95 | 11.30 |
    | 2 | 4.03 | 5.67 | 6.89 | 7.86 | 8.67 | 9.35 | 9.93 | 10.43 | 10.85 | 11.23 |
    | 4 | 4.04 | 5.69 | 6.93 | 7.93 | 8.77 | 9.49 | 10.11 | 10.65 | 11.12 | 11.53 |
    | 6 | 4.64 | 6.53 | 7.95 | 9.10 | 10.06 | 10.89 | 11.60 | 12.22 | 12.76 | 13.24 |
    | 8 | 4.92 | 6.92 | 8.42 | 9.64 | 10.67 | 11.54 | 12.29 | 12.95 | 13.52 | 14.03 |
    | 10 | 4.60 | 6.49 | 7.91 | 9.07 | 10.06 | 10.92 | 11.67 | 12.33 | 12.92 | 13.45 |
    | 12 | 3.89 | 5.49 | 6.71 | 7.72 | 8.60 | 9.38 | 10.07 | 10.71 | 11.28 | 11.80 |
    | 14 | 2.73 | 3.86 | 4.72 | 5.44 | 6.07 | 6.64 | 7.16 | 7.63 | 8.07 | 8.48 |
    | 16 | 1.79 | 2.53 | 3.10 | 3.58 | 4.00 | 4.37 | 4.72 | 5.03 | 5.33 | 5.60 |

  - 같은 쪽 본문(**직접 읽음**, 텍스트층): "The longitudinal component is defined as the horizontal gust in the direction of the mean wind. The longitudinal gust is superimposed with the steady-state wind to excite vehicle structures in an elastic body simulation model." "Application of the 1997 model for specifying of gust magnitude requires that adequate protection exists for all vehicle response modes, including those for the gust half-widths >100 m for which gust magnitudes can be larger than 9 m/s."
- **권고** — **직접 읽음**. 2-75쪽: "Two discrete gust models are recommended for use in conjunction with synthetic vector wind profiles for design studies ... The first model is the 'classical-NASA' 9-m/s quasi-square wave gust ... An updated version of the 1997 model (ref. 2-53) ... is recommended herein." 2-82쪽(PDF 146): "The Shuttle program uses the more conservative classical 9-m/s discrete gust model as the primary tool for DOL protection".
- **1993판** — TM-4511 2-84쪽(PDF 101) 2.3.8.1절, 식 (2.69)와 그림 2-22, **직접 읽음(스캔 PNG 확인)**: 2008판과 같은 30 m 1−cos, 60–300 m, 고원 0–240 m. 2-83쪽(PDF 100): "Quasi-square-wave gusts with amplitudes of approximately 9 m/s have been estimated as extreme gusts". 0.85 문장은 2-85쪽(PDF 102).
- **2008판의 위치 변경** — TM-2008-215633 2-118쪽(PDF 182), **직접 읽음**: "The material on the synthetic wind profile environment definitions and requirements ... presented in earlier versions of this document are still applicable as information for use in preliminary design analyses."
- **Leahy 2008** 초록(PDF 1쪽), **직접 읽음**: "Classical discrete models used by NASA during the Apollo and Space Shuttle Programs included a 9 m/sec quasi-square-wave gust with variable wavelength from 60 to 300 m."
- (노트의 해석) 9 m/s는 정확하다. 단 "1−cos 9 m/s"는 NASA classical 정의가 아니라 Air Force(Titan/Delta, 304 m) 또는 1997 모델에 가깝다. NASA classical은 가장자리만 1−cos이고 고원이 있다. 6DOF에 넣을 때 "classical, 시어 없이" 경우는 식 (2.73)+(2.74), "합성 프로파일 안" 경우는 0.85A와 식 (2.75)/(2.76)이다.
- **(유도) 표 2-63과 식 (2.82)의 불일치.** 표 2-63은 식 (2.82)의 계수 2.8이 아니라 약 2.7과 맞는다. 10 km, dm = 30/300 m에서 2.8을 쓰면 4.77/13.95 m/s, 표는 4.60/13.45 m/s(비 0.964 ≈ 2.7/2.8). 8 km, 12 km에서도 같은 비다. 원문 안의 불일치로 기록한다.

### 6.2 SP-8035 (1970)의 설계 돌풍과 겹침 규칙
요점: SP-8035는 1−cos 이산 돌풍(진폭 7.65 m/s, 파장 30–275 m)을 권장한다. 상세 측정 바람에는 돌풍을 따로 더하지 않는다. MSFC는 shear와 돌풍에 0.85를 곱했다. 이 값은 6.1절 TM-2008-215633의 classical 돌풍(9 m/s, 두께 60–300 m, 합성 프로파일 안에서 0.85×9 = 7.65 m/s)과 다른 문서의 값이다. 두 값을 각 출처대로 둔다.

- 근거: SP-8035 (NTRS 19700027637), 5절 근거 노트, **직접 읽음**.
  - 원문 p.6 / PDF p.12: Jimsphere 등 상세 측정은 "each detailed wind sounding includes both the quasi-steady-state wind and the gust ... a separate gust analysis is not required".
  - 원문 p.9 / PDF p.15: "In many analyses, a unity-correlation coefficient has been conservatively assumed and the gust loads have been superimposed on the quasi-steady-state wind and wind-shear loads ... Marshall Space Flight Center has allowed for correlation of wind shears and gusts by multiplying the wind-shear and discrete-gust values by a factor of 0.85". 같은 쪽: Saturn V에는 "gradual gust immersion"을 썼고 하중이 순간 몰입보다 컸다.
  - 원문 p.14 / PDF p.20: "The wind gust should be represented by an idealized one-minus-cosine buildup-and-decay wave shape ... amplitude of 7.65 m/sec and a variable wavelength between 30 and 275 m."
  - 원문 p.16 / PDF p.22: 예비 해석에서 제어 이득이 없으면 "a unity-control system ... always keeps the vehicle in a trimmed condition (i.e., with no rotational acceleration)". 돌풍은 "applied normal to the vehicle's longitudinal axis", 파장을 바꿔 최대 하중을 찾고 "superimposed directly on the quasi-steady-state wind and wind-shear loads". Atlas, Titan, Saturn 하단의 강체 횡하중에 "increased by 20% to account for the additional flexible-body gust loads".
  - 원문 p.11 / PDF p.17: 하중 경감은 "not normally been considered in the design of NASA space vehicles".
- 주의: 6절의 근거 노트는 "SP-8035 및 상승 풍하중 SP 모노그래프"를 NTRS 검색에서 찾지 못했다고 적었다. 5절의 근거 노트는 같은 SP-8035를 NTRS 19700027637에서 받아 읽었다. 노트 사이의 차이로 그대로 기록한다(미해결 문제 참조).

### 6.3 정상풍 속도 포락선과 시어 포락선 (8–15 km)
요점: 스칼라 정상풍 포락선은 50–99 %로 4개 장소(KSC, VAFB, WSMR, EAFB)에 있다. 시어(풍속 변화)는 99 % 조건부 포락선만 있으며 기준 풍속과 간격(100–5,000 m)의 함수다. 1993판과 2008판 값은 같다.

- **정상풍 KSC** — TM-2008-215633 표 2-72, 2-123쪽(PDF 187), **직접 읽음(PNG)**. "the tabular values can be linearly interpolated"(2-120쪽).

  | 고도 (km) | 50 % | 75 % | 90 % | 95 % | 99 % |
  |---|---|---|---|---|---|
  | 6 | 23 | 31 | 39 | 44 | 52 |
  | 11 | 43 | 55 | 66 | 73 | 88 |
  | 12 | 45 | 57 | 68 | 75 | 92 |
  | 13 | 43 | 56 | 67 | 74 | 86 |
  | 20 | 7 | 12 | 17 | 20 | 25 |

  (m/s)
- **정상풍 VAFB** — 표 2-73, 같은 쪽, **직접 읽음(PNG)**.

  | 고도 (km) | 50 % | 75 % | 90 % | 95 % | 99 % |
  |---|---|---|---|---|---|
  | 6 | 20 | 29 | 36 | 41 | 50 |
  | 11 | 31 | 43 | 53 | 60 | 73 |
  | 12 | 32 | 44 | 55 | 62 | 79 |
  | 13 | 32 | 44 | 55 | 62 | 79 |

  (m/s)
- **WSMR, EAFB와 4개 장소 포락** — 표 2-74, 2-75(2-124쪽, PDF 188, 텍스트로 읽음, 고도-풍속 쌍 형식). 4개 장소 포락 표 2-76(2-125쪽, PDF 189, PNG): 95 %: 10 km 75, 11 km 76, 12 km 78, 13 km 74 m/s; 99 %: 9 km 88, 11 km 88, 12 km 92, 13 km 88, 14 km 88 m/s.
- **정의** — 2-119쪽(PDF 183), **직접 읽음**: "To obtain the profiles, monthly frequency distributions are combined for each percentile level to give the envelope over all months. The profiles represent horizontal wind flow referenced to the Earth's surface." 정상풍은 rawinsonde로 "averaged over ≈1,000 m in the vertical"(2-73/2-74쪽, PDF 138).
- **시어 정의** — 2-122쪽(PDF 186), **직접 읽음**: "Wind speed change is defined as the total magnitude (speed) change between the wind vector at the top and bottom of a specified layer, regardless of wind direction." "tables 2-77 to 2-86 give the 99th conditional wind speed shear for various shear intervals for given wind speed values that envelop all months for each respective site."
- **KSC 빌드업 시어, 표 2-77** — 2-125쪽(PDF 189), **직접 읽음(PNG)**. 행 = 기준 풍속(m/s), 열 = 간격(m), 값 = m/s.

  | 기준 풍속 | 5000 | 4000 | 3000 | 2000 | 1000 | 800 | 600 | 400 | 200 | 100 |
  |---|---|---|---|---|---|---|---|---|---|---|
  | ≥90 | 65.6 | 59.5 | 52.3 | 43.5 | 34.0 | 29.0 | 23.8 | 17.9 | 11.2 | 6.8 |
  | =80 | 60.4 | 55.5 | 49.7 | 42.0 | 32.7 | 27.7 | 22.7 | 17.0 | 10.6 | 6.5 |
  | =70 | 56.0 | 51.7 | 47.0 | 40.4 | 31.2 | 26.6 | 21.8 | 16.4 | 10.1 | 6.2 |
  | =60 | 51.3 | 48.5 | 44.5 | 38.6 | 30.0 | 25.6 | 21.1 | 15.8 | 9.8 | 6.0 |
  | =50 | 46.5 | 45.0 | 41.2 | 36.5 | 28.5 | 24.4 | 20.0 | 15.0 | 9.2 | 5.7 |
  | =40 | 38.5 | 37.7 | 36.8 | 34.9 | 26.5 | 22.6 | 18.5 | 13.8 | 8.6 | 5.3 |
  | =30 | 28.0 | 27.5 | 26.5 | 24.5 | 20.8 | 17.8 | 14.5 | 10.8 | 6.7 | 4.1 |
  | =20 | 17.6 | 17.3 | 16.6 | 15.8 | 14.6 | 12.5 | 10.2 | 7.2 | 4.7 | 2.9 |

- **KSC back-off 시어, 표 2-78** — 같은 쪽, **직접 읽음(PNG)**.

  | 기준 풍속 | ≥90 | 80 | 70 | 60 | 50 | 40 | 30 | 20 |
  |---|---|---|---|---|---|---|---|---|
  | 1,000 m 열 | 42.6 | 40.5 | 38.8 | 36.0 | 33.0 | 29.5 | 22.6 | 14.2 |
  | 100 m 열 | 8.5 | 8.1 | 7.7 | 7.2 | 6.6 | 5.9 | 4.5 | 2.8 |

- **VAFB와 4개 장소 포락 빌드업** — VAFB 표 2-79(텍스트로 읽음, 2-125/2-126쪽): =70 행 1,000 m 33.0, 400 m 16.8, 100 m 6.5. 4개 장소 포락 빌드업 표 2-85(2-128쪽 PDF 192, PNG 렌더): =70 행 1,000 m 38.0, 100 m 7.6.
- **1,000 m 이하 규칙** — 2-128쪽(PDF 192) 식 (2.134), **직접 읽음**: "∆u = (∆u)1,000 (∆H/1,000)^0.7 ... Equation (2.134) was used to construct tables 2-77 to 2-86 for scales of distance ≤1,000 m."
- **쓰임** — 2-129쪽(PDF 193), **직접 읽음**: "An envelope of the 99-percentile wind speed buildup is used currently in constructing synthetic wind profiles. For most design studies, the use of this 99-percent scalar buildup wind shear data is warranted." "These envelopes are not meant to imply perfect correlation between shears for the various scales of distance".
- **1993판** — TM-4511 표 2-49(KSC, 2-48쪽 PDF 65)와 표 2-64(KSC 빌드업, 2-78쪽 PDF 95), **직접 읽음(텍스트)**: 값이 TM-2008-215633 표 2-72, 2-77과 같다.
- (노트의 해석) 백분위별 시어는 없다. "몇 백분위의 시어인가"에는 "99 % 조건부 시어를 어떤 기준 풍속에서 쓰는가"로만 답할 수 있다.

### 6.4 합성 바람 프로파일 구성과 용도
요점: 정상풍 포락선(보통 95 %) 위 기준 고도에서 99 % 빌드업 시어를 0.85배 해 아래로 빼서 시어 포락선을 만들고, 두 포락선의 교점에 0.85A 돌풍을 얹는다. 용도는 구조·제어 설계값과 초기 설계이고, 최종 검증은 측정 프로파일로 한다.

- **단계** — TM-2008-215633 2.4.5.1, 2-136쪽(PDF 200), **직접 읽음(PNG)**: "(1) Start with a speed on the design wind speed profile envelope at a selected (reference) altitude. (2) Subtract the amount of the shear (wind speed change) for each required altitude layer ... Continue plotting values until a 5,000-m layer is reached". 예: 11 km, KSC 95 % 73 m/s, 1,000 m 열 31.7 m/s를 빼서 10 km 41.3 m/s. 2-137쪽(PDF 201): "(4) Draw a smooth curve ... The lowest point is extended from the origin with a straight-line tangent".
- **0.85** — 2.4.5.2, 2-137쪽, **직접 읽음(PNG)**: "multiplying the shears (wind speed changes) ... and the recommended design discrete gusts ... by a factor of 0.85 before constructing the synthetic wind profile. This is equivalent, as an engineering approximation, to taking the combined 99-percentile values for the gusts and shears in a perfectly correlated manner. This approach was used successfully in both the Apollo/Saturn and Space Shuttle vehicle development programs."
- **돌풍 배치** — 2-138쪽(PDF 202), **직접 읽음**: "The base of the discrete gust is located at the intersection of the buildup wind shear envelope and the wind speed profile envelope ... The gust amplitude, A, shall be multiplied by a factor of 0.85". "(3) ... Vehicle response through both the wind profile envelope with gusts and the synthetic wind profile with shears and gusts in combination should be examined." "(4) If a power spectrum representation ... is used, then disregard all previous references to discrete gusts. Use the 0.85 factor on shears".
- **비수직 비행** — 2.4.5.4, 2-138쪽, **직접 읽음**: "multiply the wind shear buildup and back-off values by the cosine of the angle between the vertical axis (Earth-fixed coordinate system) and the vehicle's flight path. The gust (or turbulence spectra) is applied directly to the vehicle without respect to the flight path angle." 같은 규칙이 2-128쪽(PDF 192)에도 있다.
- **지면 바람과 연결** — 2.4.5.3, 2-138쪽: 3,000 m 위에서 시작하는 시어 포락선은 3,000 m 값과 1,000 m 포락선 값을 직선으로 잇는다.
- **설계 철학** — 2-118쪽(PDF 182), **직접 읽음**: "The 95th percentile in-flight synthetic ascent wind profile design requirement philosophy was to ensure, for the worst wind condition month, that the vehicle would encounter a maximum of 5-percent launch delay risk ... the associated 99-percent wind shear/gust design requirement was to ensure a maximum of 1-percent risk in compromising the structural loads and control system design".
- **용도** — **직접 읽음**. 2-38쪽(PDF 102): "In-flight wind speed profiles ... are used in vehicle design studies primarily to establish structural and control system capabilities and to compute performance requirements." 2-38쪽: synthetic 방식은 "a reasonable approach for most design studies when properly used, especially during the early design periods ... includes the wind speed, wind speed change, maximum wind layer thickness, and gusts that are required to establish vehicle design structural and control system values." 2-39쪽(PDF 103): "Selection of a set of detailed wind profiles for final design verification and launch delay risk calculations requires the matching of vehicle simulation resolution and technique to frequency or information content of the profile."
- **1993판 같은 절차** — TM-4511 2.3.9, 2-91/2-92쪽(PDF 108–109) (텍스트로 읽음).
- **원문 예제 숫자의 불일치** (**직접 읽음(PNG)**; 31.65는 **유도**). 2.4.5.1은 31.7 m/s(73 m/s를 70–80 행 사이 보간; 내 계산 31.65)와 41.3 m/s다. 2.4.5.2는 "31.2 × 0.85, or 25.5 m/s"와 "instead of the value of 41.8 m/s"다. 그림 2-51, 2-52 제목은 "96th-Percentile"이다. 2008판의 상호 참조(sec. 2.5.3.1, 2.5.5, 2.3.6)도 1993 번호가 남은 것으로 보인다. 계산에는 표 값을 쓰면 된다.

### 6.5 설계 바람은 방향과 무관하게 쓰고, 돌풍은 기체 축에 수직으로 건다
요점: 설계 바람(스칼라 포락선과 시어)은 방향과 무관하게 쓰는 것이 기본이다. 방향성 성분(맞·뒷·좌우 횡풍)은 발사장·방위·임무가 고정될 때만 쓴다. 돌풍은 기체 축에 수직으로 건다.

- TM-2008-215633 2-119쪽(PDF 183), **직접 읽음**: "The scalar wind speed envelopes are normally applied without regard to flight directions. Directional wind criteria for use with the synthetic wind profile techniques should be applied with care and only with specific knowledge of the vehicle mission and flight path since severe launch wind constraints could result for other flight paths and missions."
- 2-39쪽(PDF 103), **직접 읽음**: "launch vehicles ... are designed by use of synthetic vector wind and wind shear models without regard to specific wind direction. However, if a vehicle is restricted to a given launch site, flight azimuths, and a specific configuration and mission, wind components (head, tail, left-cross, or right-cross) are often used ... for a given percentile, the magnitudes of component winds are equal to or less than those of the scalar winds. Component or directionally-dependent winds should not be employed in initial design studies unless specifically authorized".
- 2-75쪽(PDF 139), **직접 읽음**: "In vehicle response analyses, the discrete gust is applied perpendicular to the launch vehicle longitudinal axis, and it is assumed that the vehicle is instantaneously immersed in the time-dependent gust profile".
- 2-80쪽(PDF 144), 1997 모델, **직접 읽음**: "The longitudinal component is defined as the horizontal gust in the direction of the mean wind. The longitudinal gust is superimposed with the steady-state wind".
- 2-1쪽(PDF 65), **직접 읽음**: "Initial design work using unbiased (with respect to wind) trajectories based on nondirectional ground or in-flight winds may be used unless the vehicle and its mission are well known and the exact launch azimuth and time(s) are established".
- SP-8035의 같은 규칙("applied normal to the vehicle's longitudinal axis")은 6.2절.

### 6.6 이산 돌풍과 연속 스펙트럼은 따로 계산해 포락한다
요점: 문서는 둘 다 제시한다. 둘은 같은 난류의 다른 표현이므로 하나씩 따로 계산해 포락하라고 한다. 제어 연구에 어느 쪽을 권한다는 명시 문장은 없다.

- TM-2008-215633 2-4쪽(PDF 68), TM-4511 같은 문장(2.2절, 텍스트), **직접 읽음**: "the discrete gust and spectrum (a discrete bandwidth of energy in the turbulent spectrum) of turbulence are representations of the same thing, namely atmospheric turbulence. Thus, one should not calculate the responses of a vehicle due to the discrete gust and spectrum and then combine the results by addition, root-sum-square, or any other procedure ... Rather, the responses should be calculated with each input and then enveloped."
- 2-74쪽(PDF 138), **직접 읽음**: "to date, no universal gust representation has been formulated."
- 2-138쪽, **직접 읽음**: 스펙트럼을 쓰면 "disregard all previous references to discrete gusts. Use the 0.85 factor on shears".
- TM-4511 2-91쪽(PDF 108), **직접 읽음(텍스트)**: "Vehicle responses obtained from application of these turbulence spectra should be added to rigid vehicle responses resulting from use of the synthetic wind speed and wind profile (with the 0.85 factor on shears) but without a discrete gust. One method of application is to inverse Fourier transform from wavenumber space to height space with random, uniformly distributed phase spectra and add the transformed small-scale winds to synthetic profiles in a Monte Carlo analysis."
- 2-82쪽(PDF 146), **직접 읽음**: 소규모 운동 스펙트럼은 약 1,200개 상세 프로파일에서 백분위 포락(50/95/99 %, E = E0 k^−P; 99 %: E0 25.55, P 2.49).
- 2-118쪽(PDF 182), **직접 읽음**: "the turbulence model in section 2.3.6 should be applied to ascending and descending aerospace vehicles when the angle between the flight path and the local vertical is ≤30º ... between 30º from the local vertical and 30º from the local horizontal, both turbulence models should be independently applied and the most adverse responses used in the design."
- 2-75쪽, **직접 읽음**: 이산 돌풍의 주된 쓰임은 탄성체·버핏 하중("Assessments of elastic body and buffeting response").
- (노트의 해석) 강체 자세 제어와 짐벌 크기에는 시어(긴 파장)가 주로 걸리고, 짧은 이산 돌풍은 탄성 하중에 주로 쓰인다는 것이 원문 쓰임새에서 읽힌다. 이는 내 해석이다.

### 6.7 궤적은 예상 바람으로 미리 바이어스하고, 돌풍은 유도가 모르는 외란이다
요점: 궤적은 예상 바람(월 평균·중앙값 또는 발사 전 측정 프로파일)으로 미리 바이어스할 수 있다. 하중은 계획한 바람에서 벗어난 부분이 만든다. 돌풍과 측정 해상도 아래의 작은 규모 운동은 차량이 모르는 것으로 다룬다. 기체별 실제 방식은 5.1, 5.2절.

- TM-2008-215633 2-45쪽(PDF 109) 2.3.4, **직접 읽음**: "it is sometimes desirable to wind bias the pitch program; i.e., to tilt the vehicle sufficiently to produce the desired flight path and minimize dynamic pressure-level loads with the expected wind profile ... it is sometimes expedient to use the monthly or seasonal pitch plane median wind speed profile for bias analyses."
- 2-42쪽(PDF 106), **직접 읽음**: "To develop real-time wind biasing programs ... which involve the use of wind profiles observed a number of hours prior to launch, it is necessary that consideration be given to the changes in wind speed and direction that can occur during the time elapsed ... If the observed wind profile 8 hr prior to launch is to be used as a wind biasing profile, then consideration should be given to the dispersions".
- 그림 2-9, 2-38쪽(PDF 102), **직접 읽음**: "Flight Profiles are Matched to Wind Profiles: – Departures From the Planned Wind Profiles Create the Loads."
- 2-75쪽, **직접 읽음**: "Simulation of the autopilot response to the gust produces the loads that are responses to the gust-induced deviations of the angle of attack and angle of sideslip from the prelaunch-programmed vehicle guidance commands. Launch vehicles can have significant response to gusts with wavelengths below ≈60 m that are not observable with the Jimsphere wind profile measurement system used for DOL rigid body trajectory and loads assessments."

### 6.8 표준 돌풍과 시어를 우리 비행의 시간으로 바꾼 값 (유도)
요점(**유도**): 표준 돌풍은 우리 비행에서 0.14–0.85 s다(3 s보다 3.5–21배 짧음). 1.5 s와 3 s에 오르는 고도는 533–634 m와 1,065–1,269 m다. KSC 11 km 95 % 바람(73 m/s)의 99 % 빌드업 시어는 1.5 s에 20.4–23.0 m/s(×0.85 → 17.3–19.6), 3 s에 32.3–34.1 m/s다.

- **가정** (근거 노트 그대로)
  - 대기 상대 속도 V = 410–450 m/s, 비행경로각 γ = 60–70° (수평 위) — 사용자가 준 값, 정확한 값은 나중에 받음. 바람은 수평이므로 수직 속도 Vz = V sin γ는 대지·대기 기준이 같다.
  - 돌풍 두께 λ와 시어 간격 ΔH는 고도 간격으로 정의되어 있다(TM-2008-215633 식 2.73의 "H ... height", 표의 "Altitude Interval"). 그래서 시간 = 고도 간격 / Vz로 바꾼다.
  - 2.4.5.4는 "the gust ... is applied directly to the vehicle without respect to the flight path angle"라고만 한다. 두께를 비행경로 길이로 읽으면 시간 = λ/V이다. 두 해석을 모두 적는다.
- **계산 (유도)**
  - Vz = V sin γ: 410·sin60° = 355.1, 410·sin70° = 385.3, 450·sin60° = 389.7, 450·sin70° = 422.9 m/s → 355–423 m/s.
  - 수직과 비행경로 사이 각 20–30°, cos = 0.940–0.866.
  - classical 돌풍(고도 기준): 30 m 가장자리 30/423–30/355 = 0.071–0.084 s; 전체 60 m = 0.142–0.169 s; 300 m = 0.709–0.845 s → 0.14–0.85 s. 경로 기준이면 60/450–60/410 = 0.133–0.146 s, 300/450–300/410 = 0.667–0.732 s.
  - 1.5 s에 오르는 고도 = 1.5 Vz = 533–634 m; 3 s = 1,065–1,269 m.
  - 우리 3 s 1−cos를 고도로 바꾸면 전체 1,065–1,269 m, 반파장 dm ≈ 533–634 m. NASA classical 상한 300 m의 3.6–4.2배.
- **KSC 11 km 99 % 빌드업 시어 (유도)** — 표 2-77; 정상풍은 표 2-72 11 km 값; 행 사이 선형 보간; ≤1,000 m은 식 2.134, 1,000–2,000 m은 1,000/2,000 열 사이 선형 보간 — 보간 방법은 내 선택.

  | 백분위 (11 km 풍속) | ΔH 533 m | 634 m | 1,066 m | 1,269 m |
  |---|---|---|---|---|
  | 50 % (43 m/s) | 17.4 | 19.7 | 27.6 | 29.3 |
  | 75 % (55) | 18.8 | 21.3 | 29.8 | 31.5 |
  | 90 % (66) | 19.8 | 22.3 | 31.3 | 33.1 |
  | 95 % (73) | 20.4 | 23.0 | 32.3 | 34.1 |
  | 99 % (88) | 21.7 | 24.5 | 34.4 | 36.3 |

  (m/s. back-off 표 2-78로는 95 %에서 25.3/28.6/40.2/43.0 m/s.)
  - 95 % 행에 0.85를 곱하면: 1.5 s 17.3–19.6 m/s, 3 s 27.5–29.0 m/s.
  - 2.4.5.4의 cos 규칙을 고도 기준 값에 다시 곱하면(문서를 글자대로 읽은 하한 해석) 95 %, 1.5 s: 20.4×0.866 ≈ 17.7 ~ 23.0×0.940 ≈ 21.6 m/s.
  - 빌드업 20 m/s가 나오는 기준 풍속: ΔH 533 m에서 69 m/s, 634 m에서 46 m/s, 1,066 m에서 29 m/s, 1,269 m에서 28 m/s.
- **1997 모델의 외삽 (유도).** 식 2.82, 표 2-62 σ·L로 우리 돌풍 길이 dm = 533–634 m의 진폭(표 범위 300 m 밖으로 외삽): 10 km 16.7–17.4 m/s(계수 2.8) 또는 16.1–16.8 m/s(표와 맞는 2.7); 12 km 15.3–16.1 m/s(2.8). 이는 "심한 난류" 조건(10 km 확률 0.43 %)의 값이다.

### 6.9 우리 모델에 대한 의미
아래는 모두 근거 노트의 **유도** 또는 해석이다.
- **길이.** NASA classical 돌풍은 0.14–0.85 s, 가장자리 0.07–0.08 s다. 우리 3 s 돌풍은 3.5–21배 길다. 1997 모델도 표 범위(dm ≤ 300 m)는 전체 1.4–1.7 s까지다.
- **크기.** 20 m/s는 classical 9 m/s(합성 프로파일 안 7.65 m/s)의 2.2–2.6배다.
- **SP-8035 돌풍과의 비교 (5절 근거 노트의 유도).** SP-8035 설계 돌풍(파장 30–275 m)을 max-q 속도 약 400–500 m/s로 지나는 시간은 0.06–0.7 s다. D3 기준 돌풍(20 m/s, 3 s)은 약 1.2–1.5 km 파장이다. 진폭은 SP-8035 이산 돌풍의 약 2.6배이고, 성격은 "짧은 돌풍"보다 "shear/준정상 바람 변화"에 가깝다. 따라서 D3 돌풍은 강체 제어·짐벌 크기용으로 보수적인 시험값이다(판단). 실제 설계 관행처럼 "준정상 프로파일 + 짧은 1−cos 돌풍"을 따로 두면 해석이 출처와 더 잘 맞는다(제안). (이 비교는 경로 길이 기준이고, 6.8절의 1,065–1,269 m는 고도 기준이다. 두 값을 각 노트대로 둔다.)
- **시어로 보면.** 0→20 m/s를 1.5 s에(ΔH 533–634 m) 오르는 것은 KSC 11 km의 99 % 조건부 빌드업 시어와 같은 크기이며, 기준 풍속 46–69 m/s(대략 50–95 % 정상풍) 경우에 해당한다. 95 % 설계 경우(73 m/s, ×0.85)의 17.3–19.6 m/s와 거의 같다. 3 s 전체로 보면 순 변화는 0이고(올랐다 내려감), 3 s 시어 포락선(27–34 m/s)보다 작다. 즉 크기는 NASA "돌풍"이 아니라 "시어"에 해당한다.
- **차이점.** NASA 설계 경우는 73 m/s 정상풍 위의 변화이고 방향과 무관한 속력 변화다. 우리 시험은 정지 대기에서의 횡풍 20 m/s다. 정지 대기에서 받음각 변화는 대략 20/430 rad ≈ 2.7°다(유도, 대기 상대 속도 430 m/s, 바람이 속도에 수직이라고 가정할 때). (5.7절은 V ≈ 400 m/s로 약 2.9°라고 적는다.)
- **근거를 대는 방법.** "20 m/s, 3 s, 1−cos"는 NASA 문서에 그대로 있는 돌풍이 아니다. 근거를 대려면 (a) 시어 성분: 95 % 정상풍 + 99 % 빌드업 시어 ×0.85 (표 2-72, 2-77, 식 2.134, 2.4.5.2), (b) 돌풍 성분: 0.85×9 m/s classical 돌풍, λ = 60–300 m을 따로 또는 합성 프로파일로 넣는 것이 원문을 따르는 방법이다.
- **방향.** 스칼라 바람을 방향 없이 쓴다는 것은 실제로는 모든 방향(맞·뒷·횡)을 시도해 가장 나쁜 응답을 쓰는 것과 같은 효과다. SPEC 7절의 4방향 탐색과 맞는다. 다만 "worst direction"이라는 문장 자체는 원문에서 찾지 못했다.
- **방향 (유도).** "기체 축에 수직" 규칙에 따르면 돌풍은 받음각을 최대로 만드는 쪽이다. 우리 비행(γ 60–70°)에서 피치면 안의 수평 바람(맞·뒷바람)은 속도 벡터와 수직이 아니다. 속도에 수직인 성분은 W·sin γ = 0.87–0.94 W이다. 수평 횡풍(방위 90°/270°)은 속도에 수직이다.
- **모델 범위.** 우리 비행(수직에서 20–30°)은 수직 상승 모델 범위다(γ = 60°는 경계, 2-118쪽).
- **유도는 돌풍을 모른다.** SPEC 12절 1("유도는 돌풍을 모른다")은 원문과 맞는다. 정상풍을 넣는다면 그 일부를 바이어스로 "안다"고 둘 수 있으나, 시어·돌풍은 모르는 외란이다.

---

## 7. 제어계 설계 기준과 안정 여유

- 근거: 조사 노트 "상승 중 강체 자세 제어계의 설계 기준과 안정 여유 (NASA 원문)" (2026-12-12). 모든 근거는 ntrs.nasa.gov에서 받은 원문 PDF를 열어 읽은 것이다. 2차 출처는 쓰지 않았다.
- 쪽 표기: "p.N" = 보고서에 인쇄된 쪽, "pdf N" = PDF 파일의 쪽.
- 라벨: **직접 읽음** = 원문 페이지를 PNG로 그려 눈으로 확인함. **직접 읽음(텍스트)** = 텍스트 층이 깨끗해 pdftotext 결과를 그대로 읽음(숫자·식은 가능한 한 그림으로 다시 확인함).
- 이 절에서 부르는 문헌 (약칭 | 문헌 | 번호 / NTRS id | PDF 쪽 대응):

  | 약칭 | 문헌 | 번호 / NTRS id | PDF 쪽 대응 |
  |---|---|---|---|
  | AAS 14-038 | Orr, Wall, VanZwieten, Hall, "Space Launch System Ascent Flight Control Design" (2014) | AAS 14-038, M14-3168 / 20140008731 | pdf = p. (1–15쪽 논문, 16쪽부터 발표 슬라이드) |
  | M11-0523 | Jang, Alaniz, Hall, Bedrossian, Hall, Jackson, "Design of Launch Vehicle Flight Control Systems Using Ascent Vehicle Stability Analysis Tool" (2011) | M11-0523 / 20110015701 | pdf = p. |
  | M10-0788 | Jang 외, "Ares I Flight Control System Design" (2010) | M10-0788 / 20100035660 | pdf = p. |
  | TM X-53036 | Garner, D., "Control Theory Handbook", MSFC (1964) | NASA TM X-53036 / 19650017697 | pdf = p. + 8 |
  | TN D-5869 | Haeussermann, W., "Description and Performance of the Saturn Launch Vehicle's Navigation, Guidance, and Control System" (1970) | NASA TN D-5869 / 19700023342 | pdf = p. + 8 |
  | CR-826 | Greensite, A. L., "Analysis and Design of Space Vehicle Flight Control Systems, Vol. VII – Attitude Control During Launch" (1967) | NASA CR-826, GD/C-DDE66-028 / 19670024702 | pdf = p. + 6 |
  | SP-8036 | "Effects of Structural Flexibility on Launch Vehicle Control Systems" (1970) | NASA SP-8036 / 19700030458 | pdf = p. + 5 |
  | TN D-4786 | Sca…(OCR 불확실) L. L. & Teren, F., "Load Relief Autopilot Analysis to Minimize Launch Vehicle Peak Thrust Vector Deflection Requirements" (1968) | NASA TN D-4786 / 19680024284 | pdf = p. + 3 |
  | Patha 1972 | Patha, Noess, Lines (Boeing), "Space Shuttle Atmospheric Ascent Flight Dynamics" (1972, 초기 이단 재사용 셔틀 개념) | 19720013232 | 인쇄 쪽 없음, pdf만 적음 |

### 7.0 결론 먼저
- **안정 여유 요구값.**
  - Ares I: 강체 루프 명목 6 dB / 30°, 섭동(분산) 3 dB / 20°. 굽힘 모드는 이득 안정화 시 명목 9 dB·분산 6 dB, 위상 안정화 시 명목 45°·분산 30°. [M11-0523 p.12; M10-0788 p.10] **직접 읽음(텍스트)**. "강체 이득 여유"는 강체 위상 교차 주파수들(복수)에서의 최소값으로 정의된다. 그래서 저주파(공기) 쪽과 고주파(강체) 쪽 모두에 6 dB가 걸린다. [M11-0523 p.14]
  - SLS: Nichols 원판(disc) 여유. 명목은 ±30°, ±6 dB 타원, 분산은 ±20°, ±3 dB 타원이다. 원판은 저주파(공기)와 고주파(강체) −180° 교차의 중간점 근처에서 잰다. [AAS 14-038 p.11] **직접 읽음**
  - 1964 MSFC 핸드북: 6 dB / 30° [TM X-53036 p.115]. SP-8036: 설계 시작값 6 dB / 40° [SP-8036 p.27]. SP-8036 표 II(Saturn V 1차 굽힘 45° 등)는 굽힘 모드 여유다. 강체 여유가 아니다. [SP-8036 p.28]
  - 지연 여유(시간) 요구값은 읽은 문서 어디에서도 찾지 못했다.
- **제어 주파수.** 강체 제어 주파수는 가장 낮은 슬로시/1차 굽힘 주파수보다 충분히 낮아야 한다. 동시에 정착 시간, 응답, 추력 비정렬 분산, 계수 공차를 포함한 정적 안정 여유를 감당할 만큼 높아야 한다. [TM X-53036 p.12, 15, 31; TN D-5869 p.10] 수치 예: Saturn V 1단 0.08–0.2 Hz, 2단 약 0.15 Hz, 3단 0.2–0.5 Hz [TN D-5869 p.12]; "Saturn class" 최대 동압 0.25 cps, ζ 0.6 [TM X-53036 p.7]; 260인치 고체 로켓 ω_n 1 rad/s, ζ 0.707 [TN D-4786 p.8]. 감쇠비는 "between 0.4 and 0.8" [TM X-53036 p.31], 0.707이 관례 값이다 [TM X-53036 p.11; TN D-4786 p.3].
- **"ω_n = κ·√(M_α/I)" 같은 비율 규칙은 찾지 못했다.** 원문의 하한 조건은 정적 조건 K_A μ_c > μ_α (a0·C2 > |C1|)뿐이다 [CR-826 p.33]. 원문 예에서 ω_n/√μ_α를 계산하면 약 1.2–1.3배다 (**유도**).
- **제어 법칙.** 기본형은 β = a0·Δφ + a1·φ̇ (+ g2·ÿ 가속도계, 또는 b0·α)다 [TN D-5869 p.10 식 3; TM X-53036 p.6, p.26 식 30]. Saturn V는 PD만 쓴다 [TN D-5869 p.10]. Ares I·SLS는 PID를 쓴다 [M11-0523 p.6; AAS 14-038 p.8]. SLS의 적분 이득은 "relatively low"이고, 이륙 직후까지 0, 부스터 추력 감소 구간에서 0으로 줄인다 [AAS 14-038 p.8]. 적분이 필요한 이유는 추력 비정렬·질량중심 편차·외란에 의한 정상 오차다 [AAS 14-038 p.9; CR-826 p.34]. 적분은 긴 돌풍에서 짐벌 요구량을 늘린다 [TN D-4786 p.19].
- **이득 조정.** 비행 시간의 함수로 미리 짠다. Saturn V는 단마다 2–3개의 계단식 값 [TN D-5869 p.12], Greensite는 "programmed as a function of flight time" [CR-826 p.6], Ares I는 설계점 사이 선형 보간 [M11-0523 p.6–7]. Ares I의 조정 이득은 추력·관성·질량중심·무게와 관련된다 [M11-0523 p.7]. SP-8036은 "preprogramed change in gain (gain scheduling)"을 권고한다 [SP-8036 p.27].
- **구동기 표현.** Saturn은 2차 β/β_c = 1/(m2 p² + m1 p + 1)이다(1단 ω ≈ 30 rad/s, ζ ≈ 0.71, 유도; 8.1절). Greensite 예는 1차 K_c/(s+K_c), K_c = 15 rad/s다 [CR-826 p.34, 36]. 동적 조건은 1/K_R < K_c, 즉 "the lead from the rate gyro must be greater than the lag from the actuator"다 [CR-826 p.33].
- **시간 영역 요구.** 자세 오차 한계(도), 분리 직후 오차, 포화 지속 시간의 수치 요구는 찾지 못했다. 찾은 것: 오버슈트 5%(ζ = 0.707)가 바람직하다 [TM X-53036 p.11]. Ares I는 상승 시간·오버슈트·정착 시간·정상 오차 사양이 비행 중 달라진다고만 썼다(수치 없음) [M11-0523 p.12]. 짐벌은 "usually … not permitted to reach its maximum value" [TN D-4786 p.1]. 셔틀 초기 개념의 제약: TVC ±5.15°, 5°/s [Patha 1972 pdf 2].
- **제어 가능성.** T_c δ_max l_c > L_α α_max l_α가 첫 요구다. 동적 오버슈트를 보려면 α_max를 30–50% 줄인다 [CR-826 p.6–7] **직접 읽음**. 소형 로켓일수록 C1/C2가 크고, C1/C2가 크면 오버슈트가 커진다 [TM X-53036 p.12].

### 7.1 안정 여유 요구값: 강체 명목 6 dB/30°, 분산 3 dB/20°
요점: 현대 NASA 사업(Ares I, SLS)은 강체 루프에 명목 6 dB/30°, 분산 3 dB/20°를 건다. 이득 여유는 저주파(공기 불안정) 쪽과 고주파(강체) 쪽 모두에 적용된다. 1960년대 MSFC도 6 dB/30°를 썼다. SP-8036은 설계 시작값으로 6 dB/40°를 권한다.

- **Ares I** — M11-0523 p.12 (pdf 12); M10-0788 p.10 (pdf 10), **직접 읽음(텍스트)**.
  - "(O2). At least 6 dB / 30 degree rigid gain/phase margin is required for nominal control systems."
  - "(O3). At least 3 dB / 20 degree rigid gain/phase margin is required for perturbed control systems."
  - "(O4). At least 9 dB nominal gain margin is required for gain stabilized bending modes." / "(O5). At least 45 degree nominal phase margin is required for phase stabilized bending modes." / "(O6) … 6 dB perturbed …" / "(O7) … 30 degree perturbed phase margin …"
  - 출처 표시: "Experience has shown that the following design objectives similar to Reference 14 are adequate". Reference 14는 Garner, TM X-53036이다 [M11-0523 p.16].
  - 정의 [M11-0523 p.14]: "Rigid gain margin: minimum gain margin at rigid phase crossover frequencies." Nichols 그림의 마름모는 "the top and bottom vertices denote the rigid gain margins". 즉 위(이득 증가)와 아래(이득 감소, 공기 쪽) 모두 6 dB다.
  - 섭동 해석: 시점마다 2,000개 분산 개루프 응답을 계산한다 [M11-0523 p.14].
- **SLS** — AAS 14-038 p.11 (pdf 11) Table 1, **직접 읽음(그림)**.
  - "Nominal | Nichols Disc Margin | Ellipse with axes ±30 deg and ±6 dB". 슬로시 위상 안정 피크 < +10 dB, 굽힘 이득 안정 < −10 dB.
  - "Dispersed | Nichols Disc Margin | Ellipse with axes ±20 deg and ±3 dB". 굽힘 피크 < −6 dB.
  - "Stability criteria associated with dispersed (uncertain) models are lower than those associated with the nominal system, but are nonzero" [AAS 14-038 p.11].
  - "The disc margin is calculated in the Nichols plane by computing the scale factor of the largest disc that can be inscribed in the interior of the frequency response near the midpoint of the low-frequency (aerodynamic) and high-frequency (rigid-body) crossings of -180 degrees of phase." [AAS 14-038 p.12]
  - 원판 여유는 "a conservative lower bound for the classical gain and phase margins"다 [AAS 14-038 p.12].
  - 슬라이드 [AAS 14-038 pdf 27]: "Launch vehicles are often conditionally stable due to competing objectives of unstable aerodynamics and parasitic internal dynamics. Because of uncertainty in models, we have to design with sufficient gain margins". 하한(Lower Limit) = "Performance, Aerodynamic Stability", 상한 = "High Frequency/Flex & Servo Dynamics".
- **MSFC 1964** — TM X-53036 p.115 (pdf 123), **직접 읽음**.
  - "A minimum of 6 db gain margin and 30 degrees phase margin is considered to be acceptable margins for system stability in control system design."
  - 조건부 안정계에서는 이득 여유가 둘이다: "there are two gain margins to consider - a factor by which the gain is increased and a factor by which the gain is decreased" [TM X-53036 p.131 (pdf 139)]. **직접 읽음**
- **SP-8036** — SP-8036 p.27 (pdf 32), **직접 읽음(텍스트)**.
  - "The gain and phase margin values given in table II are representative of those used on successful designs in the past." "Gain margins of 6 dB and phase margins of 40° have proved to be suitable values with which to begin the design."
  - 표 II [SP-8036 p.28 (pdf 33)], **직접 읽음**. 진동(굽힘) 모드별 요구값이다. **강체 루프 값이 아니다.**
    - Saturn V: 1차 모드 "45° phase margin", 2차 "45° phase margin; 6 dB gain margin", 3차 이상 "6 dB gain margin".
    - Saturn IB: 1차 45°, 2차 이상 6 dB.
    - Titan III: 1차 30°(저주파 쪽)/45°(고주파 쪽), 1·2차 사이 8 dB, 3차 이상 10 dB.
    - Atlas, Centaur, Thor는 6 dB / 30° 계열이다.
- **Saturn 공차** — TN D-5869 p.11 (pdf 19), **직접 읽음**. 설계 공차는 다음과 같다. Saturn 강체 여유의 dB 값은 이 문서에 없다.
  - "±0.2 caliber variation in the center of pressure location"
  - "±6% of the normalized force coefficient c_zα"
  - "±0.15 caliber variation in the vehicle center of mass"
  - "±10% variation in the control gains"
  - "±3% variation in engine thrust and/or loss of the thrust of one or even two engines"
- Orr & Russell 2022의 공력 이득여유 "GM_a ≥ 6 dB" 관례는 5.3절 참조.

### 7.2 제어 주파수와 감쇠: 위는 슬로시·굽힘이, 아래는 정착 시간·비정렬·공차가 정한다
요점: 원문은 "공기 발산 속도의 몇 배" 규칙을 쓰지 않는다. 주파수 대역의 위쪽은 슬로시와 1차 굽힘이 정하고, 아래쪽은 정착 시간, 추력 비정렬 분산, 공차를 포함한 정적 안정 조건이 정한다. 대형 액체 로켓의 값은 0.08–0.5 Hz(0.5–3 rad/s)이고, 감쇠비는 0.4–0.8(관례 0.7)이다.

- **상한** — TM X-53036 p.12 (pdf 20), **직접 읽음**: "The natural frequency of the rigid body mode should be kept sufficiently low so that there is a wide separation with frequencies of other degrees of freedom. Generally, the first slosh mode frequency establishes the upper limit on the control frequency of the rigid body … yet not so low that long settling times result."
  - TM X-53036 p.15 (pdf 23), **직접 읽음**: "The upper bound on control frequency is established by the first slosh mode frequency or the first bending mode frequency whichever is less."
- **Saturn 기준 세 가지** — TN D-5869 p.10 (pdf 18), **직접 읽음**:
  - "1. The rigid-body control frequency should be sufficiently below the frequency of the lowest bending mode …"
  - "2. The control frequency must be high enough to provide adequate vehicle response and to minimize trajectory dispersions caused by thrust vector misalignment."
  - "3. The control gains, which determine the control frequency, must be high enough to guarantee that the operating point does not go below the static stability margin when tolerances in coefficients are included."
- **Saturn 값** — TN D-5869 p.12 (pdf 20), **직접 읽음** (5절 근거 노트도 같은 쪽을 원문 p.12 / PDF p.20으로 인용):
  - "During the first propulsion phase, the control frequency chosen ranges from 0.08 to 0.2 Hz. Simulator studies indicate that these values give reasonable dynamic response while lower values cause undesirably large dispersions in case of thrust vector misalignment".
  - 2단 "approximately 0.15 Hz", 3단 "between 0.2 and 0.5 Hz".
  - 그림 7 [TN D-5869 p.11]: 1단 피치/요 제어 주파수는 0 근처 띠, 1차 굽힘은 약 1 Hz, 추력 벡터 제어계는 약 4 Hz다.
- **"Saturn class" 최대 동압 예** — TM X-53036 p.7 (pdf 15) 그림 1a, **직접 읽음**: "Control Frequency = .25 cps, Control Damping Ratio = .6".
- **Greensite 대표 기체(최대 동압)** — CR-826 p.14 (pdf 20) 표 1, **직접 읽음**: μ_α = 3.75 s⁻², μ_c = 4.54 s⁻², K_A = 2, K_R = 0.4 s. (원문 표는 K_R의 단위를 "sec⁻¹"로 인쇄했지만 식 (5)의 차원으로는 s다. 5.3절 참조. 5.3절의 인용에는 V = 1320 ft/s도 있다.)
  - **유도** (구동기 무시, 식 56에서 K_c→∞):
    - ω_n² = K_A μ_c − μ_α = 9.08 − 3.75 = 5.33 → ω_n = 2.31 rad/s.
    - 2ζω_n = K_A K_R μ_c = 3.63 → ζ = 0.79.
    - √μ_α = 1.94 rad/s이므로 ω_n/√μ_α = 1.19.
- **260인치 고체 + S-IVB** — TN D-4786 p.8 (pdf 11), **직접 읽음**: "The control system undamped natural frequency and damping ratio were specified to be 1 radian per second and 0.707".
  - 표 I: F_n = 7.92×10⁶ N/rad, b = 17.4 m, a = 23.6 m, I = 2.17×10⁸ kg m², T = 24.7×10⁶ N.
  - **유도**: μ_α = F_n b/I = 0.635 s⁻² → √μ_α = 0.80 rad/s. ω_n/√μ_α = 1.25. μ_c = T a/I = 2.69 s⁻².
- **감쇠비** — TM X-53036 p.31 (pdf 39), **직접 읽음**: "rigid body control frequency should be selected below the lowest frequency existing in the system. A fast well damped transient response can be obtained by selecting a damping ratio ζ between 0.4 and 0.8."
  - TM X-53036 p.11 (pdf 19), **직접 읽음**: "In most control systems, a peak overshoot of 5 percent is desirable and corresponds to ζ = 0.707."
  - TM X-53036 p.12: ζ 0.3–0.5에서는 진동이 오래 남고, 0.7–0.8이 "more desirable response"다(0.3 cps 예, 그림 3–6).
- **이득과 ω_n, ζ의 관계 (Garner, 자이로 제어)** — TM X-53036 p.28–29, 33 (pdf 36–37, 41), **직접 읽음**:
  - 정의: C1 = (x_cg − x_cp)N′/I, C2 = (x_cg − x_h)R′/I.
  - 식 50: ω_n² = C1 + C2(a0 + b0) + g2(…). 식 51: ζ = a1C2/(2ω_n(…)).
  - 식 65: a0 = (ω_n² − C1)/C2. 식 66: a1 = 2ζω_n/C2.
  - 식 50의 형태로 보면, 이 부호 규약에서는 공기 불안정 기체의 C1이 음수다(**유도**).
- **정적 조건** — CR-826 p.33 (pdf 39) 식 56–58, **직접 읽음**.
  - 그림 10의 루프: 1차 구동기 K_c/(s+K_c), 기체 μ_c/(s² − μ_α), 귀환 1 + K_R s.
  - 특성식: s³ + K_c s² + (K_A K_c K_R μ_c − μ_α)s + K_c(K_A μ_c − μ_α) = 0.
  - 안정 조건은 "K_A μ_c > μ_α (57)"와 "1/K_R < K_c (58)"이다.
  - 원문 설명: "The first of these is basically a static stability criterion; it states that the restoring moment per unit attitude change must be greater than the overturning moment. The second is a dynamic stability requirement; it stipulates that the lead from the rate gyro must be greater than the lag from the actuator."
  - 근궤적에서 "K_A = μ_α/μ_c is the gain for neutral stability" [CR-826 p.33, 그림 11 p.35].
- **기체 크기와 C1/C2** — TM X-53036 p.12 (pdf 20), **직접 읽음**: "Increasing the C1/C2 ratio (aerodynamic to control moment coefficient) has the effect of increasing the overshoot in the transient response … Smaller vehicles generally have a large C1/C2 ratio which decreases as the size of the vehicle increases."
- **(유도)** 원문 예의 ω_n/√μ_α는 Greensite 1.19, TN D-4786 1.25다. 둘 다 2 아래다. 이 대형 기체들은 1차 굽힘(약 1 Hz)과 슬로시가 대역을 위에서 막는다. 그래서 낮은 배율은 공기 불안정이 요구한 결과라기보다 굽힘·슬로시 때문에 생긴 상한으로 보인다(해석, 원문 문장 아님).

### 7.3 제어 법칙: Saturn은 PD, Ares I·SLS는 낮은 적분 이득의 PID
요점: 1960년대 Saturn은 자세 + 자세각속도(+ 필요하면 가속도계)를 쓰고 적분이 없다. Ares I과 SLS는 PID를 쓴다. 적분 이득은 낮게 두고, 이륙 직후와 부스터 추력 감소 구간에서는 0이다. 정상 외란(비정렬, 질량중심 편차, 정상 바람 모멘트)은 적분, 각/병진 외란 보상기, 하중 경감(가속도 귀환)으로 다룬다.

- **Saturn V** — TN D-5869 p.10 (pdf 18), **직접 읽음**: "An attitude/attitude-rate control scheme is used for the Saturn V … Should a structural load relief become necessary … accelerometer control will be added". 식 (3): "β = a0Δφ + a1φ̇ + [g2 ÿ]". (식 (4)와 ÿ의 정의는 5.2절.)
  - 표 3 [TN D-5869 p.12 (pdf 20)], **직접 읽음** (5절 근거 노트도 1단 값을 같은 쪽에서 인용):

    | 단 | 구간 | a0 (deg/deg) | a1 (deg/deg s⁻¹) |
    |---|---|---|---|
    | 1단 (S-IC) | 0–105 s | 0.9 | 0.69 |
    | 1단 (S-IC) | 105–130 s | 0.45 | 0.44 |
    | 1단 (S-IC) | 130 s–종료(컷오프) | 0.32 | 0.30 |
    | 2단 | – | 1.12 → 0.65 → 0.44 | 1.9 → 1.1 → 0.74 |
    | 3단 | – | 0.81 → 0.81 | 0.97 → 0.70 |

- **Garner** — TM X-53036 p.6 (pdf 14), **직접 읽음**: "β = a0φ + a1φ̇ where a0 is the attitude gain and a1 is the rate gain. If angle of attack (α) is included in the control law, … β = a0φ + a1φ̇ + b0α".
  - 일반형 [TM X-53036 p.26 (pdf 34) 식 30], **직접 읽음(텍스트)**: β = a0φ + a1φ̇ + a2φ̈ + b0α + g2ÿ_cg.
  - 각 제어 법칙(자세, α, 가속도계)의 이득식과 준정상 각(식 59–75)이 p.32–34에 있다 (**직접 읽음**).
  - 자이로 제어는 준정상 드리프트가 ż_ss = V_w다(식 69a) [TM X-53036 p.33].
- **Ares I** — M11-0523 p.6 (pdf 6) 식 8, **직접 읽음(텍스트)**: "The controller is a proportional-integral-derivative (PID) controller that outputs a gimbal command angle".
  - 첫 단 비행에서는 "an anti-drift/load-relief controller is added in parallel". 이것은 "force bias term"과 "moment bias term"을 내고 "help alleviate vehicle loading, trajectory dispersions, thrust vector uncertainty, and center of gravity (CG) offsets" [M11-0523 p.7]. (AD의 센서 구성은 5.2절.)
- **SLS** — AAS 14-038 p.8 (pdf 8), **직접 읽음(텍스트)** (5절 근거 노트도 같은 쪽의 적분 이득 일정을 원문 p.8 / PDF p.8로 인용):
  - "The proportional action of the controller is required to maintain stability of the aerodynamically unstable rigid body."
  - "The integral gain of the system is relatively low with the intention of removing any residual steady state error without compromising command tracking response. The integral gain is scheduled at zero until just after the liftoff flyaway maneuver … The integral gain is also scheduled to fade to zero during the booster thrust decay and hold until SRB separation".
  - "The input to the integral channel is gained prior to integration to avoid wind-up and to allow faster response to changes in the gain schedule."
  - 명령 변수: "Vehicle commands are issued in terms of angular acceleration … proportional and derivative gains are directly related to the closed loop system natural frequency and damping" [AAS 14-038 p.6].
  - 적분이 필요한 이유 [AAS 14-038 p.9]: "Using only proportional-derivative (PD) control … the steady state error … will be nonzero in the presence of disturbances, thrust vector misalignment, and center of mass deviations. Integral control provides the necessary feedback to drive the steady state error to zero. However, due to its inherent low-pass nature, the integral action is slow … higher integral feedback gains … typically incurs significant penalties in attitude transient response performance." 이 단점을 각 외란 보상기(angular DCA)가 보완한다.
- **Greensite** — CR-826 p.34 (pdf 40) 식 59, **직접 읽음**: PD 루프의 계단 정상값은 θ_ss = 1/(1 − μ_α/(μ_c K_A))이다. "Since there are definite upper limits to permissible values of K_A, one must seek to null the error by other means. This may, in fact, be done by adding integral control in the forward loop".
  - 적분이 있으면 "the steady-state value is zero for a step input" [CR-826 p.41 식 67]. **직접 읽음(텍스트)**
- **TN D-4786** — TN D-4786 p.7 (pdf 10), **직접 읽음(텍스트)**: 적분 이득은 "to guarantee that the vehicle will follow the desired pitch program, even if the autopilot and vehicle parameters are not accurately known" 넣었다.
  - "The value of the integral gain constant (K_I) was chosen by specifying the third pole of the system (p) … p is chosen as small as possible to yield a satisfactory pitch response. The value of p was selected to be 0.3 radian per second" [TN D-4786 p.7–8]. 이때 ω_n = 1 rad/s → p/ω_n = 0.3 (**유도**).
  - 대가 [TN D-4786 p.19 (pdf 22)], **직접 읽음(텍스트)**: "the addition of the integral gain results in an increased deflection requirement for long wind durations … The increased δ_R is a result of the integral gain forcing the attitude error to zero. This increases the angle of attack".

### 7.4 이득 조정은 비행 시간에 대한 사전 프로그램이다
요점: 모든 사례가 비행 시간에 대한 사전 프로그램이다(개루프 조정). Saturn은 계단식, Ares I은 설계점 사이 선형 보간을 쓴다. 조정 입력은 추력, 관성, 질량중심, 무게 같은 예측 기체 특성이다. 동압 측정에 따른 실시간 조정 사례는 찾지 못했다. Garner는 공기 자료 측정이 필요하다는 점을 조정의 단점으로 든다.

- TN D-5869 p.12 (pdf 20), **직접 읽음**: "Changes in the attitude and attitude-rate gain for all stages will be by discrete steps as a function of flight times. These changes are necessary to adjust to changing vehicle characteristics as propellant is consumed." 1단 계단은 105 s와 130 s다(7.3절 표 3).
  - 하드웨어 [TN D-5869 p.34 (pdf 42)], **직접 읽음**: "To provide gain factor adaptation, provisions are made for changing this resistance discretely as a function of flight time."
- CR-826 p.5–6 (pdf 11–12), **직접 읽음**: "In phase 2 the basic control gains are calculated. These are further refined in phase 3 and usually result in values approximately 40-60% lower than those calculated in phase 2. Phase 4 gain values are the linearized curve fit values from phase 3, and are the actual flight values which are programmed as a function of flight time." (phase 2 = 강체, phase 3 = 탄성체, phase 4 = 비선형 시변 모사)
  - 설계 방법은 "time slice" 선형 해석이다 [CR-826 p.3].
- M11-0523 p.6–7, **직접 읽음(텍스트)**: "The controller gains (KI, KP, and KD) are designed using gain scheduling, a process that involves optimizing a controller for specific design points throughout the time of flight and linearly interpolating between these points to obtain gain values for any flight time". "The blended attitude control and anti-drift / load relief control laws require scheduled gains that are related to thrust, inertia, CG location, and weight."
- SP-8036 p.27 (pdf 32), **직접 읽음(텍스트)**: "the control system gain values chosen to satisfy liftoff stability requirements may be inadequate later in the flight. Implementation of a preprogramed change in gain (gain scheduling) is a recommended procedure."
- TM X-53036 p.142 (pdf 150), **직접 읽음(텍스트)**: "If the vehicle aerodynamic and structural data are known accurately and if there is adequate separation between the desired rigid body frequency and the lowest structural mode, adequate control can be achieved by scheduling control gain in an open loop manner, e.g. changing gain as a function of time. Basic to this approach is the requirement for adequate rigid-body and structural mode gain margins."
  - TM X-53036 p.136 (pdf 144): 조정의 단점은 정확한 공기·구조 자료가 필요하고, "there is the need to measure air data", 그리고 조정표를 만드는 일이 "long difficult process"라는 점이다.
- SLS: 굽힘 필터는 비행 구간별로 바꾸고 사건(부스터 분리 등)에서도 바꾼다 [AAS 14-038 p.8]. 적응 이득은 명목 고전 이득 여유에서 정한 상·하한 안에서만 움직인다 [AAS 14-038 p.9].

### 7.5 구동기 표현과 요구 대역: 정량 조건은 "자이로 앞섬 > 구동기 지연"뿐이다
요점:
- 설계 초기에는 1차 지연을 쓰고(Greensite), 실제 Saturn 서보는 저주파 2차 전달함수로 나타냈다.
- Saturn 1단 서보는 약 30 rad/s(약 5 Hz)로, 제어 주파수(0.08–0.2 Hz)보다 수십 배 빠르다.
- Greensite 예는 K_c = 15 rad/s로 ω_n의 약 6.5배다.
- 정량 조건은 "자이로 앞섬 > 구동기 지연"(1/K_R < K_c)뿐이다.
- 각속도·각 한계는 비선형 해석 대상으로 다룬다.

- **Saturn 서보 전달함수** — TN D-5869 p.35 (pdf 43) 그림 28. 원문 인용, m1·m2 표, ω·ζ 유도, 서보 피드백 문장은 8.1절에 모았다(두 노트가 같은 그림을 인용함). 이 절의 근거 노트가 계산한 값: 1단 ω = 1/√m2 = 30.2 rad/s (4.8 Hz), ζ = m1/(2√m2) = 0.71. 2단 30.2 rad/s, ζ 0.45. 3단 24.3 rad/s, ζ 0.59 (**유도**).
- **Greensite 1차 구동기** — CR-826 p.33–36 (pdf 39–42), **직접 읽음**: "Here a simple first-order lag was used to simulate the electro-hydraulic servoactuator". 그림 12의 예: K_c = 15, K_R = 1/3, 필터 τ = 0.04 s.
  - "It is also apparent that an indefinite increase in K_A does not lead to instability. This conclusion is valid only for the simplified case considered here. The addition of lags due to filtering and higher-order dynamic effects will set an upper limit on K_A for stability." [CR-826 p.33]
  - 수동 필터의 영향: "The deterioration in gain and phase margin is quite apparent." [CR-826 p.34]
- **TN D-4786** — p.2–3 (pdf 5–6), **직접 읽음(텍스트)**: 이 연구는 구동기 동특성을 무시했다. "actuator response requirements for the autopilot studied herein are not significantly greater than required for a conventional autopilot".
- **셔틀 개념 설계 제약** — Patha 1972 pdf 2, **직접 읽음(텍스트)**: "±5.15 deg TVC deflection", "±5 deg/sec nozzle deflection rate limit under loaded condition", "one engine out capability". (같은 쪽의 max q, 95 percentile 바람 제약은 5.4절.)
- **SP-8036** — p.13 (pdf 18), **직접 읽음(텍스트)**: 구동기·엔진 마운트 유연성 항목에서 "A nondestructive 17-Hz limit-cycle oscillation was observed on telemetry during the flight of the Atlas 4A launch vehicle"를 든다. 이 문서는 구동기를 굽힘 상호작용 쪽에서 다룬다.
- 실제 짐벌 각·각속도 하드웨어 값과 S-IC 구동기 주파수 요구(SP-8090)는 8.1절.

### 7.6 시간 영역 요구: 자세 오차·포화의 수치 요구는 없다
요점: 읽은 문서에는 자세 오차 한계(도), 분리·점화 직후 오차 한계, 포화 지속 시간 한계의 수치가 없다. 찾은 것은 정성적 원칙과 몇 가지 관례값뿐이다.

- TM X-53036 p.11 (pdf 19), **직접 읽음**: "The control system must be designed such that the transient response to a disturbance does not impose excessive loads on the vehicle as would be the case for a very fast responding system, and yet not so sluggish that large errors accumulate in the vehicle's attitude, angle of attack, engine deflection, etc." 오버슈트 5% → ζ 0.707.
- M11-0523 p.12, **직접 읽음(텍스트)**: "attitude step response specifications are imposed … These attitude pointing specifications, which include requirements for rise time, percent overshoot, settling time, and steady state errors, vary during the entire flight time." 수치는 없다.
- TN D-4786 p.1 (pdf 4), **직접 읽음(텍스트)**: "Conventional autopilots are designed to maintain trimmed flight conditions … Usually, the deflection angle is not permitted to reach its maximum value."
  - 이어서 ref. 2(Borsody & Teren)의 "ideal autopilot which allows the deflection angle to increase to its maximum value and remain at this value for some finite time"를 소개한다. 이 내용은 TN D-4786 안의 서술로 읽은 것이다. Borsody & Teren 원문은 읽지 않았다.
- Patha 1972 pdf 8: 하중 경감 모드 전환 때 "< 3 deg/sec"(5.3절 인용). 결과값이고 요구값은 아니다.
- 바람 입력: 95 또는 99 백분위 바람 분포와 그에 얹힌 돌풍으로 설계한다 [TM X-53036 p.4 (pdf 12)] **직접 읽음**.
- 분리 직후 자세·각속도 허용치("about 3° and 2° per second", TN D-4662)와 Saturn IB 짐벌 멈춤 2.4 s 사례는 8.4, 8.6절.

### 7.7 공기 불안정 기체의 제어 가능성과 짐벌 한계
요점: 첫 요구는 최대 제어 모멘트가 예상 최대 공기 모멘트보다 커야 한다는 것이다. 최대 짐벌각이 정해지면 허용 받음각이 정해지고, 동적 오버슈트를 위해 그 값을 30–50% 줄여 예비 설계를 한다. 정적 안정 조건(복원 모멘트 > 전복 모멘트)은 이득 하한, 곧 저주파 이득 여유의 근거다.

- CR-826 p.6 (pdf 12) 식 1, **직접 읽음** (5절 근거 노트도 원문 p.6 / PDF p.12로 같은 조건을 인용): "The first requirement of attitude control is that there exist sufficient control capability to counteract anticipated aerodynamic loads … T_c δ_max l_c > L_α α_max l_α (1)". "In short, the thrust control moment must be greater than the maximum anticipated aerodynamic moment. Based on a maximum available thrust deflection angle, δ_max, a maximum permissible angle of attack, α_max, is determined. Exceeding this angle leads to loss of control. Eq. (1) yields only a first approximation of control capability, since dynamic overshoot effects have not been considered."
- CR-826 p.7 (pdf 13), **직접 읽음**: "For preliminary estimates, one may reduce α_max by 30-50 percent to take account of the dynamic effects. As the design is refined, complete time-varying computer simulations, using many wind profiles, are employed to ensure that critical parameters are within design limits."
- **유도** (식 1을 계수로 쓰면): C2·δ_max > |C1|·α_max, 즉 α_max < (C2/|C1|)·δ_max. 예비 설계값은 α_max,설계 = (0.5–0.7)·(C2/|C1|)·δ_max다.
- CR-826 p.33의 정적 조건 K_A μ_c > μ_α와 TN D-5869 p.10의 기준 3("operating point does not go below the static stability margin when tolerances in coefficients are included")이 저주파 이득 여유의 근거다. Saturn 공차(압력중심 ±0.2 구경 등, TN D-5869 p.11, 7.1절)가 그 크기를 정한다.
- TM X-53036 p.5 (pdf 13), **직접 읽음**: "The location of the center of pressure (c.p.) relative to the vehicle center of gravity (c.g.) … places a requirement on the amount of control torque necessary to maintain stability and control of the vehicle."
- TN D-4786 p.1, 3: 짐벌 요구량은 바람이 지배한다. 비정렬·질량중심 편차·피치 프로그램에 필요한 몫은 "generally much smaller than the TVD required for winds".

### 7.8 우리 모델에 대한 의미
아래 표와 판단은 모두 근거 노트의 **유도**다.

D3 수치: A 최대 동압에서 √(M_α/I) = 1.94 rad/s, ω_n = 5.8 rad/s, ζ = 0.7, p_i = ω_n/4, τ_a = 0.073 s, 위상 여유 36°, 저주파 이득 여유 0.31배(−10 dB), 지연 여유 0.108 s. Greensite 표 1 기체의 √μ_α(1.94 rad/s)는 우리 로켓 A의 최대 동압 값과 같다.

| 항목 | D3 | 원문 | 판단 (유도) |
|---|---|---|---|
| 위상 여유 | 36° (A 최대 동압, 최소) / 45–51° (그 밖) | 명목 ≥ 30°, 분산 ≥ 20° (Ares I [M11-0523 p.12], SLS 원판 ±30° [AAS 14-038 p.11], MSFC [TM X-53036 p.115]); 설계 시작값 40° [SP-8036 p.27] | 명목 30°는 넘는다. SP-8036 시작값 40°에는 4° 모자란다. 분산 사례(CNα ±20%, 압력중심 ±1 D)의 위상 여유는 재지 않았으므로 분산 20° 기준은 아직 판단할 수 없다. |
| 저주파(공기) 이득 여유 | 0.31배 = 10.2 dB | 명목 ≥ 6 dB (0.50배), 분산 ≥ 3 dB (0.71배) [M11-0523 p.12, 14; AAS 14-038 p.11] | 명목 기준을 4 dB 넘는다. 분산 사례에서 다시 재야 한다. 원문 공차 예: 압력중심 ±0.2 구경, c_zα ±6%, 이득 ±10% [TN D-5869 p.11]. |
| 고주파 이득 여유 | ≥ 236배 (굽힘·슬로시 없음) | ≥ 6 dB | 강체만 있는 모델이라 의미가 약하다. 실제로는 굽힘·슬로시와 구동기 고차 동특성이 상한을 정한다 [CR-826 p.33; AAS 14-038 pdf 27]. |
| 지연 여유 | 0.108 s | 요구값 찾지 못함 | 비교할 근거 없음. |
| ω_n / √μ_α | 3.0 (A 최대 동압) | 원문 예 1.19 (Greensite 표 1, 같은 √μ_α = 1.94), 1.25 (TN D-4786). 비율 규칙은 없다 | D3는 원문 예보다 약 2.5배 빠르다. 원문의 상한은 굽힘·슬로시였고 D3 모델에는 그것이 없다. "κ = 3"은 원문에 근거가 없는 우리 규칙이다. |
| ω_n (Hz) | 0.93 Hz (A 최대 동압), 그 밖 0.32–0.41 Hz | Saturn V 1단 0.08–0.2 Hz, 3단 0.2–0.5 Hz [TN D-5869 p.12]; Saturn class 0.25 cps [TM X-53036 p.7] | D3 대부분 구간(2 rad/s = 0.32 Hz)은 Saturn 상단 범위 안이다. A 최대 동압 0.93 Hz는 Saturn V 1차 굽힘(약 1 Hz, TN D-5869 그림 7)과 겹치는 높이다. 1.4 m 소형 기체의 굽힘 주파수는 더 높을 수 있지만 확인하지 않았다. |
| 감쇠비 | 0.7 | 0.4–0.8 [TM X-53036 p.31], 0.707 [TM X-53036 p.11; TN D-4786 p.8], 0.6 [TM X-53036 p.7] | 원문 범위 안. |
| 적분 | PID, p_i = ω_n/4 | Saturn은 PD [TN D-5869 p.10]; Ares I·SLS는 PID, 적분 이득 낮음 [M11-0523 p.6; AAS 14-038 p.8]; TN D-4786 p = 0.3ω_n [TN D-4786 p.7–8] | D3의 0.25ω_n은 TN D-4786의 0.3ω_n과 같은 크기다. SLS처럼 이륙 직후와 추력 감소 구간에서 적분을 0으로 두는 방식은 D3에 없다(D3는 엔진 정지 때만 0으로 되돌림). |
| 이득 조정 | 10 Hz로 I, F·l, M_α(명목 공기 모델)를 써서 연속 극배치 | 비행 시간에 대한 사전 프로그램(계단식 [TN D-5869 p.12], 선형 보간 [M11-0523 p.6–7]) | D3는 순간 M_α를 아는 것으로 가정한다. 원문은 예측값을 시간표로 넣는다. 감도 사례에서 명목 모델로 이득을 계산하는 D3 방식은 원문의 "예측값 기반 개루프 조정"과 성격이 같다. |
| 구동기 | 1차, τ_a = 0.073 s (1/τ = 13.7 rad/s), 1/τ ÷ ω_n = 2.4 | Saturn 1단 2차, ω ≈ 30 rad/s, ζ ≈ 0.71, 제어 주파수의 약 24–60배 [TN D-5869 p.35, 유도]; Greensite 예 K_c = 15 rad/s, ω_n의 약 6.5배 [CR-826 p.36] | D3 구동기는 상대적으로 매우 느리다. 원문 사례 중 가장 낮은 배율(6.5)보다도 낮다. Greensite 식 58의 근사 점검(PD, 적분·지연 무시): K_R = a1/a0 ≈ 2ζω_n/(ω_n² + μ_α) = 8.1/37.4 = 0.22 s → 1/K_R = 4.6 rad/s < 1/τ = 13.7 rad/s. 조건은 만족한다(약 3배). |
| 구동기 시정수 규칙 | 최대 통과값 ÷ 1.5 | 찾지 못함 | 근거 없음. 원문은 τ를 정해진 하드웨어 값으로 두고 여유는 주파수 영역(dB, °)으로 본다. τ 여유 대신 위상·지연 여유 요구로 바꾸는 편이 원문과 맞는다. |
| 자세 오차·포화 기준 | ≤ 1°, 분리 뒤 ≤ 3°/3 s, α ≤ 5°, 포화 ≤ 1 s | 수치 요구 찾지 못함. 짐벌은 보통 한계에 닿지 않게 한다 [TN D-4786 p.1]; α_max는 식 1 값의 50–70%로 예비 설계 [CR-826 p.7] | D3 기준은 그대로 [가정]으로 남는다. 식 1로 A·B의 C2·δ_max/\|C1\|을 계산해 α ≤ 5°가 그 값의 50–70% 안인지 점검할 수 있다. |
| 짐벌 한계 여유 | 최소 통과값 × 1.5 | 식 1 + 30–50% 감소 [CR-826 p.6–7]; 셔틀 개념 ±5.15°, 5°/s [Patha 1972] | 1.5배(= 33% 감소)는 Greensite 30–50% 범위의 아래쪽 끝과 같은 크기다(정의는 다름: 우리는 시뮬레이션 최소값, Greensite는 정적 모멘트 균형). |

요약 (유도): 원문 기준(명목 6 dB/30°)으로 D3의 최악점은 통과한다. 다만 분산 사례의 여유, 구동기 대역(원문보다 훨씬 느림), ω_n 배율 κ = 3, τ·포화·오차 기준에는 NASA 근거가 없다.

---

## 8. 짐벌·구동기·외란의 실제값

- 근거: 조사 노트 "짐벌·구동기·외란의 실제값 (NASA 1차 문서)" (2026-12-12). 모든 수치는 ntrs.nasa.gov에서 받은 원문 PDF에서 읽었다. 2차 출처는 쓰지 않았다.
- 쪽 표기: "보고서 쪽 (pdf 쪽)".
- 라벨: **직접 읽음** = 원문 페이지(표는 PNG로 렌더링해 확인)를 읽음. **직접 읽음(텍스트층)** = 텍스트층이 깨끗해서 텍스트로 읽고 렌더링은 하지 않음. "확대 렌더링"은 표를 확대해 렌더링해 읽었다는 뜻이다.

### 8.0 결론 먼저
- **실제 짐벌 한계(액체 엔진).** 각도는 ±3°(Centaur RL10, Atlas 서스테이너)부터 ±5°(S-IC F-1, Atlas 부스터, Ares I 상단 J-2X), ±7°(S-II·S-IVB J-2), ±8°(S-IB H-1)까지다. 각속도 한계는 5°/s(S-IC, Ares I 상단), 8°/s(S-II, S-IVB), 15°/s(S-IB)이다. S-IVB의 짐벌 각가속도는 171.5°/s²이다. (8.1절)
- **구동기 동특성.** Saturn 유압 구동기의 저주파 전달함수는 2차 β/β_c = 1/(m₂p² + m₁p + 1)이다. m₁ = 0.047/0.030/0.049 s, m₂ = 0.0011/0.0011/0.0017 s²(1·2·3단, TN D-5869 p.35). 유도: ωn 4.8/4.8/3.9 Hz, ζ 0.71/0.45/0.59. S-IC 짐벌 요구는 "1 Hz까지 평탄, 1 Hz에서 위상 지연 25° 이하"다(SP-8090 p.57). 같은 위상을 내는 1차 지연은 τ ≈ 0.074 s다(유도). (8.1절)
- **필요 편향 산정법** (NASA Lewis TN D-4662, TM X-1906). 총 편향 = 정상 바람(99% 또는 90% 바람) 트림 + RSS(돌풍 3σ, 추력 비정렬 3σ, 추력·중량 분산 3σ)다. 피치 프로그램(기울이기)과 바람 최대 구간은 시점이 달라 더하지 않고, 둘 중 큰 값을 쓴다. 바람 항을 RSS에 넣지 않는 이유는 "발사 시점에 바람 프로파일을 알기 때문"이다. 예: 1.35 + RSS(0.15, 0.25, 0.15) = 1.68°. 이 위에 얹는 별도의 배수 여유는 읽은 문서에 없다. (8.2절)
- **추력 비정렬.** 3σ 0.25°(TN D-4662 표 II, TM X-1906 고정 노즐). 무게중심 오프셋을 포함한 실효값은 0.40°(TM X-1906, 짐벌 노즐). Saturn V F-1 엔진마다 3σ ±0.34°, 적재·발사대 ±0.29°(AS-510 표 10-2). 정적 연소 시험에서 얻은 S-II 실효 비정렬은 0.0/−0.1/0.14°이다. 무게중심 오프셋 수치는 S-IB 횡방향 ±1.1 in(약 28 mm, 분리 공차)만 찾았다. (8.3절)
- **분리 외란.** Atlas 부스터 엔진 투하 때 최대 3.11°/s, Atlas–Centaur 분리 때 0.5°/s 이하(AC-16 실측)였다. S-IB/S-IVB 분리 뒤 첨두 피치 각속도의 포락선은 4.36°/s다(엔진 고장 사례 포함 해석). TN D-4662는 분리 시점 허용치로 "약 3°와 2°/s"를 제시한다. 분리부터 다음 단 점화까지: Saturn V 1/2단은 1.6 s(90% 추력까지 3.6 s), 2/3단은 3.1 s(5.6 s), Saturn IB는 "약 4.5 s 동안 유효한 J-2 제어 추력이 없다", Atlas–Centaur는 9.6 s(유도)다. 그 사이 Saturn은 명령을 고정하고, J-2는 중립에 묶는다. Centaur는 터빈 배기와 냉각 유동을 내뿜는 주 엔진을 짐벌해 자세를 유지한다. (8.4절)
- **롤·관성 비행 자세 제어.** S-IVB는 APS(150 lbf = 667 N 하이퍼골릭 엔진 6개, 모듈 2개)로 추진 중 롤과 관성 비행 중 3축을 제어한다. 자세 불감대는 ±1°, 최소 펄스는 약 70 ms이다. 다발 엔진 단(S-IC, S-II, Centaur)은 차동 짐벌로 롤을 제어한다. Atlas 서스테이너 단은 버니어 엔진 2개(각 2,980 N, 작동 범위 ±70°)로 롤을 제어한다. Centaur의 관성 비행 자세 제어는 H₂O₂ 엔진 15.6 N·26.7 N이고, 각속도 문턱은 0.2°/s이다. 크기를 정하는 명시적 규칙은 찾지 못했다. 실측 사례로, 수소 배기 토크 289 N·m가 Centaur의 소형 엔진 제어 토크를 넘어 222 N 엔진이 대신 작동했다. (8.5절)
- **각속도 한계 대 요구.** TM X-1906에서 요구 짐벌 각속도는 0.62–2.0°/s, 각가속도는 0.94–5.4°/s²이다. 실제 하드웨어는 5–15°/s이므로 요구의 약 3–8배다(유도). 지속 포화를 금지하는 명시적 요구 문장은 찾지 못했다. 반대로 S-IB 사례에서는 분리 직후 J-2가 7° 멈춤에 2.4 s 붙어 있는 경우도 "제어 유지"로 받아들였다. (8.6절)

### 8.1 실제 짐벌 각·각속도 한계와 구동기 동특성
요점: 액체 엔진 짐벌은 ±3–8°, 5–15°/s이다. Saturn 구동기는 감쇠비 0.45–0.71, 고유진동수 3.9–4.8 Hz인 2차 계로 모델링된다. 설계 요구는 1 Hz에서 위상 지연 25° 이하다.

**하드웨어 값 표 (단·엔진별)**

| 비행체/단 (엔진) | 짐벌 각 한계 | 짐벌 각속도 한계 | 구동기 동특성 | 롤 제어 | 출처 (쪽) | 라벨 |
|---|---|---|---|---|---|---|
| Saturn V S-IC (F-1 ×5, 바깥 4기 짐벌) | ±5.0° 정사각 패턴 (인쇄 "+5.0") | 5°/s | m₁ 0.047 s, m₂ 0.0011 s² (2차). 요구: 1 Hz까지 평탄, 1 Hz 위상 지연 ≤25° | 차동 짐벌 | SA-503 매뉴얼 p.4-7 (pdf 64); TN D-5869 p.35 (pdf 43); SP-8090 p.57 (pdf 68) | 직접 읽음 |
| Saturn V S-II (J-2 ×5, 바깥 4기) | ±7.0° | 8°/s | m₁ 0.030, m₂ 0.0011 | 차동 짐벌 | SA-503 p.5-1 (pdf 86), p.5-11 (pdf 96); TN D-5869 p.35 | 직접 읽음(텍스트층), 표는 직접 읽음 |
| Saturn S-IVB (J-2 ×1) | ±7° 정사각 패턴 | 8°/s (각 평면), 각가속도 171.5°/s² | m₁ 0.049, m₂ 0.0017 | APS 150 lbf ×6 | Skylab Saturn IB 매뉴얼 p.5-5 (pdf 125); SA-503 p.6-18 (pdf 133) | 직접 읽음 |
| Saturn IB S-IB (H-1 ×8, 바깥 4기) | ±8° 정사각 패턴 | 15°/s (각 평면) | – | 차동 짐벌 | Skylab Saturn IB 매뉴얼 p.4-4 (pdf 60) | 직접 읽음 |
| Atlas 부스터 (추력실 2개) | ±5° | 찾지 못함 | – | 부스터 추력실 짐벌 | AC-16 TM X-1989 p.75 (pdf 79) | 직접 읽음 |
| Atlas 서스테이너 / 버니어 | 서스테이너 ±3°, 버니어 ±70° | 찾지 못함 | – | 버니어 차동 짐벌 (2,980 N 각) | 같은 쪽; 추력 p.3 (pdf 7, 텍스트층) | 직접 읽음 |
| Centaur (RL10A-3-3 ×2) | ±3° | 찾지 못함 | – | 차동 짐벌, 관성 비행 중 H₂O₂ | AC-16 p.76 (pdf 80) | 직접 읽음 |
| Ares I 상단 (J-2X) | "5 degrees in any direction" | "up to 5 degrees/sec" | – | 1단 RoCS, 상단 ReCS (수치 없음) | IAC-11-D2.3.2 p.2 (pdf 2) | 직접 읽음(텍스트층) |
| SLS 코어 (RS-25 ×4) | 읽은 문서에 수치 없음 | 수치 없음 | – | – | AAS 23-152 (NTRS 20230001023) | 찾지 못함 |
| Shuttle SSME / SRB | 찾지 못함 | 찾지 못함 | – | – | – | 찾지 못함 |
| Titan, Delta, Scout | 읽지 못함 | – | – | – | – | 찾지 못함 |

비교 (유도): 실제 비행에서 쓴 짐벌 각은 AS-510에서 S-IC 0.54°(최대 동압), S-II 0.9°, S-IVB 1.0°였고, AC-16 Atlas 부스터는 2.4°(능력의 48%)였다. (5.4절의 AS-503 실측 평균 짐벌 최대 −0.5°도 참조.)

- **S-IC** — Saturn V Flight Manual SA-503 (MSFC-MAN-503, NASA-TM-X-72151, NTRS 19750063889), p.4-7 (pdf 64), **직접 읽음**: "The servoactuators are mounted 90 degrees apart on each outboard engine and provide for engine gimbaling at a rate of 5 degrees per second and a maximum angle of +5.0 degrees square pattern." 인쇄본에 "+5.0"으로 찍혀 있고, ± 기호는 보이지 않는다.
- **S-II** — SA-503 매뉴얼, **직접 읽음(텍스트층)**: "capable of being gimbaled through a plus or minus 7.0 degree pattern for thrust vector control" — p.5-1 (pdf 86). "capable of deflecting the engine + 7 degrees in the pitch and yaw planes, at the rate of 8 degrees per second." — p.5-11 (pdf 96).
- **S-IVB** — SA-503 매뉴얼 p.6-18 (pdf 133), **직접 읽음(텍스트층)**: "The engine is gimbaled (figure 6-11) in a 7.0 degrees square pattern by a closed loop hydraulic system."
- **S-IVB 자료 요약표** — Skylab Saturn 1B Flight Manual (MSFC-MAN-206, NASA-TM-X-70137, NTRS 19740021163), 그림 5-4, p.5-5 (pdf 125), **직접 읽음(확대 렌더링)**: "GIMBAL ANGLE ±7 DEG SQUARE PATTERN / GIMBAL RATE 8 DEG/SEC EACH PLANE / GIMBAL ACCELERATION 171.5 DEG/SEC²"
- **S-IB 자료 요약표** — MSFC-MAN-206 그림 4-4, p.4-4 (pdf 60), **직접 읽음(확대 렌더링)**: "ACTUATORS (OUTBOARD ONLY) 2 PER ENGINE / GIMBAL ANGLE ±8 DEG SQUARE PATTERN / GIMBAL RATE 15 DEG/SEC IN EACH PLANE". 같은 칸의 각가속도 값은 해상도가 낮아 확인하지 못했다.
- **Saturn 구동기 전달함수** — Haeussermann, NASA TN D-5869 (NTRS 19700023342), p.34–35 (pdf 42–43), **직접 읽음** (7절 근거 노트도 p.35 (pdf 43) 그림 28과 p.34를 같은 내용으로 인용).
  - 그림 28 "APPROXIMATE LOW FREQUENCY TRANSFER FUNCTION β/β_c = 1/(m₂p² + m₁p + 1)".
  - 표: 1단 m₁ 0.047, m₂ 0.0011; 2단 0.030, 0.0011; 3단 0.049, 0.0017.
  - 같은 쪽 본문: "The hydraulic valves employ negative feedback of the actuator piston pressure to reduce actuator resonance resulting from structural compliance and fluid compressibility." 서보는 "mechanical feedback"도 쓴다(7절 근거 노트, p.34).
- **S-IC 구동기 요구** — NASA SP-8090 "Liquid Rocket Actuators and Operators" (NTRS 19740009672), p.57 (pdf 68), **직접 읽음**: "The S-IC gimbal actuation system has a required frequency response flat to 1 Hz with an allowable phase lag of 25° at 1 Hz. Mechanical feedback servoactuators satisfy those requirements."
- **Atlas/Centaur** — NASA TM X-1989 (Atlas-Centaur AC-16 flight performance evaluation, NTRS 19700018041), p.75 (pdf 79), **직접 읽음**: "The maximum booster engine gimbal angle capability is ±5° in the pitch and yaw planes." "Actuator limit travel for the vernier engines is ±70° and for the sustainer engine is ±3°." Centaur: "Maximum engine gimbal capability is ±3°." — p.76 (pdf 80), **직접 읽음(확대 렌더링)**.
- **Ares I 상단 J-2X** — "ARES I Upper Stage Subsystems Design and Development" (IAC-11-D2.3.2, NTRS 20110016430), p.2 (pdf 2), **직접 읽음(텍스트층)**: "Some of the key driving requirements for TVC ... included: holding the engine still within 1 degree of centered, ability to gimbal the engine 5 degrees in any direction and at a rate up to 5 degrees/sec"
- **짐벌 범위와 각속도의 결정 주체** — Stepp, "Considerations for TVC In-Flight Load Predictions", NASA MSFC ER63 (2024, NTRS 20240010637), 슬라이드 2 (pdf 2), **직접 읽음(텍스트층)**: "Required gimbal range of motion and gimbal-rate determined by GN&C dispersions"
- **(유도) TN D-5869 2차 모델.** ωn = 1/√m₂ → 30.2, 30.2, 24.3 rad/s (4.8, 4.8, 3.9 Hz). ζ = m₁/(2√m₂) → 0.71, 0.45, 0.59. −3 dB 대역폭 약 4.8, 6.4, 4.5 Hz. 1 Hz 위상 지연 17.2°, 11.1°, 18.3°.
- **(유도) SP-8090 요구의 1차 지연 환산.** "1 Hz에서 25°"를 1차 지연으로 바꾸면 τ = tan 25°/(2π) = 0.074 s다.
- **(유도) 모델 형태.** 2차 모델로 바꾸려면 위 m₁, m₂를 그대로 쓰면 된다. 1차 근사가 필요하면 τ ≈ m₁(0.03–0.05 s)이 저주파 위상을 맞춘다.

### 8.2 필요 편향은 정상 바람 트림 + 3σ 성분의 RSS로 산정한다
요점: NASA Lewis 방식은 "정상 바람 트림 + 3σ 항(돌풍, 비정렬, 추력·중량)의 RSS"다. 시점이 다른 기울이기 요구는 따로 계산해서 큰 쪽을 쓴다. 별도의 곱셈 여유는 문서에 없다. 실제 하드웨어 능력은 비행 사용량의 약 2배 이상이었다.

- **산정 규칙** — NASA TN D-4662 (Teren 외, NTRS 19680019218), p.8–9 (pdf 11–12), **직접 읽음(텍스트층)**: "The total TVD requirement was calculated by adding the root-sum-square of the wind gusts, thrust misalinement, and thrust and weight dispersions to the steady state wind requirement. The wind requirement was added, rather than root-sum-squared, since the wind profile is known at the time of launch. Since the TVD required for pitchover and for winds occur at different times during the flight, the pitchover requirement does not contribute to the overall TVD requirement." "Other effects, such as launch release transients and ground winds, have been studied and were found to be small compared to thrust misalinement."
- **편향 예산 표** — TN D-4662 표 II "THRUST-VECTOR DEFLECTION ANGLE REQUIREMENTS", p.25 (pdf 28), **직접 읽음**. 주석: "Total consists of item 1 plus root sum square of items 2, 3, and 4."

  | 항목 (deg) | Apollo | Voyager | SSOPM |
  |---|---|---|---|
  | 1. Steady stage winds 99 percent | 1.35 | 2.30 | 1.17 |
  | 2. Wind gusts 3σ | .15 | .26 | .13 |
  | 3. Thrust misalinement 3σ | .25 | .25 | .25 |
  | 4. Thrust and weights 3σ | .15 | .15 | .15 |
  | 5. Pitch program maximum | .50 | .50 | .50 |
  | Total | 1.68 | 2.69 | 1.49 |

- **트림 가정과 하중 경감** — TN D-4662 p.4 (pdf 7), **직접 읽음(텍스트층)**: "the TVD requirements quoted herein are based on trim requirements. The results presented in reference 2 show that for the type of vehicle considered herein at least 80 percent of the fully trimmed requirement must be provided for vehicle stability."
- **"no drift" 가정의 보수성** — TN D-4662 p.4 (pdf 7), **직접 읽음(텍스트층)**: "the drift effect can reduce the TVD requirements by as much as 30 percent"
- **TM X-1906 표 I (짐벌 노즐, 90% 바람)** — NASA TM X-1906 (260-in 고체 1단 TVC 요구, NTRS 19700003019), p.7 (pdf 9), **직접 읽음**.
  - Steady-state winds 0.93–2.84°, Wind gusts 3σ 0.14–0.43, Thrust misalinement 3σ 0.40, Thrusts and weights 3σ 0.06–0.10, Pitch program maximum 0.62–0.98.
  - Total 1 = item 1 + RSS(3,4,5): 1.36–3.44°. Total 3 = items 4 + 6 + 7의 단순 합(기울이기 시점). (항목 번호는 근거 노트에 적힌 그대로다.)
  - "Wind gusts dispersion was calculated by adding 7.6 meters per second to the peak wind velocity, which resulted in a maximum of 15 percent of the maximum thrust vector deflection angle for winds"
- **각속도·각가속도 요구** — TM X-1906 표 II, p.8–9 (pdf 10–11), **직접 읽음**: 기울이기 구간 1.0–1.7°/s, 3.4–5.4°/s²; 최대 동압 구간 0.62–2.0°/s, 0.94–3.1°/s². "The design values for the rate δ̇ and acceleration δ̈ are the larger of the two values presented. For the reference vehicle, δ̇ is 1.3 degrees per second and δ̈ is 4.0 degrees per second²."
- **실제 사용률 (Atlas)** — TM X-1989 (AC-16), p.13 (pdf 17), p.132 (pdf 136), **직접 읽음(텍스트층)**: "In this table, the control capability (in percent) is the ratio of engine gimbal angle used to the available total engine gimbal angle." "During this period [max q], a maximum of 48 percent of the control capability was required to overcome both steady-state and transient loading." "Booster engine gimbal angles for thrust vector control did not exceed 2.4° during the atmospheric ascent."
- **Saturn V AS-510 실비행 최대 평균 짐벌 각** — Saturn V Flight Evaluation Report AS-510 (MPR-SAT-FE-71-2, NASA-TM-X-69539, NTRS 19730025086): S-IC 0.54°(피치, 78.2 s), S-II 0.9°, S-IVB 1차 연소 1.0°. 표 10-1 p.10-5 (pdf 169), 표 10-3 p.10-7 (pdf 171), **직접 읽음**. 표 10-4 p.10-12 (pdf 176), **직접 읽음(텍스트층)**.
- **(유도) 표 II 합계 검산.** 1.35 + √(0.15² + 0.25² + 0.15²) = 1.678 ≈ 1.68. 2.30 + √(0.26² + 0.25² + 0.15²) = 2.69. 1.17 + √(0.13² + 0.25² + 0.15²) = 1.49. 표와 일치한다.
- **(유도) 여유.** Atlas 부스터는 능력 ±5°에 최대 동압에서 48%(2.4°)를 썼으므로 능력/사용 ≈ 2.1이다. Saturn V AS-510은 5/0.54 ≈ 9(S-IC), 7/0.9 ≈ 8(S-II)이다. 다만 이것은 한 비행의 실제 바람에서 얻은 값이고, 설계 바람(95–99%)에 대한 값이 아니다.
- 고정 노즐 액체 분사 TVC 표(TM X-1906 표 III)는 비정렬 0.25°를 썼다. 짐벌 노즐 표 I은 0.40°를 썼다.

### 8.3 추력 비정렬은 3σ 0.25–0.40°, 실측 실효값은 0.1–0.2° 수준이다
요점: 분산 해석의 3σ 비정렬은 0.25–0.40°(Lewis)와 엔진당 ±0.34°(Saturn V F-1)다. 실측 실효 비정렬은 0.1–0.2° 수준이다. 무게중심 횡오프셋은 S-IB 분리 공차 ±1.1 in(≈28 mm)만 찾았다.

- TN D-4662 표 II: Thrust misalinement 3σ 0.25° (p.25, pdf 28), **직접 읽음** (8.2절 표).
- TM X-1906 p.7 (pdf 9), **직접 읽음**: "An effective misalinement of 0.40° was assumed, which includes the effect of center of gravity offset as well as nozzle misalinement. ... This number is representative of gimbaled nozzle systems; however, the actual value of misalinement will be a function of the particular nozzle and gimbal design."
- **AS-510 표 10-2 "Liftoff Misalignment Summary"** — p.10-7 (pdf 171), **직접 읽음**.

  | 항목 | PREDICTED 3σ RANGE (deg) | 실측 LAUNCH (deg) |
  |---|---|---|
  | Outboard Engine Misalignment | ±0.34 (pitch, yaw, roll) | −0.03 / 0.07 / 0.07 |
  | Center Engine Misalignment | ±0.34 (pitch, yaw) | 0.23 / 0.0 |
  | Vehicle Stacking & Pad Misalignment | ±0.29 (pitch, yaw), 0.0 (roll) | – |

- **S-II** — AS-510 p.10-7 (pdf 171), **직접 읽음**: "Based on static firing tests, the effective thrust misalignments were 0.0, -0.1, and 0.14 degree for the pitch, yaw and roll axes, respectively."
- **S-IB/S-IVB 분리 공차** — MSFC-MAN-206 p.2-13 (pdf 33), **직접 읽음(확대 렌더링)**: "retro rocket thrust variation (±13.28%), retro rocket thrust misalignment (±0.50°), and S-IB lateral CG deviation (±1.1 in.)"
- **추력 중심 오프셋은 구동기 하중의 큰 항목이다** — Stepp 슬라이드 2, **직접 읽음(텍스트층)**: "Radial thrust vector offset (typically relatively LARGE contribution)"

### 8.4 단 분리 외란, 점화 지연, 그 사이 자세 제어
요점: 실측 분리 각속도는 0.5°/s(Atlas–Centaur)부터 3.1°/s(Atlas 부스터 투하)까지다. 고장 사례 포락선은 4.4°/s(S-IB/S-IVB)다. 분리부터 다음 단 점화까지는 1.6–4.5 s(Saturn)에서 9.6 s(Atlas–Centaur)이다. 이 동안 Saturn은 엔진을 중립에 묶고 명령을 고정한다.

- **Atlas–Centaur 분리와 부스터 투하** — TM X-1989 p.13–14 (pdf 17–18), **직접 읽음(텍스트층)**: "The transients during separation were small, and the maximum angular rate imparted to the vehicle did not exceed 0.5 degree per second." 부스터 투하: "Staging transients were small, and the maximum vehicle angular rate in pitch, yaw, or roll did not exceed 3.11 degrees per second."
- **Atlas–Centaur 시각** — TM X-1989 p.13–14, p.134 (pdf 138), **직접 읽음(텍스트층)**: 서스테이너 정지 T+234.5 s, 분리 명령 T+236.4 s, Centaur 주 엔진 점화 T+246.0 s. "Vehicle control was maintained during the period between sustainer engine cutoff and main engine start by gimbaling the main engines as they were discharging boost pump turbine exhaust and chilldown flow."
- **Saturn V 사건 표 (그림 2-1)** — SA-503 매뉴얼 p.2-3 (pdf 26), **직접 읽음** (같은 그림의 이륙 직후 사건 시각은 5.1절):

  | 사건 | 시각 |
  |---|---|
  | S-IC 바깥 엔진 정지 | T₃+0.0 |
  | S-II 얼리지 점화 | T₃+0.5 |
  | 분리 신호 | T₃+0.7 |
  | "S-IC/S-II First Plane Separation Complete" | T₃+0.8 |
  | S-II 점화 | T₃+2.4 |
  | S-II 90% 추력 | T₃+4.4 |
  | S-II 정지 | T₄+0.0 |
  | "S-II/S-IVB Separation Complete" | T₄+0.9 |
  | S-IVB 점화 | T₄+4.0 |
  | S-IVB 90% 추력 | T₄+6.5 |

- SA-503 p.2-1 (pdf 24), **직접 읽음(텍스트층)**: "An interval of 6.5 seconds elapses between S-II cutoff and the time the S-IVB J-2 engine attains 90% operating thrust level (mainstage). During this coast period, the S-IVB ullage rockets are fired to seat the stage propellant, the S-II/S-IVB separation occurs, and retrorockets back the S-II stage away"
- **S-IVB 엔진 중립** — SA-503 p.6-18 (pdf 133), **직접 읽음(텍스트층)**: "During the boost and separation phase, the J-2 engine is commanded to the null position to prevent damage by shifting. The engine is also nulled before engine restart to minimize the possibility of contact between the engine bell and the interstage at S-II/S-IVB separation, and to minimize inertial effects at ignition."
- **AS-510** — p.10-5, p.10-7 (pdf 169, 171), **직접 읽음**: "Between S-IC OECO and initiation of IGM Phase I, commands were held constant. ... Steady state attitudes were achieved within 10 seconds from S-IC/S-II separation." "The maximum values of yaw and roll control parameters occurred in response to S-IC/S-II separation conditions." (S-II 구간 최대 각속도: 롤 1.4°/s, 피치 −1.1°/s, 표 10-3)
- **Saturn IB** — MSFC-MAN-206 p.2-13 (pdf 33), **직접 읽음**: "the S-IVB stage is without effective J-2 control thrust for approximately 4.5 sec after physical separation from the S-IB stage. It is during this time interval that S-IVB stage dynamic transients can become excessively large." "These post-separation transients may cause the J-2 engine to hardover against the 7-degree gimbal limit. However, vehicle response is such that the J-2 engine hardover exists for only a few seconds (in the worst case) and S-IVB control is maintained throughout flight."
- MSFC-MAN-206 p.2-14 (pdf 34), **직접 읽음(텍스트층)**: "the envelope of the peaks of these pitch attitude rates was 4.36 deg/sec for engine no. 5 failure at liftoff. It can be seen that the 10 deg/sec EDS abort limit ... for post separation controllability is not violated" "failure of engine no. 5 at liftoff causes the J-2 to be on the 7-degree gimbal limit for 2.4 sec."
- **분리 시점 허용치** — TN D-4662 p.10 (pdf 13), **직접 읽음**: "Reasonable limits on attitude and attitude rate errors are about 3° and 2° per second, respectively. With these limits, the attitude (approximately equal to angle of attack) at second stage startup will not exceed 10° for a three second delay from separation to upper stage startup."
- **비행 중단(EDS) 각속도 기준** — **직접 읽음(텍스트층)**.
  - Saturn IB: "Pitch and Yaw 5 ± 0.5 deg/sec Liftoff to S-IB cutoff(J-2 ignition); 10 ± 0.5 deg/sec J-2 ignition to J-2 cutoff; Roll 20 ± 0.5 deg/sec" — MSFC-MAN-206 Section III (pdf 47).
  - Saturn V: "LV rates exceed 4 degrees per second in pitch or yaw or 20 degrees per second in roll." — SA-503 p.3-6 (pdf 47). (5절 근거 노트는 같은 문장을 SA-503 Flight Manual 원문 p.3-5/3-6, PDF p.47로 적는다.)
- **(유도) 분리부터 점화까지.** 분리 완료 → 점화(시동 밸브 열림): Saturn V 1/2단 1.6 s, 2/3단 3.1 s. 분리 완료 → 90% 추력: 3.6 s, 5.6 s. Atlas–Centaur 분리 명령 → 점화 9.6 s.
- (노트의 해석) Saturn 방식(그 사이 명령 고정, 엔진 중립, 롤은 S-IVB APS)과 Centaur 방식(배기 유동을 내는 엔진을 짐벌)이 다르다.
- Saturn V의 tilt-arrest(분리 전 피치 자세 고정)는 5.5절.

### 8.5 단일 엔진 단의 롤 제어와 관성 비행 자세 제어
요점: 단일 엔진 단은 별도의 소형 추력기로 롤을 제어한다. S-IVB는 667 N 엔진 6개, Centaur는 15–27 N H₂O₂ 엔진을 쓴다. Atlas 서스테이너는 짐벌 버니어 엔진(2,980 N)을 쓴다. 불감대 ±1°, 각속도 문턱 0.2°/s 같은 값이 문서에 있다. 크기를 정하는 공식은 찾지 못했다.

- SA-503 p.7-13 (pdf 162 부근), **직접 읽음(텍스트층)**: "Since the S-IVB stage has only one engine, an auxiliary propulsion system (APS) is used for roll control during powered flight. The APS provides complete attitude control during coast flight of the S-IVB/IU/spacecraft."
- SA-503 p.6-22 (pdf 137), **직접 읽음(텍스트층)**: "Two of the three 150-pound thrust engines in each module control roll and yaw, while one controls pitch. The 70-pound thrust engine in each module is used to settle the propellants ... The minimum engine firing pulse duration is approximately 70 milliseconds. ... The attitude deviation dead band for roll, pitch, and yaw is ±1 degree." "The attitude engine control signal is composed of an attitude error signal and a vehicle turning rate signal."
- **APS 표** — MSFC-MAN-206 p.5-5 (pdf 125), **직접 읽음(확대 렌더링)**: "NUMBER OF ENGINES 6 (3 PER MODULE) / THRUST (PER ENGINE) 150 LBf VACUUM / PROPELLANTS HYPERGOLIC (MMH AND N₂O₄) / PROPELLANT LOAD 62 LBm PER MODULE / LOCATION AFT SKIRT AT FIN POSITIONS I AND III"
- **Saturn 제어 계산기** — TN D-5869 p.31, p.34 (pdf 39, 42), **직접 읽음(텍스트층)**: "During coasting periods, the torques needed for attitude control are supplied by an auxiliary propulsion system composed of six small hypergolic rocket engines ... The nonlinear switching characteristics consist of a first order lag circuit in a negative feedback loop around an electronic relay which has variable deadband and hysteresis." "For the first and second stages, roll torques are initiated by simultaneous commands to the pitch and yaw servos. Roll torques are produced from the auxiliary propulsion system during the third stage of flight."
- **Atlas** — TM X-1989 p.3–4 (pdf 7–8 부근, III장), **직접 읽음(텍스트층)**: "the sustainer engine is gimbaled for pitch and yaw control, while the vernier engines are gimbaled for roll control only." 버니어 "a thrust at sea level of 2980 newtons (670 lbf) each".
- **Centaur** — TM X-1989 p.33 (pdf 37), **직접 읽음(텍스트층)**: "Four 222.4-newton- (50-lbf-) thrust engines and four 13.3-newton- (3-lbf-) thrust engines are used primarily for propellant settling and retention and for retromaneuver. Two clusters, each of which consists of two 15.6-newton- (3.5-lbf-) thrust engines and one 26.7-newton- (6-lbf-) thrust engine, are used for attitude control"
- **문턱과 허용 각속도** — TM X-1989 p.14 (pdf 18), **직접 읽음(텍스트층)**: "quickly damped to rates less than the control threshold of 0.2 degree per second." "These rates are well within the maximum allowable rate of 1 degree per second for the Centaur at the time of spacecraft separation."
- **외란 토크 실측** — TM X-1989 p.135 (pdf 139), **직접 읽음**: "A peak disturbance torque of approximately 289 newton-meters (2560 in.-lbf) was calculated from yaw rate gyro data. The disturbing torque exceeded the control torque for about 3 seconds. The maximum angular rate due to this disturbance was approximately 0.58 degree per second." p.34 (pdf 38), **직접 읽음(텍스트층)**: "a large disturbing torque on the vehicle exceeded the control capability of the S-engines. ... the 222.4-newton- (50-lbf-) thrust engine fired to maintain vehicle control. The disturbing torque was caused by venting of the liquid-hydrogen tank."
- **롤 외란 실측** — TM X-1989 p.14, p.135, **직접 읽음**: 페어링 투하 때 "a slight roll disturbance of 1.76 degrees per second; but this disturbance was damped out within 2 seconds", 태양 전지판 전개 때 "a roll rate of 1.69 degrees per second".
- **(유도) S-IVB 롤 토크의 크기.** 롤 엔진 한 쌍 2 × 667 N에 팔 길이를 단 반지름(21.7 ft/2 = 3.31 m)으로 가정하면 약 4.4 kN·m다. 실제 팔 길이는 문서에서 확인하지 못했으므로 이 값은 가정이 들어간 추정이다.
- **(유도) 크기 근거.** 문서에 보이는 요인은 (a) 외란 토크(배기 289 N·m가 소형 엔진을 넘었다), (b) 불감대와 최소 펄스(±1°, 70 ms), (c) 허용 각속도(1°/s, 문턱 0.2°/s)이다.

### 8.6 각속도 한계는 요구보다 넉넉하고, 지속 포화 금지 문장은 없다
요점: 요구 짐벌 각속도는 1–2°/s 수준이다(Lewis). 하드웨어 각속도는 5–15°/s다. 지속 포화를 금지하는 문장은 찾지 못했다. Saturn IB는 분리 뒤 2.4 s 멈춤 접촉을 받아들였다.

- 요구 각속도(TM X-1906 표 II): 최대 동압 0.62–2.0°/s, 기울이기 1.0–1.7°/s. 설계값은 두 구간 중 큰 값이다 (8.2절).
- 하드웨어 각속도: S-IC 5°/s, S-II·S-IVB 8°/s, S-IB 15°/s, Ares I 상단 5°/s (8.1절).
- 짐벌 범위·각속도는 "GN&C dispersions"가 정한다(Stepp, 8.1절).
- **포화 허용 사례** — MSFC-MAN-206 p.2-13–2-14 (pdf 33–34), **직접 읽음**: "the J-2 engine hardover exists for only a few seconds (in the worst case) and S-IVB control is maintained", "on the 7-degree gimbal limit for 2.4 sec." (전문은 8.4절.)
- **TN D-4662 꼬리 감소 사례** — p.9, p.25 (pdf 12, 28), **직접 읽음**: 짐벌 능력이 트림 요구보다 작을 때 "The vehicle will then be trimmed until the TVD capability is exceeded." 그 결과 자세·각속도 오차를 표 III에 냈다(능력 0.5–1.5°에서 1.2–10.2°, 0.9–3.5°/s).
- **(유도) 배수.** 하드웨어 각속도 / 요구 각속도 ≈ 5/1.3 = 3.8(기준 비행체) ~ 8/2.0 = 4. 각 한계 / 요구 각 ≈ 5/1.7 = 3, 7/2.7 = 2.6이다. 실제 하드웨어는 각보다 각속도에 더 큰 배수를 두었다.

### 8.7 우리 모델에 대한 의미
아래는 모두 근거 노트의 **유도**다. 우리 1차 값: 짐벌 각 A 2.6°, B 4.9°; 짐벌 각속도 A 12.5°/s, B 18.9°/s; 구동기 1차 τ 0.07 s; 비정렬 0.25°; 분리 각속도 2°/s; 분리→점화 2 s. (7.8절은 D3 구동기를 τ_a = 0.073 s로 적는다.)

| 항목 | 우리 값 | 실제/문서 값 | 판단 |
|---|---|---|---|
| 짐벌 각 | A 2.6°, B 4.9° | 하드웨어 ±3–8°; 요구량 예 1.4–3.4° | 범위 안. A는 소형 액체 단(±3°)보다 조금 작고, B는 S-IC ±5°와 같다 |
| 짐벌 각속도 | A 12.5°/s, B 18.9°/s | 하드웨어 5–15°/s; 요구 0.6–2.0°/s | 큼. B는 읽은 모든 액체 엔진보다 크다 |
| 구동기 | 1차 τ 0.07 s | Saturn 2차, 1 Hz 위상 11–18°; 요구 ≤25° @1 Hz (τ ≈ 0.074 s 상당) | 요구 경계. 실제 하드웨어보다 느리다 |
| 비정렬 | 0.25° | 3σ 0.25°(Lewis), 실효 0.40°, F-1 ±0.34°/엔진 | 3σ 수준. 실효(무게중심 포함)로는 작은 편 |
| 분리 각속도 | 2°/s (피치·요, 롤) | 실측 0.5–3.1°/s; 허용 2°/s; 고장 포락선 4.36°/s | 범위 안 |
| 분리→점화 | 2 s | 1.6–4.5 s (Saturn), 9.6 s (Atlas–Centaur) | 짧은 쪽 |
| 여유 규칙 | 통과 최소값 × 1.5 | 바람 트림 + RSS(3σ); 능력/사용 ≈ 2 (Atlas) | 같은 규칙 없음 |

- **짐벌 각.** 2.6°(A), 4.9°(B)는 실제 범위 ±3–8° 안에 든다(A는 Centaur·Atlas 서스테이너 ±3°보다 조금 작다). 소형 비행체(로켓 A 규모)에 맞는 짐벌 값은 Centaur(엔진당 약 67 kN, ±3°)와 Atlas 서스테이너(258 kN, ±3°)가 가장 가깝다. A의 1단(286 kN)은 Atlas 서스테이너와 추력 규모가 비슷하다.
- **짐벌 각속도.** 12.5°/s와 18.9°/s는 실제 5–8°/s보다 크다. B는 읽은 모든 액체 엔진 값을 넘는다(최대 S-IB 15°/s). 실제 하드웨어는 요구 각속도의 약 4배를 두었는데(8.6절), 우리 결과는 반대로 각속도 요구(12.5–18.9°/s, ×1.5 포함)가 실제 하드웨어보다 크다. 원인 후보는 이렇다. (a) 구동기 시정수와 함께 정한 높은 폐루프 대역폭, (b) 분리 각속도 2°/s를 짐벌이 바로 받아야 하는 사례(실제 Saturn은 명령 고정·엔진 중립·APS), (c) 20 m/s 돌풍을 3 s 1−cos로 넣어 바람 전단이 실제 설계 바람(7.6 m/s 돌풍 가산)보다 급하다. 셋 다 우리 모델 안에서 확인해야 할 가설이다.
- **구동기.** 우리 τ = 0.07 s는 1 Hz에서 23.7°, 대역폭 2.3 Hz다. SP-8090 요구(τ ≈ 0.074 s 상당)의 경계에는 들지만 실제 Saturn 구동기(1 Hz 위상 11–18°)보다 느리다. 이 값이 "통과하는 최대 τ ÷ 1.5"에서 나왔다면, 우리 설계는 실제 하드웨어보다 느린 구동기도 견딘다는 뜻이다.
- **편향 산정 방식.** 우리 돌풍(20 m/s 1−cos)은 Lewis 방식에서는 "정상 바람 트림"과 "돌풍 3σ" 둘로 나뉜다. 우리 비정렬 0.25°는 RSS의 한 성분에 해당한다. Lewis 방식으로 계산하려면 각 외란을 따로 넣어 짐벌 요구량을 얻고, 바람 항 + RSS(나머지)로 합친 뒤 하드웨어 한계를 정하면 된다. 지금처럼 모든 외란을 같은 비행에 동시에 넣는 방식은 각 성분을 단순 합하는 것과 비슷하다. 그래서 RSS보다 보수적이다.
- **여유 규칙.** "통과하는 최소값 × 1.5"와 같은 곱셈 여유는 읽은 문서에서 찾지 못했다. 가장 가까운 근거는 (a) 3σ 성분을 RSS로 합한 "요구량"과 (b) 하드웨어 능력이 실제 사용량의 약 2배라는 실측이다(Atlas 최대 동압 사용률 48% → 약 2배, Saturn V 실비행 0.5–1.0° 대 ±5–7°).
- **비정렬.** 우리 0.25°는 Lewis 표의 3σ와 같고, Saturn F-1 엔진당 3σ(0.34°)보다 작다. 무게중심 오프셋까지 포함한 실효값(0.40°)과 비교하면 작은 쪽이다. 실효값으로 시험하려면 0.25–0.40°의 범위를 제안할 수 있다.
- **무게중심 오프셋.** 28 mm를 각으로 바꾸면 θ ≈ e/l_p이다. A(l_p 수 m)에서는 0.3–0.5°의 실효 비정렬에 해당한다. l_p는 우리 모델 값을 넣어 다시 계산해야 한다.
- **분리 각속도.** 우리 2°/s는 실측(0.5–3.1°/s) 안에 있고, TN D-4662의 허용 상한과 같다. 고장 사례까지 덮으려면 4–5°/s를 상한 감도로 쓸 수 있다(S-IB 포락선 4.36°/s).
- **분리→점화.** 우리 가정 2 s는 Saturn V 1/2단과 비슷하고 다른 사례보다 짧다. 2–5 s 범위로 감도를 보는 것이 실제에 가깝다. 우리 "2 s 동안 분사기 3축"은 S-IVB APS 방식에 가깝다.
- **롤.** 롤 외란 1.7–1.8°/s(페어링 투하, 전지판 전개)는 우리 롤 크기 사례 2°/s와 비슷하다. "최소 통과 토크 × 1.5"와 같은 규칙은 찾지 못했다.

---

## 미해결 문제 (Open issues)

1. **무차원화 불일치 주의.** Sacks와 TN D-859는 q̂ = q·l_r/V (2 없음). 많은 6DOF 코드와 DATCOM 계열은 q·D/(2V). 코드에 넣을 때 2배 차이를 반드시 확인한다.
2. **C_mq와 C_mα̇의 분리.** 풍동/진동 데이터(TN D-859)는 합 C_mq + C_mα̇만 준다. 세장체 이론에서 α̇ 항은 부가질량 힘 ρS·∂w/∂t이다. 6DOF에서 α̇(=ẇ/V)를 쓰면 가속도 의존(대수 루프)이 생긴다. 선택지: (a) 합을 q에 곱해 쓰기 (흔한 관행, 비행경로가 거의 안 꺾이면 α̇ ≈ q), (b) α̇를 이전 스텝 값으로 쓰기, (c) 부가질량을 질량 행렬로 옮기기. 결정 필요.
3. **초음속에서 세장체 감쇠의 과소평가.** TN D-859: M ≥ 1.6에서 측정 감쇠가 세장체보다 40–120% 크다. Bond & Packard의 선형화 세장체 이론(마하수 의존)이 경향을 더 잘 따른다. M = 2.4 이상(우리는 최대 M 25)에서의 데이터는 찾지 못했다. 고마하에서는 뉴턴 이론(예: Mayo & Ried, NASA TN D-1085 — 제목만 확인, 읽지 않음)이 대안일 수 있다.
4. **아음속(M 0.5–1.0) 무핀 오자이브-원통 감쇠 데이터를 NTRS에서 찾지 못했다.** Tobak & Lessing (1961) 그림 11은 Ames 아음속 회전체 데이터지만 눈금과 형상이 없다. AEDC/BRL 데이터(예: Uselton & Uselton)는 DTIC에 있고 NTRS에는 없다 — 미확인.
5. **점성 횡류 + 회전의 직접 출처 없음.** 섹션 2.3의 C_mq,visc 식은 내 유도다. NTRS에서 이 식을 쓰고 실험과 비교한 문서를 찾지 못했다. α = 0 진동 데이터로는 검증할 수 없다 (선형 항이 0). 평균 받음각이 있는 진동 데이터가 필요하다.
6. **천음속 비감쇠.** Bartels (2011)와 Ericsson & Reding (1965): 천음속/박리 영역에서 준정상 모델은 감쇠를 과대평가할 수 있다. 우리 모델의 M ≈ 0.8–1.2 구간 불확도를 크게 잡아야 한다.
7. **TN D-859 실험 조건 미기재.** 진폭, Re, 천이, 지지 간섭(sting)이 보고서에 없다. 실험 원 보고서도 인용되지 않았다. 검증 허용오차를 넉넉히 (예: ±10–15%) 잡을 것.
8. **Sacks Table I의 인쇄 품질.** p.56 (pdf 58) 스캔이 비어 있다. C_Lα̇의 부호 인쇄가 흐릿하다 (p.27의 관계식으로 +로 판정). C_mq, C_mα̇, C_mq̇는 p.57에서 선명하게 읽었다.
9. **jet damping 세부.** (a) 노즐 출구 유한 반지름 항 ṁR_e²/4 (피치), ṁR_e²/2 (롤)은 리드 식에 없다 (Eke 4.10–4.13). 피치에는 무시 가능, 롤 감쇠를 모델링하려면 필요. (b) "내부 상대유동 무시"라는 문구를 "축대칭·정상 내부유동, whirl 무시, 점 노즐"로 고칠 것: İω와 ṁl_e² 항 자체가 내부 유동의 코리올리 모멘트다 (Eke 식 3.18). (c) 병진식의 코리올리 힘 −2ṁ ω×r_e (Eke 3.8–3.9)를 넣을지는 병진식에서 a°를 어떻게 정의하는지에 달려 있다 — 별도 검토 필요.
10. **İ의 계산.** İ는 CM 기준, 기체축 성분의 시간미분이어야 한다 (Eke의 ᴿdĨ/dt). CM 이동에 따른 평행축 변화가 들어간다. 질량 특성 테이블을 미분할 때 기준점을 확인할 것.

### 제어 설계 근거 조사 (5–8절)에서 찾지 못한 것

5절 (대기 구간 명령과 바람 처리):

11. **Hoelker TN D-555 (1961) 원문.** NTRS 검색(제목, 번호, 저자)에서 찾지 못했다. drift-minimum과 load-minimum의 정의는 Greensite CR-826(참고문헌 4 = TN D-555, PDF p.100)과 TN D-5869를 통해서만 확인했다. "네 가지 원리" 중 나머지 두 개의 원 정의는 확인하지 못했다.
12. **Titan, Scout의 대기 구간 명령 문서.** 찾지 못했다(NTRS 검색 시간 부족).
13. **Titan, Atlas/Centaur, Scout의 제어 센서 구성 원문.** 읽지 못했다. Atlas/Centaur 원문은 SP-8035의 참고문헌 표시만 보았다(5.1절).
14. **Saturn IB 하중 경감 비행 시험 원 보고서.** 찾지 못했다. Orr 2022의 요약만 읽었다(5.2절).
15. **SLS·Ares I의 qα 한계 수치와 자세 오차 요구 수치.** 읽은 문서에 없었다. Ares I는 "attitude pointing specifications ... vary during the entire flight time"라고만 쓴다(M10-0788 원문 p.11 / PDF p.11).
16. **Saturn V qα 설계 한계 수치.** 찾지 못했다(Flight Manual 그림 2-27은 읽지 않음).
17. **Saturn V 틸트 프로그램의 식(시간 다항식 계수)과 피치율 값.** 이번에 읽은 쪽에서 찾지 못했다.
18. **Saturn V 피치 틸트 명령의 최대 각속도나 율 제한 수치, Saturn IGM 율 제한 수치.** 찾지 못했다.
19. **법칙별 자세 오차·짐벌의 실측 비교표(같은 기체, 같은 바람).** CR-61375의 굽힘 모멘트·drift 외에는 찾지 못했다.
20. **Atlas, Titan의 돌풍 해석 원문(SP-8035 참고문헌).** 읽지 않았다.

6절 (설계 바람과 돌풍 기준):

21. **NASA-HDBK-1001(2000) 원문.** NTRS 20040161483은 PDF가 없다.
22. **SP-8035 및 상승 풍하중 SP 모노그래프.** 6절의 근거 노트는 NTRS 검색 결과가 없다고 적었다. 5절의 근거 노트는 SP-8035를 NTRS 19700027637에서 받아 읽었다(6.2절). 두 노트의 기록이 다르다.
23. **TM-2008-215633 이전 판 본문.** 1973(TM X-64757), 1977(TM-78118), 1982(TM-82473)판 본문은 열지 않았다. 판별 변화는 2008판의 기원 설명과 1993→2008 비교로만 확인했다.
24. **99 % 이외 백분위(50/75/90/95 %)의 시어 포락선.** 두 판 모두에서 찾지 못했다.
25. **돌풍 적용 고도 상한.** 읽은 쪽에 없다.
26. **2008판 2.3.9의 벡터 바람·벡터 시어 모델(Shuttle용).** 수치를 뽑지 않았다.
27. **합성 프로파일 검증에 쓰는 측정 프로파일의 개수와 선정.** 2.3.11에 있다고 하나 읽지 않았다.
28. **돌풍 두께를 고도로 읽을지 경로 길이로 읽을지.** 명시한 문장을 찾지 못했다(2.4.5.4만 있음, 6.8절).
29. **바람 방향 변화 포락선(2.4.3.2).** 수치를 뽑지 않았다.
30. **"가장 나쁜 방향" 규칙.** 명시한 문장을 찾지 못했다(6.5절).
31. **제어 설계에 이산 돌풍과 스펙트럼 중 어느 쪽을 권하는지.** 문장을 찾지 못했다.

7절 (제어계 설계 기준과 안정 여유):

32. **지연 여유(s) 요구값.** 7절에서 읽은 문서(AAS 14-038, M11-0523, M10-0788, TM X-53036, TN D-5869, CR-826, SP-8036) 어디에도 없다.
33. **Saturn·Shuttle의 강체 루프 이득/위상 여유 요구값(굽힘 모드가 아닌 것).** 찾지 못했다. Shuttle 상승 비행 제어 설계 문서는 NTRS 검색에서 PDF가 있는 것을 찾지 못했다(19800053271, 19760045906은 PDF 없음).
34. **제어 주파수와 발산 속도(√C1)의 비, 또는 구동기 대역과 제어 주파수의 비에 대한 명시 규칙.** Greensite 식 58(1/K_R < K_c)이 유일한 정량 조건이었다. "구동기 대역은 제어 주파수의 N배 이상"이라는 규칙도 없다.
35. **소형(직경 1–3 m) 액체 로켓의 제어 주파수 사례.** 찾지 못했다.
36. **Saturn·Ares I의 적분 극 위치나 적분 이득 크기.** TN D-4786의 p = 0.3 rad/s(ω_n의 0.3배)만 찾았다.
37. **동압 측정에 따른 실시간 이득 조정 사례.** 찾지 못했다(7.4절).
38. **구동기 시정수 여유 규칙(우리의 "최대 통과값 ÷ 1.5" 같은 것)과 짐벌 각속도 요구값을 정하는 방법.** 찾지 못했다.
39. **시간 영역 수치 요구.** 자세 오차 ≤ 1°, 분리 뒤 ≤ 3°/3 s, 최대 동압 α ≤ 5°, 포화 ≤ 1 s에 해당하는 NASA 요구값이 없다. 우리 기준과 비교할 원문 수치가 없다.

8절 (짐벌·구동기·외란의 실제값):

40. **Shuttle SSME·SRB, SLS RS-25, Titan, Delta, Scout의 짐벌 각·각속도 수치.** 읽은 문서에서 찾지 못했다. SLS 코어 TVC 개요(AAS 23-152)와 과제 슬라이드는 열어 보았지만 각과 각속도 숫자가 없었다. TM-82439(SRB TVC 시험)에는 시험 명령 각속도(1–5.75°/s)만 있고 설계 한계는 없다.
41. **Atlas·Centaur 구동기 각속도 한계.** AC-16 보고서에 없다. S-IB 자료 요약표의 각가속도 값은 해상도가 낮아 확인하지 못했다.
42. **SP-8114(고체 TVC).** 스캔본이고 텍스트층이 없다. 목차와 1–7쪽을 렌더링해 보니 가요 조인트와 LITVC 하드웨어 설계가 중심이었다. 표 I(기술 현황)은 해상도가 낮아 숫자를 읽지 않았다.
43. **액체 TVC 편향 산정만 다루는 NASA SP-8000 계열 모노그래프.** 찾지 못했다. NTRS 검색에 나온 SP-8114(고체)와 SP-8090(구동기 하드웨어)만 받았다. 편향 산정 표는 두 문서 모두 제공하지 않는다. Lewis TN D-4662와 TM X-1906은 고체 1단 비행체(260-in 고체 + S-IVB)에 대한 연구다. 다만 상단은 액체 S-IVB이고, 산정 방식은 일반적이다.
44. **액체 엔진 비정렬의 "typical(1σ)" 값.** 따로 찾지 못했다. 문서는 3σ 범위와 한 번의 실측값만 준다.
45. **액체 단의 무게중심 오프셋 3σ(mm).** 직접 준 NASA 표는 찾지 못했다(S-IB ±1.1 in만 있음).
46. **분리 각속도의 "통계적 3σ" 값(예: 설계 사양의 tip-off 3σ).** 명시한 NASA 문서는 찾지 못했다. 8.4절 값은 실측 최대값과 고장 해석 포락선이다.
47. **단 분리 설계기준 모노그래프(SP-8000 계열).** NTRS 검색에서 찾지 못했다.
48. **S-IVB APS 모듈의 팔 길이, 롤 토크 요구값, 자세 기동 각속도 요구.** 찾지 못했다.
49. **Scout와 소형 액체 상단의 반작용 제어 자료.** 읽지 못했다(Scout CR-132560, TN D-1240은 검색에만 나옴).
50. **"지속 짐벌 포화 금지" 또는 "포화 시간 ≤ N s" 요구.** 명시한 NASA 문서는 찾지 못했다. 우리 기준(포화 1 s 이하)은 문서 근거가 없는 [가정]이다.
51. **각속도 한계를 요구 대비 몇 배로 두는지.** 규정한 문서는 찾지 못했다.

---

## 파일 목록 (pdf/)
- `sacks_tn3283.pdf` — NACA TN 3283 (NTRS 19930083872)
- `eke_cr1998-208246.pdf` — NASA/CR-1998-208246 (NTRS 19980210404)
- `meirovitch_cr1528.pdf` — NASA CR-1528 (NTRS 19700010018)
- `buglia_trr110.pdf` — NASA TR R-110 (NTRS 19980228448)
- `bond_tnd859.pdf` — NASA TN D-859 (NTRS 20040006386)
- `ericsson_cr76912.pdf` — NASA CR-76912 (NTRS 19660023391)
- `bartels_2011_quasisteady.pdf` — AIAA 2011-1114 (NTRS 20110005488)
- `tobak_lessing_1961.pdf` — NTRS 20150018562
- 참고로 확인했으나 결론에 쓰지 않음: `barrowman_tm2001-209983.pdf`, `jorgensen_trr474.pdf`, `lessing_memo6-5-59a.pdf`, `schiff_trr421.pdf`, `near_cr1448.pdf`, `gd_cr944_exit_stability.pdf`, `price_cr95054.pdf`, `hoffman_tnd3440.pdf`, `ruo_cr124033.pdf`
- 렌더링 이미지와 텍스트 추출본은 `pdf/img/`, `pdf/*.txt`.

---

## 문서 목록 (5–8절)
5–8절의 PDF는 저장소에 두지 않았다. 아래 NTRS id로 https://ntrs.nasa.gov/citations/<id> 에서 다시 받을 수 있다.

| 문서 | 보고서 번호 | NTRS id | 쓴 절 |
|---|---|---|---|
| Haeussermann, "Description and Performance of the Saturn Launch Vehicle's Navigation, Guidance, and Control System" (1970) | NASA TN D-5869 | 19700023342 | 5.1, 5.2, 5.5, 7.1–7.5, 7.7, 8.1, 8.5 |
| Saturn V Flight Manual SA-503 | MSFC-MAN-503, NASA-TM-X-72151 | 19750063889 | 5.1, 5.2, 5.4, 5.5, 8.1, 8.4, 8.5 |
| Saturn V Flight Evaluation Report AS-503 | MPR-SAT-FE-69-1, NASA-TM-X-61651 | 19690015314 | 5.1, 5.2, 5.4 |
| Sharp, "Attitude Control Systems for Load Relief of Saturn-Class Launch Vehicles" | NASA CR-61375 | 19720011005 | 5.1, 5.3, 5.5, 5.6 |
| Minott, Peller, Cox, "Space Shuttle Digital Flight Control System" (1976) | – | 19760024058 | 5.1, 5.2, 5.5 |
| Harrington, "Space Shuttle Day-of-Launch Trajectory Design Operations" | JSC-CN-24725 | 20110003654 | 5.1, 5.4, 5.6 |
| Patha, Noess, Lines (Boeing), "Space Shuttle Atmospheric Ascent Flight Dynamics" (1972, 개념 단계) | – | 19720013232 | 5.3, 5.4, 5.6, 7.5, 7.6 |
| Jang, Hall 외, "Ares I Flight Control System Design" (2010) | M10-0788 | 20100035660 | 5.1, 5.2, 7.1 |
| "Space Launch System Ascent Flight Control Design" (2014). 저자 표기는 노트마다 다르다: 5절 Wall, Orr, VanZwieten / 7절 Orr, Wall, VanZwieten, Hall | AAS 14-038, M14-3168 | 20140008731 | 5.1, 5.2, 7.1, 7.3, 7.4 |
| Orr & Russell, "A Modern Load Relief Guidance Scheme for Space Launch Vehicles" (2022) | AAS 22-111 | 20220000587 | 5.1, 5.2, 5.3 |
| Greensite, "Analysis and Design of Space Vehicle Flight Control Systems, Vol. VII – Attitude Control During Launch" (1967) | NASA CR-826, GD/C-DDE66-028 | 19670024702 | 5.3, 5.6, 7.2–7.5, 7.7 |
| "Wind Loads During Ascent" (1970) | NASA SP-8035 | 19700027637 | 5.1, 5.4, 6.2 |
| "Terrestrial Environment (Climatic) Criteria Guidelines for Use in Aerospace Vehicle Development, 2008 Revision" | NASA/TM-2008-215633 (MSFC-1247) | 20090022159 | 6.1, 6.3–6.9 |
| 같은 제목, 1993 Revision (스캔본) | NASA-TM-4511 | 19940010351 | 6.1, 6.3, 6.4, 6.6 |
| Leahy, "Discrete Gust Model for Launch Vehicle Assessments" (AMS 2008) | – | 20080014847 | 6.1 |
| Jang, Alaniz, Hall, Bedrossian, Hall, Jackson, "Design of Launch Vehicle Flight Control Systems Using Ascent Vehicle Stability Analysis Tool" (2011) | M11-0523 | 20110015701 | 7.1, 7.3, 7.4, 7.6 |
| Garner, "Control Theory Handbook", MSFC (1964) | NASA TM X-53036 | 19650017697 | 7.1–7.4, 7.6, 7.7 |
| "Effects of Structural Flexibility on Launch Vehicle Control Systems" (1970) | NASA SP-8036 | 19700030458 | 7.1, 7.4, 7.5 |
| Sca…(OCR 불확실) L. L. & Teren, F., "Load Relief Autopilot Analysis to Minimize Launch Vehicle Peak Thrust Vector Deflection Requirements" (1968) | NASA TN D-4786 | 19680024284 | 7.2, 7.3, 7.5–7.7 |
| "Liquid Rocket Actuators and Operators" | NASA SP-8090 | 19740009672 | 8.1 |
| Teren 외 (Lewis), 고체 1단 비행체 TVC 요구 | NASA TN D-4662 | 19680019218 | 8.2–8.4, 8.6 |
| 260-in 고체 1단 TVC 요구 | NASA TM X-1906 | 19700003019 | 8.2, 8.3, 8.6 |
| Atlas-Centaur AC-16 flight performance evaluation | NASA TM X-1989 | 19700018041 | 8.1, 8.2, 8.4, 8.5 |
| Skylab Saturn 1B Flight Manual | MSFC-MAN-206, NASA-TM-X-70137 | 19740021163 | 8.1, 8.3, 8.4, 8.5, 8.6 |
| Saturn V Flight Evaluation Report AS-510 | MPR-SAT-FE-71-2, NASA-TM-X-69539 | 19730025086 | 8.1–8.4 |
| "ARES I Upper Stage Subsystems Design and Development" | IAC-11-D2.3.2 | 20110016430 | 8.1 |
| Stepp, "Considerations for TVC In-Flight Load Predictions", NASA MSFC ER63 (2024) | – | 20240010637 | 8.1, 8.3, 8.6 |
| "Overview of the SLS Core Stage TVC System Design" | AAS 23-152 | 20230001023 | 8.1 (수치 없음), 미해결 문제 |
| "SLS Core Stage TVC Systems Engineering Challenges" (슬라이드) | – | 20230001550 | 미해결 문제 (수치 없음) |
| "Solid Rocket Thrust Vector Control" (스캔본) | NASA SP-8114 | 19760010106 | 미해결 문제 (목차만 확인) |
| SRB TVC V-2 off-nominal testing | NASA TM-82439 | 19810022740 | 미해결 문제 (시험 명령값만) |
| NASA-HDBK-1001 (2000) | NASA-HDBK-1001 | 20040161483 (PDF 없음) | 미해결 문제 |
| Shuttle 상승 비행 제어 설계 문서 (제목은 노트에 없음) | – | 19800053271, 19760045906 (PDF 없음) | 미해결 문제 |

본문에 이름만 나오고 읽지 않은 문서: Hoelker, NASA TN D-555 (1961, NTRS에서 찾지 못함); White, M.E., "Surveyor Mission Launch Wind Constraints at AMR for Month of March" (1964, SP-8035 참고문헌 17); Borsody & Teren (TN D-4786의 ref. 2); Orr & Russell 2022의 참고문헌 9, 10; TM-2008-215633의 이전 판 TM X-64757, TM-78118, TM-82473; Scout CR-132560, TN D-1240.
