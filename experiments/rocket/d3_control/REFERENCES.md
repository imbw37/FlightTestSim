# D3 연구 노트: 피치/요 감쇠와 가변질량 회전 방정식

작성: 2026-12-08. 모든 PDF는 `pdf/` 폴더에 있다. 페이지 번호는 "보고서 쪽(p.)"과 "PDF 쪽(pdf)"를 함께 적는다.
라벨: **직접 읽음** = 원문 페이지를 이미지로 렌더링하여 직접 확인함. **2차 출처** = 다른 문헌의 인용/요약에 의존함.
**유도** = 원문 식을 내가 대수적으로 정리한 것(원문에는 그 형태로 없음).

### 요약
- (1) Sacks TN 3283: 회전체의 국소 하중은 N'(x) = ρV·∂(S w)/∂x + ρS·∂w/∂t, w = Vα + q(x − x_m). 끝이 원통이면 C_Nq = 2S_b(l−x_m)/(S_r l_r), C_mq = −(2/(S_r l_r²))[S_b(l−x_m)² − V(x_V−x_m)], C_mα̇ = −(2/(S_r l_r²))V(x_V−x_m), 합 = −2(S_b/S_r)((l−x_m)/l_r)². 무차원 각속도는 q·l_r/V (2 없음). q와 α̇를 분리한다.
- (2) Allen–Perkins 항을 국소 받음각으로 회전체에 적용한 NTRS 문서는 찾지 못했다. 같은 준정상 국소 받음각 구조는 Ericsson & Reding (NASA CR-76912)와 Bartels (AIAA 2011-1114)에 있다. 유도식: C_mq,visc = −(4ηC_dc|sin α|/(S_r l_r²))∫r(x−x_m)²dx.
- (3) 리드의 가변질량 회전식은 Eke (NASA/CR-1998-208246), Buglia 외 (NASA TR R-110), Meirovitch (NASA CR-1528)와 **일치**한다. İω + ṁl_e²ω는 내부 가스 유동의 코리올리 모멘트다 (Eke 3.18). 유일한 차이: 유한 출구면 항 ṁR_e²/4 (피치), ṁR_e²/2 (롤).
- (4) 검증 데이터: NASA TN D-859 (L/D = 10 포물선 노즈-원통, α = 0, M 1.1–2.4, b/l = 0.4–0.6), −(C_mq+C_mα̇) 측정값 20–90, 판독 ±1. M ≥ 1.6에서 세장체 이론보다 40–120% 크다.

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
