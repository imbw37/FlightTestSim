# D4 상승 유도 타당성 시제품 보고서 (3DOF, Python)

- 작성일: 2026-12-13
- 위치: `experiments/rocket/d4_guidance/prototype/` (진행자가 명세를 확정하기 전에 맡긴 간이 계산이다. 작업 폴더에서 만든 뒤 여기로 옮겼고, 옮기면서 `world.py`와 `spec_count_match.py`의 절대 경로만 상대 경로로 고쳤다. `results/old_pre_termhold/`는 옮기지 않았다.)
- 코드: `world.py`(지구·대기·기체), `peg.py`(UPFG형 PEG), `sim.py`(3DOF 비행), `opt.py`(1차원 탐색), `cases.py`(M1 세 경우), `design.py`(M4·M5·M7·M8이 함께 쓰는 열 경우의 θ_k와 방위각)
- 측정별 실행 파일: `selfcheck.py`, `selfcheck4.py`, `m1.py`, `m2.py`, `m2b.py`(피치오버의 다른 매개변수), `m3.py`, `m4.py`, `m5.py`, `m6.py`, `m6b.py`(경사각만 형식), `m7.py`, `m7b.py`(말단 호출 기록), `m8.py`, `m8b.py`(2차 연소 보충), `m9.py`, `spec_check.py`(명세 초안에 맞댄 보충 측정, `python3 spec_check.py 1 2 3 4`)
- 원자료: `results/*.csv`(표의 숫자는 모두 여기서 옮겼다), 실행 기록 `results/*_log.txt`. `results/old_pre_termhold/`는 말단 유지를 기본으로 켜기 전의 출력이다.
- 다시 만들기: `python3 design.py`, `python3 m1.py`를 먼저 돌린다(`results/design.json`, `results/nominal.json`을 만든다). 그다음 각 실행 파일을 `python3 <파일>`로 돌린다. 보고서는 `python3 build_report.py`가 `report_parts/*.md`를 이어 붙여 만든다.
- 궤적 1회 계산 시간은 0.05–0.15 s다(순수 Python, 코어 1개).
- 저장소는 읽기만 했다. 읽은 파일은 `REFERENCES.md`, `v7_A_curves.csv`, `v7_B_curves.csv`(모형의 입력)와 `SPEC.md` 초안(13절의 대조에만 썼고 모형의 입력이 아니다)이다.
- 차례: 0 가정과 의문점 · 핵심 결과 · 1 모형과 조정 상수 · 2 자가 점검 · 3 M1 · 4 M6 · 5 M7 · 6 M2 · 7 M4 · 8 M3 · 9 M5 · 10 M8 · 11 M9 · 12 빠진 것과 한계 · 13 명세 초안에 맞대어 본 것
