FlightTestSim (Windows)
=======================

지구에서 예시 로켓을 발사해 위성을 목표 궤도에 넣고, 그 위성의 궤도를 최대 20년 또는 재진입까지
계산해 3D로 다시 보여 주는 프로그램입니다. 로켓의 상승은 6자유도로 계산하고, 자동 유도가 엔진을
끄고 다시 켜는 순간까지 정합니다.

결과는 프로그램 안에서 앞뒤가 맞는지를 기준으로 확인한 값이며, 실제 로켓과 같은 정확도를 보증하지
않습니다(화면 위쪽 띠에도 적혀 있습니다). 계산 방법과 값은 저장소의 결정 문서
docs/decisions/0001 ~ 0007에 있습니다.


1. 실행 방법
------------

1) 내려받은 FlightTestSim-demo-windows.zip의 압축을 풉니다(마우스 오른쪽 단추 → 모두 압축 풀기).
   압축 파일 안에서 바로 실행하지 말고, 꼭 압축을 푼 다음 실행하십시오.
2) 압축을 푼 FlightTestSim-demo 폴더의 FlightTestSim.exe를 두 번 누릅니다.
   폴더 이름과 위치는 한글이 들어가도 괜찮습니다. 다만 data 폴더는 FlightTestSim.exe 옆에
   그대로 두어야 합니다.
3) 서명하지 않은 프로그램이라 "Windows의 PC 보호" (SmartScreen) 창이 뜰 수 있습니다.
   "추가 정보"를 누른 뒤 "실행"을 누르면 시작됩니다.

설치는 필요 없습니다. 지우려면 폴더를 지우면 됩니다.

이 Windows판은 자동 빌드 서버(CI)에서 빌드·시험하고, 소프트웨어 OpenGL(Mesa)로 한글 폴더에서
실제로 실행해 화면 6장을 찍고 결과 저장까지 확인했습니다. 실제 PC에서는 세 번 확인했습니다.
2026-12-15에 Windows 11 노트북(i5-1340P)에서 실행해 창, 한글, 결과 파일 저장을 확인했고(아래
"관성 비행 동안의 자세"를 고치기 전의 판), 2026-12-19에 고친 판을 Windows에서 실행해 관성 비행
동안의 자세와 받음각 표시를 확인했습니다. 같은 날 위성만 계산, 외란 선택, 설정 저장·불러오기를
넣은 판도 Windows에서 확인했고, 그래프 이미지 저장을 넣은 판도 확인했습니다.

그래픽 드라이버가 OpenGL 3.3을 제공하지 않으면(원격 데스크톱, 3D 가속이 없는 가상 머신 등)
"창을 열 수 없습니다" 알림이 뜨고 프로그램이 닫힙니다. 그래픽 드라이버를 최신으로 바꾸거나
컴퓨터 앞에서 직접 실행해 보십시오.

명령줄 실행(선택): FlightTestSim.exe --auto-demo <폴더> [--rocket A|B] [--mode launch|satellite]
[--days N] 은 기본 입력으로 계산하고 화면 6장과 결과를 저장한 뒤 끝냅니다(자동 빌드의 확인에
씁니다). 창 프로그램이라 명령 프롬프트가 끝나기를 기다리지 않으므로, 종료 코드를 보려면
start /wait FlightTestSim.exe --auto-demo 결과 다음에 echo %errorlevel% 을 실행하십시오.
0은 정상, 1은 실패, 2는 명령줄 오류, 3은 OpenGL 3.3이 없음입니다. 폴더 이름에 한글을 써도 됩니다.

폴더 구성
  FlightTestSim.exe                     프로그램
  data\gravity\EGM2008_120.gfc          지구 중력 계수
  data\fonts\NotoSansKR-Regular.otf     화면 글꼴(없으면 Windows의 맑은 고딕을 씀)
  data\fonts\OFL.txt                    글꼴 사용 허가(SIL Open Font License 1.1)
  README-demo.txt                       이 안내
  results\                              "결과 저장"을 누르면 생기는 폴더


2. 화면 3개
-----------

1) 설정 화면
   - 모드: "로켓 발사" 또는 "위성만 계산"(아래 따로 설명)
   - 로켓: 예시 로켓 A(소형 2단) 또는 B(중형 3단), 탑재 질량
   - 발사: 발사장 위도·경도, 날짜(월·일), 지방 태양시
   - 목표: 원궤도(고도) 또는 타원(근지점·원지점 고도), 경사각, 발사 방향(북쪽으로/남쪽으로)
   - 위성: 항력계수×면적÷질량, 복사압 계수×면적÷질량
   - 태양: F10.7 최저·최고, Ap, 태양 주기 시작 위치
   - 기간: 1년, 5년, 10년, 재진입까지(최대 20년)
   - 외란(선택, 기본 꺼짐): 추력 비정렬, 단 분리 때의 각속도, 돌풍(고전 모형 또는 1997 모형)
   기본값은 예시 로켓 A, 탑재 300 kg, 원궤도 500 km, 경사각 51.6°, 발사장 북위 35°, 기간 1년입니다.
   로켓 B를 고르면 탑재 질량만 5,000 kg(타원이면 1,500 kg)으로 바뀌고 나머지 값은 그대로입니다.

   목표 고도는 "궤도 고도"(지구 중심 거리에서 적도 반지름 6,378.137 km를 뺀 값)로 넣습니다.
   입력 범위는 200 ~ 40,000 km이고, 경사각은 발사장 위도 이상, 180° − 위도 이하여야 합니다.
   로켓이 그 목표에 갈 수 있는지는 입력에서 막지 않고 발사 전 계획이 판정합니다.

   발사 방향: 같은 경사각으로 가는 길은 북쪽으로 오르는 방향과 남쪽으로 내려가는 방향 두 가지입니다.
   기본은 북쪽입니다. 실제 발사 방위각은 결과 요약에 나옵니다.

   외란: 자세 제어를 시험하려고 넣는 흔들림입니다. 6자유도 비행에만 들어가고 발사 전 계획은
   모릅니다. 결정 0006에서 합격을 확인한 범위(비정렬 0.40° 이하, 분리 각속도 축마다 2°/s 이하,
   돌풍 바닥 고도 2~14 km, 고전 모형 두께 60~300 m, 1997 모형 반폭 150·300 m) 밖의 값은 막습니다.
   로켓을 바꾸면 돌풍 바닥 고도가 그 로켓에서 가장 나빴던 값(A 8 km, B 6 km)으로 바뀝니다.
   켠 외란은 결과 요약과 summary.csv의 "외란" 줄에 적힙니다.

   위성만 계산: 로켓 없이, 입력한 궤도에서 위성의 궤도만 계산합니다. 근지점·원지점 고도(적도
   반지름 기준, 근지점 120 km 이상), 경사각, 승교점 적경, 근지점 인수, 평균 근점 이각과 시작
   날짜·시각(그리니치 기준 지방 태양시)을 넣습니다. 명령줄 도구 fts_orbit의 "satellite_only"
   시나리오와 같은 계산이라 결과가 마지막 자리까지 같습니다. 재생은 궤도 장면에서 시작하고,
   결과 저장은 ascent.csv 없이 파일 4개입니다.

   설정 파일: 화면 아래 "설정 파일" 줄에서 이름을 적고 "저장"을 누르면 FlightTestSim.exe 옆의
   settings 폴더에 "이름.json"으로 모든 입력을 저장합니다. 목록에서 골라 "불러오기"를 누르면
   그 입력으로 바뀝니다. 계산을 시작할 수 없는 입력은 저장하지 않고, 그런 파일이나 손상된
   파일은 불러오지 않고 까닭을 보여 줍니다(화면의 입력은 그대로입니다).

   확인해 둔 예시 임무
     A: 원궤도 500 km, 경사각 51.6°, 탑재 300 kg (기본값)
     B: 원궤도 400 km, 경사각 51.6°, 탑재 5,000 kg
     B: 타원 250 × 35,786 km(정지 전이 궤도), 경사각 6°, 발사장 위도 5°, 탑재 1,500 kg

2) 계산 진행 화면
   계산은 세 단계입니다.
   - 발사 전 계획: 간단한 계산(질점)으로 상승을 12~18번쯤 미리 날려 발사 방향과 기울이기 각을
     정합니다.
   - 상승 계산: 6자유도 비행입니다. 자동 유도가 엔진 정지와 재점화를 정합니다.
   - 궤도 계산: 위성 분리부터 고른 기간의 끝 또는 재진입까지입니다.
   지난 시간과 남은 시간(최대)을 보여 줍니다. "취소"로 멈출 수 있고, 궤도 계산 도중에 멈추면
   그때까지의 결과로 재생할 수 있습니다.

3) 재생 화면
   계산 결과를 3D로 재생합니다. 카메라(로켓 따라가기, 발사장, 지구 전체), 배속, 지상 궤적을
   고를 수 있습니다. 오른쪽 칸에 비행·궤도 값, 투입 궤도와 목표, 사건 목록이 있고 아래쪽에
   그래프가 있습니다.
   - 관성 비행 동안의 자세: 원궤도 임무에서 첫 엔진 정지부터 재점화까지(낮은 궤도에서 45분쯤)
     로켓은 기수를 진행 방향(관성 속도 방향)에 두고 궤도를 따라 천천히 돕니다(약 0.07°/초).
     재점화 60초 전에 둘째 연소 방향으로 몇 도 돕니다. 실제 상단(Saturn V S-IVB, Centaur,
     Agena)이 주차 궤도에서 쓴 방식을 따른 것입니다(결정 0007 2.6절, 3.9절). 이전 판은 정지
     직후 둘째 연소 방향으로 170°쯤 돌아 뒤를 향한 채로 날았습니다. 궤도 결과는 사실상 같습니다
     (확인한 61회 비행에서 마지막 엔진 정지 순간의 반장축 차이가 1억분의 1 m 이하).
   - 받음각: 오른쪽 칸의 "받음각"은 페어링 분리(기본 설정에서 고도 112~114 km) 뒤에는 "—"로
     나오고, ascent.csv의 받음각 칸은 비어 있습니다. 받음각은 기수와, 지구와 함께 도는 대기에
     대한 속도 사이의 각입니다. 이 프로그램은 페어링 분리 뒤에는 공기 힘을 계산하지 않고, 대기
     밖에서는 이 값이 자세를 말해 주지 않습니다(이렇게 바꾸기 전에는, 높은 궤도로 올라가는 동안
     기수가 진행 방향을 향하는데도 150°까지 나왔습니다). 마하와 동압은 그대로 나옵니다.
   - "결과 요약": 목표에 도달했는지, 마지막 엔진 정지 순간의 궤도(반장축·이심률·경사각)와 목표의
     차이, 그 차이가 기준(반장축 1 km, 이심률 0.001, 경사각 0.01°) 안인지, 남은 추진제, 발사
     방위각과 기울이기 각, 계산 시간을 보여 줍니다.
   - "결과 저장": FlightTestSim.exe 옆의 results\result_날짜_시각 폴더에 CSV 파일 5개를 만듭니다
     (위성만 계산은 ascent.csv 없이 4개).
       summary.csv      입력값과 결과 요약
       events.csv       사건 목록
       ascent.csv       상승 기록(0.1초 간격)
       orbit.csv        궤도 계산의 순간 상태(600초 간격)
       orbit_daily.csv  하루 평균 궤도 값
       graphs_ascent.png  상승 그래프(고도·속도·동압), graphs_orbit.png  궤도 그래프(평균 고도·F10.7)
     그래프 그림은 저장할 때 그래프 창을 현재 시각 선 없이 한 번씩 다시 그려 찍은 것이라, 크기는 그때
     그래프 창의 크기입니다. 창을 최소화했거나 그래프 창이 너무 작으면 그림은 빼고 저장합니다.
     저장하는 동안 "저장하는 중입니다…"가 보입니다. orbit.csv는 계산 기간이 길수록 커집니다.
     20년 결과는 약 105만 줄, 약 140 MB이고 저장에 몇 초가 걸립니다. 엑셀은 1,048,576줄까지만
     읽으므로 긴 결과는 orbit_daily.csv(하루 한 줄)로 보십시오.

화면 오른쪽 위의 "정보" 단추를 누르면 고지를 볼 수 있습니다.


3. 걸리는 시간
--------------

개발용 컴퓨터(4코어 2.3 GHz 서버 CPU)에서 다른 계산 없이 한 번에 하나씩 잰 시간입니다. 같은
계산도 실행할 때마다 10% 안팎 달라집니다. 내 컴퓨터에서 걸린 시간은 결과 요약의 "계산 시간" 줄에
나옵니다.

  임무                                  상승 계산(계획 + 비행)   궤도 계산
  A 500 km·51.6°, 300 kg (기본값)       53초                     242초 (1,333일에 재진입)
  A 700 km·51.6°, 300 kg                52초 (*)                 1,193초, 약 20분 (20년 생존)
  B 400 km·51.6°, 5,000 kg              72초                     108초 (516일에 재진입)
  B 250 × 35,786 km·6°, 1,500 kg        70초                     497초 (20년 생존)

  (*) 궤도 계산 시간 전부와 A 700 km의 상승 계산 시간은 자세 제어 규칙을 고치기(결정 0006 개정)
      전의 프로그램으로 잰 값입니다. 궤도 계산 코드는 그 뒤로 바뀌지 않았습니다. 고치기 전의
      상승 계산은 위에서부터 58초, 52초, 69초, 67초였습니다.

- Windows 11 노트북(i5-1340P)에서 2026-12-15에 잰 값은 로켓 A가 상승 33초(계획 8초 + 비행
  25초)에 궤도 38초, 로켓 B가 상승 40초(계획 9초 + 비행 32초)에 궤도 49초였습니다. 관성 비행
  자세를 고치기 전의 판으로 잰 값이고, 어떤 목표와 기간이었는지는 적어 두지 않았습니다.
- 개발용 컴퓨터에서 상승 계산은 로켓과 목표에 따라 50~75초쯤 걸립니다. 2만 km가 넘는 높은
  원궤도는 엔진을 끄고 올라가는 구간이 길어 70~90초 걸렸습니다.
- 궤도 계산은 낮은 원궤도에서 궤도 기간 1년마다 60~80초쯤 걸립니다. 재진입하지 않는 낮은 궤도를
  20년 계산할 때가 가장 오래 걸립니다(예: 위 표의 700 km, 약 20분).
- 기본값(A 500 km)에서는 위성이 분리 후 약 3.7년(1,333일)에 재진입하므로 "5년", "10년",
  "재진입까지"가 모두 그때 끝납니다.
- 계산 진행 화면의 "남은 시간(최대)"은 넉넉하게 잡은 위쪽 어림값이라, 특히 "재진입까지"에서는
  실제보다 훨씬 길게 나올 수 있습니다.
- 계산하는 동안에도 창은 멈추지 않으며, 언제든 "취소"할 수 있습니다.


4. 이 판의 한계
---------------

- 자동 유도는 결정 0007, 자세 제어는 결정 0006(2026-12-14 개정)의 방법과 값을 씁니다. 유도 설정은
  여러 후보를 견주어 고른 값이 아니라, 기준값이 정확도 기준을 지키는지만 확인한 값입니다.
- 한 번의 상승 계산을 1분 안에 끝낸다는 목표를 개발용 컴퓨터에서 로켓 B가 지키지 못했습니다
  (3절의 표). Windows 11 노트북(i5-1340P)에서는 A 33초, B 40초로 지켰습니다. 높은 궤도는 그
  노트북에서 재지 않았습니다. 결과의 정확도와는 무관합니다.
- 관성 비행 동안의 자세는 모든 임무에서 "기수를 진행 방향으로" 하나만 씁니다. 실제 상단은 몇
  시간짜리 높은 고도의 관성 비행에서 태양·안테나 방향과 열 조절용 롤을 쓰기도 했습니다. 이
  프로그램에는 열, 추진제 가라앉히기, 통신, 자세 제어 분사기의 연료 소모 모델이 없습니다. 재점화
  60초 전에 돈다는 값과 도는 속도(2°/초)는 공개 자료의 값이 아니라 이 프로그램이 정한 값입니다.
- 예시 로켓 A·B만 다룹니다. 로켓을 직접 설계해 넣는 기능은 없습니다.
- 비행으로 확인한 목표는 정해 둔 목록뿐입니다(원궤도 200 ~ 35,786 km, 타원 250 × 40,000 km를
  포함한 약 70개 비행). 그 밖의 목표도 같은 방법으로 계산하지만, 결과 요약의 "기준 안/기준 밖"
  표시로 직접 확인해야 합니다.
- 로켓이 갈 수 없는 목표를 넣으면 발사 전 계획이 연료 부족을 알립니다. 비행은 연료가 다할 때까지
  하고, 실제로 간 궤도를 "목표 미달"로 보여 줍니다. 능력에서 아주 먼 목표(예: 로켓 A로 30,000 km)는
  발사 전 계획 자체가 실패해, 비행하지 않고 "발사 전 계획이 실패해 비행하지 않았습니다" 알림만
  나옵니다.
- 외란(추력 비정렬, 돌풍 등)을 넣는 화면은 없습니다. 비행은 외란 없이 계산합니다.
- 엔진을 다시 켜는 것은 마지막 단 한 번뿐이고, 비행 중에 궤도면을 바꾸는 기동은 하지 않습니다.
  그래서 경사각은 발사장 위도보다 낮을 수 없습니다.
- 고도의 기준이 두 가지입니다. 목표·투입·근지점·원지점 고도는 적도 반지름 6,378.137 km를
  기준으로 잰 값이고, 평균 고도와 상승 중의 고도는 지표(타원체) 위의 높이입니다. 경사각
  51.6°에서는 평균 고도가 평균 약 6.6 km 더 크게 나오고, 순간 궤도 요소는 지구가 납작한 탓에
  한 바퀴 도는 동안 몇 km씩 오르내립니다. 그래서 목표 500 km인데 평균 고도가 약 510 km로 보이는
  것은 오류가 아닙니다.


5. 고지
-------

미국 정부가 작성한 자료(NRLMSISE-00)가 포함되어 있으며, 이 자료는 저작권 보호 대상이 아님
이 프로그램은 미국 해군연구소(NRL)의 보증을 받거나 NRL과 관련된 것이 아닙니다.


6. 함께 쓴 소프트웨어와 자료의 사용 허가
-----------------------------------------

- raylib 5.5 (zlib 사용 허가) — Copyright (c) 2013-2024 Ramon Santamaria (@raysan5)
  raylib에 들어 있는 GLFW 3.4 (zlib 사용 허가) — Copyright (c) 2002-2006 Marcus Geelnard,
  Copyright (c) 2006-2019 Camilla Löwy
- rlImGui (zlib 사용 허가) — Copyright (c) 2020-2021 Jeffery Myers
- Dear ImGui 1.91.9 (MIT 사용 허가) — Copyright (c) 2014-2025 Omar Cornut
- ImPlot (MIT 사용 허가) — Copyright (c) 2020 Evan Pezent
- raylib과 Dear ImGui 안에 함께 들어 있는 코드: raylib에는 stb_image·stb_truetype·
  stb_rect_pack 등 stb 계열, miniaudio, dr_wav·dr_mp3·dr_flac, cgltf, par_shapes, glad 등이,
  Dear ImGui에는 imstb_truetype·imstb_rectpack·imstb_textedit(stb 계열)가 들어 있습니다. 대부분
  퍼블릭 도메인이나 MIT 계열 사용 허가이며, 각 사용 허가는 해당 소스 파일 머리말에 있습니다.
- Noto Sans KR (SIL Open Font License 1.1) — Copyright 2014-2021 Adobe
  (http://www.adobe.com/), with Reserved Font Name 'Source'. 사용 허가 전문은
  글꼴과 함께 data\fonts\OFL.txt에 있습니다(https://openfontlicense.org).
- EGM2008 중력 계수 120차: 미국 국가지리정보국(NGA)의 EGM2008 모델입니다. brahe 1.10.0
  (MIT 사용 허가)에 들어 있는 파일을 꺼낸 것이며, ICGEM에 공개된 EGM2008 계수와 모두 같음을
  확인했습니다.

MIT 사용 허가 (Dear ImGui, ImPlot에 적용)

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files (the "Software"), to deal
  in the Software without restriction, including without limitation the rights
  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  copies of the Software, and to permit persons to whom the Software is
  furnished to do so, subject to the following conditions:

  The above copyright notice and this permission notice shall be included in all
  copies or substantial portions of the Software.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
  SOFTWARE.

zlib 사용 허가 (raylib, GLFW, rlImGui에 적용)

  This software is provided 'as-is', without any express or implied
  warranty. In no event will the authors be held liable for any damages
  arising from the use of this software.

  Permission is granted to anyone to use this software for any purpose,
  including commercial applications, and to alter it and redistribute it
  freely, subject to the following restrictions:

  1. The origin of this software must not be misrepresented; you must not
     claim that you wrote the original software. If you use this software
     in a product, an acknowledgment in the product documentation would be
     appreciated but is not required.
  2. Altered source versions must be plainly marked as such, and must not be
     misrepresented as being the original software.
  3. This notice may not be removed or altered from any source distribution.
