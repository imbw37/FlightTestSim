FlightTestSim 시연판 (Windows)
==============================

지구에서 예시 로켓을 발사해 위성을 궤도에 넣고, 그 위성의 궤도를 계산해 3D로 다시 보여 주는
시연용 프로그램입니다.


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
실제로 실행해 화면 5장을 찍어 확인했습니다. 다만 실제 그래픽 드라이버와 화면이 있는 PC에서
실행해 본 적은 아직 없습니다. 처음 실행하는 것이 그 첫 확인입니다.

그래픽 드라이버가 OpenGL 3.3을 제공하지 않으면(원격 데스크톱, 3D 가속이 없는 가상 머신 등)
"창을 열 수 없습니다" 알림이 뜨고 프로그램이 닫힙니다. 그래픽 드라이버를 최신으로 바꾸거나
컴퓨터 앞에서 직접 실행해 보십시오.

폴더 구성
  FlightTestSim.exe                     프로그램
  data\gravity\EGM2008_120.gfc          지구 중력 계수
  data\fonts\NotoSansKR-Regular.otf     화면 글꼴(없으면 Windows의 맑은 고딕을 씀)
  data\fonts\OFL.txt                    글꼴 사용 허가(SIL Open Font License 1.1)
  README-demo.txt                       이 안내


2. 화면 3개
-----------

1) 설정 화면
   예시 로켓(A 소형 2단, B 중형 3단)과 탑재 질량, 발사장 위치·날짜·시각, 목표 궤도(원궤도 또는
   타원, 경사각), 위성의 항력·복사압 값, 태양 활동, 궤도 계산 기간(1년·5년·10년·재진입까지(최대
   20년) 중 선택)을 정하고 "계산 시작"을 누릅니다. 기본값은 예시 로켓 A, 탑재 300 kg, 원궤도 500 km, 경사각
   51.6°, 기간 1년입니다.
2) 계산 진행 화면
   로켓 상승 계산(6자유도)과 위성 궤도 계산의 진행 정도, 지난 시간, 남은 시간(최대)을
   보여 줍니다. "취소"로 멈출 수 있고, 궤도 계산 도중에 멈추면 그때까지의 결과로 재생할 수
   있습니다.
3) 재생 화면
   계산 결과를 3D로 재생합니다. 카메라(로켓 따라가기, 발사장, 지구 전체), 배속, 지상 궤적을
   고를 수 있고, 오른쪽 칸에 비행·궤도 값과 사건 목록, 아래쪽에 그래프가 있습니다.

화면 오른쪽 위의 "정보" 단추를 누르면 잠정 제어 값 표와 고지를 볼 수 있습니다.


3. 걸리는 시간
--------------

기본값(예시 로켓 A, 원궤도 500 km, 기간 1년)으로 개발용 컴퓨터(4코어 2.3 GHz 서버 CPU)에서 잰 시간:
  - 로켓 상승 계산: 약 26초
  - 위성 궤도 계산(1년): 약 37초
궤도 계산은 궤도 기간 1년마다 약 50초 걸립니다. 재진입하지 않는 궤도를 20년 계산할 때가 가장
오래 걸리며, 900 km 원궤도로 20년을 계산했을 때 약 17분(1,007초) 걸렸습니다.
기본값(예시 로켓 A, 500 km, 위성·태양 값 기본)에서는 위성이 분리 후 약 3.7년(1,350일)에
재진입하므로 "5년", "10년", "재진입까지"가 모두 그때 끝나며, 전체 계산에 약 225초 걸렸습니다.
계산 진행 화면의 "남은 시간(최대)" 값은 넉넉하게 잡은 위쪽 어림값이라, 특히 "재진입까지"에서는
실제보다 훨씬 길게 나올 수 있습니다(약 3분 걸린 계산에서 약 17분으로 보였습니다).
갈 수 있는 범위의 위쪽 끝에 가까운 목표(예: 가벼운 탑재로 아주 높은 원궤도)는 상승 계산만 약 3분
걸립니다. 계산하는 동안에도 창은 멈추지 않으며, 언제든 "취소"할 수 있습니다.


4. 시연판의 한계
----------------

- 유도는 임시 규칙입니다. 마지막 단의 유도는 시연용 임시 규칙이며, 정밀 유도(D4)로 바꿀
  예정입니다.
- 자세 제어 값은 잠정 값입니다. 결과를 검증된 값으로 쓰지 마십시오.
- 목표 범위가 제한됩니다. 로켓·탑재 질량마다 갈 수 있는 목표 고도의 범위를 미리 재어 두었고,
  그 밖의 목표는 "갈 수 없음(추정)"으로 표시되어 시작할 수 없습니다. 예를 들어 예시 로켓 A는
  타원 목표에 갈 수 없습니다. 이 범위는 북위 35°, 경사각 51.6°에서 잰 값이라 다른 발사장이나
  경사각에서는 어림값입니다.
- 타원 목표는 원지점만 맞춥니다. 마지막 단은 원지점 고도가 목표에 이르면 꺼지고 다시 점화하지
  않으므로, 근지점은 조정하지 않으며 목표 근지점과 다를 수 있습니다. 나온 값은 결과에 그대로
  보입니다(재생 화면의 목표 근지점 칸에 "조정 안 함").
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
