# Upper-stage attitude during an unpowered coast between two burns — notes from primary documents

Written 2026-12-19 by the researcher of decision 0007's coast-attitude amendment (section 2.6, 3.9).
The coordinator re-read the quoted sentences of sections 1.1 (PDF p. 24, 232), 1.2 (PDF p. 265, 308),
2.1 (AC-8, PDF p. 144), 2.2, 2.3, 2.5 (TC-4 and the Systems Summary, PDF p. 162) and 3.1 (PDF p. 94) in
the PDFs. The independent reviewer of the change re-read or rendered: 1.1 (PDF p. 24, 232: 0.3 and
1 deg/s), 1.2 (PDF p. 265, 308, Figure 11-17: about 0.35 deg/s; Table 2-3: ullage engines 73.7 s before
the engine start), 2.2 (40 s), 2.4 (the 1.6 deg/s limit), 2.5 (TC-3, word for word), 3.1 (PDF p. 94) and
3.2 (PDF p. 76, word for word; 120 deg/min). The rest is the researcher's reading only.

Scope: what real programs did between the first cutoff and the restart of the same upper stage (payload attached).
All documents are from NTRS (ntrs.nasa.gov, document id given with each). "PDF p." = page index in the PDF file;
"printed p." = page number printed on the page. The PDFs are not stored in this repository.

Labels
- **read directly (image)** — the page was rendered and read.
- **read directly (text)** — taken from the PDF's embedded/OCR text layer; wording checked for sense, but individual characters were not checked against the page image. OCR spacing artefacts ("e r r o r") removed, nothing else changed.
- **secondary** — one document reporting on another. (None of the items below is secondary unless marked.)
- **inference** — the researcher's own reading, not a statement in a document.

---

## 1. Saturn V S-IVB / Instrument Unit in Earth parking orbit

### 1.1 Saturn V Flight Manual SA-503 — MSFC-MAN-503, NASA-TM-X-72151, NTRS 19750063889

**Coast attitude (reference, axis, roll).** PDF p. 24, printed p. 2-1 — read directly (image):
> "The normal vehicle attitude in parking orbit has Position I pointed toward the center of the earth (astronauts heads are down), the vehicle longitudinal axis in the inertial orbital plane and perpendicular to the radius vector, and the nose ahead."

**Local-vertical reference.** PDF p. 163, printed p. 7-14 — read directly (image):
> "Additional navigational computations are used in maintaining vehicle attitude during orbit. These computations establish a local vertical which is used as a reference for attitude control. The attitude of the vehicle roll axis will be maintained at 90 degrees with respect to the local vertical."

**Timeline figure.** PDF p. 235, printed p. 10-4, Figure 10-3 "Attitude Maneuver Requirements" — read directly (image). Labels on the "EARTH PARKING ORBIT" line, in order: "INERTIAL HOLD" at "TB5"; "ALIGN ALONG LOCAL HORIZONTAL" at "TB5 +0:00:20"; "S-IVB RESTART ATTITUDE" at "TB6". The vehicle is drawn nose-forward along the dashed "LOCAL HORIZONTAL" line from TB5+20 s through TB6; a "POSITION 1" label sits beside the first (tilted, inertial-hold) vehicle sketch. The "TRANSLUNAR TRAJECTORY" line shows the same pattern after the second cutoff ("INERTIAL HOLD" at TB7, "ALIGN ALONG LOCAL HORIZONTAL" at "TB7 + 0:00:20"), then "CSM SEPARATION AND S-IVB COMMUNICATIONS INERTIAL ATTITUDE" at "TB7 +0:15:00".

**Mission constraints (restart attitude and rate limits).** PDF p. 232, printed p. 10-1 — read directly (image):
> "1. During Time Base 5, the crew shall be capable of issuing manual attitude commands to the LV. At "hand back," the S-IVB/IU shall maintain the hand back attitude in the mode (local or inertial) which is in the timeline at "hand back.""
> "2. The S-IVB restart attitude will be local horizontal."
> "3. The crew command S-IVB attitude rate limits are 0.3 degrees per second in pitch and yaw, and 0.5 degrees per second in roll."
> "4. Vehicle pitch and yaw attitude rates shall not exceed one degree per second."

**Settling / venting after first cutoff.** PDF p. 24, printed p. 2-1 — read directly (image):
> "At first S-IVB engine cutoff, the 70-pound thrust auxiliary propulsion system (APS) engines are started and operated for approximately 88 seconds. The LH2 continuous vents open approximately 49 seconds after insertion. This venting provides a continuous low-level thrust to keep the S-IVB propellant seated against the aft bulkheads."

**An exception inside the coast (crew task).** Same page — read directly (image):
> "A maneuver to the appropriate attitude for landmark sighting is performed between 45 minutes and 1.5 hours after insertion. The maneuver to the sighting attitude consists of a 180-degree roll, followed by a pitch maneuver, that places ..." (sentence continues on the next page, not read).

### 1.2 Saturn V Launch Vehicle Flight Evaluation Report AS-503, Apollo 8 — MPR-SAT-FE-69-1, NASA-TM-X-61651, NTRS 19690015314

**Plan.** PDF p. 43, printed p. xli — read directly (image):
> "At 20 seconds after S-IVB first cutoff, the vehicle was to align itself with the local horizontal with position I down. This attitude was to be maintained through S-IVB restart preparation."

**What the guidance commanded (this is the clearest single statement).** PDF p. 265, printed p. 10-5 — read directly (image):
> "Orbital guidance controls the vehicle attitude during the earth parking orbit (T5) and after S-IVB second burn cutoff (T7)."
> "During T5, the vehicle is continuously commanded to track the local horizontal with a zero degree roll. This attitude is maintained until IGM starts in the second S-IVB burn. In T7, the local horizontal is again commanded until the spacecraft separation maneuver at T7 + 907.98 seconds. The separation attitude is dependent on lighting constraints for the spacecraft and may be different for each day of launch. This inertial attitude for separation is held until T7 + 6540 seconds."

Same page (how attitude is held in orbit):
> "The orbital minor loop is entered 10 times per second. The first and fifth passes being the attitude update pass (cycled through twice per second) and the remaining eight passes are for attitude hold (cycled through eight times per second) to minimize drift problems."

Same page (what the orbital navigation models — relevant to "reasons"): accelerations in orbit are obtained "by solving an approximate atmospheric drag equation, by rotating prestored body-fixed vent accelerations through the platform gimbal angles, and by solving for gravitational accelerations."

**Timing.** PDF p. 277, printed p. 10-17 (printed number by page offset from 10-5) — read directly (text):
> "The orbital guidance routine was entered at the start of T5 and T7. The program commanded the vehicle to local horizontal 20 seconds into each time base. All commands were proper."

**What the vehicle did.** PDF p. 308, printed p. 11-26, section 11.5.2 — read directly (image):
> "The APS provided satisfactory orientation and stabilization during parking orbit. Following S-IVB first cutoff, the vehicle was maneuvered to the local horizontal (through approximately 16 degrees), and an orbital pitch rate was established."

PDF p. 284, printed p. 11-2 — read directly (text):
> "At approximately 20 seconds after S-IVB first and second cutoffs, the vehicle was maneuvered to align the longitudinal axis along the local horizontal."

**Rate of the manoeuvre.** PDF p. 309, printed p. 11-27, Figure 11-17 "Pitch Attitude Control During Maneuver to Local Horizontal Following S-IVB First Burn" — read directly (image); numbers are my reading of the plotted curves, so approximate:
- Event flags: "S-IVB ENGINE CUTOFF, APS ULLAGE ENGINES ON; 684.98, 685.46, 685.60"; "MANEUVER TO THE LOCAL HORIZONTAL, 705.19"; "CONTINUOUS VENT SYSTEM ON, 744.15"; "APS ULLAGE ENGINES OFF; 772.18, 772.26".
- Commanded pitch attitude ramps from about −106.5° to about −119.5° between about 707 s and 745 s (≈13° in ≈38 s ≈ 0.3–0.35 deg/s), then continues at a much shallower slope (the orbital rate). The measured "PITCH ANGULAR RATE" trace sits at about −0.3 deg/s during the ramp. Panel annotation: "POSITION I DOWN".
- So: start 20 s after cutoff; size ≈ 16°; rate ≈ 0.3 deg/s; then orbital rate (≈ 0.07 deg/s for a 100 n mi orbit — the last figure is my arithmetic, not from the report).

**Reorientation before restart: none.** The statement on printed p. 10-5 ("This attitude is maintained until IGM starts in the second S-IVB burn") says the vehicle stays on the local horizontal through the restart. Figure legends on PDF pp. 312–314 (printed 11-30 to 11-32 by offset) — read directly (text): "S-IVB ENGINE RESTART COMMAND, 10,229.51"; "OUT OF ORBIT IGM INITIATION, 10,245.83". So active steering to the burn direction begins ≈ 16 s after the restart command (inference from the two times).

**Restart preparation (Time Base 6).** Table 2-3, "Sequence of Switch Selector Events":
- PDF p. 69, printed p. 2-18 — read directly (text): start of Time Base 6 at range time 9659.54 s ("Begin Restart Preparations").
- PDF p. 71, printed p. 2-20 — read directly (image), time from base in seconds: "LH2 Tank Repressurization Control Valve, OPEN ON" 48.10; "LOX Chilldown Pump, ON" 248.95; "Fuel Chilldown Pump, ON" 253.95; "Prevalves, CLOSE ON" 258.97; "S-IVB Restart Alert, ON" 493.55; "S-IVB Ullage Engine No. 1, ON" 496.27 (range time 10,155.82); "S-IVB Ullage Engine No. 2, ON" 496.36; "LH2 Tank Continuous Vent Valve, CLOSE ON" 497.15.
- Ullage engines therefore come on ≈ 74 s before the restart command (10,229.51 − 10,155.82; my subtraction). PDF p. 72, printed p. 2-21 — read directly (text): "S-IVB Ullage Thrust Present Indication, OFF" at 10,232.69 (TB6 + 573.15).
- PDF p. 177, printed p. 7-17 — read directly (text): "Burner Start Command (BSC) was initiated at 9700.80 seconds." … "The burner continued to operate for a total of 460 seconds providing nominal propellant settling forces." (O2/H2 burner; "BSC" appears as "sse" in the OCR.)
- Summary of the S-IVB sequence (inference from the above): TB6 starts ≈ 570 s before the restart command; burner thrust settles propellant from ≈ TB6+41 s; chilldown pumps at ≈ TB6+250 s; 70-lb ullage engines for the last ≈ 74 s; continuous vent closed at TB6+497 s.

**After the second burn (for contrast — an inertial hold is used when a payload operation needs it).** PDF p. 315, printed p. 11-33 — read directly (text):
> "Following S-IVB second cutoff the vehicle was maneuvered to the local horizontal and an orbital pitch rate established and maintained until 11,458.40 seconds, at which time the vehicle was commanded to the separation attitude."
PDF p. 284, printed p. 11-2 — read directly (text): "Following CSM separation the launch vehicle maintained a frozen inertial attitude until 6541 seconds after second cutoff".

### 1.3 Reasons (Saturn)
No sentence was found that says *why* local horizontal was chosen for the parking orbit. What the documents do say: the roll orientation is "astronauts heads are down" / "position I down"; the LH2 continuous vent "provides a continuous low-level thrust to keep the S-IVB propellant seated"; the orbital navigation uses a drag model and "prestored body-fixed vent accelerations"; the separation attitude after TLI "is dependent on lighting constraints". Anything beyond that (drag, vent thrust along the orbit, communications) would be my inference.

---

## 2. Centaur (Atlas-Centaur and Titan-Centaur two-burn missions)

### 2.1 AC-8 (first two-burn R&D flight with the new coast system) — "Postflight evaluation of Atlas-Centaur AC-8 (Launched April 7, 1966)", NASA TM X-1343, NTRS 19670015716

PDF p. 144, printed p. 147 — read directly (image):
> "Data during coast showed that the attitude control system logic was operating properly. The attitude control system maintained the longitudinal axis of the vehicle in the plane of the trajectory and parallel to the local horizontal throughout the 25-minute coast phase."

PDF p. 157, printed p. 160 — read directly (image):
> "At SECO, the Y-resolver chain output indicated a small pitchdown maneuver, and the X-resolver chain outputs remained at null, indicating that the vehicle was steering to the proper vector."

PDF p. 146, printed p. 149 (by offset) — read directly (text):
> "MECO 1 occurred at T + 575.5 seconds. The Centaur propellant settling engines were commanded on at this time for 100 seconds, providing at least 100 pounds of force."

"Centaur AC-8 Postflight Guidance Analysis", GD/C-BTD66-072, NASA-CR-83536, NTRS 19670013933:
- PDF p. 25, printed p. 4-1 — read directly (image): "Guidance steering is enabled by the autopilot during the following intervals: a. BECO + 8 seconds to SECO b. First MES + 4 seconds to second MES c. Second MES + 4 seconds to second MECO d. Continuously from second MES + 181 seconds". So guidance steering stayed enabled through the whole parking-orbit coast.
- PDF p. 49, printed p. 8-1 — read directly (text): "At second MES, the inertial pitchover angle of the vehicle roll axis was believed to be about 212 degrees, while the roll orientation was about 240 degrees clockwise. An average clockwise roll rate of 0.18 deg/sec occurred during the coast phase." (The roll axis had therefore rotated a long way in inertial space by the end of the coast — consistent with following the orbit; inference. The roll drift suggests roll was rate-stabilised only; inference.)
- PDF p. 50, printed p. 8-2 — read directly (text): "The X (yaw) and Y (pitch) steering voltage outputs of the resolver chain were maintained close to null throughout the sustainer and Centaur first-burn and coast periods, except when guidance was locked out."
- PDF p. 78, printed p. A-18 — read directly (image): constant J36 = 0.98563999+02 sec, "Constant for f* vector during coast phase. Also used as time test constant". The equation that uses it is not in this report; I could not establish what it does.

"Design of coast-phase propellant management system for two-burn Atlas-Centaur flight AC-8", NASA TM X-1318, NTRS 19670001460, PDF p. 17, printed p. 16 — read directly (text), slew-rate limit used for the post-injection turnaround:
> "the autopilot channel selector limit was set to limit vehicle rotation rate to 1.6° per second."

### 2.2 AC-17 (ATS-D, 61-minute coast) — "Atlas-Centaur AC-17 performance for Applications Technology Satellite ATS-D mission", NASA TM X-2525, NTRS 19720017275

PDF p. 15, printed p. 13 — read directly (image):
> "At main engine first cutoff, the Centaur/ATS-D began a 61.2-minute orbital coast. The hydrogen peroxide thrusters provided attitude control throughout the coast period. During the first 51 minutes, the inertial guidance system provided attitude error information to the flight control system to aline the Centaur roll axis with the flightpath velocity vector. During the last 10 minutes, the inertial guidance system issued small incremental attitude changes to reorient the Centaur/ATS-D to the desired attitude for Centaur second powered phase."
> "The coast-phase control mode sequence consisted of firing two of the four 222-newton (50-lbf) thrust engines at main engine cutoff for the first 76 seconds of coast." … "After 76 seconds the 222-newton (50-lbf) thrust engines were commanded off, and two of the 13.3-newton (3-lbf) thrust engines were commanded on to provide a continuous, low-level acceleration of 4×10⁻⁴ g's."
> "Forty seconds prior to main engine restart, the thrust level was increased to 444 newtons (100 lbf) by again firing two of the 222-newton (50-lbf) thrust hydrogen peroxide engines."

### 2.3 AC-18 (ATS-5, 25-minute coast) — "Atlas-Centaur AC-18 performance evaluation for Applications Technology Satellite ATS-5 mission", NASA TM X-2383, NTRS 19720005227

PDF p. 18, printed p. 13 — read directly (image):
> "At main engine first cutoff, the Centaur/ATS-5 began a 25-minute orbital coast. The hydrogen peroxide thrusters provided attitude control throughout the coast period. During the first 15 minutes, the inertial guidance system provided attitude error information to the flight control system to aline the Centaur roll axis with the flightpath velocity vector. During the last 10 minutes, the inertial guidance system issued small incremental attitude changes to reorient the Centaur/ATS-5 to the desired attitude for Centaur second powered phase."
> "Forty seconds prior to main engine restart the thrust level was increased to 444 newtons (100 lbf)" … "Engine prestart valves were opened 17 seconds prior to engine start to allow liquid hydrogen to flow through and chill down the lines and engine components."

(In both ATS flights the reorientation starts 10 minutes before restart, whatever the coast length, and is done in "small incremental attitude changes" — no rate is stated.)

### 2.4 Surveyor two-burn flights (AC-9, AC-12, AC-13/14/15)

"Performance evaluation of Atlas-Centaur restart capability in earth orbit" (AC-9), NASA TM X-1647, NTRS 19680025885:
- PDF p. 21, printed p. 12 — read directly (text): "At main engine cutoff, the vehicle began a 24-minute orbital coast. Guidance generated steering commands to the flight control system were discontinued at this time, but vehicle attitude control was maintained by the hydrogen peroxide attitude control system. Coincident with main engine first cutoff, two of the four 50-pound (222-N) thrust engines were fired for 76 seconds." … "After 76 seconds of coast, the thrust level was reduced to 6 pounds (26.7 N)".
- PDF p. 174, printed p. 165 (by offset) — read directly (text): "During the coast phase of flight the maximum steering signals were 4° in pitch and 3° in yaw." … "Guidance steering was deactivated at Centaur main engine second start and was reactivated 4 seconds later. At this time, 3° pitchdown and 4° yaw-left maneuvers were commanded."
- PDF p. 23, printed p. 14 (by offset) — read directly (text): "Angular rates during the turnaround were limited, for structural considerations, to a maximum of 1.6 degrees per second."
- The two statements (steering "discontinued" at cutoff vs steering signals reported "during the coast phase") are not reconciled in the report. The report does not state which vector was held during the coast.

"Atlas-Centaur AC-12 flight performance for Surveyor 3", NASA TM X-1678, NTRS 19690000964:
- PDF p. 18–19, printed pp. 11–12 — read directly (text): "At main engine cutoff, the vehicle began a 22-minute orbital coast." … "Coincident with main engine cutoff, two 50-pound (222-N) thrust engines were fired to provide an acceleration level of 6.9×10⁻³ g's for 76 seconds." … "Forty seconds prior to main engine restart the thrust level on the vehicle was increased back up to 100 pounds (444 N) to give added assurance of proper propellant settling." … "Engine prestart valves were opened 17 seconds prior to engine start".
- PDF p. 145, printed p. 138 (by offset) — read directly (text): "Prestart and start operations resulted in a vehicle attitude 1° nose high and 6° nose right. These attitude errors were corrected when guidance steering was enabled at approximately T + 1921 seconds." (i.e. the coast attitude was already within a few degrees of the burn attitude when the burn steering began.) Also: "Guidance gimbal resolver data indicated that the vehicle turned through a total angle of 162° in approximately 100 seconds." (post-separation turnaround — a measured large-angle slew at about 1.6 deg/s).

"Flight performance of Atlas-Centaur AC-13, AC-14, AC-15 in support of the Surveyor lunar landing program", NASA TM X-1844, NTRS 19700011207:
- PDF p. 15, printed p. 11 — read directly (text): "At main engine cutoff, the vehicle began a 22-minute orbital coast. Guidance flight control commands continued to maintain vehicle attitude and rate control by means of the hydrogen peroxide engine system."
- PDF p. 202, printed p. 198 — read directly (text): "During the coast phase of the flights, the steering signals did not exceed 5° in pitch and in yaw. Guidance steering was deactivated at Centaur main engine second start and was reactivated 4 seconds later. At this time the steering signals were 5° (AC-15) or less."
- No sentence naming the coast steering vector, and no separate pre-restart reorientation is described for these flights.

### 2.5 Titan-Centaur D-1T

"Titan/Centaur D-1T TC-4 Viking A flight data report", NASA TM X-73475, NTRS 19760021170, PDF p. 9, printed p. 5 — read directly (image):
> "Continuous Centaur propellant settling was maintained during the parking orbit coast phase. During most of the coast phase the vehicle was aligned along the inertial velocity vector. Prior to the second burn the vehicle was aligned to the proper attitude for the burn."

"Titan/Centaur D-1T TC-3 Viking B Flight Data Report", NASA TM X-73481, NTRS 19760021171, PDF p. 10, printed p. 5 — read directly (image): the same three sentences, word for word.

"Titan 3E/Centaur D-1T Systems Summary", NASA-CR-141014, NTRS 19750004937:
- PDF p. 162, printed p. 5-13, "COAST GUIDANCE (CGUID)" — read directly (image): "FUNCTION: Furnish next main engine start time to sequencer and provide reorientation steering coefficients for next burn phase. METHOD: Compute MES time and steering for velocity alignment. Compute perigee of next orbit and reinitialize steering coefficients for next burn phase." Flow chart: test "TIME TO BEGIN REORIENTATION ?" — NO → "COMPUTE MES TIME AND STEERING FOR VELOCITY ALIGNMENT"; YES → "COMPUTE PERIGEE OF NEXT ORBIT & REINITIALIZE STEERING COEFFICIENTS & TIME-TO-GO FOR NEXT POWERED PHASE". Run at "0.125 Hz"; "ACTIVE DURING FIRST AND SECOND COAST PHASES ONLY". (The lead time itself is not given.)
- PDF p. 175, printed p. 5-26, section 5.6.2 — read directly (text): "During coast phases, pitch and yaw steering can be used to fulfill several requirements. These requirements can be for jettison/separation attitudes, retromaneuvers, thermal maneuvers, and/or propellant retention. The roll steering as well as the pitch/yaw steering in coast phases will likely be mission/payload peculiar and can accommodate special solar or antenna pointing requirements." And 5.6.3: "Coast autopilot software uses the same error inputs as powered autopilot but can operate in three modes: (1) the limit cycle mode is used for general attitude control requirements, (2) the precision mode is used when requirements dictate a precise pointing need, (3) the maneuver mode is called upon whenever large angle (>10°) maneuvers are required."
- PDF p. 41, printed p. 2-12 (by offset) — read directly (text): "All four axial engines are turned on for propellant settling at the start of coast phase. The axial engines are then turned on and off alternately in pairs during the coast period to maintain the proper axial thrust for propellant settling" … "A second chilldown process occurs for 17 seconds prior to MES 2."

"Titan/Centaur T/C-1 post flight evaluation report", NASA TM X-71692, NTRS 19750013258:
- PDF p. 25, printed p. IV-6, Figure IV-1a "Titan/Centaur Proof Flight Compendium" — read directly (image, poor scan): note under the coast segments "ATTITUDE DEFINITION: PITCH-BY VELOCITY VECTOR ROLL-BY TLM REQ'MTS"; the parking-orbit coast is labelled "CONTINUOUS PROPELLANT SETTLING", the next coast "ZERO-g PROPELLANT MANAGEMENT MODE".
- PDF p. 346, printed p. VIII-16 — read directly (image): "guidance began putting out the null pointing vector (which causes the vehicle to aline to the velocity vector)". (This sentence is about the prestart period before the first Centaur burn; it shows what the default "null" pointing vector is.)

### 2.6 Long zero-g coasts at high altitude are handled differently (not velocity-aligned)

TC-1 report (above), PDF p. 20, printed p. IV-1 — read directly (text): "The Centaur then was intended to reorient for Sun alinement and antenna pointing and coast in "zero g" for 5-hours to near synchronous altitude. During this coast a series of "thermal maneuvers" to maintain" (PDF p. 21) "vehicle temperatures would have occurred."
TC-1 report, PDF p. 282 — read directly (text; printed page not read): "the flight plan was designed to include a thermal maneuver (a 180° vehicle roll every 28 min) during the coast, in order to provide uniform heating and cooling of the Centaur components".

"Centaur zero gravity coast and engine restart demonstration on the Titan/Centaur (TC-2) extended mission", NASA TM X-71821, NTRS 19760006067, PDF p. 16 — read directly (text, heavily letter-spaced OCR; printed page not read): "The 180°, 90-second, thermal roll maneuver performed every 28 minutes throughout the 3-hour zero gravity coast was generally satisfactory in" … "providing uniform heating of the Centaur propellant tanks" … "In order to avoid this type of temperature behavior for future missions, a different thermal roll is recommended. Either a continuous slow roll, or a roll that indexes at an angle to avoid frequent, exact, repetition of the sun view angle, would be satisfactory." (180° in 90 s = 2 deg/s roll; my arithmetic.)

### 2.7 Reasons (Centaur)
The reports do not give a one-line reason for velocity alignment in the parking orbit. They tie the coast design to propellant control: continuous low-level axial thrust "to retain the propellants in a settled condition", higher thrust for 76–100 s after cutoff and again from 40–46 s before restart. The D-1T Systems Summary lists the things coast steering may serve: "jettison/separation attitudes, retromaneuvers, thermal maneuvers, and/or propellant retention", plus "special solar or antenna pointing requirements".

---

## 3. Agena D (Atlas-Agena, parking-orbit missions)

### 3.1 Lunar Orbiter III, IV, V — "Flight performance of Atlas-Agena launch vehicles in support of the Lunar Orbiter missions III, IV, and V", NASA TM X-1859, NTRS 19690027903

PDF p. 91, printed p. 85 — read directly (text):
> "Primary attitude reference is provided by three orthogonal rate-integrating gyroscopes in the IRP. The infrared horizon sensors provide corrections in pitch and roll to the IRP as required. Yaw attitude is referenced to the attitude of the Atlas at the time of Atlas-Agena separation and is then corrected by gyro-compassing techniques during long (greater than 10 min) coast periods."

PDF p. 93, printed p. 87 — read directly (image):
> "Subsequent to the cold gas attitude control activation, each vehicle completed a programmed pitch down of 10° and the programmed geocentric rate of 3.21 degrees per minute pitch down was applied. For the Agena first burn, the pitch horizon sensors were set at a pitch bias angle of 5.22° (nose up) for Lunar Orbiter III and a pitch bias angle of 5.05° (nose up) for Lunar Orbiters IV and V."

PDF p. 94, printed p. 88 — read directly (image):
> "Approximately 20 seconds after Agena engine shutdown, the programmed geocentric pitch rate was increased to 4.20 degrees per minute pitch down and the horizon sensor bias angle was decreased to −0.12° (nose down) for Lunar Orbiter III and 0.21° for Lunar Orbiters IV and V. Horizon sensor and cold gas attitude control data show that the vehicles maintained the proper attitude in the coast phase."

No reorientation before the second burn is described; the next event in the text is "Gas generator turbine spin-up at Agena engine second ignition". Coast lengths, from the event times on PDF p. 123 (read directly, text): first cutoff / second ignition at 527.4 / 1105.6 s (LO III), 518.17 / 1761.17 s (LO IV), 523.56 / 1880.51 s (LO V) — about 10, 21 and 23 minutes.
(4.20 deg/min = 0.070 deg/s, i.e. one revolution in 85.7 min — a low-orbit orbital rate; my arithmetic.)

### 3.2 Mariner Venus 67 — "Atlas-Agena performance for the 1967 Mariner Venus mission", NASA TM X-1826, NTRS 19690020216

PDF p. 76, printed p. 70 — read directly (image):
> "Approximately 20 seconds after Agena engine shutdown, the programmed geocentric pitch rate was increased to 4.20 degrees per minute pitchdown, and the horizon sensor bias angle was decreased to 0°. The horizon sensor left head was disabled during the coast period to preclude sun interference." … "The cold gas attitude control system was transferred to ascent mode during the time of left head disable to minimize attitude error cross coupling. Horizon sensor and cold gas attitude control data show that the vehicle maintained the proper attitude in the coast phase."

PDF pp. 86–87 (event table) — read directly (text; table columns scrambled by OCR, so times are not paired here): events "Initiate −120 deg/min pitch rate", "Transfer to −3.2 deg/min pitch", and after first cutoff "Transfer to −420 deg/min pitch rate" (evidently −4.20 with the decimal point lost in OCR, matching the text on printed p. 70). The 120 deg/min (2 deg/s) rate is the programmed pitch-down right after Atlas–Agena separation.

### 3.3 Reasons (Agena)
Not stated as a rationale, but the mechanism is itself the reason: the pitch and roll reference in the coast is the infrared horizon sensor and yaw is held by gyrocompassing, both of which need the vehicle held level to the local horizontal and turning at the geocentric rate. A sensor constraint is also mentioned: one horizon-sensor head "disabled during the coast period to preclude sun interference".

"NASA Agena D mission capabilities and restraints catalog, volume II", NASA TM X-52146, NTRS 19660009137 was downloaded, but its text layer is scrambled (two-column pages read across); I did not extract anything usable from it.

---

## 4. Answers to the five questions

**(a) Local-horizontal / velocity-aligned with orbital rate**
- Saturn V S-IVB/IU (AS-503 plan, guidance description and flight result): tracks the local horizontal, nose ahead, position I down, zero roll, from 20 s after cutoff until the second burn's guidance starts.
- Centaur: AC-8 ("in the plane of the trajectory and parallel to the local horizontal"), AC-17 and AC-18 ("aline the Centaur roll axis with the flightpath velocity vector"), TC-3 and TC-4 ("aligned along the inertial velocity vector"), D-1T coast guidance ("steering for velocity alignment").
- Agena D (Lunar Orbiter III–V, Mariner Venus 67): horizon-sensor local-horizontal reference with a programmed geocentric pitch rate of 4.20 deg/min.
- Note the three references differ slightly: Saturn = perpendicular to the radius vector; Centaur = along the inertial velocity vector; Agena = horizon-sensor level with a small bias angle. On a circular parking orbit they coincide; on an ellipse they differ by the flight-path angle (inference).

**(b) Inertial attitude or something else**
- No document read describes turning to the second-burn direction right after the first cutoff and holding it inertially through a parking-orbit coast.
- Inertial holds do occur for other purposes: S-IVB holds inertial for the first 20 s after each cutoff; after TLI it goes to an inertial separation attitude 15 min after cutoff (lighting), later an inertial "slingshot" attitude.
- Long zero-g coasts at high altitude (Titan-Centaur TC-1 plan, TC-2 extended mission): Sun alinement/antenna pointing plus a 180° thermal roll every 28 minutes.
- S-IVB: a crew landmark-sighting manoeuvre (180° roll then pitch) between 45 min and 1.5 h after insertion; crew may hand back in "local or inertial" mode.

**(c) Pre-restart reorientation: lead time and rate**
- Saturn V: none. Local horizontal is the restart attitude; steering to the burn direction starts with IGM ≈ 16 s after the restart command.
- Centaur ATS flights (AC-17, AC-18): the last 10 minutes of the coast, "small incremental attitude changes". Viking (TC-3, TC-4): "Prior to the second burn the vehicle was aligned to the proper attitude for the burn" — time not given. D-1T software has an explicit "time to begin reorientation" test.
- Surveyor Centaur flights and Agena: no separate reorientation described; at the start of second-burn steering the Centaur was within ≤ 6° of the commanded direction.
- Rates actually documented: S-IVB ≈ 0.3 deg/s for the 16° manoeuvre after cutoff (figure reading); S-IVB limits 0.3 deg/s pitch/yaw and 0.5 deg/s roll (crew commands), 1 deg/s maximum vehicle pitch/yaw rate; Centaur large-angle turns limited to 1.6 deg/s "for structural considerations" (162° in about 100 s on AC-12); Agena programmed pitch-down 120 deg/min (2 deg/s); Centaur thermal roll 180° in 90 s.
- Settling before restart: S-IVB burner thrust for 460 s plus 70-lb ullage engines for the last ≈ 74 s, chilldown pumps ≈ 320 s before the restart command; Centaur 100 lbf for the last 40 s (46 s on AC-8) after a 6-lbf continuous settling thrust all through the coast, prestart (chilldown) valves open 17 s before start.

**(d) Evidence against tracking the velocity vector during the coast**
- Only for coasts that are long and high (hours, toward synchronous altitude): thermal rolls and Sun/antenna pointing replace velocity alignment (TC-1, TC-2 extended mission, D-1T Systems Summary).
- Payload-driven exceptions inside a parking-orbit coast: S-IVB landmark sighting, crew manual attitude control.
- Sensor constraint: Agena horizon-sensor head disabled against Sun interference (the attitude itself was unchanged).
- Nothing read argues against it for a 45–50 minute low parking-orbit or transfer coast.
- Caveat: every flight above coasted in a low, near-circular parking orbit (about 90–100 n mi). I found no primary document for a coast along a transfer ellipse between two burns of the same stage other than the Titan-Centaur zero-g experiments.

**(e) Not found / not verified**
- Delta second-stage restart missions: nothing usable (the only hit, NTRS 19730019087 "Delta launch vehicle inertial guidance system (DIGS)", is a two-page summary with no coast information).
- Saturn IB S-IVB, Gemini Agena, Ranger, Ariane, IUS/PAM, modern user guides: not researched (time; most hosts unreachable).
- "Saturn V Flight Manual SA-507" and the Saturn "Astrionics System Handbook": not found on NTRS under those titles.
- A stated reason for the S-IVB local-horizontal attitude: not found.
- The lead time for the Titan-Centaur pre-burn reorientation, and any rate for the Centaur ATS "small incremental attitude changes": not stated.
- Which vector the Surveyor-era Centaur (AC-9, AC-12 to AC-15) held in the coast: not stated; AC-9 and AC-12 say steering commands were "discontinued" at cutoff while also reporting coast-phase steering signals.
- Later Saturn V flights (AS-504 to AS-512) were not checked; the Saturn evidence is AS-503 only.
- Printed page numbers marked "by offset" were computed from neighbouring pages, not read.
