"""D1: 예시 로켓 크기 결정 계산 (로켓 방정식, 진공 비추력; 페어링은 보수적으로 2단 연소가 끝날 때까지 싣고 간다고 가정)."""
import math, sys
G0 = 9.80665

def dv_budget(stages, payload, fairing, fairing_stage=2):
    # stages: list of dict(dry, prop, isp_vac, isp_sl, thrust_vac), bottom first
    out = []; n = len(stages)
    for k in range(n):
        upper = sum(s["dry"] + s["prop"] for s in stages[k+1:])
        fair = fairing if (k + 1) <= fairing_stage else 0.0
        m0 = stages[k]["dry"] + stages[k]["prop"] + upper + payload + fair
        mf = m0 - stages[k]["prop"]
        dv = stages[k]["isp_vac"] * G0 * math.log(m0 / mf)
        tw = (stages[k]["thrust_vac"] * (stages[k]["isp_sl"] / stages[k]["isp_vac"] if k == 0 else 1.0)) / (m0 * G0)
        out.append((m0, mf, dv, tw))
    return out

def report(name, stages, payload, fairing, need):
    b = dv_budget(stages, payload, fairing)
    tot = sum(x[2] for x in b)
    print(f"{name}: 이륙질량 {b[0][0]/1000:.2f} t, 탑재 {payload} kg, 이상 Δv {tot:.0f} m/s, 합격선 {need:.0f} → 여유 {100*(tot/need-1):+.1f}%")
    for k, (m0, mf, dv, tw) in enumerate(b):
        s = stages[k]; sr = s["dry"] / (s["dry"] + s["prop"])
        print(f"   {k+1}단: 점화질량 {m0/1000:7.2f} t  Δv {dv:6.0f}  추력/중량 {tw:4.2f}{' (해면)' if k==0 else ''}  구조비 {sr:.3f}")
    return tot

A = [dict(dry=1250, prop=14500, isp_vac=312, isp_sl=285, thrust_vac=286e3),
     dict(dry=260,  prop=2600,  isp_vac=345, isp_sl=0,   thrust_vac=32e3)]
B = [dict(dry=9000, prop=125000, isp_vac=312, isp_sl=285, thrust_vac=2.60e6),
     dict(dry=2600, prop=30000,  isp_vac=345, isp_sl=0,   thrust_vac=480e3),
     dict(dry=700,  prop=6000,   isp_vac=345, isp_sl=0,   thrust_vac=80e3)]
if __name__ == "__main__":
    report("A (500 km, 51.6°)", A, 300, 120, 9397.4)
    report("B 저궤도 (400 km, 51.6°)", B, 5000, 900, 9455.1)
    report("B GTO (북위5°, 6°)", B, 1500, 900, 11878.3)
    # 길이: 등유/액체산소 혼합 밀도(O/F 2.56) 1,023.5 kg/m³, 탱크 길이 ×1.1(공간·격벽) + 엔진·단간부
    import math
    RHO = 1023.5
    for name, D, st, extra, fair_len in (("A", 1.4, A, [1.5, 1.4], 3.0), ("B", 3.0, B, [3.0, 3.0, 2.0], 8.0)):
        area = math.pi * (D/2)**2; tot = fair_len; parts = []
        for k, s_ in enumerate(st):
            L = s_["prop"] / RHO / area * 1.1 + extra[k]; tot += L; parts.append(f"{k+1}단 {L:.1f} m")
        print(f"{name}: 지름 {D} m, " + ", ".join(parts) + f", 페어링 {fair_len} m → 전체 {tot:.1f} m (세장비 {tot/D:.1f})")
