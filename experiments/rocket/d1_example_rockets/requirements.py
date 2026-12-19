"""D1: 목표 궤도별 필요 속도증분 (내부 일관성 기준, 계획 2 합격 기준의 정의).
필요 = (투입 지점 관성 속도) - (발사장 자전 속도의 발사 방향 성분) + 손실 여유 1.8 km/s, 합격선은 여기에 3% 여유.
"""
import math
MU = 3.986004415e14; RE = 6378137.0; W = 7.292115e-5; LOSS = 1800.0; MARGIN = 0.03

def required(name, rp_alt_km, ra_alt_km, inc_deg, lat_deg):
    rp = RE + rp_alt_km * 1e3; ra = RE + ra_alt_km * 1e3; a = (rp + ra) / 2
    v_ins = math.sqrt(MU * (2 / rp - 1 / a))                      # 근지점(투입점) 관성 속도
    lat = math.radians(lat_deg); inc = math.radians(inc_deg)
    sin_az = math.cos(inc) / math.cos(lat)                         # 관성 발사 방위각 (북쪽 기준)
    v_site = W * RE * math.cos(lat)
    v_gain = v_site * sin_az                                       # 자전 속도의 발사 방향 성분
    need = v_ins - v_gain + LOSS
    print(f"{name:34s} v_ins {v_ins:8.1f}  자전이득 {v_gain:6.1f}  필요 {need:8.1f}  합격선(+3%) {need*(1+MARGIN):8.1f} m/s  (방위각 {math.degrees(math.asin(sin_az)):.1f}°)")
    return need * (1 + MARGIN)

if __name__ == "__main__":
    required("A: 500 km 원궤도, i51.6, 북위35", 500, 500, 51.6, 35.0)
    required("B: 400 km 원궤도, i51.6, 북위35", 400, 400, 51.6, 35.0)
    required("B: GTO 250x35786, i6, 북위5", 250, 35786, 6.0, 5.0)
