import numpy as np, math, os
D=os.path.join(os.path.dirname(os.path.abspath(__file__)),"results")
def L(o,N,z,t):
    f=f"{D}/long_o{o}_N{N}_z{z}_t{t}.txt"
    if not (os.path.exists(f) and os.path.getsize(f)>0): return None
    rows=[list(map(float,l.split())) for l in open(f) if len(l.split())==9]
    return np.array(rows) if rows else None
deg=180/math.pi
yrs=[365,730,1096,1461,1826]
# columns: 0 day,1 a,2 ex,3 ey,4 i,5 raan_unw,6 lon,7 rp_alt,8 e
print("=== SSO 561 km (15 rev/day 근처), 5년, 일평균 요소, 기준 EGM2008 120x120 + 태양/달 + SRP")
ref=L(0,120,0,1)
for lab,(N,z,t) in [("J2만",(2,1,1)),("8x8",(8,0,1)),("20x20",(20,0,1)),("36x36",(36,0,1)),("70x70",(70,0,1)),("36x36, 태양/달 없음",(36,0,0))]:
    d=L(0,N,z,t)
    if d is None or ref is None: print(lab,"(없음)"); continue
    n=min(len(d),len(ref)); r=ref[:n]; x=d[:n]
    da=np.max(np.abs(x[:,1]-r[:,1])); di=np.max(np.abs(x[:,4]-r[:,4]))*deg; dO=np.max(np.abs(x[:,5]-r[:,5]))*deg
    de=np.max(np.hypot(x[:,2]-r[:,2],x[:,3]-r[:,3]))
    print(f"  {lab:20s} max|Δa|={da:8.1f} m  max|Δi|={di:.5f}°  max|ΔRAAN|={dO:.4f}° (LTAN {dO*4:.2f}분)  max|Δe벡터|={de:.2e}")
if ref is not None:
    print("  기준의 i(°) 연별:", [round(ref[k-1,4]*deg,4) for k in yrs if k<=len(ref)], " e 범위:", f"{ref[:,8].min():.5f}~{ref[:,8].max():.5f}")
    d=L(0,36,0,0)
    if d is not None: print("  태양/달 없음 i(°) 연별:", [round(d[k-1,4]*deg,4) for k in yrs if k<=len(d)])
print("\n=== GEO (경도 0°에서 시작), 5년")
ref=L(1,120,0,1)
for lab,(N,z,t) in [("120x120 (기준)",(120,0,1)),("J2만",(2,1,1)),("4x4",(4,0,1)),("8x8",(8,0,1)),("8x8, 태양/달 없음",(8,0,0))]:
    d=L(1,N,z,t)
    if d is None: print(lab,"(없음)"); continue
    lon=np.unwrap(d[:,6])*deg
    print(f"  {lab:18s} 경도 연별(°): {[round(lon[k-1],1) for k in yrs if k<=len(d)]}  경도범위 {lon.min():.1f}~{lon.max():.1f}  i 연별(°): {[round(d[k-1,4]*deg,3) for k in yrs if k<=len(d)]}")
print("\n=== Molniya (a=26560 km, e=0.74, i=63.4°, 근지점 고도 527 km에서 시작), 5년")
for lab,(N,z,t) in [("120x120 (기준)",(120,0,1)),("J2만",(2,1,1)),("8x8",(8,0,1)),("36x36",(36,0,1)),("36x36, 태양/달 없음",(36,0,0))]:
    d=L(2,N,z,t)
    if d is None: print(lab,"(없음)"); continue
    rp=d[:,7]/1e3
    print(f"  {lab:20s} 근지점고도 연별(km): {[round(rp[k-1],1) for k in yrs if k<=len(d)]}  최저 {rp.min():.1f} km   ω변화 {((math.atan2(d[-1,3],d[-1,2])-math.atan2(d[0,3],d[0,2]))*deg):+.3f}°")
