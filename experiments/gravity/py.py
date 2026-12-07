import math,time,random
MU=3.986004418e14; RE=6378136.3
def mk(N):
    random.seed(1); C=[[0.0]*(N+2) for _ in range(N+2)]; S=[[0.0]*(N+2) for _ in range(N+2)]
    for n in range(2,N+1):
        for m in range(n+1):
            s=1e-5/n/n; C[n][m]=s*random.uniform(-1,1); S[n][m]=s*random.uniform(-1,1) if m else 0
    C[0][0]=1; C[2][0]=-4.84165143790815e-4; return C,S
def accel(N,C,S,r):
    x,y,z=r; rho=math.hypot(x,y); rr=math.hypot(rho,z); t=z/rr; u=rho/rr; lam=math.atan2(y,x)
    P=[[0.0]*(N+3) for _ in range(N+3)]; P[0][0]=1; P[1][1]=math.sqrt(3)*u
    for m in range(2,N+2): P[m][m]=u*math.sqrt((2*m+1)/(2*m))*P[m-1][m-1]
    for m in range(N+1):
        P[m+1][m]=math.sqrt(2*m+3)*t*P[m][m]
        for n in range(m+2,N+2):
            P[n][m]=math.sqrt((2*n-1)*(2*n+1)/((n-m)*(n+m)))*t*P[n-1][m]-math.sqrt((2*n+1)*(n+m-1)*(n-m-1)/((n-m)*(n+m)*(2*n-3)))*P[n-2][m]
    cm=[math.cos(m*lam) for m in range(N+1)]; sm=[math.sin(m*lam) for m in range(N+1)]
    dr=dp=dl=0; q=RE/rr; qn=1
    for n in range(N+1):
        sr=sp=sl=0
        for m in range(n+1):
            cs=C[n][m]*cm[m]+S[n][m]*sm[m]
            k=math.sqrt(n*(n+1)/2) if m==0 else math.sqrt((n-m)*(n+m+1))
            dP=(k*P[n][m+1] if m<n else 0)-m*(t/u)*P[n][m]
            sr+=P[n][m]*cs; sp+=dP*cs; sl+=m*P[n][m]*(S[n][m]*cm[m]-C[n][m]*sm[m])
        dr+=-(n+1)*qn*sr; dp+=qn*sp; dl+=qn*sl; qn*=q
    return dr,dp,dl
for N in (2,8,20,70):
    C,S=mk(N); it={2:20000,8:5000,20:1000,70:100}[N]; t0=time.perf_counter()
    for _ in range(it): accel(N,C,S,(4e6,3.5e6,3.9e6))
    dt=(time.perf_counter()-t0)/it; print(f"N={N:3d}  {dt*1e6:9.1f} us/eval  {1/dt:9.0f} evals/s")
