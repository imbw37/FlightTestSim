// 5-year lifetime: EGM2008 36x36 + Sun/Moon + SRP + drag (NRLMSISE-00 gtd7d, synthetic 11-yr F10.7 cycle)
#define main main_prop5
#include "prop5.c"
#undef main
#include "nrlmsise-00.h"
static double FMIN=70, FMAX=180, APC=15, PHASE0=0, BCOEF=0.022; // Cd*A/m [m^2/kg]
static const double YR=365.25*86400, CYC=11.0;
static double f107_of(double t){ double ph=fmod(PHASE0+t/(CYC*YR),1.0), r=4.0/11.0, g;
  if(ph<r) g=pow(sin(0.5*M_PI*ph/r),2); else g=pow(cos(0.5*M_PI*(ph-r)/(1-r)),2); return FMIN+(FMAX-FMIN)*g; }
static void geodetic(const double r[3],double*lat,double*lon,double*h){ const double a=6378137.0,f=1/298.257223563,e2=f*(2-f);
  double p=hypot(r[0],r[1]); *lon=atan2(r[1],r[0]); double la=atan2(r[2],p*(1-e2)),N=a;
  for(int i=0;i<6;i++){ double s=sin(la); N=a/sqrt(1-e2*s*s); double hh=p*cos(la)+(r[2]+e2*N*s)*s-N; la=atan2(r[2],p*(1-e2*N/(N+hh))); *h=hh; }
  *lat=la; double s=sin(la); N=a/sqrt(1-e2*s*s); *h=p*cos(la)+(r[2]+e2*N*s)*s-N; }
static struct nrlmsise_flags FL; static long NMSIS=0;
static double density(double t,const double ri[3],double*halt){ // ri inertial
  double th=WE*t,c=cos(th),s=sin(th),re[3]={c*ri[0]+s*ri[1],-s*ri[0]+c*ri[1],ri[2]},lat,lon,h; geodetic(re,&lat,&lon,&h); *halt=h;
  double sp[3]; body_pos(0,t,sp); double lam=fmod(2*M_PI*t/(365.256363*86400)+2.5,2*M_PI); if(lam<0)lam+=2*M_PI;
  double alpha=atan2(sp[1],sp[0]); double gha=fmod(th-alpha,2*M_PI); if(gha<0)gha+=2*M_PI;
  struct nrlmsise_input in={0}; struct nrlmsise_output out; double F=f107_of(t);
  in.doy=fmod(79.0+lam/(2*M_PI)*365.25,365.25)+1.0; /* continuous day of year (patched header) */ in.sec=fmod(gha/(2*M_PI)+0.5,1.0)*86400; in.alt=h/1000; in.g_lat=lat*180/M_PI;
  double lond=lon*180/M_PI; if(lond<0)lond+=360; in.g_long=lond; in.lst=fmod(in.sec/3600+lond/15,24); in.f107=F; in.f107A=F; in.ap=APC;
  FL.switches[0]=1; for(int i=1;i<24;i++) FL.switches[i]=1; gtd7d(&in,&FL,&out); NMSIS++; return out.d[5]; }
static int STOP=0; static double HSTOP=120e3;
static void fd(const Model*m,double t,const double*y,double*dy){ NEV++; deriv(m,t,y,dy);
  double h, rho=density(t,y,&h); double vr[3]={y[3]+WE*y[1],y[4]-WE*y[0],y[5]}, v=sqrt(vr[0]*vr[0]+vr[1]*vr[1]+vr[2]*vr[2]);
  double k=-0.5*rho*BCOEF*v; for(int i=0;i<3;i++) dy[3+i]+=k*vr[i]; }
typedef struct { FILE*fp; double day,acc,w,tprev,hmin; } Acc2;
static long dop853s(const Model*m,double*tp,double t1,double*y,double rtol,double h,Acc2*A){
  double t=*tp,K[13][6],yn[6],fy[6],tmp[6]; long nacc=0; fd(m,t,y,fy);
  while(t<t1 && !STOP){ if(t+h>t1) h=t1-t; int rej=0;
    for(;;){ memcpy(K[0],fy,sizeof fy);
      for(int s=1;s<12;s++){ for(int i=0;i<6;i++){ double a=0; for(int j=0;j<s;j++) a+=DA[s][j]*K[j][i]; tmp[i]=y[i]+h*a; } fd(m,t+DC[s]*h,tmp,K[s]); }
      for(int i=0;i<6;i++){ double a=0; for(int j=0;j<12;j++) a+=DB[j]*K[j][i]; yn[i]=y[i]+h*a; }
      fd(m,t+h,yn,K[12]);
      double rn=fmax(sqrt(y[0]*y[0]+y[1]*y[1]+y[2]*y[2]),sqrt(yn[0]*yn[0]+yn[1]*yn[1]+yn[2]*yn[2]));
      double vn=fmax(sqrt(y[3]*y[3]+y[4]*y[4]+y[5]*y[5]),sqrt(yn[3]*yn[3]+yn[4]*yn[4]+yn[5]*yn[5]));
      double e5=0,e3=0; for(int i=0;i<6;i++){ double sc=rtol*(i<3?rn:vn),a=0,b=0; for(int j=0;j<13;j++){a+=DE5[j]*K[j][i]; b+=DE3[j]*K[j][i];} a/=sc; b/=sc; e5+=a*a; e3+=b*b; }
      double en=(e5==0&&e3==0)?0:fabs(h)*e5/sqrt((e5+0.01*e3)*6);
      if(en<1){ double fac=en==0?10:fmin(10,0.9*pow(en,-1.0/8)); if(rej) fac=fmin(1,fac);
        t+=h; memcpy(y,yn,sizeof yn); memcpy(fy,K[12],sizeof fy); h*=fac; nacc++;
        double hh; density(t,y,&hh); NMSIS--; if(hh<A->hmin)A->hmin=hh; double w=t-A->tprev; A->tprev=t; A->acc+=w*hh; A->w+=w;
        if(t>=(A->day+1)*86400){ fprintf(A->fp,"%.0f %.3f %.2f\n",A->day+1,A->acc/A->w/1000,f107_of(t)); A->day+=1; A->acc=0; A->w=0; }
        if(hh<HSTOP) STOP=1; break; }
      h*=fmax(0.2,0.9*pow(en,-1.0/8)); rej=1; } }
  *tp=t; return nacc; }
int main(int argc,char**argv){ load("EGM2008_120.gfc");
  if(argc>1 && !strcmp(argv[1],"doystep")){ // size of daily step from integer doy at 400 km
    double mx=0; int md=0; for(int d=1;d<365;d++){ struct nrlmsise_input in={0}; struct nrlmsise_output o1,o2; in.sec=43200; in.alt=400; in.g_lat=45; in.g_long=0; in.lst=12; in.f107=in.f107A=150; in.ap=15;
      FL.switches[0]=1; for(int i=1;i<24;i++) FL.switches[i]=1; in.doy=d; gtd7d(&in,&FL,&o1); in.doy=d+1; gtd7d(&in,&FL,&o2); double r=fabs(o2.d[5]/o1.d[5]-1); if(r>mx){mx=r;md=d;} }
    printf("정수 doy 하루 계단: 400 km 최대 %.3f%% (doy %d)\n",100*mx,md); return 0; }
  double alt=atof(argv[1])*1e3, inc=atof(argv[2]); PHASE0=atof(argv[3]); double years=atof(argv[4]);
  Model m={36,0,0,1,1,1}; double y[6]; kep2rv(6378137.0+alt,0.0005,inc*M_PI/180,0.3,0.2,0,y);
  char fn[128]; sprintf(fn,"life_h%.0f_i%.1f_p%.3f.txt",alt/1e3,inc,PHASE0); Acc2 A={0}; A.fp=fopen(fn,"w"); A.hmin=1e9;
  double t=0,t0=now(); NEV=0; dop853s(&m,&t,years*YR,y,1e-12,30,&A); fclose(A.fp);
  printf("%s  %s  수명=%s%.1f일(%.2f년)  F10.7(0)=%.0f  계산=%.1fs  힘계산=%ld  MSIS=%ld\n",fn,STOP?"재진입":"생존",STOP?"":">",t/86400,t/YR,f107_of(0),now()-t0,NEV,NMSIS); }
