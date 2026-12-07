#include <time.h>
#include "gravlib.h"
#include "dop853.h"
static long NEV=0;
static void f(const Model*m,double t,const double*y,double*dy){ NEV++; deriv(m,t,y,dy); }
static double now(){ struct timespec ts; clock_gettime(CLOCK_MONOTONIC,&ts); return ts.tv_sec+1e-9*ts.tv_nsec; }
typedef void (*cb_t)(double t,const double*y,void*ud);
// DOP853 (port of SciPy's step control). Error scale: rtol*|r| for position, rtol*|v| for velocity.
static long dop853(const Model*m,double t,double t1,double*y,double rtol,double h,cb_t cb,void*ud){
  double K[13][6],yn[6],fy[6],tmp[6]; long nacc=0; f(m,t,y,fy);
  while(t<t1){ if(t+h>t1) h=t1-t; int rej=0;
    for(;;){ memcpy(K[0],fy,sizeof fy);
      for(int s=1;s<12;s++){ for(int i=0;i<6;i++){ double a=0; for(int j=0;j<s;j++) a+=DA[s][j]*K[j][i]; tmp[i]=y[i]+h*a; } f(m,t+DC[s]*h,tmp,K[s]); }
      for(int i=0;i<6;i++){ double a=0; for(int j=0;j<12;j++) a+=DB[j]*K[j][i]; yn[i]=y[i]+h*a; }
      f(m,t+h,yn,K[12]);
      double rn=fmax(sqrt(y[0]*y[0]+y[1]*y[1]+y[2]*y[2]),sqrt(yn[0]*yn[0]+yn[1]*yn[1]+yn[2]*yn[2]));
      double vn=fmax(sqrt(y[3]*y[3]+y[4]*y[4]+y[5]*y[5]),sqrt(yn[3]*yn[3]+yn[4]*yn[4]+yn[5]*yn[5]));
      double e5=0,e3=0; for(int i=0;i<6;i++){ double sc=rtol*(i<3?rn:vn),a=0,b=0; for(int j=0;j<13;j++){a+=DE5[j]*K[j][i]; b+=DE3[j]*K[j][i];} a/=sc; b/=sc; e5+=a*a; e3+=b*b; }
      double en = (e5==0&&e3==0)?0: fabs(h)*e5/sqrt((e5+0.01*e3)*6);
      if(en<1){ double fac= en==0?10: fmin(10,0.9*pow(en,-1.0/8)); if(rej) fac=fmin(1,fac);
        t+=h; memcpy(y,yn,sizeof yn); memcpy(fy,K[12],sizeof fy); h*=fac; nacc++; if(cb)cb(t,y,ud); break; }
      h*=fmax(0.2,0.9*pow(en,-1.0/8)); rej=1; } }
  return nacc; }
static void kep2rv(double a,double e,double inc,double raan,double w,double nu,double*y){
  double p=a*(1-e*e), r=p/(1+e*cos(nu)), ci=cos(inc),si=sin(inc),cO=cos(raan),sO=sin(raan);
  double xp=r*cos(nu),yp=r*sin(nu),vx=-sqrt(GM/p)*sin(nu),vy=sqrt(GM/p)*(e+cos(nu));
  double cw=cos(w),sw=sin(w); double P[3]={cO*cw-sO*sw*ci, sO*cw+cO*sw*ci, sw*si}, Q[3]={-cO*sw-sO*cw*ci, -sO*sw+cO*cw*ci, cw*si};
  for(int i=0;i<3;i++){ y[i]=xp*P[i]+yp*Q[i]; y[3+i]=vx*P[i]+vy*Q[i]; } }
static double jacobi(int N,double t,const double*y){ double th=WE*t,c=cos(th),s=sin(th),re[3]={c*y[0]+s*y[1],-s*y[0]+c*y[1],y[2]},a[3],U;
  grav(N,0,re,a,&U); return 0.5*(y[3]*y[3]+y[4]*y[4]+y[5]*y[5]) - U - WE*(y[0]*y[4]-y[1]*y[3]); }
int main(int argc,char**argv){
  load("EGM2008_120.gfc"); const char*mode=argc>1?argv[1]:"";
  if(!strcmp(mode,"kepler")){ // validate DOP853 port vs analytic two-body
    Model pm={0,1,0,0,0,1}; double a=7000e3,e=0.1,y[6]; kep2rv(a,e,0.9,0.3,0.5,0.0,y);
    double n=sqrt(GM/(a*a*a)),T=10*86400; for(double rt=1e-9;rt>=1e-13;rt/=10){ double yy[6]; memcpy(yy,y,sizeof y); NEV=0; dop853(&pm,0,T,yy,rt,60,NULL,NULL);
      double M=fmod(n*T,2*M_PI),E=M; for(int k=0;k<50;k++) E-= (E-e*sin(E)-M)/(1-e*cos(E));
      double nu=2*atan2(sqrt(1+e)*sin(E/2),sqrt(1-e)*cos(E/2)), ye[6]; kep2rv(a,e,0.9,0.3,0.5,nu,ye);
      printf("kepler 10d rtol=%.0e  |dr|=%.3e m  evals=%ld\n",rt,sqrt(pow(yy[0]-ye[0],2)+pow(yy[1]-ye[1],2)+pow(yy[2]-ye[2],2)),NEV); } }
  if(!strcmp(mode,"jacobi")){ // integrator consistency: Jacobi integral drift, rotating 36x36 field, LEO 300 km
    int N=argc>2?atoi(argv[2]):36; double days=argc>3?atof(argv[3]):10;
    Model g={N,0,0,0,0,1}; double a=6678137.0;
    double rlo=argc>4?atof(argv[4]):1e-9, rhi=argc>4?atof(argv[4]):1e-13; for(double rt=rlo;rt>=rhi*0.99;rt/=10){ double y[6]; kep2rv(a,0.001,51.6*M_PI/180,0,0,0,y); double H0=jacobi(N,0,y); NEV=0; double t0=now();
      dop853(&g,0,days*86400,y,rt,30,NULL,NULL); double dH=jacobi(N,days*86400,y)-H0;
      printf("N=%d %4.0fd rtol=%.0e  dH=%+.3e J/kg -> equiv da=%+.4f m (per 5yr if linear: %+.2f m)  evals/day=%.0f  %.2fs\n",N,days,rt,dH,2*a*a*dH/GM,2*a*a*dH/GM*1826.25/days,NEV/days,now()-t0); } }
  if(!strcmp(mode,"cost")){ // evals/day and wall time per simulated day; gravity N + Sun/Moon + SRP
    double rtol=atof(argv[2]); double days=argc>3?atof(argv[3]):2;
    struct{const char*n;double a,e,i;} orb[]={{"LEO 300km i51.6",6678137,0.0005,51.6},{"SSO 550km i97.6",6928137,0.001,97.6},
      {"LEO 1200km i87.4",7578137,0.001,87.4},{"MEO 20200km i55",26559700,0.002,55},{"GEO",42164170,0.0002,0.05},
      {"GTO 250x35786 i28.5",24396137,0.7306,28.5},{"Molniya i63.4",26560000,0.74,63.4}};
    int Ns[]={2,8,20,36,70,120};
    printf("%-22s","orbit \\ N"); for(int k=0;k<6;k++) printf(" %16d",Ns[k]); printf("   [evals/day | sec per 5yr]\n");
    for(int o=0;o<7;o++){ printf("%-22s",orb[o].n);
      for(int k=0;k<6;k++){ Model m={Ns[k],Ns[k]==2,0,1,1,1}; double y[6]; kep2rv(orb[o].a,orb[o].e,orb[o].i*M_PI/180,0.3,0.2,0,y);
        NEV=0; double t0=now(); dop853(&m,0,days*86400,y,rtol,30,NULL,NULL); double w=now()-t0;
        printf(" %7.0f|%7.0fs",NEV/days,w/days*1826.25); fflush(stdout); }
      printf("\n"); } }
}
