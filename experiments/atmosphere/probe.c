#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include "nrlmsise-00.h"
static const double KB=1.380649e-23;
static struct nrlmsise_flags FL;
static void setfl(){ FL.switches[0]=1; for(int i=1;i<24;i++) FL.switches[i]=1; }
// returns rho [kg/m3] (gtd7d), T [K], p [Pa]
static void msis(double alt,double lat,double lon,int doy,double sec,double f107,double f107a,double ap,double*rho,double*T,double*p){
  struct nrlmsise_input in={0}; struct nrlmsise_output out; in.year=0; in.doy=doy; in.sec=sec; in.alt=alt; in.g_lat=lat; in.g_long=lon;
  in.lst=sec/3600.0+lon/15.0; in.f107=f107; in.f107A=f107a; in.ap=ap; setfl(); gtd7d(&in,&FL,&out);
  *rho=out.d[5]; *T=out.t[1]; double n=out.d[0]+out.d[1]+out.d[2]+out.d[3]+out.d[4]+out.d[6]+out.d[7]; *p=n*KB*(*T); }
static void us76(double h,double*T,double*p,double*rho){ // 0..86 km geometric
  const double r0=6356.766, Hb[]={0,11,20,32,47,51,71,84.852}, Lb[]={-6.5,0,1.0,2.8,0,-2.8,-2.0};
  double H=r0*h/(r0+h), Tb=288.15, Pb=101325, g0=9.80665, M=0.0289644, R=8.31432; int i=0;
  for(;i<7;i++){ double Ht=fmin(H,Hb[i+1]); double dH=(Ht-Hb[i])*1000, L=Lb[i]/1000, Tt=Tb+L*dH;
    double Pt= L==0? Pb*exp(-g0*M*dH/(R*Tb)) : Pb*pow(Tb/Tt,g0*M/(R*L)); if(H<=Hb[i+1]){ *T=Tt;*p=Pt;break;} Tb=Tt;Pb=Pt; }
  *rho=(*p)*M/(R*(*T)); }
int main(){
  double rho,T,p,r2,T2,p2;
  printf("== (1) 해수면·저고도 타당성: MSIS(45N, 0E, doy 80, 12h UT, F10.7=150, Ap=4) vs US76\n");
  printf("%6s %10s %10s %10s | %10s %10s %10s | %8s\n","h[km]","T","p[Pa]","rho","T76","p76","rho76","rho/r76");
  double hs[]={0,5,11,20,32,47,51,71,80,86};
  for(int i=0;i<10;i++){ msis(hs[i],45,0,80,43200,150,150,4,&rho,&T,&p); us76(hs[i],&T2,&p2,&r2);
    printf("%6.1f %10.2f %10.4g %10.4g | %10.2f %10.4g %10.4g | %8.3f\n",hs[i],T,p,rho,T2,p2,r2,rho/r2); }
  printf("\n== (2) F10.7/Ap 민감도: rho(조건)/rho(F10.7=150,Ap=4), 45N 0E doy80 12h\n%7s %9s %9s %9s %9s\n","h[km]","F=70","F=250","Ap=15","Ap=50");
  double hh[]={0,20,50,70,75,80,85,90,100,120,150,200,300,400,500,600,800,1000,1500,2000,3000};
  for(int i=0;i<21;i++){ double r0_,ra,rb,rc,rd,t,pp; msis(hh[i],45,0,80,43200,150,150,4,&r0_,&t,&pp);
    msis(hh[i],45,0,80,43200,70,70,4,&ra,&t,&pp); msis(hh[i],45,0,80,43200,250,250,4,&rb,&t,&pp);
    msis(hh[i],45,0,80,43200,150,150,15,&rc,&t,&pp); msis(hh[i],45,0,80,43200,150,150,50,&rd,&t,&pp);
    printf("%7.0f %9.4f %9.4f %9.4f %9.4f   rho(150)=%.3e\n",hh[i],ra/r0_,rb/r0_,rc/r0_,rd/r0_,r0_); }
  printf("\n== (3) 연속성: 0~1000 km를 1 m 간격으로 훑어 인접 점 사이 ln(rho) 변화의 이상치 (F10.7=70/250 각각)\n");
  for(int k=0;k<2;k++){ double F=k?250:70, prev=0, prevT=0, worst=0, wh=0, worstT=0, wTh=0; double base;
    for(long i=0;i<=1000000;i++){ double h=i*0.001; msis(h,45,0,80,43200,F,F,4,&rho,&T,&p);
      double l=log(rho); if(i>0){ double d=fabs(l-prev); if(d>worst){worst=d;wh=h;} double dt=fabs(T-prevT); if(dt>worstT){worstT=dt;wTh=h;} } prev=l; prevT=T; }
    printf("  F10.7=%3.0f: 1 m당 최대 |Δln rho|=%.2e (h=%.3f km), 최대 |ΔT|=%.3f K (h=%.3f km)\n",F,worst,wh,worstT,wTh); }
  printf("\n== (4) 호출 비용 (gtd7d)\n");
  { srand(1); int N=2000000; double acc=0; clock_t c0=clock();
    for(int i=0;i<N;i++){ double h=(rand()/(double)RAND_MAX)*1000; msis(h,(rand()/(double)RAND_MAX)*180-90,(rand()/(double)RAND_MAX)*360,1+i%365,(i%86400),150,150,15,&rho,&T,&p); acc+=rho; }
    double s=(double)(clock()-c0)/CLOCKS_PER_SEC; printf("  0~1000 km 무작위: %.2f us/call (chk %.3e)\n",1e6*s/N,acc);
    acc=0; c0=clock(); for(int i=0;i<N;i++){ msis(300+200*(rand()/(double)RAND_MAX),45,(i%360),1+i%365,(i%86400),150,150,15,&rho,&T,&p); acc+=rho; }
    s=(double)(clock()-c0)/CLOCKS_PER_SEC; printf("  300~500 km: %.2f us/call\n",1e6*s/N); }
}
