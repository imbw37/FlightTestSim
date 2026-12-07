#include <stdio.h>
#include <math.h>
#include "nrlmsise-00.h"
static struct nrlmsise_flags FL;
static double rho_at(double alt,double F,double ap,double*T){ struct nrlmsise_input in={0}; struct nrlmsise_output out;
  in.doy=80; in.sec=43200; in.alt=alt; in.g_lat=45; in.g_long=0; in.lst=12; in.f107=F; in.f107A=F; in.ap=ap;
  FL.switches[0]=1; for(int i=1;i<24;i++) FL.switches[i]=1; gtd7d(&in,&FL,&out); *T=out.t[1]; return out.d[5]; }
int main(){ double T1,T2;
  printf("경계 전후 값 점프 (h-1mm vs h+1mm):\n");
  double hb[]={32.5,72.5,120.0,123.435,123.436,123.437};
  for(int k=0;k<2;k++){ double F=k?250:70;
    for(int i=0;i<6;i++){ double h=hb[i]; double a=rho_at(h-1e-6,F,4,&T1), b=rho_at(h+1e-6,F,4,&T2);
      printf("  F=%3.0f h=%8.3f km: rho %+.3f%%  T %+.3f K\n",F,h,100*(b/a-1),T2-T1); } }
  // find exact location of the jump near 123.4 km by bisection on large local change
  double lo=123.40, hi=123.47; for(int it=0;it<60;it++){ double mid=0.5*(lo+hi);
    double a=rho_at(lo,70,4,&T1), m=rho_at(mid,70,4,&T2); double c=log(m/a)/(mid-lo), ref=log(rho_at(lo+1e-4,70,4,&T1)/rho_at(lo,70,4,&T2))/1e-4;
    if(fabs(c-ref)>0.5*fabs(ref)) hi=mid; else lo=mid; }
  printf("  123 km 부근 점프 위치 ~ %.6f km\n",0.5*(lo+hi));
  { double a=rho_at(0.5*(lo+hi)-1e-7,70,4,&T1), b=rho_at(0.5*(lo+hi)+1e-7,70,4,&T2); printf("  그 위치 전후: rho %+.4f%%, T %+.4f K\n",100*(b/a-1),T2-T1); }
  printf("고고도 동작 (F10.7=150, Ap=15):\n");
  double hh[]={1000,2000,5000,10000,20000,35786,50000};
  for(int i=0;i<7;i++){ double r=rho_at(hh[i],150,15,&T1); printf("  %6.0f km: rho=%.3e kg/m3  T=%.1f K\n",hh[i],r,T1); }
}
