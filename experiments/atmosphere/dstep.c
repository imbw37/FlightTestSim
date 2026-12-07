#include <stdio.h>
#include <math.h>
#include "nrlmsise-00.h"
int main(){ struct nrlmsise_flags FL; FL.switches[0]=1; for(int i=1;i<24;i++) FL.switches[i]=1; double mx=0,prev=0;
  for(int k=0;k<=365*1000;k++){ double d=1+k/1000.0; struct nrlmsise_input in={0}; struct nrlmsise_output o; in.doy=d; in.sec=43200; in.alt=400; in.g_lat=45; in.g_long=0; in.lst=12; in.f107=in.f107A=150; in.ap=15;
    gtd7d(&in,&FL,&o); if(k){ double r=fabs(o.d[5]/prev-1); if(r>mx)mx=r; } prev=o.d[5]; }
  printf("연속 doy: 1/1000일 간격 최대 밀도 변화 %.5f%%  (하루 환산 최대 ~%.3f%%)\n",100*mx,100*mx*1000); }
