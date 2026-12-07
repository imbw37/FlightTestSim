// Truncation study: EGM2008 (to 120x120) truth vs truncated fields; plus drag/3rd-body/SRP context.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#define NM 121
static double C[NM+2][NM+2],S[NM+2][NM+2],A_[NM+3][NM+3],B_[NM+3][NM+3];
static const double GM=3.986004415e14, RE=6378136.3, WE=7.292115e-5;
static void load(const char*f){ FILE*fp=fopen(f,"r"); char ln[512];
  while(fgets(ln,512,fp)){ if(strncmp(ln,"gfc",3))continue; int n,m; char c[64],s[64];
    sscanf(ln,"gfc %d %d %63s %63s",&n,&m,c,s); for(char*p=c;*p;p++)if(*p=='d')*p='e'; for(char*p=s;*p;p++)if(*p=='d')*p='e';
    C[n][m]=atof(c); S[n][m]=atof(s);} fclose(fp);
  for(int n=2;n<=NM+1;n++)for(int m=0;m<n-1;m++){
    A_[n][m]=sqrt((2.0*n-1)*(2.0*n+1)/((double)(n-m)*(n+m)));
    B_[n][m]=sqrt((2.0*n+1)*(n+m-1.0)*(n-m-1.0)/((double)(n-m)*(n+m)*(2.0*n-3)));}
}
// N: max degree; zonal_only: ignore m>0 ; returns ECEF accel (and potential in *U if non-null)
static void grav(int N,int zonal_only,const double r[3],double a[3],double*U){
  static double P[NM+3][NM+3];
  double x=r[0],y=r[1],z=r[2],rho=sqrt(x*x+y*y),rr=sqrt(rho*rho+z*z),t=z/rr,u=rho/rr,lam=atan2(y,x);
  int M = zonal_only?0:N;
  P[0][0]=1; P[1][1]=sqrt(3.0)*u;
  for(int m=2;m<=M+1;m++) P[m][m]=u*sqrt((2.0*m+1)/(2.0*m))*P[m-1][m-1];
  for(int m=0;m<=M;m++){ P[m+1][m]=sqrt(2.0*m+3)*t*P[m][m];
    for(int n=m+2;n<=N+1;n++) P[n][m]=A_[n][m]*t*P[n-1][m]-B_[n][m]*P[n-2][m]; }
  if(zonal_only){ // m=1 column needed for d/dphi of m=0 terms
    P[1][1]=sqrt(3.0)*u; P[2][1]=sqrt(5.0)*t*P[1][1];
    for(int n=3;n<=N+1;n++) P[n][1]=A_[n][1]*t*P[n-1][1]-B_[n][1]*P[n-2][1]; }
  double cm[NM+2],sm[NM+2]; cm[0]=1;sm[0]=0; double cl=cos(lam),sl=sin(lam);
  for(int m=1;m<=M;m++){cm[m]=cm[m-1]*cl-sm[m-1]*sl; sm[m]=sm[m-1]*cl+cm[m-1]*sl;}
  double dr=0,dp=0,dl=0,uu=0,q=RE/rr,qn=1;
  for(int n=0;n<=N;n++){ double sr=0,sp=0,sl2=0; int mm = n<M?n:M;
    for(int m=0;m<=mm;m++){ double cs=C[n][m]*cm[m]+S[n][m]*sm[m];
      double k=(m==0)?sqrt(n*(n+1)/2.0):sqrt((double)(n-m)*(n+m+1));
      double dP=(m<n?k*P[n][m+1]:0)-m*(t/u)*P[n][m];
      sr+=P[n][m]*cs; sp+=dP*cs; sl2+=m*P[n][m]*(S[n][m]*cm[m]-C[n][m]*sm[m]); }
    uu+=qn*sr; dr+=-(n+1)*qn*sr; dp+=qn*sp; dl+=qn*sl2; qn*=q; }
  double f=GM/rr; if(U)*U=f*uu; dr*=f/rr; dp*=f; dl*=f;
  double ar=dr,ap=dp/rr,al=dl/(rr*u);
  a[0]=(ar*u-ap*t)*cos(lam)-al*sin(lam); a[1]=(ar*u-ap*t)*sin(lam)+al*cos(lam); a[2]=ar*t+ap*u;
}
// ---- model config
typedef struct { int N, zonal, drag, third, srp; double rhofac; } Model;
static double Bc=2.2*0.01; // Cd*A/m [m^2/kg]
static double dens(double hkm){ // Vallado exponential model (subset)
  static const double h0[]={200,250,300,350,400,450,500,600,700,800,900,1000};
  static const double r0[]={2.789e-10,7.248e-11,2.418e-11,9.518e-12,3.725e-12,1.585e-12,6.967e-13,1.454e-13,3.614e-14,1.170e-14,5.245e-15,3.019e-15};
  static const double H[]={37.105,45.546,53.628,53.298,58.515,60.828,63.822,71.835,88.667,124.64,181.05,268.00};
  int i=0; while(i<11 && hkm>=h0[i+1]) i++; if(hkm<150) return 0; return r0[i]*exp(-(hkm-h0[i])/H[i]); }
static void body_pos(int moon,double t,double p[3]){ // crude circular ephemerides in equatorial frame
  double eps=23.44*M_PI/180, d,T,inc; if(moon){d=3.844e8;T=27.321661*86400;inc=5.145*M_PI/180;} else {d=1.495978707e11;T=365.256363*86400;inc=0;}
  double th=2*M_PI*t/T + (moon?1.0:2.5); double x=d*cos(th), y=d*sin(th)*cos(inc), zz=d*sin(th)*sin(inc);
  p[0]=x; p[1]=y*cos(eps)-zz*sin(eps); p[2]=y*sin(eps)+zz*cos(eps); }
static void deriv(const Model*md,double t,const double s[6],double ds[6]){
  double th=WE*t, c=cos(th), sn=sin(th), re[3]={c*s[0]+sn*s[1],-sn*s[0]+c*s[1],s[2]}, ae[3];
  grav(md->N,md->zonal,re,ae,NULL);
  double a[3]={c*ae[0]-sn*ae[1], sn*ae[0]+c*ae[1], ae[2]};
  if(md->drag){ double r=sqrt(s[0]*s[0]+s[1]*s[1]+s[2]*s[2]); double vr[3]={s[3]+WE*s[1],s[4]-WE*s[0],s[5]};
    double v=sqrt(vr[0]*vr[0]+vr[1]*vr[1]+vr[2]*vr[2]); double k=-0.5*md->rhofac*dens((r-6378137.0)/1000)*Bc*v;
    for(int i=0;i<3;i++)a[i]+=k*vr[i]; }
  if(md->third){ for(int b=0;b<2;b++){ double p[3],mu=b?4.9028e12:1.32712440018e20; body_pos(b,t,p);
      double d[3]={p[0]-s[0],p[1]-s[1],p[2]-s[2]}, dn=sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]), pn=sqrt(p[0]*p[0]+p[1]*p[1]+p[2]*p[2]);
      for(int i=0;i<3;i++) a[i]+=mu*(d[i]/(dn*dn*dn)-p[i]/(pn*pn*pn)); } }
  if(md->srp){ double p[3]; body_pos(0,t,p); double pn=sqrt(p[0]*p[0]+p[1]*p[1]+p[2]*p[2]); double k=-4.56e-6*1.3*0.01/pn;
    for(int i=0;i<3;i++) a[i]+=k*p[i]; }
  ds[0]=s[3];ds[1]=s[4];ds[2]=s[5];ds[3]=a[0];ds[4]=a[1];ds[5]=a[2]; }
static void rk4(const Model*md,double t,double s[6],double h){ double k1[6],k2[6],k3[6],k4[6],tmp[6];
  deriv(md,t,s,k1); for(int i=0;i<6;i++)tmp[i]=s[i]+0.5*h*k1[i];
  deriv(md,t+0.5*h,tmp,k2); for(int i=0;i<6;i++)tmp[i]=s[i]+0.5*h*k2[i];
  deriv(md,t+0.5*h,tmp,k3); for(int i=0;i<6;i++)tmp[i]=s[i]+h*k3[i];
  deriv(md,t+h,tmp,k4); for(int i=0;i<6;i++) s[i]+=h/6*(k1[i]+2*k2[i]+2*k3[i]+k4[i]); }
