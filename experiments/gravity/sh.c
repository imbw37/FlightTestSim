// Benchmark: fully-normalized spherical-harmonic gravity acceleration, degree/order N.
// Cost depends only on N (coefficient values are synthetic, Kaula-like).
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#define NMAX 400
static double C[NMAX+2][NMAX+2], S[NMAX+2][NMAX+2], P[NMAX+3][NMAX+3];
static double A[NMAX+3][NMAX+3], B[NMAX+3][NMAX+3];
static const double MU=3.986004418e14, RE=6378136.3;
static void init(int N){
  srand(1);
  for(int n=0;n<=N;n++)for(int m=0;m<=n;m++){
    double s = n<2?0: 1e-5/(double)(n*n);
    C[n][m]=s*((rand()/(double)RAND_MAX)*2-1); S[n][m]= m? s*((rand()/(double)RAND_MAX)*2-1):0;
  }
  C[0][0]=1; C[2][0]=-4.84165143790815e-4;
  for(int n=2;n<=N+1;n++)for(int m=0;m<n-1;m++){
    A[n][m]=sqrt((2.0*n-1)*(2.0*n+1)/((double)(n-m)*(n+m)));
    B[n][m]=sqrt((2.0*n+1)*(n+m-1.0)*(n-m-1.0)/((double)(n-m)*(n+m)*(2.0*n-3)));
  }
}
static void accel(int N,const double r[3],double a[3]){
  double x=r[0],y=r[1],z=r[2], rho2=x*x+y*y, rr=sqrt(rho2+z*z), rho=sqrt(rho2);
  double t=z/rr, u=rho/rr, lam=atan2(y,x);
  // normalized Legendre P[n][m](t), up to degree N+1 for derivative
  P[0][0]=1; P[1][1]=sqrt(3.0)*u;
  for(int m=2;m<=N+1;m++) P[m][m]=u*sqrt((2.0*m+1)/(2.0*m))*P[m-1][m-1];
  for(int m=0;m<=N;m++){ P[m+1][m]=sqrt(2.0*m+3)*t*P[m][m];
    for(int n=m+2;n<=N+1;n++) P[n][m]=A[n][m]*t*P[n-1][m]-B[n][m]*P[n-2][m]; }
  double dr=0,dphi=0,dlam=0, q=RE/rr, qn=1;
  double cm[NMAX+2], sm[NMAX+2]; cm[0]=1; sm[0]=0; double cl=cos(lam), sl=sin(lam);
  for(int m=1;m<=N;m++){ cm[m]=cm[m-1]*cl-sm[m-1]*sl; sm[m]=sm[m-1]*cl+cm[m-1]*sl; }
  for(int n=0;n<=N;n++){
    double sr=0,sp=0,sl2=0;
    for(int m=0;m<=n;m++){
      double cs=C[n][m]*cm[m]+S[n][m]*sm[m];
      double k = (m==0)? sqrt(n*(n+1)/2.0) : sqrt((double)(n-m)*(n+m+1));
      double dP = (m<n? k*P[n][m+1]:0) - m*(t/u)*P[n][m];
      sr+=P[n][m]*cs; sp+=dP*cs; sl2+=m*P[n][m]*(S[n][m]*cm[m]-C[n][m]*sm[m]);
    }
    dr += -(n+1)*qn*sr; dphi += qn*sp; dlam += qn*sl2; qn*=q;
  }
  double f=MU/rr; dr*=f/rr; dphi*=f; dlam*=f;
  double ar=dr, ap=dphi/rr, al=dlam/(rr*u);
  a[0]=(ar*u-ap*t)*cos(lam)-al*sin(lam);
  a[1]=(ar*u-ap*t)*sin(lam)+al*cos(lam);
  a[2]= ar*t+ap*u;
}
int main(){
  int Ns[]={2,4,8,20,36,50,70,120,200,360};
  init(360);
  printf("%5s %12s %14s\n","N","us/eval","evals/sec");
  for(int i=0;i<10;i++){ int N=Ns[i];
    double r[3]={4.0e6,3.5e6,3.9e6}, a[3], acc=0; int it = N<40? 400000 : (N<130? 40000: 4000);
    clock_t c0=clock();
    for(int k=0;k<it;k++){ r[0]+=0.1; accel(N,r,a); acc+=a[0]; }
    double s=(double)(clock()-c0)/CLOCKS_PER_SEC;
    printf("%5d %12.3f %14.0f   (chk %.3e)\n",N,1e6*s/it,it/s,acc);
  }
}
