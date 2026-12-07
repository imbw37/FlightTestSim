#define main main_prop5
#include "prop5.c"
#undef main
typedef struct { FILE*fp; double tprev, day, acc[8], w; double raan_prev, raan_unw; int first; } Acc;
static void elems(double t,const double*y,double*o){ // o: a,e,i,raan,argp,nu,lon_geo,rp_alt
  double r[3]={y[0],y[1],y[2]},v[3]={y[3],y[4],y[5]},rn=sqrt(r[0]*r[0]+r[1]*r[1]+r[2]*r[2]),v2=v[0]*v[0]+v[1]*v[1]+v[2]*v[2];
  double h[3]={r[1]*v[2]-r[2]*v[1],r[2]*v[0]-r[0]*v[2],r[0]*v[1]-r[1]*v[0]},hn=sqrt(h[0]*h[0]+h[1]*h[1]+h[2]*h[2]);
  double a=1/(2/rn-v2/GM), rv=r[0]*v[0]+r[1]*v[1]+r[2]*v[2], ev[3]; for(int k=0;k<3;k++) ev[k]=((v2-GM/rn)*r[k]-rv*v[k])/GM;
  double e=sqrt(ev[0]*ev[0]+ev[1]*ev[1]+ev[2]*ev[2]), inc=acos(h[2]/hn), raan=atan2(h[0],-h[1]);
  double nn[3]={cos(raan),sin(raan),0}, w=atan2((nn[0]*ev[1]-nn[1]*ev[0])*0+ (h[0]*(nn[1]*ev[2]-nn[2]*ev[1])+h[1]*(nn[2]*ev[0]-nn[0]*ev[2])+h[2]*(nn[0]*ev[1]-nn[1]*ev[0]))/hn, nn[0]*ev[0]+nn[1]*ev[1]+nn[2]*ev[2]);
  o[0]=a;o[1]=e;o[2]=inc;o[3]=raan;o[4]=w; o[6]=atan2(y[1],y[0])-WE*t; o[7]=a*(1-e)-6378137.0; }
static void cb(double t,const double*y,void*ud){ Acc*A=(Acc*)ud; double o[8]; elems(t,y,o);
  if(A->first){ A->raan_prev=o[3]; A->raan_unw=o[3]; A->first=0; }
  double d=o[3]-A->raan_prev; d=remainder(d,2*M_PI); A->raan_unw+=d; A->raan_prev=o[3];
  double lon=remainder(o[6],2*M_PI); double ex=o[1]*cos(o[4]), ey=o[1]*sin(o[4]);
  double vals[8]={o[0],ex,ey,o[2],A->raan_unw,lon,o[7],o[1]}; double wgt=t-A->tprev; A->tprev=t;
  for(int k=0;k<8;k++) A->acc[k]+=wgt*vals[k]; A->w+=wgt;
  if(t>=(A->day+1)*86400-1e-6){ fprintf(A->fp,"%.0f",A->day+1); for(int k=0;k<8;k++) fprintf(A->fp," %.12e",A->acc[k]/A->w); fprintf(A->fp,"\n");
    A->day+=1; memset(A->acc,0,sizeof A->acc); A->w=0; } }
int main(int argc,char**argv){ load("EGM2008_120.gfc");
  int orb=atoi(argv[1]),N=atoi(argv[2]),zon=atoi(argv[3]),third=atoi(argv[4]); double years=atof(argv[5]);
  double a,e,i; if(orb==0){a=6378137+561e3;e=0.0012;i=97.64;} else if(orb==1){a=42164170;e=0.0002;i=0.05;} else {a=26560000;e=0.74;i=63.4;}
  double y[6]; kep2rv(a,e,i*M_PI/180,0.3,orb==2?270*M_PI/180:0.2,0,y);
  if(orb==1){ double lon0=atan2(y[1],y[0]); double rot=-lon0+0.0*M_PI/180; double c=cos(rot),s=sin(rot),t0[6]; memcpy(t0,y,sizeof t0);
    y[0]=c*t0[0]-s*t0[1]; y[1]=s*t0[0]+c*t0[1]; y[3]=c*t0[3]-s*t0[4]; y[4]=s*t0[3]+c*t0[4]; } // GEO starts over lon 0
  int srp=argc>6?atoi(argv[6]):third; Model m={N,zon,0,third,srp,1}; char fn[128]; sprintf(fn,"long_o%d_N%d_z%d_t%d_s%d.txt",orb,N,zon,third,srp);
  Acc A={0}; A.fp=fopen(fn,"w"); A.first=1; double t0=now(); NEV=0;
  dop853(&m,0,years*365.25*86400,y,1e-12,30,cb,&A); fclose(A.fp);
  printf("%s  wall=%.1fs evals=%ld\n",fn,now()-t0,NEV); }
