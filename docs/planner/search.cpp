#include <bits/stdc++.h>
#include <thread>
#include "../../include/zone.hpp"
using namespace std; typedef double D; typedef float F; const D PI=M_PI,W=71.4,T=23.8,HT=5.5;
D rad(D a){return a*PI/180;} D wrap(D a){a=fmod(a+180,360);if(a<0)a+=360;return a-180;}
struct P{D x,y,h;};
const int NG=5; const char*GN[]={"G2","G3","TALL","LS","BR"}; D GX[]={-2*T,-T,0,-2*T,T},GY[]={-T,-2*T,0,T,-2*T},GH[]={3.25,3.25,8.77,5.77,5.77};
D OX[]={-2*T,-T,0,-2*T,T,-T,2*T,T,2*T},OY[]={-T,-2*T,0,T,-2*T,2*T,-T,2*T,T},OR[]={3.5,3.5,4.5,3.5,3.5,3.5,3.5,3.5,3.5};
#ifdef MID
const int MID_=2;
#else
const int MID_=0;
#endif
#ifdef MID // match autos never get to the far side, so two of its places hold the stacks on the corners of the midfield tape (ML left, MB bottom: red half up, 5 points)
#define M6 "ML"
#define M7 "MB"
const D X6=-T,X7=0,Y6=0,Y7=-T;
#else
#define M6 "R2"
#define M7 "FS2"
const D X6=69.5,X7=T,Y6=24,Y7=T;
#endif
const int NS=12,NK_=8; const char*SN[]={"A","C","FS","CS","B","D",M6,M7,"CS2","T2","T","X0","KBW","KBE","KBS","KBN","KLW","KLE","KLS","KLN"}; // K..: cluster pins (KB right, KL left cluster), worth 5
D SX[]={-69.5,-69.5,-T,-2*T,-24,24,X6,X7,2*T,24,-24,69.5,T-5,T+5,T,T,-T-5,-T+5,-T,-T},SY[]={24,-24,-T,-2*T,-69.5,-69.5,Y6,Y7,2*T,69.5,69.5,-24,-T,-T,-T-5,-T+5,T,T,T-5,T+5};
D CXs[]={-T,T,-2*T,2*T},CYs[]={T,-T,2*T,-2*T}; D MX[]={-T,0,T,0},MY[]={0,-T,0,T};
#ifndef STRICT // 1: check every move as finely as refine.cpp does (slower)
#define STRICT 0
#endif
#ifndef FINE
#define FINE 36
#endif
const int NH=FINE; const D DH=360./NH;
F tt[2400]; D prof(D L){if(L<=0)return 0;D i=L*4;int j=min(2398,(int)i);return tt[j]+(tt[j+1]-tt[j])*(i-j);}
void mkprof(){const D VF=74,AC=190,BK=190,k=AC/VF;for(int i=0;i<2400;i++){D L=i/4.,lo=0,hi=12;auto acc=[&](D t){return VF*(t-(1-exp(-k*t))/k);};auto vel=[&](D t){return VF*(1-exp(-k*t));};for(int j=0;j<50;j++){D m=(lo+hi)/2;if(acc(m)+vel(m)*vel(m)/(2*BK)<L)lo=m;else hi=m;}tt[i]=i?lo+vel(lo)/BK+.02:0;}}
inline D rgap(D dx,D dy,D c,D s,D hw,D f,D b){D a=fabs(dx*c-dy*s)-hw,l=dx*s+dy*c;D e=l>f?l-f:l<b?b-l:0;a=max(a,0.);return a==0?e:e==0?a:sqrt(a*a+e*e);}
const D MG=.6,MS=.5; // clearance to goals / stacks
// -1 = hits something fixed, otherwise the stacks it would hit; pen counts loose midfield pins
thread_local int TG=-1; // the stack this drive picks up: only the claw or the middle of the intake may touch it
int target(P b){for(int i=0;i<NS;i++){D dx=SX[i]-b.x,dy=SY[i]-b.y,s=sin(rad(b.h)),c=cos(rad(b.h)),l=dx*s+dy*c;if(fabs(dx*c-dy*s)<1e-6&&(fabs(l-9.45)<1e-6||fabs(l+11.35)<1e-6))return i;}return -1;}
thread_local bool LV=0; // leaving a goal: the claw is still around the stack on it
const int ZONE=getenv("ZONE")?atoi(getenv("ZONE")):0; // match autos: include/zone.hpp
int hits(D x,D y,D h,int&pen){D c=cos(rad(h)),s=sin(rad(h));if(ZONE&&zone::over(ZONE,x,y,c,s)>0)return -1;if(W-fabs(x)-6.5*fabs(c)-7.25*fabs(s)<.15||W-fabs(y)-6.5*fabs(s)-7.25*fabs(c)<.15)return -1;
 for(int q=-1;q<2;q+=2){D px=x-12.95*s+q*c,py=y-12.95*c-q*s;if(fabs(px)>W+.05||fabs(py)>W+.05)return -1;}
 for(int i=0;i<9;i++){D dx=OX[i]-x,dy=OY[i]-y;if(dx*dx+dy*dy>400)continue;if(rgap(dx,dy,c,s,6.5,7.25,-7.25)<OR[i]+MG-.02)return -1;D l=dx*s+dy*c,a=fabs(dx*c-dy*s);if(LV&&l<-8&&l>-13&&a>1.6&&a<4)return -1;}
 for(int i=0;i<4;i++){D dx=CXs[i]-x,dy=CYs[i]-y;if(dx*dx+dy*dy>300)continue;if(rgap(dx,dy,c,s,6.5,7.25,-7.25)<6)return -1;}
 for(int i=MID_;i<4;i++){D dx=MX[i]-x,dy=MY[i]-y;if(dx*dx+dy*dy<150&&rgap(dx,dy,c,s,6.5,7.25,-7.25)<1)pen|=1<<i;}
 int m=0;for(int i=0;i<NS;i++){D dx=SX[i]-x,dy=SY[i]-y;if(i==TG&&fabs(dx*c-dy*s)>3&&rgap(dx,dy,c,s,6.5,7.25,-7.25)<1.8)return -1;if(dx*dx+dy*dy<200&&rgap(dx,dy,c,s,6.5,7.25,-7.25)<1.6+MS)m|=1<<i;}return m;}
const D GRIP=getenv("GRIP")?atof(getenv("GRIP")):50;
// extra time a curve costs because an all-omni robot has to slow down for it (else it slides)
struct Slow{int n=0;D l[330],m[330];void add(D ds,D dh){D dl=ds+HT*dh;if(dl<1e-6||n>=330)return;D kk=ds*dh/(HT*0+dl*dl);l[n]=dl;m[n++]=kk<1e-6?74:min(74.,sqrt(GRIP/kk));}
 D extra(){bool any=0;for(int i=0;i<n;i++)any|=m[i]<73;if(!any)return 0;auto run=[&](bool lim){static thread_local D v[331];const D k=190/74.;v[n]=0;for(int i=n-1;i>=0;i--){D c=lim?min(m[i],i?m[i-1]:74.):74.;v[i]=min(c,sqrt(v[i+1]*v[i+1]+380*l[i]));}
  D u=0,t=0;for(int i=0;i<n;i++){D w=min(v[i+1],sqrt(u*u+2*k*max(2.,74-u)*l[i]));if(i==n-1)w=0;D a=(u+w)/2;D peak=a;if(a<3)peak=sqrt(l[i]*95);t+=l[i]/max(peak,3.);u=w;}return t;};return max(0.,run(1)-run(0));}};
struct Opt{F t;short mask;char e,sp,k,s;}; // k: both ends of the curve the same
struct Best{Opt o[3];Best(){for(auto&q:o)q.t=99;}
 F worst(int m){for(auto&q:o)if((q.mask&~m)==0)return q.t;return 99;}
 void add(Opt n){for(auto&q:o)if((q.mask&~n.mask)==0&&q.t<=n.t)return;for(int i=0;i<3;i++)if(n.t<o[i].t){for(int j=2;j>i;j--)o[j]=o[j-1];o[i]=n;return;}}};
#if FINE>40
const int NE=6,NK=5,NSP=5;const D EA[]={0,2,4,6,9,13},KK[]={.12,.2,.3,.42,.6};
#else
const int NE=4,NK=3,NSP=3;const D EA[]={0,3,6.5,11},KK[]={.2,.35,.55};
#endif
// leave: +1 the first inches go forwards, -1 backwards. s: direction of the main move
// trace fills poses for drawing/checking
bool path(P a,P b,int leave,int s,int ei,int sp,int ki,D&t,int&mask,int&pen,D cap,vector<array<D,4>>*tr=0){
 D e=EA[ei];t=0;mask=0;pen=0;P c=a;TG=target(b);D L=0;D sh=sin(rad(a.h)),ch=cos(rad(a.h));
 auto rec=[&](D x,D y,D h,D tm){if(tr)tr->push_back({x,y,h,tm});};
 int n=ei?(tr?20:1+ei):0;for(int i=1;i<=n;i++){D d=leave*e*i/n;int m=hits(a.x+sh*d,a.y+ch*d,a.h,pen);if(m<0)return 0;mask|=m;}
 c.x+=leave*e*sh;c.y+=leave*e*ch;D cx=b.x-c.x,cy=b.y-c.y,C=hypot(cx,cy);if(C<2)return 0;D chord=atan2(cx,cy)*180/PI+(s<0?180:0);
 D to=sp==0?c.h:sp==1?chord:sp==2?b.h:chord+(sp==3?18:-18);D dh=wrap(to-c.h);if(sp&&fabs(dh)<4)return 0;
 bool chain=!sp&&leave==s&&ei;D t1=0,t2=0;
 if(ei&&!chain){t1=prof(e);if(tr)for(int i=0;i<=20;i++)rec(a.x+sh*leave*e*i/20,a.y+ch*leave*e*i/20,a.h,-1);}
 if(sp){D l=HT*rad(fabs(dh));t2=prof(l);if(t1+t2+prof(C)>cap)return 0;int q=max(1,(int)(fabs(dh)/(tr?3:STRICT?6:13)));for(int i=1;i<=q;i++){int m=hits(c.x,c.y,c.h+dh*i/q,pen);if(m<0)return 0;mask|=m;}c.h=to;if(tr){tr->push_back({0,0,0,-2});for(int i=0;i<=20;i++)rec(c.x,c.y,to-dh+dh*i/20,-1);}}
 if(t1+t2+prof(C)>cap)return 0;
 Slow sl;if(chain)sl.add(e,0);D qx=s*sin(rad(c.h)),qy=s*cos(rad(c.h)),ex=s*sin(rad(b.h)),ey=s*cos(rad(b.h));if((qx*cx+qy*cy)<.1*C||(ex*cx+ey*cy)<.1*C)return 0;
 D d=KK[ki]*C,x1=c.x+qx*d,y1=c.y+qy*d,x2=b.x-ex*d,y2=b.y-ey*d,px=c.x,py=c.y,ph=c.h;int N=tr?160:max(8,min(STRICT?60:30,(int)(C/(STRICT?1.4:2.6))));
 if(tr&&(t1||t2))tr->push_back({0,0,0,-2});if(chain&&tr)for(int i=0;i<=20;i++)rec(a.x+sh*leave*e*i/20,a.y+ch*leave*e*i/20,a.h,-1);
 if(tr)rec(c.x,c.y,c.h,-1);
 for(int i=1;i<=N;i++){D u=(D)i/N,v=1-u,w0=v*v*v,w1=3*v*v*u,w2=3*v*u*u,w3=u*u*u,x=w0*c.x+w1*x1+w2*x2+w3*b.x,y=w0*c.y+w1*y1+w2*y2+w3*b.y;D tx=v*v*(x1-c.x)+2*v*u*(x2-x1)+u*u*(b.x-x2),ty=v*v*(y1-c.y)+2*v*u*(y2-y1)+u*u*(b.y-y2);D h=ph+wrap(atan2(s*tx,s*ty)*180/PI-ph);
  if(STRICT&&fabs(h-ph)>1.5&&fabs(h-ph)>hypot(x-px,y-py)*11)return 0;L+=hypot(x-px,y-py)+HT*rad(fabs(h-ph));sl.add(hypot(x-px,y-py),rad(fabs(h-ph)));int m=hits(x,y,h,pen);if(m<0)return 0;mask|=m;px=x;py=y;ph=h;rec(x,y,h,-1);}
 t=t1+t2+prof(L+(chain?e:0))+.3*__builtin_popcount(pen);if(t<cap)t+=sl.extra();return t<cap;}
void leg(P a,P b,int leave,int s,int e0,Best&B,bool lvg=0){LV=lvg;for(int sp=0;sp<NSP;sp++)for(int ei=e0;ei<NE;ei++){if(!sp&&ei>e0&&leave!=s&&0)continue;for(int k=0;k<NK;k++){D t;int m,p;if(path(a,b,leave,s,ei,sp,k,t,m,p,B.o[2].t))B.add({(F)t,(short)m,(char)ei,(char)sp,(char)k,(char)s});}}}
P gp(int g,D h){D r=g==2?12.35:11.35;return{GX[g]+r*sin(rad(h)),GY[g]+r*cos(rad(h)),h};}
P sp_(int i,int mode,D h){D r=mode?-9.45:11.35;return{SX[i]+r*sin(rad(h)),SY[i]+r*cos(rad(h)),h};}
// pick nodes: stack i: back headings 0..35, front 36..71; then load, 5 toggle spots, start
const int NA=NS+NK_,NP=NA*2*NH+1+5+1,LOADN=NA*2*NH,TOGN=LOADN+1,STARTN=TOGN+5;
P PP[NP];bool PO[NP];P GPp[NG*NH];bool GO_[NG*NH];
int kind(int n){return n<LOADN?(n/NH)%2:n==LOADN?0:2;} // 0 arrive backwards, 1/2 forwards
Best *GP,*PG,*TP; // goal->pick, pick->goal, toggle->pick
template<class Fn>void par(int n,Fn f){atomic<int>q{0};vector<thread>v;for(int k=0;k<4;k++)v.emplace_back([&]{for(int i;(i=q++)<n;)f(i);});for(auto&t:v)t.join();}
D env(const char*n,D d){const char*v=getenv(n);return v?atof(v):d;}
const D UPV=env("UPV",30),DNV=UPV*4/3,SCORE=env("SCORE",.30),GRAB=.07,INTK=env("INTK",.40),LOADT=.50,TOG=.35;
D top(int g,int n){return GH[g]+(n?5.9+6.5*(n-1):0)+1.2;}
struct Seq{int n=17;int pc[17],g[18];int tog;}; // pc: 0..11 stack, 12 bare load, 13 stack load, 14..21 cluster pin; g[0] preload
int nd(int s){return s<12?s:s>=14?s-2:-1;} // which pick spot, -1 = the loader
int lastPick[17],lastGoal[18];int usedTog;
F eval(const Seq&q,bool keep=false){static thread_local F f[18][NH],pk[17][2*NH];static thread_local short bp[18][NH],bg[17][2*NH];static thread_local char bt[17][2*NH];
 int cnt[NG]={0};int gone=0;for(int i=0;i<NH;i++){F t=GO_[q.g[0]*NH+i]?PG[STARTN*NG*NH+q.g[0]*NH+i].worst(0):99;f[0][i]=t+.37+SCORE;}
 int prev=q.g[0];D ph=top(prev,0);cnt[prev]=1;
 for(int k=0;k<17;k++){int s=q.pc[k];int lo=nd(s)>=0?nd(s)*2*NH:LOADN,m=nd(s)>=0?2*NH:1;int now=s<12?gone|1<<s:gone;D dn=ph/DNV;
  for(int j=0;j<m;j++){F b=99;int bi=-1,bz=0;if(PO[lo+j]){for(int i=0;i<NH;i++){if(f[k][i]>90)continue;if(k==q.tog){for(int z=0;z<5;z++){F a=GP[(prev*NH+i)*NP+TOGN+z].worst(gone);if(a>9)continue;F c=TP[z*NP+lo+j].worst(now);F t=f[k][i]+a+(F)TOG+c;if(c<9&&t<b)b=t,bi=i,bz=z;}}else{F c=GP[(prev*NH+i)*NP+lo+j].worst(now);if(c>9)continue;F t=f[k][i]+max(c,(F)dn);if(t<b)b=t,bi=i;}}}
   pk[k][j]=b+(nd(s)<0?LOADT:j<NH?GRAB:INTK);bg[k][j]=bi;bt[k][j]=bz;}
  gone=now;int g=q.g[k+1];D up=top(g,cnt[g])/UPV+.1;ph=top(g,cnt[g]);cnt[g]++;bool any=false;
  for(int i=0;i<NH;i++){F b=999;int bi=-1;if(GO_[g*NH+i])for(int j=0;j<m;j++){if(pk[k][j]>90)continue;F c=PG[(lo+j)*NG*NH+g*NH+i].worst(gone);if(c>9)continue;F t=pk[k][j]+max(c,(F)up);if(t<b)b=t,bi=j;}f[k+1][i]=b+SCORE;bp[k+1][i]=bi;any|=b<90;}
  if(!any)return 999;prev=g;}
 F r=999;int ri=0;for(int i=0;i<NH;i++)if(f[17][i]<90){P p=GPp[prev*NH+i];D rem=(fabs(p.x)+fabs(p.y)-T)/1.41421+2;F t=f[17][i]+(rem>0?prof(rem)+.1:0);if(t<r)r=t,ri=i;}
 if(keep){int i=ri;for(int k=16;k>=0;k--){lastGoal[k+1]=i;int j=bp[k+1][i];int s=q.pc[k];lastPick[k]=(nd(s)>=0?nd(s)*2*NH:LOADN)+j;if(k==q.tog)usedTog=bt[k][j];i=bg[k][j];}lastGoal[0]=i;}
 return r;}
const int CAPG=(int)env("CAPG",6);
const int CAP=(int)env("CAP",6);
const int PINS=(int)env("PINS",0),LOADS=(int)env("LOADS",7); // cluster pins (188: none, 183: one), most match loads
// how many rules an order breaks: a bare pin goes first on a goal and only there, not too many on one, 7 loads of which 3 bare
int broken(const Seq&q){int c[NG]={0},b=0,pins=0,loads=0,bares=0;for(int k=0;k<18;k++){int g=q.g[k],s=k?q.pc[k-1]:12;bool bare=s==12||s>=14;if(k){pins+=s>=14;loads+=s==12||s==13;bares+=s==12;}b+=(c[g]==0)!=bare;b+=++c[g]>(g==2?CAP:CAPG);}return b+abs(pins-PINS)+max(0,loads-LOADS)+max(0,bares-3);}
F cost(const Seq&q){return eval(q)+4*broken(q);}
int main(int ac,char**av){mkprof();D secs=atof(av[1]);int fixed=ac>2?atoi(av[2]):0; // fixed: bit mask of goals allowed
 if(!fixed)fixed=31;auto t0=chrono::steady_clock::now();auto el=[&]{return chrono::duration<D>(chrono::steady_clock::now()-t0).count();};
 auto fix=[&](P p){int pen=0;return hits(p.x,p.y,p.h,pen);};
 for(int g=0;g<NG;g++)for(int i=0;i<NH;i++){GPp[g*NH+i]=gp(g,i*DH);GO_[g*NH+i]=(fixed>>g&1)&&fix(gp(g,i*DH))>=0;}
 for(int i=0;i<NA;i++)for(int m=0;m<2;m++)for(int j=0;j<NH;j++){int n=(i*2+m)*NH+j;PP[n]=sp_(i,m,j*DH);int r=fix(PP[n]);PO[n]=(i<NS||m)&&r>=0&&(r&~(1<<i))==0;}
 PP[LOADN]={-56.5,-59.2,90};PO[LOADN]=1;for(int z=0;z<5;z++)PP[TOGN+z]={-8.+4*z,-63.9,180},PO[TOGN+z]=1;PP[STARTN]={-63.5,-9,270};PO[STARTN]=1;
 {int pen;int a=0;printf("load pose ok %d toggle %d start %d\n",hits(-56.5,-59.2,90,a),hits(0,-63.9,180,a),hits(-63.5,-9,270,a));}
 {int a=0,b=0;for(int n=0;n<LOADN;n++)(kind(n)?a:b)+=PO[n];printf("picks front %d back %d\n",a,b);}
 GP=new Best[NG*NH*NP];PG=new Best[NP*NG*NH];TP=new Best[5*NP];
 par(NG*NH,[&](int a){if(GO_[a])for(int n=0;n<STARTN;n++)if(PO[n])leg(GPp[a],PP[n],1,kind(n)?1:-1,kind(n)?0:1,GP[a*NP+n],1);});
 par(NP,[&](int n){if(PO[n]&&(n<TOGN||n==STARTN))for(int a=0;a<NG*NH;a++)if(GO_[a])leg(PP[n],GPp[a],kind(n)?-1:1,-1,0,PG[n*NG*NH+a]);});
 par(5*NP,[&](int i){int n=i%NP;if(n<TOGN&&PO[n])leg(PP[TOGN+i/NP],PP[n],-1,kind(n)?1:-1,0,TP[i]);});
 printf("tables %.0f s\n",el());fflush(stdout);
 vector<pair<F,Seq>> res(4);par(4,[&](int w){mt19937 r(w*77+(int)env("SEED",7));auto R=[&](int n){return (int)(r()%n);};auto U=[&]{return r()/4294967296.;};pair<F,Seq>best;best.first=9999;
  int st=0;while(el()<secs){D T0=el(),TE=min(secs,T0+max(12.,(secs-T0)/2));Seq q;// user's order as the first start
   int o[17]={0,1,2,3,12,4,13,13,13,13,13,12,5,6,7,8,9},g[18]={0,0,0,0,0,1,1,1,1,1,1,0,2,2,2,2,2,2};copy(o,o+17,q.pc);copy(g,g+18,q.g);q.tog=12;
   if(fixed!=31&&!(fixed&4))for(auto&x:q.g)if(x==2)x=(fixed&16)?4:3; if(ac>4){ifstream f(av[4]);vector<Seq>v;Seq a;while(f>>a.tog){for(int&x:a.pc)f>>x;for(int&x:a.g)f>>x;v.push_back(a);}q=v[(w+st)%v.size()];}F c=cost(q);if(w==0&&st==0)printf("old order, new planner: %.2f\n",c);if(st++||w){if(best.first<900&&R(2))q=best.second,c=best.first;}
   while(el()<TE){D fr=(TE-el())/(TE-T0),temp=.03+env("HOT",ac>4?.6:2.5)*fr*fr;Seq n=q;int m=R(9);
    if(m<3){int a=R(17),b=R(17);swap(n.pc[a],n.pc[b]);if(m==1)swap(n.g[a+1],n.g[b+1]);}
    else if(m==3){int a=R(17),b=R(17);int p=n.pc[a],g=n.g[a+1];if(a<b)for(int i=a;i<b;i++)n.pc[i]=n.pc[i+1],n.g[i+1]=n.g[i+2];else for(int i=a;i>b;i--)n.pc[i]=n.pc[i-1],n.g[i+1]=n.g[i];n.pc[b]=p;n.g[b+1]=g;}
    else if(m==4){int a=R(18),b=R(18);swap(n.g[a],n.g[b]);}
    else if(m==5){n.tog=R(17);}
    else if(m==6){int a=R(17),s=R(14+(PINS?NK_:0));if(s<12||s>=14){bool u=0;for(int x:n.pc)u|=x==s;if(u)continue;}n.pc[a]=s;}
    else if(m==7){int a=R(18);n.g[a]=R(5);if(!(fixed>>n.g[a]&1))continue;}
    else{int a=R(5),b=R(5);if(!(fixed>>a&1)||!(fixed>>b&1))continue;for(auto&x:n.g)x=x==a?b:x==b?a:x;}
    F e=cost(n);if(e<c||U()<exp((c-e)/temp)){q=n;c=e;}if(e<best.first)best={e,n};}}
  res[w]=best;});
 sort(res.begin(),res.end(),[](auto&a,auto&b){return a.first<b.first;});
 for(auto&z:res){printf("%.2f: pre>%s",z.first,GN[z.second.g[0]]);eval(z.second,true);for(int k=0;k<17;k++){int s=z.second.pc[k];printf(" %s%s%s>%s",k==z.second.tog?"[TOG] ":"",nd(s)>=0?SN[nd(s)]:s==12?"Lbare":"L",nd(s)>=0&&lastPick[k]/NH%2?"(i)":"",GN[z.second.g[k+1]]);}puts("");}
 {ofstream f(string(av[3])+".seq");for(auto&z:res){f<<z.second.tog;for(int x:z.second.pc)f<<" "<<x;for(int x:z.second.g)f<<" "<<x;f<<"\n";}}
 // best one: nodes for the refiner
 for(int zi=3;zi>=0;zi--){auto&z=res[zi];eval(z.second,true);ofstream o(zi?string(av[3])+"."+to_string(zi):string(av[3]));o<<z.first<<"\n";for(int k=0;k<18;k++){if(k){int s=z.second.pc[k-1];if(k-1==z.second.tog)o<<"T "<<usedTog<<"\n";o<<"P "<<(nd(s)>=0?SN[nd(s)]:s==12?"Lbare":"L")<<" "<<(nd(s)>=0?lastPick[k-1]/NH%2:0)<<" "<<(nd(s)>=0?lastPick[k-1]%NH*DH:90)<<"\n";}o<<"G "<<GN[z.second.g[k]]<<" "<<lastGoal[k]*DH<<"\n";}
}}
