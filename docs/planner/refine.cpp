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
#ifndef FINE
#define FINE 36
#endif
const int NH=FINE; const D DH=360./NH;
F tt[2400]; D prof(D L){if(L<=0)return 0;D i=L*4;int j=min(2398,(int)i);return tt[j]+(tt[j+1]-tt[j])*(i-j);}
void mkprof(){const D VF=74,AC=190,BK=190,k=AC/VF;for(int i=0;i<2400;i++){D L=i/4.,lo=0,hi=12;auto acc=[&](D t){return VF*(t-(1-exp(-k*t))/k);};auto vel=[&](D t){return VF*(1-exp(-k*t));};for(int j=0;j<50;j++){D m=(lo+hi)/2;if(acc(m)+vel(m)*vel(m)/(2*BK)<L)lo=m;else hi=m;}tt[i]=i?lo+vel(lo)/BK+.02:0;}}
inline D rgap(D dx,D dy,D c,D s,D hw,D f,D b){D a=fabs(dx*c-dy*s)-hw,l=dx*s+dy*c;D e=l>f?l-f:l<b?b-l:0;a=max(a,0.);return a==0?e:e==0?a:sqrt(a*a+e*e);}
thread_local D SL=0; const D MG=.6,MS=.5; // clearance to goals / stacks
// -1 = hits something fixed, otherwise the stacks it would hit; pen counts loose midfield pins
thread_local int TG=-1; // the stack this drive picks up: only the claw or the middle of the intake may touch it
int target(P b){for(int i=0;i<NS;i++){D dx=SX[i]-b.x,dy=SY[i]-b.y,s=sin(rad(b.h)),c=cos(rad(b.h)),l=dx*s+dy*c;if(fabs(dx*c-dy*s)<1e-6&&(fabs(l-9.45)<1e-6||fabs(l+11.35)<1e-6))return i;}return -1;}
thread_local bool LV=0; // leaving a goal: the claw is still around the stack on it
const int ZONE=getenv("ZONE")?atoi(getenv("ZONE")):0; // match autos: include/zone.hpp
int hits(D x,D y,D h,int&pen){D c=cos(rad(h)),s=sin(rad(h));if(ZONE&&zone::over(ZONE,x,y,c,s)>SL)return -1;if(W-fabs(x)-6.5*fabs(c)-7.25*fabs(s)<.15-SL||W-fabs(y)-6.5*fabs(s)-7.25*fabs(c)<.15-SL)return -1;
 for(int q=-1;q<2;q+=2){D px=x-12.95*s+q*c,py=y-12.95*c-q*s;if(fabs(px)>W+.05+SL||fabs(py)>W+.05+SL)return -1;}
 for(int i=0;i<9;i++){D dx=OX[i]-x,dy=OY[i]-y;if(dx*dx+dy*dy>400)continue;if(rgap(dx,dy,c,s,6.5,7.25,-7.25)<OR[i]+MG-.02-SL)return -1;D l=dx*s+dy*c,a=fabs(dx*c-dy*s);if(LV&&l<-8&&l>-13&&a>1.6+3*SL&&a<4)return -1;}
 for(int i=0;i<4;i++){D dx=CXs[i]-x,dy=CYs[i]-y;if(dx*dx+dy*dy>300)continue;if(rgap(dx,dy,c,s,6.5,7.25,-7.25)<6-SL)return -1;}
 for(int i=MID_;i<4;i++){D dx=MX[i]-x,dy=MY[i]-y;if(dx*dx+dy*dy<150&&rgap(dx,dy,c,s,6.5,7.25,-7.25)<1)pen|=1<<i;}
 int m=0;for(int i=0;i<NS;i++){D dx=SX[i]-x,dy=SY[i]-y;if(i==TG&&fabs(dx*c-dy*s)>3&&rgap(dx,dy,c,s,6.5,7.25,-7.25)<1.8)return -1;if(dx*dx+dy*dy<200&&rgap(dx,dy,c,s,6.5,7.25,-7.25)<1.6+MS-SL)m|=1<<i;}return m;}
P gp(int g,D h){D r=g==2?12.35:11.35;return{GX[g]+r*sin(rad(h)),GY[g]+r*cos(rad(h)),h};}
P sp_(int i,int mode,D h){D r=mode?-9.45:11.35;return{SX[i]+r*sin(rad(h)),SY[i]+r*cos(rad(h)),h};}
const D UPV=30,DNV=40,SCORE=.20,GRAB=.07,INTK=getenv("INTK")?atof(getenv("INTK")):.40,LOADT=.50,TOG=.35;
D top(int g,int n){return GH[g]+(n?5.9+6.5*(n-1):0)+1.2;}

// continuous move: ease along an arc (length e, turning del), optional turn to `to`, then a curve (k1,k2) in direction s
struct Mv{D e=0,del=0,to=0,k1=.3,k2=.3;int spin=0;};
struct Nd{char ty;int id,mode;D a;}; // S start, G goal, P stack, L load, T toggle
typedef vector<array<D,4>> Tr; // x,y,h,(outer travel); a row with h=1e9 = stop
P pose(const Nd&n){switch(n.ty){case 'S':return{-63.5,-9,270};case 'G':return gp(n.id,n.a);case 'P':return sp_(n.id,n.mode,n.a);case 'T':return{n.a,-63.9,180};}return{-56.5,-59.2,90};}
const D GRIP=getenv("GRIP")?atof(getenv("GRIP")):50;
// extra time a curve costs because an all-omni robot has to slow down for it (else it slides)
struct Slow{int n=0;D l[330],m[330];void add(D ds,D dh){D dl=ds+HT*dh;if(dl<1e-6||n>=330)return;D kk=ds*dh/(HT*0+dl*dl);l[n]=dl;m[n++]=kk<1e-6?74:min(74.,sqrt(GRIP/kk));}
 D extra(){bool any=0;for(int i=0;i<n;i++)any|=m[i]<73;if(!any)return 0;auto run=[&](bool lim){static thread_local D v[331];const D k=190/74.;v[n]=0;for(int i=n-1;i>=0;i--){D c=lim?min(m[i],i?m[i-1]:74.):74.;v[i]=min(c,sqrt(v[i+1]*v[i+1]+380*l[i]));}
  D u=0,t=0;for(int i=0;i<n;i++){D w=min(v[i+1],sqrt(u*u+2*k*max(2.,74-u)*l[i]));if(i==n-1)w=0;D a=(u+w)/2;D peak=a;if(a<3)peak=sqrt(l[i]*95);t+=l[i]/max(peak,3.);u=w;}return t;};return max(0.,run(1)-run(0));}};
bool GO_AT(P p){for(int g=0;g<NG;g++){D d=hypot(p.x-GX[g],p.y-GY[g])-(g==2?12.35:11.35);if(fabs(d)<1e-6&&fabs(wrap(atan2(p.x-GX[g],p.y-GY[g])*180/PI-p.h))<1e-4)return 1;}return 0;}
bool mv(P a,P b,int leave,int s,const Mv&m,int gone,D&t,int&pen,Tr*tr=0){LV=GO_AT(a);pen=0;t=0;P c=a;TG=target(b);Slow sl;D L=0;
 auto bad=[&](D x,D y,D h){int q=hits(x,y,h,pen);return q<0||(q&~gone);};
 if(m.e>.2){D rho=rad(m.del);int n=tr?40:max(2,(int)(m.e/2)+(int)(fabs(m.del)/12));for(int i=1;i<=n;i++){D u=(D)i/n,hm=a.h+m.del*(u-.5/n);c.x+=leave*m.e/n*sin(rad(hm));c.y+=leave*m.e/n*cos(rad(hm));c.h=a.h+m.del*u;if(bad(c.x,c.y,c.h))return 0;if(tr)tr->push_back({c.x,c.y,c.h,(m.e+HT*fabs(rho))*u});}
  L=m.e+HT*fabs(rho);for(int q=0;q<8;q++)sl.add(m.e/8,fabs(rho)/8);}
 bool chain=!m.spin&&leave==s;if(!chain&&L>0){t+=prof(L)+sl.extra();sl.n=0;L=0;if(tr)tr->push_back({0,0,1e9,0});}
 if(m.spin){D dh=wrap(m.to-c.h);D l=HT*rad(fabs(dh));t+=prof(l);int q=tr?40:max(1,(int)(fabs(dh)/10));D h0=c.h;for(int i=1;i<=q;i++){c.h=h0+dh*i/q;if(bad(c.x,c.y,c.h))return 0;if(tr)tr->push_back({c.x,c.y,c.h,l*i/q});}if(tr)tr->push_back({0,0,1e9,0});}
 D cx=b.x-c.x,cy=b.y-c.y,C=hypot(cx,cy);if(C<1)return 0;D qx=s*sin(rad(c.h)),qy=s*cos(rad(c.h)),ex=s*sin(rad(b.h)),ey=s*cos(rad(b.h));if(qx*cx+qy*cy<.05*C||ex*cx+ey*cy<.05*C)return 0;
 D x1=c.x+qx*m.k1*C,y1=c.y+qy*m.k1*C,x2=b.x-ex*m.k2*C,y2=b.y-ey*m.k2*C,px=c.x,py=c.y,ph=c.h;int N=tr?200:max(10,min(44,(int)(C/1.7)));
 for(int i=1;i<=N;i++){D u=(D)i/N,v=1-u,w0=v*v*v,w1=3*v*v*u,w2=3*v*u*u,w3=u*u*u,x=w0*c.x+w1*x1+w2*x2+w3*b.x,y=w0*c.y+w1*y1+w2*y2+w3*b.y,tx=v*v*(x1-c.x)+2*v*u*(x2-x1)+u*u*(b.x-x2),ty=v*v*(y1-c.y)+2*v*u*(y2-y1)+u*u*(b.y-y2),h=ph+wrap(atan2(s*tx,s*ty)*180/PI-ph);D dd=hypot(x-px,y-py),dh=fabs(h-ph);
  if(dh>1.5&&dh>dd*11)return 0;L+=dd+HT*rad(dh);sl.add(dd,rad(dh));if(bad(x,y,h))return 0;px=x;py=y;ph=h;if(tr)tr->push_back({x,y,h,L});}
 t+=prof(L)+sl.extra()+.3*__builtin_popcount(pen);return 1;}
struct Sol{vector<Nd>n;vector<Mv>m;};
int lv(const Nd&n){return (n.ty=='P'&&n.mode)||n.ty=='T'||n.ty=='S'?-1:1;} int ar(const Nd&n){return n.ty=='T'||(n.ty=='P'&&n.mode)?1:-1;}
struct Ev{vector<D>w,act,lt;}; vector<int> goneAt(const Sol&s){vector<int>g;int m=0;for(auto&n:s.n){if(n.ty=='P')m|=1<<n.id;g.push_back(m);}return g;}
D mtime(Sol&s,int i,const vector<int>&g){D t;int p;P a=pose(s.n[i]),b=pose(s.n[i+1]);int gg=g[i+1];if(s.n[i+1].ty=='G'||1)return mv(a,b,lv(s.n[i]),ar(s.n[i+1]),s.m[i],gg,t,p)?t:99;}
D total(Sol&s,const vector<D>&mt,Ev*e=0){int c[NG]={0};if(ZONE)c[2]=c[3]=c[4]=1;D t=0,down=0;/* in a match the short goals start with a pin */for(size_t i=0;i<s.n.size();i++){auto&n=s.n[i];D act=n.ty=='S'?.37:n.ty=='G'?SCORE:n.ty=='L'?LOADT:n.ty=='T'?TOG:n.mode?INTK:GRAB;D need=0;
  if(n.ty=='G'){need=top(n.id,c[n.id])/UPV+.1;if(i&&s.n[i-1].ty=='S')need=0;if(i>1&&s.n[i-1].ty=='T')need-=mt[i-2]+TOG;down=top(n.id,c[n.id]++)/DNV;}else if(n.ty=='P'||n.ty=='L'){need=down-(i&&s.n[i-1].ty=='T'?mt[i-2]+TOG:0);}
  D w=i?max(mt[i-1],need):0;t+=w+act;if(e){e->w.push_back(i?w-mt[i-1]:0);e->act.push_back(act);}}
 P p=pose(s.n.back());D rem=(fabs(p.x)+fabs(p.y)-T)/1.41421+2;return t+(rem>0&&!ZONE?prof(rem)+.1:0);}
int main(int ac,char**av){mkprof();D secs=atof(av[1]);string tag=av[2];Sol s0;s0.n.push_back({'S',0,0,270});{ifstream f(av[3]);D x;f>>x;string ty,a;while(f>>ty){if(ty=="T"){int z;f>>z;s0.n.push_back({'T',0,0,-8.+4*z});}else if(ty=="G"){D h;f>>a>>h;int g=0;while(a!=GN[g])g++;s0.n.push_back({'G',g,0,h});}else{int m;D h;f>>a>>m>>h;if(a[0]=='L')s0.n.push_back({'L',a=="Lbare",0,h});else{int k=0;while(a!=SN[k])k++;s0.n.push_back({'P',k,m,h});}}}}
 int N=s0.n.size();s0.m.resize(N-1);{Sol&q=s0;(void)q;}auto g=goneAt(s0);auto t0=chrono::steady_clock::now();auto el=[&]{return chrono::duration<D>(chrono::steady_clock::now()-t0).count();};
 // first guess per move: small grid
 auto seed=[&](Sol&s,int i,mt19937&r,int tries){auto R=[&](D a,D b){return a+(b-a)*(r()/4294967296.);};D best=mtime(s,i,g);P a=pose(s.n[i]),b=pose(s.n[i+1]);int sd=ar(s.n[i+1]);if(tries>1000)for(D e:{0.,3.,5.,8.,12.})for(D dl:{0.,-30.,30.})for(int q=0;q<6;q++)for(D k1:{.1,.15,.2,.28,.35,.42,.6})for(D k2:{.1,.15,.2,.28,.35,.42,.6}){Mv o=s.m[i],m;m.e=e;m.del=dl;D hr=a.h+(e>0?dl:0),lx=lv(s.n[i])*e;D qx=a.x+lx*sin(rad(a.h+dl/2)),qy=a.y+lx*cos(rad(a.h+dl/2)),ch=atan2(b.x-qx,b.y-qy)*180/PI+(sd<0?180:0);(void)hr;m.spin=q>0;m.to=q==1?ch:q==2?b.h:q==3?ch+18:q==4?ch-18:ch+wrap(b.h-ch)/2;m.k1=k1;m.k2=k2;s.m[i]=m;D t=mtime(s,i,g);if(t<best)best=t;else s.m[i]=o;}
 for(int k=0;k<tries;k++){Mv o=s.m[i],m;m.e=r()%3?R(0,14):0;m.del=r()%2?R(-90,90):0;m.spin=r()%4>0;D ch=atan2(b.x-a.x,b.y-a.y)*180/PI+(sd<0?180:0);m.to=(r()%2?ch:b.h)+R(-40,40);m.k1=R(.08,.6);m.k2=R(.08,.6);s.m[i]=m;D t=mtime(s,i,g);if(t<best)best=t;else s.m[i]=o;}return best;};
 vector<pair<D,Sol>>res(4);mutex M;pair<D,Sol>GB;GB.first=1e9;vector<thread>v;for(int w=0;w<4;w++)v.emplace_back([&,w]{mt19937 r(w+1);auto U=[&]{return r()/4294967296.;};normal_distribution<D>G(0,1);Sol s=s0;vector<D>mt(N-1);for(int i=0;i<N-1;i++)mt[i]=seed(s,i,r,9000);D c=total(s,mt);res[w]={c,s};D T0=el();double nx=T0;
  while(el()<secs){if(el()>nx){nx+=(secs-T0)/7;lock_guard<mutex>l(M);if(res[w].first<GB.first)GB=res[w];if(GB.first<c){s=GB.second;c=GB.first;for(int i=0;i<N-1;i++)mt[i]=mtime(s,i,g);}}for(int rep=0;rep<200;rep++){D fr=max(0.,(secs-el())/(secs-T0)),te=.002+.05*fr*fr,sc=.15+fr;Sol&S=s;int i=r()%(N-1);
    if(U()<.4&&i>0&&S.n[i].ty!='L'){Nd on=S.n[i];Mv o1=S.m[i-1],o2=S.m[i];D ma=mt[i-1],mb=mt[i];S.n[i].a+=G(r)*(on.ty=='T'?2:8)*sc;if(on.ty=='T')S.n[i].a=max(-9.,min(9.,S.n[i].a));int pn=0;P p=pose(S.n[i]);bool ok=hits(p.x,p.y,p.h,pn)>=0;if(ok){if(U()<.5)S.m[i-1].to+=S.n[i].a-on.a;mt[i-1]=mtime(S,i-1,g);mt[i]=mtime(S,i,g);if(U()<.3){mt[i-1]=seed(S,i-1,r,15);mt[i]=seed(S,i,r,15);}D n=total(S,mt);if(n<c||U()<exp((c-n)/te)){c=n;goto done;}}S.n[i]=on;S.m[i-1]=o1;S.m[i]=o2;mt[i-1]=ma;mt[i]=mb;}
    else{Mv o=S.m[i];D om=mt[i];Mv&m=S.m[i];if(U()<.12)seed(S,i,r,40);else for(int q=0;q<2;q++)switch(r()%6){case 0:m.e=max(0.,m.e+G(r)*3*sc);break;case 1:m.del=max(-120.,min(120.,m.del+G(r)*20*sc));break;case 2:m.to+=G(r)*15*sc;break;case 3:m.k1=max(.05,min(.7,m.k1+G(r)*.12*sc));break;case 4:m.k2=max(.05,min(.7,m.k2+G(r)*.12*sc));break;case 5:if(U()<.2)m.spin^=1;}mt[i]=mtime(S,i,g);D n=total(S,mt);if(n<c||U()<exp((c-n)/te))c=n;else{m=o;mt[i]=om;}}
    done:;if(c<res[w].first-1e-6)res[w]={c,s};}}});
 for(auto&t:v)t.join();
 {mt19937 r(5);for(auto&z:res){Sol&s=z.second;vector<D>mt;for(int i=0;i<N-1;i++){auto dense=[&](D&t){Tr tr;int pen;SL=.12;bool ok=mv(pose(s.n[i]),pose(s.n[i+1]),lv(s.n[i]),ar(s.n[i+1]),s.m[i],g[i+1],t,pen,&tr);SL=0;return ok;};D t;if(!dense(t)){Mv bm;D bt=99;auto old=s.m[i];for(int k=0;k<6000;k++){Mv m=old;auto R=[&](D q){return normal_distribution<D>(0,q)(r);};m.e=max(0.,m.e+R(1.5));m.del+=R(8);m.to+=R(6);m.k1=max(.05,m.k1+R(.06));m.k2=max(.05,m.k2+R(.06));s.m[i]=m;D q=mtime(s,i,g);if(q<bt&&dense(t))bt=t,bm=m;}s.m[i]=bm;t=bt;}mt.push_back(t);}z.first=total(s,mt);}}
 sort(res.begin(),res.end(),[](auto&a,auto&b){return a.first<b.first;});printf("%s:",tag.c_str());for(auto&z:res)printf(" %.2f",z.first);puts("");
 // write the plan: every node, its wait, and the drive in parts
 Sol&s=res[0].second;SL=.12;vector<D>mt;for(int i=0;i<N-1;i++){D t;int p;Tr tr;mt.push_back(mv(pose(s.n[i]),pose(s.n[i+1]),lv(s.n[i]),ar(s.n[i+1]),s.m[i],g[i+1],t,p,&tr)?t:99);}Ev e;D tot=total(s,mt,&e);ofstream o(tag+".plan");o<<tot<<"\n";
 for(int i=0;i<N;i++){auto&n=s.n[i];P p=pose(n);string id=n.ty=='G'?GN[n.id]:n.ty=='P'?SN[n.id]:n.ty=='L'?(n.id?"bare":"stack"):"-";
  if(i){Tr tr;D t;int pen;mv(pose(s.n[i-1]),p,lv(s.n[i-1]),ar(n),s.m[i-1],g[i],t,pen,&tr);Mv&m=s.m[i-1];o<<"M "<<tr.size()<<" "<<t<<" "<<pen<<" "<<m.e<<" "<<m.del<<" "<<m.spin<<" "<<m.to<<" "<<m.k1<<" "<<m.k2<<"\n";for(auto&q:tr)o<<q[0]<<" "<<q[1]<<" "<<q[2]<<" "<<q[3]<<"\n";}
  o<<"N "<<n.ty<<" "<<id<<" "<<n.mode<<" "<<p.x<<" "<<p.y<<" "<<p.h<<" "<<e.w[i]<<" "<<e.act[i]<<"\n";}
}
