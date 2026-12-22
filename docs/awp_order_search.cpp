// every order of the Worlds-qualifier AWP (starts at the left toggle, square to both toggles, comes off the bottom-right short goal toward the middle): preload + 4 of 6 stacks on G2/G3 (the preload's goal), LS, BR
#include <bits/stdc++.h>
#include <thread>
using namespace std;typedef float F;typedef double D;const D PI=M_PI,W=71.4,T=23.8,RCH=11.35;
struct P{D x,y,h;};
D GL[7][2]={{-2*T,-T},{-2*T,T},{T,-2*T},{-T,-2*T},{0,0},{-T,2*T},{2*T,-T}},GR[7]={3.5,3.5,3.5,3.5,4.5,3.5,3.5};
D SK[6][2]={{-69.5,24},{-69.5,-24},{-T,-T},{-2*T,-2*T},{24,-69.5},{-24,-69.5}};const char*SN[]={"A","C","FS","CS","D","B"},*GN[]={"G2","LS","BR","G3"};
D rad(D a){return a*PI/180;}D wrp(D a){a=fmod(a+180,360);if(a<0)a+=360;return a-180;}
const D VF=74,AC=190,BR=190;vector<D> TB;D wt0(D L){if(L<=0)return 0;D k=AC/VF,lo=0,hi=5;for(int i=0;i<50;i++){D t=(lo+hi)/2,v=VF*(1-exp(-k*t)),s=VF*(t-(1-exp(-k*t))/k)+v*v/(2*BR);(s<L?lo:hi)=t;}return lo+VF*(1-exp(-k*lo))/BR+.02;}
D WT(D L){D q=L*10;int i=(int)q;if(i+1>=(int)TB.size())return wt0(L);return TB[i]+(TB[i+1]-TB[i])*(q-i);}
D gap(const P&p,bool left){const D c=cos(rad(p.h)),s=sin(rad(p.h)),w=left?-s:-c;D u=left?p.x:p.y;if(w<.8192||u>-52)return 9;D t=(u+W)/w,q=(left?p.y:p.x)+t*(left?c:s);return fabs(q)<=11?t-7.25:9;}
// false = not allowed; adds stacks it would hit to mask. tg = goal being scored on; hold = carrying a piece at the back
bool ok(const P&p,int tg,bool hold,int&mask){D c=cos(rad(p.h)),s=sin(rad(p.h)),ac=fabs(c),as=fabs(s);
 if(fabs(p.x)+6.5*ac+7.25*as>W-.3||fabs(p.y)+6.5*as+7.25*ac>W-.3)return false;
 if((p.x+p.y+6.5*fabs(c-s)+7.25*fabs(c+s))/1.4142>-.5)return false;
 auto cl=[&](D*q){D dx=q[0]-p.x,dy=q[1]-p.y;return hypot(max(0.,fabs(dx*c-dy*s)-6.5),max(0.,fabs(dx*s+dy*c)-7.25));};
 for(int g=0;g<7;g++)if(cl(GL[g])<GR[g]+(g==tg?.3:.55))return false;
 for(int k=0;k<6;k++)if(cl(SK[k])<3)mask|=1<<k;
 if(hold){D a=p.x-RCH*s,b=p.y-RCH*c;if(fabs(a)>69.8||fabs(b)>69.8)return false;for(int g=0;g<7;g++)if(g!=tg&&hypot(GL[g][0]-a,GL[g][1]-b)<5.2)return false;for(int k=0;k<6;k++)if(hypot(SK[k][0]-a,SK[k][1]-b)<4.5)mask|=1<<k;}
 return true;}
struct M{F t=99;int mask=0;F cl=0,cb=0;bool good=false;};
// one move: maybe spin to face the way, then a curve to q
M mv(P p,P q,int sg,bool sp,D k,int tg,bool hold){M r;D cx=q.x-p.x,cy=q.y-p.y,C=hypot(cx,cy);D T0=0;int ms=0;
 if(sp){D w=atan2(cx,cy)*180/PI+(sg<0?180:0),d=wrp(w-p.h);if(fabs(d)>1){D tt=WT(5.5*rad(fabs(d)));int n=max(3,(int)(fabs(d)/12));for(int m=1;m<=n;m++){P z{p.x,p.y,p.h+d*m/n};if(!ok(z,tg,hold,ms))return r;if(gap(z,1)<=3.)r.cl+=tt/n;if(gap(z,0)<=3.)r.cb+=tt/n;}T0=tt;p.h=w;}}
 D sx=sg*sin(rad(p.h)),sy=sg*cos(rad(p.h)),ex=sg*sin(rad(q.h)),ey=sg*cos(rad(q.h));if((sx*cx+sy*cy)/C<0||(ex*cx+ey*cy)/C<.2)return r;
 D d=k*C;D ax=p.x+sx*d,ay=p.y+sy*d,bx=q.x-ex*d,by=q.y-ey*d;int n=max(6,min(24,(int)(C/2)));P o=p;D L=0;F gl[25],gb[25],dl[25];
 for(int m=1;m<=n;m++){D u=(D)m/n,v=1-u,a=v*v*v,b=3*v*v*u,c=3*v*u*u,e=u*u*u;P z;z.x=a*p.x+b*ax+c*bx+e*q.x;z.y=a*p.y+b*ay+c*by+e*q.y;D tx=v*v*(ax-p.x)+2*v*u*(bx-ax)+u*u*(q.x-bx),ty=v*v*(ay-p.y)+2*v*u*(by-ay)+u*u*(q.y-by);z.h=atan2(sg*tx,sg*ty)*180/PI;
  D ds=hypot(z.x-o.x,z.y-o.y),dt=fabs(wrp(z.h-o.h));if(dt/(ds+.01)>14)return r;if(!ok(z,m>n-3||m<4?tg:-1,hold,ms))return r;dl[m]=ds+5.5*rad(dt);L+=dl[m];gl[m]=gap(z,1);gb[m]=gap(z,0);o=z;}
 D tt=WT(L);for(int m=1;m<=n;m++){if(gl[m]<=3.)r.cl+=tt*dl[m]/L;if(gb[m]<=3.)r.cb+=tt*dl[m]/L;}
 r.t=T0+tt;r.mask=ms;r.good=true;return r;}
const int H=72;D hb(int a){return a*360./H;}P gp(int i,int a){D h=rad(hb(a));return{SK[i][0]+RCH*sin(h),SK[i][1]+RCH*cos(h),hb(a)};}P sp(int g,D h){return{GL[g][0]+RCH*sin(rad(h)),GL[g][1]+RCH*cos(rad(h)),h};}
struct O{F t=99;int mask=0;int how=0;}; // how: -1..: direct code, or via index*4+k
struct Leg{F t=99;int mask=0;int sb=0;D h=0;bool L=0,B=0;} leg[6][H][4];
vector<P> V;const int NO=4;O tr[4][H][6][H][3][NO];struct En{F t=99;int mask=0;int v=0;bool L=0;};En en[4][H][3][3];// finish at a toggle
D pre[4][H];int preY[4][H];
void put(O*o,O n){for(int i=0;i<NO;i++)if(o[i].t<=n.t&&(o[i].mask&n.mask)==o[i].mask)return;for(int i=0;i<NO;i++)if(n.t<o[i].t||((o[i].mask&n.mask)==n.mask&&o[i].t>=n.t))swap(o[i],n);}
template<class Fn>void par(int n,Fn f){atomic<int> c{0};vector<thread> th;for(int z=0;z<4;z++)th.emplace_back([&]{int i;while((i=c++)<n)f(i);});for(auto&t:th)t.join();}
const D KS[3]={.15,.3,.45};
struct Res{F t;int gx;int st[4],go[4],a[4];int o[4][2];int fin;int fo;};
int main(int argc,char**av){for(int i=0;i<2000;i++)TB.push_back(wt0(i*.1));int top=atoi(av[1]);
 for(int i=0;i<6;i++)for(int a=0;a<H;a++){P p=gp(i,a);int m=0;if(!ok(p,-1,false,m)||(m&(1<<i)))continue;for(int g=0;g<4;g++){D dx=GL[g][0]-p.x,dy=GL[g][1]-p.y;D h=atan2(-dx,-dy)*180/PI;if(hypot(dx,dy)-RCH<1)continue;P q=sp(g,h);M r=mv(p,q,-1,true,.33,g,true);if(!r.good)continue;D H2=fmod(h+720,360);if(g==2&&(H2<248||H2>335))continue;Leg&l=leg[i][a][g];l.t=r.t+.27;l.mask=r.mask&~(1<<i);l.h=h;l.sb=((int)lround(h/(360./H))%H+H)%H;l.L=r.cl>=.36;l.B=false;}}
 for(D x=-63.5;x<36;x+=5)for(D y=-63.5;y<36;y+=5)for(int a=0;a<24;a++){P p{x,y,a*15.};int m=0;if(ok(p,-1,false,m)&&!(m&~0))V.push_back(p);}
 fprintf(stderr,"via %zu\n",V.size());int NV=V.size();vector<char> VL(NV),VB(NV);for(int v=0;v<NV;v++)VL[v]=gap(V[v],1)<=2,VB[v]=gap(V[v],0)<=2&&fabs(wrp(V[v].h-180))<1;
 struct E{F t;short v;unsigned char mask;char k;F cl,cb;};vector<vector<E>> in(6*H);
 par(6*H,[&](int z){int i=z/H,a=z%H;P q=gp(i,a);int m=0;if(!ok(q,-1,false,m)||(m&(1<<i)))return;for(int v=0;v<NV;v++){D d=hypot(V[v].x-q.x,V[v].y-q.y);if(d<3||d>65)continue;M b;int bk=0;for(int k=0;k<6;k++){M r=mv(V[v],q,-1,k>=3,KS[k%3],-1,false);if(r.good&&!(r.mask>>i&1)&&r.t<b.t)b=r,bk=k;}if(b.good&&b.t<1.8)in[z].push_back({b.t,(short)v,(unsigned char)b.mask,(char)bk,b.cl,b.cb});}});
 par(4*H,[&](int z){int g=z/H,s=z%H;P p=sp(g,hb(s));int m0=0;pre[g][s]=99;if(!ok(p,g,false,m0))return;
  if(g==0||g==3)for(int y=-9;y<=9;y++)for(int bk=3;bk<=9;bk++){P st{-63.5+bk,(D)y,270};D dx=GL[g][0]-st.x,dy=GL[g][1]-y;D h=atan2(-dx,-dy)*180/PI;if(fabs(wrp(h-p.h))>2.6)continue;int m=0;if(!ok(st,g,false,m))continue;M r=mv(st,sp(g,h),-1,true,.33,g,true);F t=r.t+.2+.37+WT(bk);if(r.good&&!r.mask&&t<pre[g][s])pre[g][s]=t,preY[g][s]=(y+20)*100+bk;}
  P p2=p;p2.x+=2.5*sin(rad(p.h));p2.y+=2.5*cos(rad(p.h));int m2=m0;bool o2=ok(p2,g,false,m2);F t2=WT(2.5);
  vector<E> ov(NV);for(int v=0;v<NV;v++){ov[v].t=99;D d=hypot(V[v].x-p.x,V[v].y-p.y);if(d<3||d>65)continue;M b;int bk=0;for(int k=0;k<6;k++){M r=mv(k<3?p:p2,V[v],1,k>=3,KS[k%3],g,false);if(k>=3){if(!o2)continue;r.t+=t2;}if(r.good&&r.t<b.t)b=r,bk=k;}if(b.good&&b.t<2.2)ov[v]={b.t,(short)v,(unsigned char)b.mask,(char)bk,b.cl,b.cb};
   if(ov[v].t<9)for(int L=0;L<2;L++)if(gap(V[v],L)<=1.5&&fabs(wrp(V[v].h-(L?270:180)))<1){F q=ov[v].t+max(0.,.37-(L?ov[v].cl:ov[v].cb));En*e=en[g][s][L];En n{q,ov[v].mask,v,(bool)L};for(int i=0;i<3;i++)if(n.t<e[i].t)swap(n,e[i]);}}
  for(int i=0;i<6;i++)for(int a=0;a<H;a++){auto&I=in[i*H+a];if(I.empty())continue;P q=gp(i,a);auto*o=tr[g][s][i][a];
   auto add=[&](F t,int mask,F cl,F cb,int how){mask&=~(1<<i);put(o[0],{t,mask,how});if(cl>=.36)put(o[1],{t,mask,how});if(cb>=.36)put(o[2],{t,mask,how});};
   for(int k=0;k<12;k++){bool pl=k>=6;if(pl&&!o2)continue;D C=hypot(q.x-p.x,q.y-p.y);if(C<1)continue;M r=mv(pl?p2:p,q,-1,k%6>=3,KS[k%3],g,false);if(r.good&&!(r.mask>>i&1))add(r.t+(pl?t2:0),r.mask,r.cl,0,-1-k);}
   for(auto&e:I){auto&u=ov[e.v];if(u.t>9||(u.mask>>i&1))continue;F t=u.t+e.t;if(t>3.6)continue;F cl=u.cl+e.cl,cb=u.cb+e.cb;add(t,u.mask|e.mask,cl,0,e.v);if(cl<.36&&VL[e.v])add(t+.38-cl,u.mask|e.mask,.4,cb,e.v+100000);if(cb<.36&&VB[e.v])add(t+.38-cb,u.mask|e.mask,cl,.4,e.v+100000);}}});
 fprintf(stderr,"tables\n");
 vector<Res> all;mutex mu;vector<array<int,3>> jobs;for(int gx:{0,3})for(int i=0;i<6;i++)for(int g:{gx,1,2})jobs.push_back({gx,i,g});
 struct N{F t;short pa;char pt;char o,oi;};
 par(jobs.size(),[&](int jj){int gx=jobs[jj][0];vector<Res> loc;static thread_local N dp[4][H][4];
  int st[4],go[4];
  auto layer=[&](int n,int gone){int i=st[n],g=go[n];bool any=false;for(int a=0;a<H;a++){for(int z=0;z<4;z++)dp[n][a][z].t=99;Leg&l=leg[i][a][g];int now=gone|1<<i;if(l.t>9||(l.mask&~now))continue;int lb=(l.L?1:0)|(l.B?2:0);
    int pg=n?go[n-1]:gx;for(int b=0;b<H;b++){int s;if(n){if(leg[st[n-1]][b][pg].t>9)continue;s=leg[st[n-1]][b][pg].sb;}else{if(pre[gx][b]>9)continue;s=b;}
     for(int w=0;w<3;w++)for(int q=0;q<NO;q++){O&o=tr[pg][s][i][a][w][q];if(o.t>9)break;if(o.mask&~gone&~(1<<i))continue;int tb=lb|(w==1?1:w==2?2:0);
      for(int z=n?0:1;z<(n?4:2);z++){F t0=n?dp[n-1][b][z].t:(F)pre[gx][b];if(t0>30)continue;F t=t0+o.t+l.t;N&d=dp[n][a][z|tb];if(t<d.t)d={t,(short)b,(char)z,(char)w,(char)q},any=true;}break;}}}return any;};
  function<void(int,int)> rec=[&](int n,int gone){if(!layer(n,gone))return;gone|=1<<st[n];if(n==3){int c1=0,c2=0,cx=0;for(int k=0;k<4;k++){c1+=go[k]==1;c2+=go[k]==2;cx+=go[k]==gx;}if(!c1||!c2||!cx)return;Res r;r.t=99;for(int a=0;a<H;a++)for(int z=0;z<4;z++){N&d=dp[3][a][z];if(d.t>30)continue;int s=leg[st[3]][a][go[3]].sb;F t=d.t;int f=-1,fo=0;if(z!=3){if(z==0)continue;int L=z==2;bool y=false;for(int e=0;e<3;e++){En&E=en[go[3]][s][L][e];if(E.t<9&&!(E.mask&~gone)){t+=E.t;f=E.v;y=true;break;}}if(!y)continue;}
     if(t<r.t){r.t=t;r.fin=f;r.gx=gx;int A=a,Z=z;for(int k=3;k>=0;k--){N&d2=dp[k][A][Z];r.st[k]=st[k];r.go[k]=go[k];r.a[k]=A;r.o[k][0]=d2.o;r.o[k][1]=d2.oi;if(k==0)r.fo=d2.pa;A=d2.pa;Z=d2.pt;}}}
    if(r.t<30)loc.push_back(r);return;}
   for(int i=0;i<6;i++)if(!(gone>>i&1))for(int g:{gx,1,2}){st[n+1]=i;go[n+1]=g;rec(n+1,gone);}};
  st[0]=jobs[jj][1];go[0]=jobs[jj][2];rec(0,0);lock_guard<mutex> l(mu);all.insert(all.end(),loc.begin(),loc.end());});
 sort(all.begin(),all.end(),[](auto&a,auto&b){return a.t<b.t;});printf("%zu orders work\n",all.size());
 auto nm=[&](Res&r){string s=string("pre>")+GN[r.gx];for(int k=0;k<4;k++)s+=string(" ")+SN[r.st[k]]+">"+GN[r.go[k]]+(r.o[k][0]==1?"(L)":r.o[k][0]==2?"(B)":"");return s+(r.fin>=0?" end toggle":" end score");};
 for(size_t z=0;z<all.size();z++){Res&r=all[z];bool cur=r.gx==0&&r.st[0]==0&&r.go[0]==1&&r.st[1]==1&&r.go[1]==0&&r.st[2]==3&&r.go[2]==0&&r.st[3]==2&&r.go[3]==2;if((int)z<top||cur)printf("%zu %.2f %s%s\n",z,r.t,nm(r).c_str(),cur?"   <- NOW":"");
  if((int)z<top||cur){ofstream f("w_"+to_string(z)+".txt");D h0=hb(r.fo);int y=preY[r.gx][r.fo];f<<"0 -1 -63.5 "<<y/100-20<<" -90 0 0 0.5 Start\n4 -1 "<<-63.5+y%100<<" "<<y/100-20<<" -90 0 0 0.33 Back straight off the toggle\n2 "<<r.gx<<" 0 0 "<<h0<<" 0 1 0.33 PRELOAD\n";int pg=r.gx,ps=r.fo;for(int k=0;k<4;k++){O&o=tr[pg][ps][r.st[k]][r.a[k]][r.o[k][0]][r.o[k][1]];P q=gp(r.st[k],r.a[k]);int how=o.how;D kk=.3;int spn=0;if(how<0){int c=-1-how;if(c>=6)f<<"5 -1 0 0 "<<hb(ps)<<" 0 0 0.5 Ease off the goal\n";spn=c%6>=3;kk=KS[c%3];}else f<<(how>=100000?1:4)<<" -1 "<<V[how%100000].x<<" "<<V[how%100000].y<<" "<<V[how%100000].h<<" 0 0 0.3 Around\n";
    f<<"3 "<<r.st[k]<<" 0 0 "<<q.h<<" 1 "<<spn<<" "<<kk<<" stack "<<SN[r.st[k]]<<"\n";Leg&l=leg[r.st[k]][r.a[k]][r.go[k]];f<<"2 "<<r.go[k]<<" 0 0 "<<l.h<<" 0 1 0.33 onto "<<GN[r.go[k]]<<"\n";pg=r.go[k];ps=l.sb;}
   if(r.fin>=0)f<<"1 -1 "<<V[r.fin].x<<" "<<V[r.fin].y<<" "<<V[r.fin].h<<" 0 0 0.3 toggle\n";}}
}
