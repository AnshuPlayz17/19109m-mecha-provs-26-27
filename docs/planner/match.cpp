// The 15 s match autos, step 1: tries EVERY order of preload + stacks (and where the bottom toggle goes in) and prints the best.
// g++ -std=c++20 -O3 -march=native -ffast-math -pthread match.cpp -o match
// ZONE=3 ./match <stacks after the preload> <bottom toggle 0/1> <all three goals need 2: 0/1> <longest s> <out>   (ZONE: include/zone.hpp)
#define STRICT 1
#define MID
#define FINE 72
#define main skills_main
#include "search.cpp"
#undef main
const int MAXMID=getenv("MAXMID")?atoi(getenv("MAXMID")):0; // how many midfield corner stacks it may use. 0: their cup has the solid half at the bottom, so on a goal they hide a yellow half and show a blue one
int main(int ac,char**av){(void)ac;mkprof();const int want=atoi(av[1]),tog=atoi(av[2]),all=atoi(av[3]);const F LIM=atof(av[4]);
 const int GS[]={0,3,4},NS6=8; // Goal 2 (the preload), left short, bottom right short; the 6 stacks on our side + the 2 midfield corner stacks
 auto fix=[&](P p){int pen=0;return hits(p.x,p.y,p.h,pen);};
 for(int g=0;g<NG;g++)for(int i=0;i<NH;i++){GPp[g*NH+i]=gp(g,i*DH);GO_[g*NH+i]=(g==0||g>2)&&fix(gp(g,i*DH))>=0;}
 for(int i=0;i<NS6;i++)for(int m=0;m<2;m++)for(int j=0;j<NH;j++){int n=(i*2+m)*NH+j;PP[n]=sp_(i,m,j*DH);int r=fix(PP[n]);PO[n]=r>=0&&(r&~(1<<i))==0;}
 for(int z=0;z<5;z++)PP[TOGN+z]={-8.+4*z,-63.9,180},PO[TOGN+z]=tog&&fix(PP[TOGN+z])>=0;PP[STARTN]={-63.5,-9,270};PO[STARTN]=1;
 const int NPK=NS6*2*NH;GP=new Best[NG*NH*NP];PG=new Best[NP*NG*NH];TP=new Best[5*NP];vector<Best>PT(NPK*5),TG_(5*NG*NH);
 par(NG*NH,[&](int a){if(GO_[a])for(int n=0;n<STARTN;n++)if(PO[n])leg(GPp[a],PP[n],1,kind(n)?1:-1,kind(n)?0:1,GP[a*NP+n],1);});
 par(NP,[&](int n){if(PO[n]&&(n<NPK||n==STARTN))for(int a=0;a<NG*NH;a++)if(GO_[a])leg(PP[n],GPp[a],kind(n)?-1:1,-1,0,PG[n*NG*NH+a]);});
 if(tog){par(5*NPK,[&](int i){int n=i%NPK,z=i/NPK;if(PO[n]&&PO[TOGN+z]){leg(PP[TOGN+z],PP[n],-1,kind(n)?1:-1,0,TP[z*NP+n]);leg(PP[n],PP[TOGN+z],kind(n)?-1:1,1,0,PT[n*5+z]);}});
  par(5*NG*NH,[&](int i){int a=i%(NG*NH),z=i/(NG*NH);if(GO_[a]&&PO[TOGN+z])leg(PP[TOGN+z],GPp[a],-1,-1,0,TG_[i]);});}
 struct St{F t;int st[8],g[8],tg,hd[8],pk[8],z;};mutex M;vector<St>best; // tg: 2k = toggle before pickup k, 2k+1 = after it
 struct Lay{F f[NH];int bp[NH];F p[2*NH];int bg[2*NH],bz[2*NH],gz[NH];};
 vector<array<int,3>>jobs;for(int a=0;a<NS6;a++)for(int g:GS)for(int q=0;q<(tog?2*want:1);q++)jobs.push_back({a,g,q});
 par(jobs.size(),[&](int J){vector<Lay>L(want+1);auto [a0,g0,tg]=jobs[J];if(!tog)tg=-1;int st[8],gs[8];
  for(int i=0;i<NH;i++)L[0].f[i]=GO_[i]?PG[STARTN*NG*NH+i].worst(0)+.37+SCORE:99;
  function<void(int,int,int,array<int,NG>)>go=[&](int k,int gone,int prev,array<int,NG>c){ // k stacks done
   if(k==want){if(all&&(c[0]<2||c[3]<2||c[4]<2))return;F t=99;int hi=0;for(int i=0;i<NH;i++)if(L[k].f[i]<t)t=L[k].f[i],hi=i;if(t>LIM)return;
    St r;r.t=t;r.tg=tg;r.z=0;for(int q=k;q>0;q--){r.st[q-1]=st[q-1];r.g[q-1]=gs[q-1];r.hd[q]=hi;int j=L[q].bp[hi];if(tg==2*(q-1)+1)r.z=L[q].gz[hi];r.pk[q-1]=j;hi=L[q].bg[j];if(tg==2*(q-1))r.z=L[q].bz[j];}r.hd[0]=hi;
    lock_guard<mutex>l(M);best.push_back(r);return;}
   for(int s=0;s<NS6;s++){if(gone>>s&1||(k==0&&s!=a0))continue;Lay&Y=L[k+1];int lo=s*2*NH;int now=gone|1<<s;if(__builtin_popcount(now>>6)>MAXMID)continue;F dn=top(prev,c[prev]-1)/DNV;bool any=0;
    for(int j=0;j<2*NH;j++){F b=99;if(PO[lo+j])for(int i=0;i<NH;i++){if(L[k].f[i]>LIM)continue;if(tg==2*k){for(int z=0;z<5;z++){F a=GP[(prev*NH+i)*NP+TOGN+z].worst(gone);if(a>9)continue;F e=TP[z*NP+lo+j].worst(now);F t=L[k].f[i]+a+(F)TOG+e;if(e<9&&t<b)b=t,Y.bg[j]=i,Y.bz[j]=z;}}
      else{F e=GP[(prev*NH+i)*NP+lo+j].worst(now);if(e>9)continue;F t=L[k].f[i]+max(e,dn);if(t<b)b=t,Y.bg[j]=i;}}Y.p[j]=b+(j<NH?GRAB:INTK);any|=b<LIM;}
    if(!any)continue;st[k]=s;
    for(int g:GS){if(k==0&&g!=g0)continue;F up=top(g,c[g])/UPV+.1;bool ok=0;for(int i=0;i<NH;i++){F b=99;if(GO_[g*NH+i])for(int j=0;j<2*NH;j++){if(Y.p[j]>LIM)continue;if(tg==2*k+1){for(int z=0;z<5;z++){F a=PT[(lo+j)*5+z].worst(now);if(a>9)continue;F e=TG_[z*NG*NH+g*NH+i].worst(now);F t=Y.p[j]+max(a+(F)TOG+e,up);if(e<9&&t<b)b=t,Y.bp[i]=j,Y.gz[i]=z;}}
      else{F e=PG[(lo+j)*NG*NH+g*NH+i].worst(now);if(e>9)continue;F t=Y.p[j]+max(e,up);if(t<b)b=t,Y.bp[i]=j;}}Y.f[i]=b+SCORE;ok|=Y.f[i]<LIM;}
     if(!ok)continue;gs[k]=g;auto d=c;d[g]++;
     Lay keep=Y;go(k+1,now,g,d);Y=keep;}}};
  array<int,NG>c{1,0,0,1,1};go(0,0,0,c);});
 sort(best.begin(),best.end(),[](auto&a,auto&b){return a.t<b.t;});printf("%zu orders fit\n",best.size());
 for(int q=0;q<8&&q<(int)best.size();q++){auto&r=best[q];printf("%.2f: pre>G2",r.t);ofstream o(string(av[5])+"."+to_string(q));o<<r.t<<"\nG G2 "<<r.hd[0]*DH<<"\n";
  for(int k=0;k<want;k++){if(r.tg==2*k)printf(" [TOG]"),o<<"T "<<r.z<<"\n";printf(" %s%s",SN[r.st[k]],r.pk[k]/NH?"(i)":"");o<<"P "<<SN[r.st[k]]<<" "<<r.pk[k]/NH<<" "<<r.pk[k]%NH*DH<<"\n";if(r.tg==2*k+1)printf(" [TOG]"),o<<"T "<<r.z<<"\n";printf(">%s",GN[r.g[k]]);o<<"G "<<GN[r.g[k]]<<" "<<r.hd[k+1]*DH<<"\n";}puts("");}
}
