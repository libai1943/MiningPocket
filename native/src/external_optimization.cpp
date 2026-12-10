#include "../include/core.hpp"
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mutex>
// Native spatial-domain adaptations of the published LIOM and C-MINLP
// optimization stages.  See docs/native_optimization_transcription.json.
// No MATLAB, fixed reference map, or protected search DLL is used.
namespace mp { namespace optnative {
using Vec = std::vector<double>;
using FCB = int(*)(int,double*,int,double*,void*);
using GCB = int(*)(int,double*,int,int,double*,void*);
using JCB = int(*)(int,double*,int,int,int,int*,int*,double*,void*);
using HCB = int(*)(int,double*,int,double,int,double*,int,int,int*,int*,double*,void*);
using ICB = int(*)(int,int,double,double,double,double,double,double,double,double,int,void*);
struct Ipopt {
 HMODULE dll=nullptr;
 void*(*create)(int,double*,double*,int,double*,double*,int,int,int,FCB,GCB,FCB,JCB,HCB)=nullptr;
 void(*release)(void*)=nullptr;
 int(*str)(void*,char*,char*)=nullptr;
 int(*num)(void*,char*,double)=nullptr;
 int(*integer)(void*,char*,int)=nullptr;
 int(*solve)(void*,double*,double*,double*,double*,double*,double*,void*)=nullptr;
 int(*intermediate)(void*,ICB)=nullptr;
 std::string runtime;
 explicit Ipopt(const std::string& dir):runtime(dir) {
  auto wd=std::filesystem::absolute(std::filesystem::u8path(dir)).wstring();
  SetDllDirectoryW(wd.c_str());
  dll=LoadLibraryW((wd+L"/libipopt-3.dll").c_str());
  if(!dll)throw std::runtime_error("Ipopt runtime load failed: "+std::to_string(GetLastError()));
  create=reinterpret_cast<decltype(create)>(GetProcAddress(dll,"CreateIpoptProblem"));
  release=reinterpret_cast<decltype(release)>(GetProcAddress(dll,"FreeIpoptProblem"));
  str=reinterpret_cast<decltype(str)>(GetProcAddress(dll,"AddIpoptStrOption"));
  num=reinterpret_cast<decltype(num)>(GetProcAddress(dll,"AddIpoptNumOption"));
  integer=reinterpret_cast<decltype(integer)>(GetProcAddress(dll,"AddIpoptIntOption"));
  solve=reinterpret_cast<decltype(solve)>(GetProcAddress(dll,"IpoptSolve"));
  intermediate=reinterpret_cast<decltype(intermediate)>(GetProcAddress(dll,"SetIntermediateCallback"));
  if(!create||!release||!str||!num||!integer||!solve||!intermediate)
   throw std::runtime_error("Incomplete Ipopt C ABI");
 }
 ~Ipopt(){if(dll)FreeLibrary(dll);}
};
struct D {
 double v=0; std::array<double,11> g{};
 D()=default; D(double x):v(x){}
 static D variable(double x,int i){D a(x);a.g[i]=1;return a;}
};
D operator+(D a,const D&b){a.v+=b.v;for(int i=0;i<11;i++)a.g[i]+=b.g[i];return a;}
D operator-(D a,const D&b){a.v-=b.v;for(int i=0;i<11;i++)a.g[i]-=b.g[i];return a;}
D operator-(D a){a.v=-a.v;for(double&v:a.g)v=-v;return a;}
D operator*(const D&a,const D&b){D c(a.v*b.v);for(int i=0;i<11;i++)c.g[i]=a.g[i]*b.v+b.g[i]*a.v;return c;}
D operator/(const D&a,const D&b){D c(a.v/b.v);for(int i=0;i<11;i++)c.g[i]=(a.g[i]*b.v-a.v*b.g[i])/(b.v*b.v);return c;}
D dsin(const D&a){D b(std::sin(a.v));for(int i=0;i<11;i++)b.g[i]=std::cos(a.v)*a.g[i];return b;}
D dcos(const D&a){D b(std::cos(a.v));for(int i=0;i<11;i++)b.g[i]=-std::sin(a.v)*a.g[i];return b;}
D datan(const D&a){D b(std::atan(a.v));for(int i=0;i<11;i++)b.g[i]=a.g[i]/(1+a.v*a.v);return b;}
struct Row {double v=0,lo=0,hi=0;std::vector<int>c;Vec g;};
struct Plane {double a,b,c;};
struct Seed {
 Path parts;std::vector<Pose>q;std::vector<int>gear;std::vector<bool>tail;
 std::vector<double>k,v;int n=0;
};
Seed discretize(const Scene&s,const Path&input,double spacing) {
 Path merged;
 for(const auto&p:input) {
  if(p.L<1e-9)continue;
  if(!merged.empty()&&p.gear==merged.back().gear&&
    std::abs(p.k0-p.k1)<1e-12&&std::abs(merged.back().k0-merged.back().k1)<1e-12&&
    std::abs(merged.back().k1-p.k0)<1e-12)merged.back().L+=p.L;
  else merged.push_back(p);
 }
 Seed out;double total=length(merged),dist=0,tailStart=total-s.tail;
 for(const auto&p:merged) {
  deadline();
  std::vector<double>cuts{0,p.L};
  if(dist<tailStart-1e-8&&dist+p.L>tailStart+1e-8)cuts.insert(cuts.begin()+1,tailStart-dist);
  for(size_t z=1;z<cuts.size();z++) {
   double a=cuts[z-1],b=cuts[z];
   int count=std::max(1,int(std::ceil((b-a)/spacing)));
   // Two intervals are needed between two stationary endpoints.
   bool isolated=merged.size()==1;
   if(isolated)count=std::max(2,count);
   for(int j=0;j<count;j++){
    double aa=a+(b-a)*j/count,bb=a+(b-a)*(j+1)/count;
    out.parts.push_back({bb-aa,p.k0+(p.k1-p.k0)*aa/p.L,p.k0+(p.k1-p.k0)*bb/p.L,p.gear});
    out.tail.push_back(dist+aa>=tailStart-1e-7);
   }
  }
  dist+=p.L;
 }
 // Split a gear run containing only one interval.
 for(size_t i=0;i<out.parts.size();i++) {
  bool left=i==0||out.parts[i-1].gear!=out.parts[i].gear;
  bool right=i+1==out.parts.size()||out.parts[i+1].gear!=out.parts[i].gear;
  if(left&&right) {
   Piece p=out.parts[i];double km=(p.k0+p.k1)/2;bool tail=out.tail[i];
   out.parts[i]={p.L/2,p.k0,km,p.gear};
   out.parts.insert(out.parts.begin()+i+1,{p.L/2,km,p.k1,p.gear});
   out.tail.insert(out.tail.begin()+i+1,tail);i++;
  }
 }
 out.n=int(out.parts.size())+1;
 out.q.push_back(s.start);out.k.resize(out.n);out.v.resize(out.n,0);
 for(size_t i=0;i<out.parts.size();i++){out.q.push_back(advance(out.q.back(),out.parts[i]));out.gear.push_back(out.parts[i].gear);}
 out.k[0]=0;out.k.back()=0;
 for(int i=1;i<out.n-1;i++)out.k[i]=(out.parts[i-1].k1+out.parts[i].k0)/2;
 for(int i=0;i<out.n-1;i++)if(out.tail[i])out.k[i]=out.k[i+1]=0;
 return out;
}
int junctionCount(const Seed&s){int c=1;for(size_t i=1;i<s.gear.size();i++)c+=s.gear[i]!=s.gear[i-1];return c;}
struct Model {
 const Scene&s;World&w;const Params&p;const json&settings;
 bool liom;Seed seed;int n,nv;Vec x,lo,hi;
 std::vector<int>outColumn,dwellColumn;
 int outgoing(int i)const{return outColumn[i]>=0?outColumn[i]:5*i+3;}
 bool lengthColumn(int c)const{return c>=5*n&&c<6*n-1;}
 struct Cut {int segment;double fraction;std::vector<Plane> planes;};
 std::vector<Cut>cuts;
 std::vector<std::vector<Plane>> corridors;
 std::vector<Row>rows;Vec gradient,last;
 double objective=0,residual=0;bool cached=false,aborted=false;
 std::string callbackError;
 double rho,wa,wphi,womega,trust,headingTrust,localStop;
 double sweepPadding()const{double r=std::hypot(std::max(s.truck.front,s.truck.rear)+p.margin,s.truck.width/2+p.margin);return std::max(p.step,p.verifyStep)*.5*(1+r/s.truck.R)+1e-5;}
 int iterations=0,evals=0,jacNnz=0;
 Model(const Scene&ss,World&ww,const json&cfg,bool li,const Path&path)
  :s(ss),w(ww),p(ww.params),settings(cfg),liom(li),
   seed(discretize(ss,path,cfg.value("node_spacing_m",4.0))),n(seed.n),nv(6*n-1+2*junctionCount(seed)),
   x(nv,0),lo(nv,-1e19),hi(nv,1e19),outColumn(n,-1),dwellColumn(n,-1),corridors(n),
   rho(cfg.value("soft_dynamics_weight",1e5)),wa(cfg.value("acceleration_weight",.025)),
   wphi(cfg.value("steering_angle_weight",.00083983)),
   womega(cfg.value("steering_rate_weight",.0051)),
   trust(cfg.value("trust_region_m",5.0)),headingTrust(cfg.value("heading_trust_rad",1.2)),
   localStop(ctx?ctx->stopAt:1e6) {
  double K=1/s.truck.R;int next=6*n-1;
  for(int i=0;i<n-1;i++)if(i==0||seed.gear[i-1]!=seed.gear[i]){
   outColumn[i]=next++;dwellColumn[i]=next++;
  }
  for(int i=0;i<n;i++) {
   x[5*i]=seed.q[i].x;x[5*i+1]=seed.q[i].y;x[5*i+2]=seed.q[i].t;x[5*i+3]=seed.k[i];
   lo[5*i]=x[5*i]-trust;hi[5*i]=x[5*i]+trust;
   lo[5*i+1]=x[5*i+1]-trust;hi[5*i+1]=x[5*i+1]+trust;
   lo[5*i+2]=x[5*i+2]-headingTrust;hi[5*i+2]=x[5*i+2]+headingTrust;
   lo[5*i+3]=-K;hi[5*i+3]=K;lo[5*i+4]=0;
   int g=i==n-1?seed.gear.back():seed.gear[i];
   hi[5*i+4]=g==1?p.vf:p.vr;
   if(i>0)hi[5*i+4]=std::min(hi[5*i+4],seed.gear[i-1]==1?p.vf:p.vr);
   bool cusp=i>0&&i<n-1&&seed.gear[i-1]!=seed.gear[i];
   if(cusp)x[5*i+3]=seed.parts[i-1].k1;
   if(cusp||i==0||i==n-1)hi[5*i+4]=0;
   if(outColumn[i]>=0){
    int k=outColumn[i],d=dwellColumn[i];x[k]=seed.parts[i].k0;lo[k]=-K;hi[k]=K;
    double turn=std::abs(std::atan(s.truck.wb*x[k])-std::atan(s.truck.wb*x[5*i+3]))/p.omega;
    lo[d]=(cusp?p.shift:0)+p.settle;hi[d]=1000;
    x[d]=std::max(turn,cusp?p.shift:0)+p.settle;
   }
  }
  auto fix=[&](int j,double v){x[j]=lo[j]=hi[j]=v;};
  for(int j=0;j<3;j++)fix(j,j==0?s.start.x:(j==1?s.start.y:s.start.t));
  fix(5*(n-1),s.goal.x);fix(5*(n-1)+1,s.goal.y);
  fix(5*(n-1)+2,seed.q.back().t+wrap(s.goal.t-seed.q.back().t));
  fix(3,0);fix(5*(n-1)+3,0);
  for(int i=0;i<n-1;i++) {
   int j=5*n+i;x[j]=seed.parts[i].L;
   lo[j]=std::max(.02,x[j]*cfg.value("length_lower_ratio",.35));
   hi[j]=std::max(x[j]+.25,x[j]*cfg.value("length_upper_ratio",2.0));
   if(seed.tail[i]) {
    fix(j,x[j]);fix(outgoing(i),0);fix(5*(i+1)+3,0);
    // The prescribed straight terminal segment remains geometrically fixed.
    for(int a=i;a<=i+1;a++){
     double remaining=0;for(int b=a;b<n-1;b++)remaining+=seed.parts[b].L;
     fix(5*a,s.goal.x+remaining*std::cos(s.goal.t));
     fix(5*a+1,s.goal.y+remaining*std::sin(s.goal.t));
     fix(5*a+2,x[5*(n-1)+2]);
    }
   }
  }
  initializeSpeed();rebuildCorridors();
 }
 void check() {
  deadline();if(ctx&&ctx->elapsed()>=localStop){aborted=true;throw Timeout();}
 }
 void initializeSpeed() {
  Vec cap(n);
  for(int i=0;i<n;i++)cap[i]=hi[5*i+4];
  for(int i=0;i<n-1;i++) {
   double L=x[5*n+i],a=x[outgoing(i)],b=x[5*(i+1)+3],K=std::max(std::abs(a),std::abs(b));
   double vmax=K>1e-12?std::sqrt(p.lat/K):1e6;
   if(std::abs(b-a)>1e-10)vmax=std::min(vmax,p.omega*L/(s.truck.wb*std::abs(b-a)));
   cap[i]=std::min(cap[i],vmax);cap[i+1]=std::min(cap[i+1],vmax);
  }
  for(int i=0;i<n-1;i++)cap[i+1]=std::min(cap[i+1],std::sqrt(cap[i]*cap[i]+2*p.acc*x[5*n+i]));
  for(int i=n-2;i>=0;i--)cap[i]=std::min(cap[i],std::sqrt(cap[i+1]*cap[i+1]+2*p.brake*x[5*n+i]));
  for(int i=0;i<n;i++)x[5*i+4]=cap[i]*.92;
 }
 bool fixed(int c)const{return hi[c]-lo[c]<1e-14;}

 std::vector<Plane> corridorAt(Pose q) {
  check();const double extra=sweepPadding();
  const double front=s.truck.front+p.margin+extra,back=s.truck.rear+p.margin+extra,half=s.truck.width/2+p.margin+extra;
  double c=std::cos(q.t),sn=std::sin(q.t);
  std::array<Plane,4>side{{{c,sn,1e19},{-c,-sn,1e19},{-sn,c,1e19},{sn,-c,1e19}}};
  for(size_t j=0;j<w.points.size();j++){
   if((j&2047)==0)check();
   const auto&v=w.points[j];double dx=v.x-q.x,dy=v.y-q.y;
   double bx=c*dx+sn*dy,by=-sn*dx+c*dy;
   std::array<double,4>clearance{bx-front,-bx-back,by-half,-by-half};
   int face=int(std::max_element(clearance.begin(),clearance.end())-clearance.begin());
   if(clearance[face]<-1e-5)throw std::runtime_error("Corridor reference footprint intersects occupied point");
   auto&h=side[face];h.c=std::min(h.c,h.a*v.x+h.b*v.y-1e-6);
  }
  std::vector<Plane>answer;
  for(auto h:side)if(h.c<1e18)answer.push_back(h);
  return answer;
 }
 void rebuildCorridors() {
  Scope scoped("optimization_corridors");
  for(int i=0;i<n;i++){
   check();corridors[i].clear();
   if(fixed(5*i)&&fixed(5*i+1)&&fixed(5*i+2))continue;
   corridors[i]=corridorAt({x[5*i],x[5*i+1],x[5*i+2]});
  }
  cached=false;
 }
 int addCollisionCuts(const Path&proposed) {
  Scope scoped("optimization_collision_refinement");
  int added=0;Pose start=s.start;
  for(int i=0;i<n-1;i++){
   check();const auto&piece=proposed[i];
   if(!seed.tail[i]){
    std::vector<double>hits;
    for(double spacing:{p.step,p.verifyStep}){
     int count=std::max(2,int(std::ceil(piece.L/spacing)));
     for(int j=0;j<=count;j++){
      if((j&63)==0)check();
      double f=double(j)/count;
      if(w.collision(advance(start,piece,piece.L*f),sweepPadding()))hits.push_back(std::clamp(f,1e-5,1.-1e-5));
     }
    }
    std::sort(hits.begin(),hits.end());
    if(!hits.empty()) {
     for(double f:{hits.front(),hits[hits.size()/2],hits.back()}) {
      bool duplicate=false;
      for(auto&c:cuts)if(c.segment==i&&std::abs(c.fraction-f)<.015)duplicate=true;
      if(duplicate)continue;
      Pose reference=advance(seed.q[i],seed.parts[i],seed.parts[i].L*f);
      cuts.push_back({i,f,corridorAt(reference)});added++;
     }
    }
   }
   start=advance(start,piece);
   if(added>=12)break;
  }
  cached=false;return added;
 }
 void row(const D&a,const std::array<int,11>&cols,std::initializer_list<int>deps,double l,double u) {
  Row r;r.v=a.v;r.lo=l;r.hi=u;
  for(int k:deps)if(!fixed(cols[k])){r.c.push_back(cols[k]);r.g.push_back(a.g[k]);}
  if(r.c.empty()){
   if(a.v<l-1e-7||a.v>u+1e-7)throw std::runtime_error("Inconsistent fixed optimization constraint");
   return;
  }
  rows.push_back(std::move(r));
 }
 std::array<D,3> prediction(const std::array<D,11>&a,int gear) {
  Pose q{a[0].v,a[1].v,a[2].v};Piece z{a[10].v,a[3].v,a[8].v,gear};
  Pose e=advance(q,z);
  std::array<D,3> v{D(e.x),D(e.y),a[2]+D(.5*gear)*(a[3]+a[8])*a[10]};
  v[0].g[0]=1;v[1].g[1]=1;
  v[0].g[2]=-(e.y-q.y);v[1].g[2]=e.x-q.x;
  for(int j:{3,8,10}){
   double h=j==10?std::max(1e-6,z.L*1e-6):1e-6;
   Piece plus=z,minus=z;
   if(j==3){plus.k0+=h;minus.k0-=h;}
   if(j==8){plus.k1+=h;minus.k1-=h;}
   if(j==10){plus.L+=h;minus.L-=h;}
   Pose b=advance(q,plus),c=advance(q,minus);
   v[0].g[j]=(b.x-c.x)/(2*h);v[1].g[j]=(b.y-c.y)/(2*h);
  }
  return v;
 }
 Path output(const Vec&z)const{
  Path path;path.reserve(n-1);
  for(int i=0;i<n-1;i++)path.push_back({z[5*n+i],z[outgoing(i)],z[5*(i+1)+3],seed.gear[i]});
  return path;
 }
 void terminalRows(const Vec&z) {
  // An exact replay endpoint constraint complements LIOM's soft local residuals.
  // Endpoint sensitivities use the chain rule through the common integrator.
  auto path=output(z);std::vector<Pose>qs{ s.start };
  std::vector<std::array<D,3>>preds;
  for(int i=0;i<n-1;i++){
   std::array<D,11>a;
   a[0]=D::variable(qs.back().x,0);a[1]=D::variable(qs.back().y,1);
   a[2]=D::variable(qs.back().t,2);a[3]=D::variable(path[i].k0,3);
   a[8]=D::variable(path[i].k1,8);a[10]=D::variable(path[i].L,10);
   auto pr=prediction(a,path[i].gear);preds.push_back(pr);
   qs.push_back({pr[0].v,pr[1].v,pr[2].v});
  }
  std::array<Vec,3> jac{Vec(nv,0),Vec(nv,0),Vec(nv,0)};
  std::array<std::array<double,3>,3>A{{{1,0,0},{0,1,0},{0,0,1}}};
  for(int i=n-2;i>=0;i--) {
   auto&pr=preds[i];
   for(int k:{3,8,10}){
    int col=k==3?outgoing(i):(k==8?5*(i+1)+3:5*n+i);
    for(int r=0;r<3;r++)for(int d=0;d<3;d++)jac[r][col]+=A[r][d]*pr[d].g[k];
   }
   auto B=A;
   for(int r=0;r<3;r++)B[r][2]=A[r][0]*pr[0].g[2]+A[r][1]*pr[1].g[2]+A[r][2];
   A=B;
  }
  const double target[3]={s.goal.x,s.goal.y,x[5*(n-1)+2]};
  const double end[3]={qs.back().x,qs.back().y,qs.back().t};
  for(int r=0;r<3;r++){
   Row row;double scale=r==2?s.truck.wb:1;row.v=(end[r]-target[r])*scale;
   for(int i=0;i<n;i++)if(!fixed(5*i+3)){row.c.push_back(5*i+3);row.g.push_back(jac[r][5*i+3]*scale);}
   for(int i=0;i<n;i++)if(outColumn[i]>=0&&!fixed(outColumn[i])){row.c.push_back(outColumn[i]);row.g.push_back(jac[r][outColumn[i]]*scale);}
   for(int i=0;i<n-1;i++)if(!fixed(5*n+i)){row.c.push_back(5*n+i);row.g.push_back(jac[r][5*n+i]*scale);}
   if(!row.c.empty())rows.push_back(std::move(row));
  }
 }
 void evaluate(const double*values) {
  check();
  if(cached&&std::equal(last.begin(),last.end(),values))return;
  last.assign(values,values+nv);const Vec&z=last;
  rows.clear();gradient.assign(nv,0);objective=0;residual=0;evals++;
  for(int i=0;i<n-1;i++){
   if((i&15)==0)check();
   std::array<int,11>cols;
   for(int j=0;j<5;j++){cols[j]=5*i+j;cols[5+j]=5*(i+1)+j;}cols[3]=outgoing(i);cols[10]=5*n+i;
   std::array<D,11>a;for(int j=0;j<11;j++)a[j]=D::variable(z[cols[j]],j);
   auto pred=prediction(a,seed.gear[i]);
   std::array<D,3>err{a[5]-pred[0],a[6]-pred[1],D(s.truck.wb)*(a[7]-pred[2])};
   D sum=a[4]+a[9],dt=D(2)*a[10]/sum;
   D acc=(a[9]*a[9]-a[4]*a[4])/(D(2)*a[10]);
   D phi0=datan(D(s.truck.wb)*a[3]),phi1=datan(D(s.truck.wb)*a[8]);
   D om=(phi1-phi0)/dt,vm=sum/D(2);
   D f=dt+D(wa)*acc*acc;
   if(liom)f=f+D(wphi)*phi1*phi1+D(womega)*om*om;
   else f=f+D(wa)*vm*vm*om*om;
   if(liom){
    for(auto&e:err){f=f+D(rho)*e*e;residual+=e.v*e.v;}
   }else{
    row(err[0],cols,{0,2,3,5,8,10},0,0);
    row(err[1],cols,{1,2,3,6,8,10},0,0);
    row(err[2],cols,{2,3,7,8,10},0,0);
   }
   objective+=f.v;for(int j=0;j<11;j++)gradient[cols[j]]+=f.g[j];
   row(acc,cols,{4,9,10},-p.brake,p.acc);
   // Conservative within-interval steering-rate bound. Curvature is linear in arc length.
   D curvatureRate=D(s.truck.wb)*(a[8]-a[3])/a[10];
   row(curvatureRate*a[4],cols,{3,4,8,10},-p.omega,p.omega);
   row(curvatureRate*a[9],cols,{3,8,9,10},-p.omega,p.omega);
   row(a[4]*a[4]*a[3],cols,{3,4},-p.lat,p.lat);
   row(a[4]*a[4]*a[8],cols,{4,8},-p.lat,p.lat);
   row(a[9]*a[9]*a[3],cols,{3,9},-p.lat,p.lat);
   row(a[9]*a[9]*a[8],cols,{8,9},-p.lat,p.lat);
   row(sum,cols,{4,9},1e-4,1e19);
  }
  for(int i=0;i<n;i++)if(outColumn[i]>=0){
   std::array<int,11>cols{};cols[0]=5*i+3;cols[1]=outColumn[i];cols[2]=dwellColumn[i];
   D ki=D::variable(z[cols[0]],0),ko=D::variable(z[cols[1]],1),wait=D::variable(z[cols[2]],2);
   D change=(datan(D(s.truck.wb)*ko)-datan(D(s.truck.wb)*ki))/D(p.omega);
   row(wait-change,cols,{0,1,2},p.settle,1e19);
   row(wait+change,cols,{0,1,2},p.settle,1e19);
   objective+=wait.v;gradient[cols[2]]+=1;
  }
  double extra=sweepPadding();
  double f=s.truck.front+p.margin+extra,b=s.truck.rear+p.margin+extra,h=s.truck.width/2+p.margin+extra;
  for(int i=0;i<n;i++){
   if((i&15)==0)check();
   std::array<int,11>cols{};for(int j=0;j<5;j++)cols[j]=5*i+j;
   D px=D::variable(z[5*i],0),py=D::variable(z[5*i+1],1),th=D::variable(z[5*i+2],2);
   D c=dcos(th),sn=dsin(th);
   for(double vx:{-b,f})for(double vy:{-h,h}) {
    D xx=px+D(vx)*c-D(vy)*sn,yy=py+D(vx)*sn+D(vy)*c;
    for(auto pl:corridors[i])
     row(D(pl.a)*xx+D(pl.b)*yy,cols,{0,1,2},-1e19,pl.c);
    // Exact maximum of the original hull half-space violations: no hull
    // simplification and no relaxed collision geometry.
    if(!corridors[i].empty()&&!w.planes.empty()){
     size_t active=0;double largest=-1e300;
     for(size_t j=0;j<w.planes.size();j++){
      auto pl=w.planes[j];double value=pl[0]*xx.v+pl[1]*yy.v-pl[2];
      if(value>largest){largest=value;active=j;}
     }
     auto pl=w.planes[active];
     row(D(pl[0])*xx+D(pl[1])*yy-D(pl[2]),cols,{0,1,2},-1e19,0);
    }
   }
  }

  for(const auto&cut:cuts){
   check();int i=cut.segment;double fraction=cut.fraction;
   std::array<int,11>cols;
   for(int j=0;j<5;j++){cols[j]=5*i+j;cols[5+j]=5*(i+1)+j;}cols[3]=outgoing(i);cols[10]=5*n+i;
   std::array<D,11>a;for(int j=0;j<11;j++)a[j]=D::variable(z[cols[j]],j);
   a[8]=a[3]+D(fraction)*(a[8]-a[3]);a[10]=D(fraction)*a[10];
   auto q=prediction(a,seed.gear[i]);
   for(int r=0;r<2;r++){
    double previous=q[r].g[8];q[r].g[3]+=(1-fraction)*previous;
    q[r].g[8]*=fraction;q[r].g[10]*=fraction;
   }
   D cs=dcos(q[2]),sn=dsin(q[2]);
   for(double vx:{-b,f})for(double vy:{-h,h}){
    D xx=q[0]+D(vx)*cs-D(vy)*sn,yy=q[1]+D(vx)*sn+D(vy)*cs;
    for(auto pl:cut.planes)
     row(D(pl.a)*xx+D(pl.b)*yy,cols,{0,1,2,3,8,10},-1e19,pl.c);
    if(!w.planes.empty()){
     size_t active=0;double largest=-1e300;
     for(size_t j=0;j<w.planes.size();j++){
      auto pl=w.planes[j];double value=pl[0]*xx.v+pl[1]*yy.v-pl[2];
      if(value>largest){largest=value;active=j;}
     }
     auto pl=w.planes[active];
     row(D(pl[0])*xx+D(pl[1])*yy-D(pl[2]),cols,{0,1,2,3,8,10},-1e19,0);
    }
   }
  }
  if(liom)terminalRows(z);
  jacNnz=0;for(auto&r:rows)jacNnz+=int(r.c.size());
  cached=true;
  if(!std::isfinite(objective))throw std::runtime_error("Nonfinite optimization objective");
 }
};
template<class F> int guarded(Model&m,F f) {
 try{f();return 1;}catch(const Timeout&){m.aborted=true;return 0;}catch(const std::exception&e){m.callbackError=e.what();return 0;}catch(...){m.callbackError="unknown_callback_error";return 0;}
}
int fcb(int,double*x,int,double*f,void*p){auto&m=*static_cast<Model*>(p);return guarded(m,[&]{m.evaluate(x);*f=m.objective;});}
int gradcb(int,double*x,int,double*g,void*p){auto&m=*static_cast<Model*>(p);return guarded(m,[&]{m.evaluate(x);std::copy(m.gradient.begin(),m.gradient.end(),g);});}
int gcb(int,double*x,int,int,double*g,void*p){auto&m=*static_cast<Model*>(p);return guarded(m,[&]{m.evaluate(x);for(size_t i=0;i<m.rows.size();i++)g[i]=m.rows[i].v;});}
int jcb(int,double*x,int,int,int,int*ir,int*jc,double*v,void*p){
 auto&m=*static_cast<Model*>(p);
 return guarded(m,[&]{
  if(v)m.evaluate(x);
  int k=0;for(size_t r=0;r<m.rows.size();r++)for(size_t j=0;j<m.rows[r].c.size();j++){
   if(v)v[k]=m.rows[r].g[j];else{ir[k]=int(r);jc[k]=m.rows[r].c[j];}k++;
  }
 });
}
int hcb(int,double*,int,double,int,double*,int,int,int*,int*,double*,void*){return 1;}
int icb(int,int iteration,double,double,double,double,double,double,double,double,int,void*p){
 auto&m=*static_cast<Model*>(p);m.iterations=iteration;return guarded(m,[&]{m.check();});
}

json endpointPolish(Model&m) {
 Path before=m.output(m.x);Pose e=endpoint(m.s.start,before);
 double pos=distance(e,m.s.goal),angle=std::abs(wrap(e.t-m.s.goal.t));
 json log={{"attempted",false},{"position_before",pos},{"heading_before",angle}};
 if(pos>=1e-3||angle>=1e-4||!std::isfinite(pos))return log;
 if(pos<1e-9&&angle<1e-11)return log;
 log["attempted"]=true;Vec original=m.x;int iterations=0;
 auto error=[&](const Vec&z){
  Pose end=endpoint(m.s.start,m.output(z));
  return std::hypot(distance(end,m.s.goal),m.s.truck.wb*wrap(end.t-m.s.goal.t));
 };
 for(int it=0;it<10;it++){
  m.check();iterations++;
  m.rows.clear();m.terminalRows(m.x);
  if(m.rows.size()!=3)break;
  auto rows=m.rows;
  double rhs[3],A[3][4]{};
  for(int r=0;r<3;r++)rhs[r]=-rows[r].v;
  int count=int(rows[0].c.size());Vec weights(count);
  for(int j=0;j<count;j++){
   int col=rows[0].c[j];
   double scale=m.lengthColumn(col)?std::max(.5,m.seed.parts[col-5*m.n].L):1/m.s.truck.R;
   weights[j]=scale*scale;
   for(int r=0;r<3;r++)for(int c=0;c<3;c++)
    A[r][c]+=rows[r].g[j]*rows[c].g[j]*weights[j];
  }
  for(int r=0;r<3;r++){A[r][r]+=1e-16;A[r][3]=rhs[r];}
  bool singular=false;
  for(int c=0;c<3;c++){
   int pivot=c;for(int r=c+1;r<3;r++)if(std::abs(A[r][c])>std::abs(A[pivot][c]))pivot=r;
   if(std::abs(A[pivot][c])<1e-18){singular=true;break;}
   for(int j=c;j<4;j++)std::swap(A[c][j],A[pivot][j]);
   double divisor=A[c][c];for(int j=c;j<4;j++)A[c][j]/=divisor;
   for(int r=0;r<3;r++)if(r!=c){
    double factor=A[r][c];for(int j=c;j<4;j++)A[r][j]-=factor*A[c][j];
   }
  }
  if(singular)break;
  Vec step(count);
  for(int j=0;j<count;j++)for(int r=0;r<3;r++)step[j]+=weights[j]*rows[r].g[j]*A[r][3];
  double old=error(m.x);bool improved=false;
  for(double alpha:{1.,.5,.25,.125,.0625}){
   Vec trial=m.x;
   for(int j=0;j<count;j++){
    int col=rows[0].c[j];trial[col]=std::clamp(trial[col]+alpha*step[j],m.lo[col],m.hi[col]);
   }
   if(error(trial)<old){m.x=std::move(trial);improved=true;break;}
  }
  if(!improved||error(m.x)<1e-10)break;
 }
 double maxL=0,maxK=0;
 for(int i=0;i<m.n;i++){
  maxK=std::max(maxK,std::abs(m.x[5*i+3]-original[5*i+3]));
  if(m.outColumn[i]>=0)maxK=std::max(maxK,std::abs(m.x[m.outColumn[i]]-original[m.outColumn[i]]));
 }
 for(int i=0;i<m.n-1;i++)maxL=std::max(maxL,std::abs(m.x[5*m.n+i]-original[5*m.n+i]));
 if(maxL>.02||maxK>5e-4){m.x=original;log["reverted_for_large_correction"]=true;}
 e=endpoint(m.s.start,m.output(m.x));
 log["iterations"]=iterations;log["max_length_change_m"]=maxL;log["max_curvature_change_per_m"]=maxK;
 log["position_after"]=distance(e,m.s.goal);log["heading_after"]=std::abs(wrap(e.t-m.s.goal.t));
 m.cached=false;return log;
}

json solve(Model&m,Ipopt&api) {
 Scope scoped("optimization_nlp");
 m.cached=false;m.evaluate(m.x.data());
 Vec gl,gu;
 for(auto&r:m.rows){gl.push_back(r.lo);gu.push_back(r.hi);}
 void*problem=api.create(m.nv,m.lo.data(),m.hi.data(),int(gl.size()),gl.data(),gu.data(),m.jacNnz,0,0,fcb,gcb,gradcb,jcb,hcb);
 if(!problem)throw std::runtime_error("CreateIpoptProblem failed");
 struct Release {Ipopt&a;void*p;~Release(){a.release(p);}}release{api,problem};
 auto str=[&](const char*k,const std::string&v){if(!api.str(problem,const_cast<char*>(k),const_cast<char*>(v.c_str())))throw std::runtime_error(std::string("Invalid Ipopt option ")+k);};
 auto num=[&](const char*k,double v){if(!api.num(problem,const_cast<char*>(k),v))throw std::runtime_error(std::string("Invalid Ipopt option ")+k);};
 auto integer=[&](const char*k,int v){if(!api.integer(problem,const_cast<char*>(k),v))throw std::runtime_error(std::string("Invalid Ipopt option ")+k);};
 str("option_file_name","");str("linear_solver",m.settings.value("linear_solver",std::string("ma27")));
 str("hessian_approximation","limited-memory");str("mu_strategy","adaptive");str("sb","yes");
 str("honor_original_bounds","yes");str("fixed_variable_treatment","make_parameter");
 integer("print_level",m.settings.value("print_level",0));integer("max_iter",m.settings.value("max_iterations",m.liom?250:1200));
 integer("acceptable_iter",0);integer("limited_memory_max_history",12);
 num("tol",m.settings.value("nlp_tolerance",1e-7));num("constr_viol_tol",1e-10);num("bound_relax_factor",0);
 num("max_cpu_time",std::max(.01,m.localStop-(ctx?ctx->elapsed():0)));
 api.intermediate(problem,icb);
 Vec g(gl.size()),lambda(gl.size(),0),zl(m.nv,0),zu(m.nv,0);double objective=0;
 auto start=Clock::now();
 int status=api.solve(problem,m.x.data(),g.data(),&objective,lambda.data(),zl.data(),zu.data(),&m);
 double elapsed=std::chrono::duration<double>(Clock::now()-start).count();
 double violation=0;for(size_t i=0;i<g.size();i++)violation=std::max({violation,gl[i]-g[i],g[i]-gu[i]});
 json report={{"ipopt_status",status},{"iterations",m.iterations},{"evaluations",m.evals},
         {"nodes",m.n},{"variables",m.nv},{"collision_cuts",m.cuts.size()},{"constraints",gl.size()},{"jacobian_nonzeros",m.jacNnz},
         {"objective",objective},{"soft_residual_sum_squares",m.residual},
         {"constraint_violation",violation},{"seconds",elapsed},{"deadline_stopped",m.aborted}};
 if(m.aborted){report["objective"]=nullptr;report["constraint_violation"]=nullptr;}
 if(!m.callbackError.empty())report["callback_error"]=m.callbackError;
 return report;
}
} // namespace optnative
Result externalOptimize(const Scene&s,World&w,const Options&,const std::string&method,
                        const Result&initial,const json&settings) {
 using namespace optnative;
 if(method!="HA+LIOM"&&method!="C-MINLP")throw std::runtime_error("Unknown optimization backend");
 if(!initial.success)return initial;
 Scope scoped("external_optimization");
 Result result=initial;result.branch=method;bool liom=method=="HA+LIOM";
 json log={{"backend","Ipopt C ABI"},{"transcription","spatial_exact_integrator"},
  {"method_mechanism",liom?"soft_dynamics_iterated_corridors":"hard_dynamics_fixed_modes_trust_region"},
  {"corridor","inflated_rectangle_separating_planes"},{"stationary_steering","independent_curvature_at_start_and_cusps"},{"initial_J",initial.timing.J},
  {"iterations",json::array()},{"optimized_candidate_accepted",false}};
 try {
  deadline();
  std::wstring executable(32768,L'\0');
  DWORD chars=GetModuleFileNameW(nullptr,executable.data(),DWORD(executable.size()));
  if(!chars||chars>=executable.size())throw std::runtime_error("Cannot locate executable for Ipopt runtime");
  executable.resize(chars);
  std::string defaultRuntime=(std::filesystem::path(executable).parent_path().parent_path()/"runtime"/"ipopt").u8string();
  std::string runtime=settings.value("ipopt_runtime",defaultRuntime);
  static std::unique_ptr<Ipopt>api;
  if(!api||api->runtime!=runtime)api=std::make_unique<Ipopt>(runtime);
  Model model(s,w,settings,liom,initial.pieces);
  double reserve=settings.value("validation_reserve_seconds",.30);
  model.localStop=ctx?std::max(ctx->elapsed(),ctx->stopAt-reserve):1e6;
  int outer=liom?settings.value("outer_iterations",4):settings.value("collision_refinement_iterations",3);
  log["effective_parameters"]={{"node_spacing_m",settings.value("node_spacing_m",4.0)},
   {"trust_region_m",model.trust},{"sweep_certificate_padding_m",model.sweepPadding()},{"heading_trust_rad",model.headingTrust},{"soft_dynamics_weight",model.rho},
   {"acceleration_weight",model.wa},{"steering_angle_weight",model.wphi},{"steering_rate_weight",model.womega},
   {"outer_iterations",outer},{"max_iterations",settings.value("max_iterations",liom?250:1200)},
   {"validation_reserve_seconds",reserve},{"runtime",runtime}};
  for(int it=0;it<outer;it++){
   model.check();
   json step=solve(model,*api);
   if(!model.aborted)step["terminal_correction"]=endpointPolish(model);
   Path proposed=model.output(model.x);
   Pose end=endpoint(s.start,proposed);
   step["endpoint_position_error"]=distance(end,s.goal);
   step["endpoint_heading_error"]=std::abs(wrap(end.t-s.goal.t));
   bool geometric=false,accepted=false;
   if(!model.aborted) {
    geometric=validate(s,w,proposed,false,w.params.verifyStep)&&validate(s,w,proposed,false,w.params.step);
    if(geometric){
     Result candidate;bool ok=accept(s,w,proposed,candidate,method,false);
     step["public_profile_valid"]=ok;
     if(ok){
      step["candidate_J"]=candidate.timing.J;step["candidate_execution_seconds"]=candidate.timing.total;
      int totalCandidates=result.candidates+candidate.candidates;
      if(candidate.timing.J<result.timing.J-1e-8){
       double first=result.first;result=candidate;result.first=first;result.expanded=initial.expanded;accepted=true;
      }
      result.candidates=totalCandidates;
     }
    }
   }
   step["public_validation_passed"]=geometric;step["accepted"]=accepted;
   log["iterations"].push_back(step);
   if(accepted)log["optimized_candidate_accepted"]=true;
   if(model.aborted)break;
   if(!liom){
    if(!geometric&&distance(end,s.goal)<1e-3&&std::abs(wrap(end.t-s.goal.t))<1e-4&&it+1<outer){
     int added=model.addCollisionCuts(proposed);
     log["iterations"].back()["added_collision_cuts"]=added;
     if(added)continue;
    }
    break;
   }
   // Update corridor references using the exact replay, not an infeasible Euler polygon.
   if(geometric){
    Pose q=s.start;
    for(int i=0;i<model.n;i++){
     model.x[5*i]=q.x;model.x[5*i+1]=q.y;model.x[5*i+2]=q.t;
     if(i+1<model.n)q=advance(q,proposed[i]);
    }
   }
   if(it+1<outer){
    try{model.rebuildCorridors();}catch(const std::exception&e){log["corridor_update_stop"]=e.what();break;}
   }
  }
 }catch(const Timeout&){log["optimization_status"]="deadline_reached_incumbent_retained";}
 catch(const std::exception&e){
  log["optimization_error"]=e.what();
  // A missing optimizer is a setup failure, not a successful optimization baseline.
  if(std::string(e.what()).find("Ipopt runtime")!=std::string::npos||
     std::string(e.what()).find("Ipopt C ABI")!=std::string::npos){
   result.success=false;result.reason="optimization_backend_unavailable";
  }
 }
 log["returned_J"]=result.success?json(result.timing.J):json(nullptr);
 result.diagnostics["optimization"]=std::move(log);
 return result;
}
} // namespace mp
