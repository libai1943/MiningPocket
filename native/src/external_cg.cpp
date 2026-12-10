// HA + nonlinear conjugate-gradient refinement, adapted from Dolgov et al.
// (IJRR 2010) and CommonParking/planners/HA_CG/+hacg. PR+ directions,
// Armijo backtracking, coarse/fine optimization, collision anchoring, and
// biarc lifting are retained. The occupied-point map and native shared
// execution evaluator replace the source repository's polygon/MATLAB APIs.
// Circular biarcs are not presented as continuous-curvature primitives.
#include "../include/core.hpp"
namespace mp {
namespace external_cg_detail {
struct V {
    double x=0,y=0;
    V operator+(V b)const{return{x+b.x,y+b.y};}
    V operator-(V b)const{return{x-b.x,y-b.y};}
    V operator*(double z)const{return{x*z,y*z};}
    V operator/(double z)const{return{x/z,y/z};}
    V&operator+=(V b){x+=b.x;y+=b.y;return *this;}
    V&operator-=(V b){x-=b.x;y-=b.y;return *this;}
};
static double dot(V a,V b){return a.x*b.x+a.y*b.y;}
static double cross(V a,V b){return a.x*b.y-a.y*b.x;}
static double norm(V a){return std::hypot(a.x,a.y);}
static V xy(Pose p){return{p.x,p.y};}
struct Stop {};
struct Config {
    double coarse=1.2,fine=.3,maxSeconds=3,gradTolerance=1e-3,stepTolerance=1e-7;
    double wObstacle=.15,wCurvature=3000,wCurvatureMin=0,wSmooth=.5,wVoronoi=.2;
    double obstacleRange=4,voronoiRange=12,alpha=3,curvatureTarget=1./15;
    double fieldSpacing=.5,siteSeparation=4,maxCoordinateStep=.6;
    int iterations=600,anchorPasses=12,fieldMaxCells=100000;
};
struct Stats {
    int objectiveCalls=0,iterations=0,lineSearches=0,anchorPasses=0,validStages=0;
    double initialObjective=0,finalObjective=0;
    int fieldPoints=0;
    json stages=json::array();
};
static void check(double until) {
    deadline();
    if(ctx && ctx->elapsed()>=until) throw Stop();
}
struct Near {
    double d=inf;
    V gradient,site;
    int label=-1;
};
static double boxDist2(const KDNode&n,V p) {
    double x=std::max({n.xmin-p.x,0.,p.x-n.xmax}),
           y=std::max({n.ymin-p.y,0.,p.y-n.ymax});
    return x*x+y*y;
}
static void nearestTree(const World&w,int id,V p,double&best,int&index) {
    const auto&n=w.tree[id];
    if(boxDist2(n,p)>best) return;
    if(n.left<0) {
        for(int i=n.begin;i<n.end;++i) {
            int j=w.order[i];V d=p-xy(w.points[j]);double v=dot(d,d);
            if(v<best) {best=v;index=j;}
        }
    } else {
        double l=boxDist2(w.tree[n.left],p),r=boxDist2(w.tree[n.right],p);
        if(l<=r) {
            if(l<=best) nearestTree(w,n.left,p,best,index);
            if(r<=best) nearestTree(w,n.right,p,best,index);
        } else {
            if(r<=best) nearestTree(w,n.right,p,best,index);
            if(l<=best) nearestTree(w,n.left,p,best,index);
        }
    }
}
static Near nearest(const World&w,V p) {
    double v=inf;int j=-1;
    if(!w.tree.empty()) nearestTree(w,0,p,v,j);
    Near r;
    if(j>=0) {
        r.d=std::sqrt(v);r.site=xy(w.points[j]);r.label=j;
        r.gradient=(p-r.site)/std::max(r.d,1e-10);
    }
    // Signed distance to the exterior hull keeps the potential inside the
    // same workspace used by the common full-vehicle collision checker.
    for(int i=0;i<int(w.planes.size());++i) {
        const auto&a=w.planes[i];
        double d=a[2]-p.x*a[0]-p.y*a[1];
        if(d<r.d) {
            r.d=d;r.gradient={-a[0],-a[1]};
            r.site=p-r.gradient*d;r.label=int(w.points.size())+i;
        }
    }
    return r;
}
struct Field {
    std::vector<V> points;
    std::vector<KDNode>tree;
    std::vector<int>order;
    double spacing=0;
    int build(int a,int b) {
        KDNode n{inf,-inf,inf,-inf,a,b};
        for(int i=a;i<b;++i) {
            auto p=points[order[i]];
            n.xmin=std::min(n.xmin,p.x);n.xmax=std::max(n.xmax,p.x);
            n.ymin=std::min(n.ymin,p.y);n.ymax=std::max(n.ymax,p.y);
        }
        int id=int(tree.size());tree.push_back(n);
        if(b-a>12) {
            int m=(a+b)/2;bool x=n.xmax-n.xmin>=n.ymax-n.ymin;
            std::nth_element(order.begin()+a,order.begin()+m,order.begin()+b,
                [&](int i,int j){return x?points[i].x<points[j].x:points[i].y<points[j].y;});
            int left=build(a,m),right=build(m,b);tree[id].left=left;tree[id].right=right;
        }
        return id;
    }
    void index() {
        order.resize(points.size());std::iota(order.begin(),order.end(),0);
        tree.clear();tree.reserve(points.size()/4+1);
        if(!points.empty())build(0,int(points.size()));
    }
    void query(int id,V p,double&best,V&site)const {
        auto n=tree[id];if(boxDist2(n,p)>best)return;
        if(n.left<0) {
            for(int i=n.begin;i<n.end;++i) {
                V q=points[order[i]];double d=dot(p-q,p-q);
                if(d<best){best=d;site=q;}
            }
        }else {
            double dl=boxDist2(tree[n.left],p),dr=boxDist2(tree[n.right],p);
            if(dl<=dr){if(dl<=best)query(n.left,p,best,site);if(dr<=best)query(n.right,p,best,site);}
            else{if(dr<=best)query(n.right,p,best,site);if(dl<=best)query(n.left,p,best,site);}
        }
    }
};
static Field buildField(const World&w,const Config&c,double until) {
    Field f;
    double xmin=inf,xmax=-inf,ymin=inf,ymax=-inf;
    for(auto p:w.hull) {
        xmin=std::min(xmin,p.x);xmax=std::max(xmax,p.x);
        ymin=std::min(ymin,p.y);ymax=std::max(ymax,p.y);
    }
    if(!std::isfinite(xmin) || xmax<=xmin || ymax<=ymin) return f;
    double h=c.fieldSpacing;
    double cells=(xmax-xmin)*(ymax-ymin)/(h*h);
    if(cells>c.fieldMaxCells) h*=std::sqrt(cells/c.fieldMaxCells);
    f.spacing=h;
    int nx=int(std::ceil((xmax-xmin)/h))+1,ny=int(std::ceil((ymax-ymin)/h))+1;
    std::vector<Near>previous(nx),row(nx);
    // A sampled GVD of the benchmark's occupied points. Requiring separated
    // sites suppresses ridges caused only by adjacent samples of one boundary.
    auto ridge=[&](const Near&a,const Near&b,V mid) {
        if(a.label!=b.label && a.d>.05 && b.d>.05 &&
           norm(a.site-b.site)>=c.siteSeparation) f.points.push_back(mid);
    };
    for(int y=0;y<ny;++y) {
        check(until);
        for(int x=0;x<nx;++x) {
            if((x&127)==0)check(until);
            V p{xmin+x*h,ymin+y*h};row[x]=nearest(w,p);
            if(x) ridge(row[x-1],row[x],{p.x-h/2,p.y});
            if(y) ridge(previous[x],row[x],{p.x,p.y-h/2});
        }
        previous.swap(row);
    }
    f.index();
    return f;
}
struct Sample {
    std::vector<Pose> q;
    std::vector<int> gear;
    std::vector<double> arc;
    std::vector<bool> fixed;
};
static Path slice(const Path&p,double a,double b) {
    Path r;double at=0;
    for(auto e:p) {
        double lo=std::max(a,at),hi=std::min(b,at+e.L);
        if(hi>lo+1e-10) {
            double k0=e.k0+(e.k1-e.k0)*(lo-at)/e.L,
                   k1=e.k0+(e.k1-e.k0)*(hi-at)/e.L;
            r.push_back({hi-lo,k0,k1,e.gear});
        }
        at+=e.L;
        if(at>=b-1e-10) break;
    }
    return r;
}
static Sample resample(Pose start,const Path&p,double spacing,bool fixedBoundaries,double until) {
    Sample s;
    std::vector<double> ends{0};
    for(auto e:p)ends.push_back(ends.back()+e.L);
    std::vector<double> cuts{0};
    for(size_t i=1;i<p.size();++i)
        if(fixedBoundaries||p[i].gear!=p[i-1].gear)cuts.push_back(ends[i]);
    cuts.push_back(ends.back());
    for(size_t k=1;k<cuts.size();++k) {
        double a=cuts[k-1],b=cuts[k];
        int n=std::max(1,int(std::ceil((b-a)/spacing)));
        for(int i=(k==1?0:1);i<=n;++i)s.arc.push_back(a+(b-a)*i/n);
    }
    Pose base=start;size_t segment=0;
    for(double at:s.arc) {
        check(until);
        while(segment+1<p.size()&&at>ends[segment+1]+1e-10) {
            base=advance(base,p[segment]);++segment;
        }
        s.q.push_back(advance(base,p[segment],std::clamp(at-ends[segment],0.,p[segment].L)));
        s.fixed.push_back(false);
    }
    segment=0;
    for(size_t i=1;i<s.arc.size();++i) {
        double midpoint=(s.arc[i-1]+s.arc[i])/2;
        while(segment+1<p.size()&&midpoint>ends[segment+1])++segment;
        s.gear.push_back(p[segment].gear);
    }
    for(double cut:cuts) {
        auto it=std::lower_bound(s.arc.begin(),s.arc.end(),cut-1e-9);
        if(it!=s.arc.end()&&std::abs(*it-cut)<1e-8)s.fixed[it-s.arc.begin()]=true;
    }
    int n=int(s.q.size());
    for(int i=0;i<std::min(3,n);++i) {s.fixed[i]=true;s.fixed[n-1-i]=true;}
    return s;
}

struct Arc {double L=0,k=0;bool ok=false;};
static Arc arc(V a,V tangent,V b) {
    V v=b-a;double r2=dot(v,v);
    if(r2<1e-20)return{0,0,true};
    double cr=cross(tangent,v),along=dot(tangent,v),k=2*cr/r2;
    if(std::abs(k)<1e-9)return{std::sqrt(r2),0,along>=0};
    double L=2*std::atan2(cr,along)/k;
    return{L,k,std::isfinite(L)&&L>=0};
}
static bool biarc(Pose a,Pose b,int gear,double R,Path&out) {
    out.clear();
    V av=xy(a),bv=xy(b),v=bv-av,
      t0{gear*std::cos(a.t),gear*std::sin(a.t)},
      t1{gear*std::cos(b.t),gear*std::sin(b.t)};
    if(norm(v)<1e-10)return std::abs(wrap(a.t-b.t))<1e-9;
    double A=2*(1-dot(t0,t1)),B=2*dot(v,t0+t1),C=-dot(v,v),u;
    if(std::abs(A)<1e-12) {
        if(B<=1e-12)return false;
        u=-C/B;
    } else {
        double root=std::sqrt(std::max(0.,B*B-4*A*C));
        u=2*(-C)/(B+root);
        if(!std::isfinite(u))u=(-B+root)/(2*A);
    }
    V mid=(av+bv+(t0-t1)*u)/2;
    Arc p=arc(av,t0,mid),q=arc(bv,t1*(-1),mid);
    if(!p.ok||!q.ok||p.L+q.L>10*norm(v)+1e-5)return false;
    if(std::abs(p.k)>1/R+1e-8||std::abs(q.k)>1/R+1e-8)return false;
    if(p.L>1e-11)out.push_back({p.L,gear*p.k,gear*p.k,gear});
    if(q.L>1e-11)out.push_back({q.L,-gear*q.k,-gear*q.k,gear});
    Pose end=endpoint(a,out);
    return distance(end,b)<=1e-7&&std::abs(wrap(end.t-b.t))<=1e-7;
}
static double objective(const std::vector<V>&P,const std::vector<int>&gear,const World&w,
                        const Field&field,const Config&c,std::vector<V>&G,double until,Stats&st) {
    check(until);++st.objectiveCalls;
    G.assign(P.size(),{});double f=0;
    for(int i=1;i<int(P.size())-1;++i) {
        if((i&63)==0)check(until);
        int d1=gear[i-1],d2=gear[i];
        V A=(P[i]-P[i-1])*d1,B=(P[i+1]-P[i])*d2;
        double la=std::max(norm(A),1e-7),lb=std::max(norm(B),1e-7),
               turn=std::atan2(cross(A,B),dot(A,B)),at=std::abs(turn),
               K=at/la,ex=std::max(0.,K-c.curvatureTarget),
               weight=2*c.wCurvature*ex+2*c.wCurvatureMin*K,
               sign=turn>0?1:turn<0?-1:0;
        f+=c.wCurvature*ex*ex+c.wCurvatureMin*K*K;
        V ga=(V{A.y,-A.x}*(sign/(la*la*la))-A*(at/(la*la*la)))*(d1*weight),
          gb=V{-B.y,B.x}*(sign/(lb*lb*la)*d2*weight);
        G[i-1]-=ga;G[i]+=ga-gb;G[i+1]+=gb;
        V dd=B-A,z=dd*(2*c.wSmooth);
        f+=c.wSmooth*dot(dd,dd);
        G[i-1]+=z*d1;G[i]-=z*(d1+d2);G[i+1]+=z*d2;
    }
    if(c.wObstacle>0||c.wVoronoi>0)for(int i=0;i<int(P.size());++i) {
        if((i&31)==0)check(until);
        Near near=nearest(w,P[i]);double dist=near.d;
        if(c.wObstacle>0) {
            double ex=std::max(0.,c.obstacleRange-dist);
            f+=c.wObstacle*ex*ex;G[i]-=near.gradient*(2*c.wObstacle*ex);
        }
        if(c.wVoronoi>0&&!field.points.empty()) {
            double best=inf;V site;
            if(!field.tree.empty())field.query(0,P[i],best,site);
            else for(auto q:field.points) {
                double d=dot(P[i]-q,P[i]-q);if(d<best){best=d;site=q;}
            }
            double dv=std::sqrt(best),d=std::max(dist,1e-6),e=std::max(dv,1e-6),
                   dm=c.voronoiRange,alpha=c.alpha;
            if(dist<=0) {f+=c.wVoronoi;continue;}
            if(dist>=dm)continue;
            double aa=alpha/(alpha+d),bb=e/(d+e),cc=(d-dm)*(d-dm)/(dm*dm);
            f+=c.wVoronoi*aa*bb*cc;
            double gd=-alpha/((alpha+d)*(alpha+d))*bb*cc-aa*e/((d+e)*(d+e))*cc+
                       aa*bb*2*(d-dm)/(dm*dm);
            double ge=aa*d/((d+e)*(d+e))*cc;
            G[i]+=near.gradient*(c.wVoronoi*gd)+(P[i]-site)*(c.wVoronoi*ge/std::max(dv,1e-10));
        }
    }
    return f;
}
static double dotv(const std::vector<double>&a,const std::vector<double>&b) {
    double v=0;for(size_t i=0;i<a.size();++i)v+=a[i]*b[i];return v;
}
static double maxabs(const std::vector<double>&a) {
    double v=0;for(double z:a)v=std::max(v,std::abs(z));return v;
}
static std::vector<V> optimize(const Sample&sample,const World&w,const Field&field,
                              const Config&c,double until,Stats&stats,const std::vector<V>&start) {
    std::vector<V> P=start;
    for(size_t i=0;i<P.size();++i)if(sample.fixed[i])P[i]=xy(sample.q[i]);
    std::vector<int>free;
    for(int i=0;i<int(P.size());++i)if(!sample.fixed[i])free.push_back(i);
    if(free.empty())return P;
    std::vector<double>x;for(int i:free){x.push_back(P[i].x);x.push_back(P[i].y);}
    auto eval=[&](const std::vector<double>&v,std::vector<double>&g) {
        for(size_t j=0;j<free.size();++j)P[free[j]]={v[2*j],v[2*j+1]};
        std::vector<V>G;
        double f=objective(P,sample.gear,w,field,c,G,until,stats);
        g.resize(v.size());
        for(size_t j=0;j<free.size();++j){g[2*j]=G[free[j]].x;g[2*j+1]=G[free[j]].y;}
        return f;
    };
    std::vector<double>g;double f=eval(x,g);
    if(stats.objectiveCalls==1)stats.initialObjective=f;
    std::vector<double>direction(g.size());
    for(size_t i=0;i<g.size();++i)direction[i]=-g[i];
    for(int iteration=0;iteration<c.iterations;++iteration) {
        check(until);++stats.iterations;
        if(!std::isfinite(f)||maxabs(g)<c.gradTolerance)break;
        double gd=dotv(g,direction);
        if(gd>=-1e-12*std::sqrt(dotv(g,g))*std::max(std::sqrt(dotv(direction,direction)),1.)) {
            for(size_t i=0;i<g.size();++i)direction[i]=-g[i];gd=-dotv(g,g);
        }
        double step=std::min(1.,c.maxCoordinateStep/std::max(maxabs(direction),1e-12));
        std::vector<double>xn(x.size()),gn;double fn=inf;bool accepted=false;
        for(int line=0;line<35;++line) {
            check(until);++stats.lineSearches;
            for(size_t i=0;i<x.size();++i)xn[i]=x[i]+step*direction[i];
            fn=eval(xn,gn);
            if(std::isfinite(fn)&&fn<=f+1e-4*step*gd){accepted=true;break;}
            step*=.5;
        }
        if(!accepted)break;
        double change=0,numerator=0;
        for(size_t i=0;i<x.size();++i) {
            change=std::max(change,std::abs(xn[i]-x[i]));
            numerator+=gn[i]*(gn[i]-g[i]);
        }
        double beta=std::max(0.,numerator/std::max(dotv(g,g),1e-30));
        if((iteration+1)%25==0||beta>10)beta=0;
        for(size_t i=0;i<g.size();++i)direction[i]=-gn[i]+beta*direction[i];
        x.swap(xn);g.swap(gn);f=fn;
        if(change<c.stepTolerance)break;
    }
    stats.finalObjective=f;
    for(size_t j=0;j<free.size();++j)P[free[j]]={x[2*j],x[2*j+1]};
    return P;
}
static std::vector<Pose> headings(const Sample&s,const std::vector<V>&P) {
    auto q=s.q;
    for(int i=0;i<int(q.size());++i) {q[i].x=P[i].x;q[i].y=P[i].y;}
    for(int i=1;i<int(q.size())-1;++i)if(!s.fixed[i]) {
        V A=P[i]-P[i-1],B=P[i+1]-P[i];
        double la=std::max(norm(A),1e-10),lb=std::max(norm(B),1e-10);
        V tangent=A*(s.gear[i-1]*lb/la)+B*(s.gear[i]*la/lb);
        if(norm(tangent)>1e-10)q[i].t=std::atan2(tangent.y,tangent.x);
    }
    return q;
}
static bool stage(const Scene&s,World&w,const Path&fallback,Sample sample,
                  const Field&field,const Config&c,double until,Stats&stats,Path&out) {
    out=fallback;
    std::vector<V> current;for(auto q:sample.q)current.push_back(xy(q));
    for(int pass=0;pass<c.anchorPasses;++pass) {
        check(until);++stats.anchorPasses;
        auto P=optimize(sample,w,field,c,until,stats,current);
        current=P;
        auto Q=headings(sample,P);
        Path trial;std::vector<int>bad;
        for(int e=0;e<int(sample.gear.size());++e) {
            check(until);
            Path edge;
            bool ok=true;
            if(sample.fixed[e]&&sample.fixed[e+1])
                edge=slice(fallback,sample.arc[e],sample.arc[e+1]);
            else ok=biarc(Q[e],Q[e+1],sample.gear[e],s.truck.R,edge);
            if(ok)ok=!edge.empty()&&w.check(Q[e],edge,w.params.verifyStep);
            if(!ok)bad.push_back(e);
            trial.insert(trial.end(),edge.begin(),edge.end());
        }
        double moved=0;int fixedCount=0;
        for(size_t i=0;i<P.size();++i) {
            moved=std::max(moved,norm(P[i]-xy(sample.q[i])));
            fixedCount+=sample.fixed[i]?1:0;
        }
        json record={{"pass",pass+1},{"nodes",sample.q.size()},
            {"fixed_fraction",double(fixedCount)/sample.q.size()},
            {"max_displacement",moved},{"invalid_edges",bad.size()},
            {"kind",c.wCurvatureMin>0?"fine":"coarse"}};
        stats.stages.push_back(record);
        if(bad.empty()) {
            Pose e=endpoint(s.start,trial),target=endpoint(s.start,fallback);
            if(distance(e,target)<1e-6&&std::abs(wrap(e.t-target.t))<1e-7) {
                out=std::move(trial);++stats.validStages;return true;
            }
            return false;
        }
        bool changed=false;
        for(int e:bad)for(int j=std::max(0,e-1);j<=std::min(int(sample.q.size())-1,e+2);++j)
            if(!sample.fixed[j]){sample.fixed[j]=true;changed=true;}
        if(!changed)return false;
    }
    return false;
}
// Continuous-curvature transcription of a CG-refined path. This is a
// representation adapter, not a search planner: it keeps every gear-run
// endpoint/cusp fixed, filters its curvature, and shoots a small smooth
// correction to reproduce that same endpoint exactly.
static bool solve3(double A[3][3],const double b[3],double x[3]) {
    double m[3][4];
    for(int i=0;i<3;++i){for(int j=0;j<3;++j)m[i][j]=A[i][j];m[i][3]=b[i];}
    for(int j=0;j<3;++j) {
        int pivot=j;for(int i=j+1;i<3;++i)if(std::abs(m[i][j])>std::abs(m[pivot][j]))pivot=i;
        if(std::abs(m[pivot][j])<1e-20)return false;
        for(int k=j;k<4;++k)std::swap(m[j][k],m[pivot][k]);
        double v=m[j][j];for(int k=j;k<4;++k)m[j][k]/=v;
        for(int i=0;i<3;++i)if(i!=j){double z=m[i][j];for(int k=j;k<4;++k)m[i][k]-=z*m[j][k];}
    }
    for(int i=0;i<3;++i)x[i]=m[i][3];return true;
}
struct CurvatureRun {
    Path original;
    std::vector<double> ends,integrals,base;
    std::vector<std::array<double,6>>basis;
    double L=0,R=15,ds=.25,width=1;
    int n=0,gear=1;
    double integral(double s)const {
        if(s<=0)return s*original.front().k0;
        if(s>=L)return integrals.back()+(s-L)*original.back().k1;
        int j=int(std::upper_bound(ends.begin(),ends.end(),s)-ends.begin())-1;
        j=std::clamp(j,0,int(original.size())-1);
        double z=s-ends[j];const auto&e=original[j];
        return integrals[j]+e.k0*z+.5*(e.k1-e.k0)/e.L*z*z;
    }
    CurvatureRun(const Path&p,double radius,double smoothing,double spacing)
        :original(p),R(radius),ds(spacing),width(smoothing) {
        gear=p.front().gear;ends={0};integrals={0};
        for(auto e:p){ends.push_back(ends.back()+e.L);integrals.push_back(integrals.back()+e.L*(e.k0+e.k1)/2);}
        L=ends.back();n=std::max(4,int(std::ceil(L/ds)));
        base.resize(n+1);basis.resize(n+1);
        double h=std::min(width,L*.2);
        for(int i=0;i<=n;++i) {
            double at=L*i/n,u=double(i)/n;
            double k=(integral(at+h/2)-integral(at-h/2))/h;
            auto blend=[](double v){v=std::clamp(v,0.,1.);return v*v*(3-2*v);};
            // Keep endpoint steering of the CG path. At a fixed saturated
            // circular cusp-to-cusp segment, imposing zero steering would
            // make an otherwise feasible geometric boundary problem impossible.
            // A pre-existing jump into the terminal straight remains one real
            // steering event; the dense interior biarc jumps are removed.
            k=original.front().k0+blend(at/h)*(k-original.front().k0);
            k=original.back().k1+blend((L-at)/h)*(k-original.back().k1);
            base[i]=k;
            for(int j=0;j<6;++j)basis[i][j]=(i==0||i==n)?0:std::sin((j+1)*pi*u);
        }
    }
    Path path(const std::array<double,7>&a)const {
        Path p;p.reserve(n);
        double scale=std::exp(a[0]),prev=base[0];
        for(int j=0;j<6;++j)prev+=a[j+1]*basis[0][j]/R;
        prev=std::clamp(prev,-1/R,1/R);
        for(int i=1;i<=n;++i) {
            double k=base[i];for(int j=0;j<6;++j)k+=a[j+1]*basis[i][j]/R;
            k=std::clamp(k,-1/R,1/R);
            p.push_back({L*scale/n,prev,k,gear});prev=k;
        }
        return p;
    }
};
static bool fitRun(Pose start,const Path&raw,double R,double width,double spacing,
                   double deviation,double until,Path&result,json&diagnostic) {
    CurvatureRun model(raw,R,width,spacing);
    Pose goal=endpoint(start,raw);
    std::array<double,7>a{};
    auto error=[&](const std::array<double,7>&z) {
        Path p=model.path(z);Pose end=endpoint(start,p);
        return std::array<double,3>{(end.x-goal.x)/R,(end.y-goal.y)/R,wrap(end.t-goal.t)};
    };
    auto merit=[](const std::array<double,3>&e){return e[0]*e[0]+e[1]*e[1]+e[2]*e[2];};
    auto e=error(a);int iterations=0;bool solved=false;
    for(;iterations<45;++iterations) {
        check(until);
        if(std::hypot(e[0],e[1])*R<2e-7&&std::abs(e[2])<2e-9){solved=true;break;}
        double jac[3][7],h=1e-5;
        for(int j=0;j<7;++j) {
            check(until);
            auto plus=a,minus=a;plus[j]+=h;minus[j]-=h;
            auto ep=error(plus),em=error(minus);
            for(int i=0;i<3;++i)jac[i][j]=(ep[i]-em[i])/(2*h);
        }
        bool accepted=false;
        for(double damping:{1e-10,1e-8,1e-6,1e-4}) {
            double normal[3][3]{},rhs[3]{-e[0],-e[1],-e[2]},dual[3];
            for(int i=0;i<3;++i)for(int k=0;k<3;++k) {
                for(int j=0;j<7;++j)normal[i][k]+=jac[i][j]*jac[k][j];
                if(i==k)normal[i][k]+=damping;
            }
            if(!solve3(normal,rhs,dual))continue;
            std::array<double,7>step{};double largest=0;
            for(int j=0;j<7;++j){for(int i=0;i<3;++i)step[j]+=jac[i][j]*dual[i];largest=std::max(largest,std::abs(step[j]));}
            double trust=largest>.25?.25/largest:1.;
            for(int line=0;line<12;++line) {
                check(until);
                auto z=a;double alpha=trust*std::pow(.5,line);
                for(int j=0;j<7;++j)z[j]+=alpha*step[j];
                z[0]=std::clamp(z[0],std::log(.75),std::log(1.35));
                for(int j=1;j<7;++j)z[j]=std::clamp(z[j],-2.,2.);
                auto ez=error(z);
                if(merit(ez)<merit(e)*(1-1e-5*alpha)) {
                    a=z;e=ez;accepted=true;break;
                }
            }
            if(accepted)break;
        }
        if(!accepted)break;
    }
    diagnostic={{"iterations",iterations},{"endpoint_position_error",R*std::hypot(e[0],e[1])},
        {"endpoint_heading_error",std::abs(e[2])},{"shooting_solved",solved}};
    if(!solved)return false;
    Path p=model.path(a);
    double maxDeviation=0;Pose q=start;
    for(int i=0;i<=model.n;++i) {
        if((i&31)==0)check(until);
        double arc=model.L*double(i)/model.n;
        Pose ref=endpoint(start,slice(raw,0,arc));
        maxDeviation=std::max(maxDeviation,distance(q,ref));
        if(i<model.n)q=advance(q,p[i]);
    }
    diagnostic["max_deviation_from_cg_path"]=maxDeviation;
    diagnostic["length_scale"]=std::exp(a[0]);
    if(maxDeviation>deviation)return false;
    result=std::move(p);return true;
}
static bool transcribe(Pose start,const Path&raw,double R,double width,double spacing,
                       double deviation,double until,Path&out,json&details) {
    out.clear();details=json::array();Pose q=start;
    for(size_t first=0;first<raw.size();) {
        size_t end=first+1;while(end<raw.size()&&raw[end].gear==raw[first].gear)++end;
        Path run(raw.begin()+first,raw.begin()+end),fitted;json detail;
        bool ok=fitRun(q,run,R,width,spacing,deviation,until,fitted,detail);
        detail["gear"]=run.front().gear;details.push_back(detail);
        if(!ok)return false;
        q=endpoint(q,run);out=cat(std::move(out),fitted);first=end;
    }
    return true;
}

}
Result externalCG(const Scene&s,World&w,const Options&o,const Result&initial,const json&settings) {
    using namespace external_cg_detail;
    (void)o;
    Scope scope("external_cg");
    const json&cfg=settings.contains("cg")?settings.at("cg"):settings;
    Result best=initial;best.branch="HA+CG";
    Stats stats;Config c;
    c.coarse=cfg.value("coarseSpacing",.08*s.truck.R);
    c.fine=cfg.value("fineSpacing",.02*s.truck.R);
    c.maxSeconds=cfg.value("maxSeconds",3.);
    c.iterations=cfg.value("maxIterations",600);c.anchorPasses=cfg.value("maxAnchorPasses",12);
    c.gradTolerance=cfg.value("gradientTolerance",1e-3);c.stepTolerance=cfg.value("stepTolerance",1e-7);
    c.wObstacle=cfg.value("wObstacle",.15);c.wCurvature=cfg.value("wCurvature",3000.);
    c.wCurvatureMin=cfg.value("wCurvatureMin",0.);c.wSmooth=cfg.value("wSmooth",.5);
    c.wVoronoi=cfg.value("wVoronoi",.2);
    c.obstacleRange=cfg.value("obstacleRange",1.25*(s.truck.width/2+w.params.margin));
    c.voronoiRange=cfg.value("voronoiRange",.8*s.truck.R);
    c.alpha=cfg.value("alpha",.2*s.truck.R);c.curvatureTarget=1/s.truck.R;
    c.fieldSpacing=cfg.value("fieldSpacing",std::max(.25,.1*s.truck.width));
    c.siteSeparation=cfg.value("siteSeparation",s.truck.width);
    c.fieldMaxCells=cfg.value("fieldMaxCells",100000);
    c.maxCoordinateStep=cfg.value("maxCoordinateStep",.04*s.truck.R);
    json candidates=json::array();
    bool improved=false;std::string status="not_started";Field field;
    double started=ctx?ctx->elapsed():0,until=ctx?std::min(ctx->stopAt,started+c.maxSeconds):inf;
    json transcriptions=json::array();
    const double fitSpacing=cfg.value("transcriptionSpacing",.25);
    const double fitDeviation=cfg.value("transcriptionDeviation",s.truck.width/2);
    std::vector<double>fitWidths=cfg.value("transcriptionWidths",
        std::vector<double>{.25*s.truck.R,.12*s.truck.R,.06*s.truck.R,.03*s.truck.R});
    auto evaluate=[&](const Path&refined,const Path&tail,const std::string&name) {
        Path candidate=cat(refined,tail);
        double before=best.timing.J;
        Timing t=profile(candidate,s.truck,w.params);
        candidates.push_back({{"stage",name},{"representation","biarc"},{"J",t.J},{"stops",t.stops},
            {"cusps",t.cusps},{"length",t.L},{"execution_seconds",t.total},
            {"better_than_incumbent",t.J<before-1e-9}});
        accept(s,w,candidate,best,"HA+CG",false);
        improved|=best.timing.J<before-1e-9;
        if(cfg.value("continuousTranscription",true))for(double width:fitWidths) {
            check(until);Path smooth;json runs;
            bool fitted=transcribe(s.start,refined,s.truck.R,width,fitSpacing,fitDeviation,until,smooth,runs);
            json record={{"stage",name},{"width",width},{"endpoint_reconstruction",fitted},{"runs",runs}};
            if(fitted) {
                Path full=cat(smooth,tail);
                bool feasible=validate(s,w,full,false,w.params.verifyStep);
                record["common_validation"]=feasible;
                if(feasible) {
                    Timing timing=profile(full,s.truck,w.params);
                    record["J"]=timing.J;record["stops"]=timing.stops;record["cusps"]=timing.cusps;
                    record["length"]=timing.L;record["execution_seconds"]=timing.total;
                    double old=best.timing.J;
                    accept(s,w,full,best,"HA+CG",false);
                    record["accepted"]=best.timing.J<old-1e-9;
                    improved|=best.timing.J<old-1e-9;
                }
            }
            transcriptions.push_back(record);
        }
    };
    try {
        if(!initial.success) {status="no_search_seed";}
        else {
            if(c.coarse<=0||c.fine<=0||c.maxSeconds<0||c.fieldSpacing<=0||
               c.fieldMaxCells<1||c.siteSeparation<0||c.voronoiRange<=0||c.alpha<=0)
                throw std::runtime_error("invalid CG settings");
            check(until);
            if(!validate(s,w,initial.pieces,false))throw std::runtime_error("invalid HA seed for CG");
            double total=length(initial.pieces),prefixLength=total-s.tail;
            if(prefixLength<0)throw std::runtime_error("HA seed missing terminal approach");
            Path fixedTail=slice(initial.pieces,prefixLength,total);
            Path coarseSeed=slice(initial.pieces,0,prefixLength);
            if(coarseSeed.empty())status="terminal_approach_only";
            else {
                if(c.wVoronoi>0)field=buildField(w,c,until);
                stats.fieldPoints=int(field.points.size());
                Sample coarse=resample(s.start,coarseSeed,c.coarse,false,until);
                Path coarsePath;
                bool coarseOk=stage(s,w,coarseSeed,coarse,field,c,until,stats,coarsePath);
                if(coarseOk)evaluate(coarsePath,fixedTail,"coarse");
                check(until);
                // The fine pass keeps primitive interfaces fixed and reduces
                // curvature magnitude, as in the source two-pass smoother.
                Config fineConfig=c;
                fineConfig.wCurvatureMin=cfg.value("fineCurvatureWeight",1.);
                fineConfig.wObstacle=fineConfig.wVoronoi=fineConfig.wSmooth=0;
                Sample fine=resample(s.start,coarsePath,c.fine,true,until);
                Path finePath;
                bool fineOk=stage(s,w,coarsePath,fine,field,fineConfig,until,stats,finePath);
                if(fineOk)evaluate(finePath,fixedTail,"fine");
                status=improved?"accepted_refinement":"retained_valid_seed";
            }
        }
    } catch(const Stop&) {status="local_budget_incumbent";}
      catch(const Timeout&) {status="query_deadline_incumbent";if(!best.success)best.reason="timeout";}
    best.seconds=ctx?ctx->elapsed():0;
    best.diagnostics={{"status",status},{"objective_calls",stats.objectiveCalls},
        {"cg_iterations",stats.iterations},{"line_search_trials",stats.lineSearches},
        {"anchor_passes",stats.anchorPasses},{"valid_stages",stats.validStages},
        {"field_points",stats.fieldPoints},{"field_actual_spacing",field.spacing},
        {"initial_objective",stats.initialObjective},{"last_stage_objective",stats.finalObjective},
        {"accepted_improvement",improved},{"stage_diagnostics",stats.stages},
        {"candidate_diagnostics",candidates},{"transcription_diagnostics",transcriptions},
        {"curve_lift","CG biarcs followed by fixed-cusp continuous-curvature transcription"},
        {"map_potential","occupied-point GVD with exterior hull"},
        {"selection","retain minimum common J among validated seed and CG candidates"},
        {"effective",{{"coarseSpacing",c.coarse},{"fineSpacing",c.fine},{"maxSeconds",c.maxSeconds},
            {"maxIterations",c.iterations},{"maxAnchorPasses",c.anchorPasses},
            {"gradientTolerance",c.gradTolerance},{"stepTolerance",c.stepTolerance},
            {"wObstacle",c.wObstacle},{"wCurvature",c.wCurvature},{"wCurvatureMin",c.wCurvatureMin},
            {"wSmooth",c.wSmooth},{"wVoronoi",c.wVoronoi},{"obstacleRange",c.obstacleRange},
            {"voronoiRange",c.voronoiRange},{"alpha",c.alpha},{"curvatureTarget",c.curvatureTarget},
            {"fieldSpacing",c.fieldSpacing},{"siteSeparation",c.siteSeparation},
            {"fieldMaxCells",c.fieldMaxCells},{"maxCoordinateStep",c.maxCoordinateStep},
            {"fineCurvatureWeight",cfg.value("fineCurvatureWeight",1.)},
            {"continuousTranscription",cfg.value("continuousTranscription",true)},
            {"transcriptionSpacing",fitSpacing},{"transcriptionDeviation",fitDeviation},
            {"transcriptionWidths",fitWidths}}}};
    return best;
}
} // namespace mp
