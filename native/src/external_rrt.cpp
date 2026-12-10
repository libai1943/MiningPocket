// Native RRT*-Connect baseline. Algorithm structure follows Klemm et al.,
// "RRT*-Connect: Faster, asymptotically optimal motion planning", ROBIO 2015,
// and CommonParking/+cp/RRTStarConnect.m. The map, vehicle, terminal reverse
// approach, execution scoring, and query deadline use the common benchmark API.
#include "../include/core.hpp"
namespace mp {
namespace external_rrt_detail {
struct Node {
    Pose q;
    int parent = -1;
    double cost = 0;
    Path edge;
    std::vector<int> children;
};
struct Tree { std::vector<Node> nodes; };
struct Counters {
    int samples=0, extensions=0, nearestCalls=0, parentChecks=0, rewires=0, meetings=0, duplicateCandidates=0;
};
static double lb(Pose a, Pose b, double R) {
    return std::max(distance(a,b),R*std::abs(wrap(a.t-b.t)));
}
static Path shortest(Pose a, Pose b, double R) {
    deadline();
    auto all=rsWords(a,b,R);
    if(all.empty()) return {};
    auto it=std::min_element(all.begin(),all.end(),
        [](const Path&a,const Path&b){return length(a)<length(b);});
    return *it;
}
static Path take(const Path& path,double L) {
    Path p;
    for(auto e:path) {
        if(L<=1e-10) break;
        if(e.L>L) {
            e.k1=e.k0+(e.k1-e.k0)*L/e.L;
            e.L=L;
        }
        if(e.L>1e-10) p.push_back(e);
        L-=e.L;
    }
    return p;
}
static std::string signature(const Path& input) {
    Path p;
    for(auto e:input) {
        if(e.L<=1e-9)continue;
        if(!p.empty()&&e.gear==p.back().gear&&
           std::abs(e.k0-e.k1)<1e-12&&std::abs(p.back().k0-p.back().k1)<1e-12&&
           std::abs(e.k0-p.back().k1)<1e-12)p.back().L+=e.L;
        else p.push_back(e);
    }
    std::ostringstream out;
    for(auto e:p)out<<std::llround(e.L*1e7)<<','<<std::llround(e.k0*1e10)<<','
                   <<std::llround(e.k1*1e10)<<','<<e.gear<<';';
    return out.str();
}
static Path rootPath(const Tree&t,int n) {
    std::vector<int> chain;
    for(int k=n;k>=0 && t.nodes[k].parent>=0;k=t.nodes[k].parent) {
        if(chain.size()>t.nodes.size()) throw std::runtime_error("RRT parent cycle");
        chain.push_back(k);
    }
    Path p;
    for(auto it=chain.rbegin();it!=chain.rend();++it)
        p.insert(p.end(),t.nodes[*it].edge.begin(),t.nodes[*it].edge.end());
    return p;
}
struct Extension { int node=-1; bool reached=false; };
static Extension extend(Tree&t,Pose target,World&w,double R,double step,double gamma,
                        int nodeCap,Counters&c) {
    deadline();
    ++c.extensions;
    std::vector<std::pair<double,int>> order;
    order.reserve(t.nodes.size());
    for(int i=0;i<int(t.nodes.size());++i) order.push_back({lb(t.nodes[i].q,target,R),i});
    std::sort(order.begin(),order.end());
    if(order.empty()) return {};
    if(order.front().first<1e-9) return {order.front().second,true};
    if(int(t.nodes.size())>=nodeCap) return {};
    int nearest=-1;
    double nearestD=inf;
    Path nearestP;
    for(auto item:order) {
        deadline();
        if(item.first>=nearestD-1e-12) break;
        ++c.nearestCalls;
        Path p=shortest(t.nodes[item.second].q,target,R);
        if(p.empty()) continue;
        double d=length(p);
        if(d<nearestD) {nearestD=d;nearest=item.second;nearestP=std::move(p);}
    }
    if(nearest<0) return {};
    bool reached=nearestD<=step+1e-10;
    Path edge=reached?nearestP:take(nearestP,step);
    if(edge.empty() || !w.check(t.nodes[nearest].q,edge)) return {};
    Pose qnew=endpoint(t.nodes[nearest].q,edge);
    if(reached && (distance(qnew,target)>1e-6 || std::abs(wrap(qnew.t-target.t))>1e-7)) return {};
    const Path nearestEdge=edge;
    int parent=nearest;
    double best=t.nodes[parent].cost+length(edge);
    int n=int(t.nodes.size())+1;
    double radius=std::min(step,gamma*std::cbrt(std::log(double(n))/double(n)));
    struct Near {int i; double d; Path toNew;};
    std::vector<Near> near;
    for(int i=0;i<int(t.nodes.size());++i) {
        if((i&63)==0) deadline();
        if(lb(t.nodes[i].q,qnew,R)>radius+1e-10) continue;
        Path p;
        if(i==nearest) p=nearestEdge;
        else p=shortest(t.nodes[i].q,qnew,R);
        if(p.empty()) continue;
        double d=length(p);
        if(d>radius+1e-10) continue;
        near.push_back({i,d,std::move(p)});
        ++c.parentChecks;
        if(t.nodes[i].cost+d<best-1e-9 && w.check(t.nodes[i].q,near.back().toNew)) {
            parent=i;best=t.nodes[i].cost+d;edge=near.back().toNew;
        }
    }
    int id=int(t.nodes.size());
    t.nodes.push_back({qnew,parent,best,edge,{}});
    t.nodes[parent].children.push_back(id);
    for(const auto&v:near) {
        deadline();
        if(v.i==0 || v.i==parent || best+v.d>=t.nodes[v.i].cost-1e-9) continue;
        // Strictly positive edge costs prohibit rewiring an ancestor through its descendant.
        Path reverse=invert(v.toNew);
        if(!w.check(qnew,reverse)) continue;
        int old=t.nodes[v.i].parent;
        auto&oldChildren=t.nodes[old].children;
        oldChildren.erase(std::remove(oldChildren.begin(),oldChildren.end(),v.i),oldChildren.end());
        t.nodes[id].children.push_back(v.i);
        double delta=best+v.d-t.nodes[v.i].cost;
        t.nodes[v.i].parent=id;
        t.nodes[v.i].edge=std::move(reverse);
        std::vector<int> queue{v.i};
        for(size_t h=0;h<queue.size();++h) {
            if((h&63)==0) deadline();
            int k=queue[h];t.nodes[k].cost+=delta;
            queue.insert(queue.end(),t.nodes[k].children.begin(),t.nodes[k].children.end());
        }
        ++c.rewires;
    }
    return {id,reached};
}
}
Result externalRRT(const Scene&s,World&w,const Options&o,const json&settings) {
    using namespace external_rrt_detail;
    Scope scope("external_rrt");
    const json&cfg=settings.contains("rrt")?settings.at("rrt"):settings;
    Result result;
    result.branch="RRT*-Connect";
    Counters counters;
    Tree trees[2];
    std::vector<std::pair<int,int>> meetings;
    std::set<std::string> submitted;
    int iterations=0;
    double started=ctx?ctx->elapsed():0;
    double improve=std::max(0.,cfg.value("improveSeconds",.20));
    int maxIterations=std::max(1,cfg.value("maxIterations",10000));
    int maxNodes=std::max(2,cfg.value("maxNodes",o.maxNodes));
    int maxCandidates=std::max(1,cfg.value("candidateLimit",12));
    double R=s.truck.R,step=cfg.value("stepRadius",1.5)*R,
           gamma=cfg.value("nearGammaRadius",5.)*R;
    std::uint32_t seed=cfg.value("seed",1729u)+std::uint32_t(s.id);
    std::mt19937 rng(seed);
    double solutionAt=-1;
    auto finish=[&]() {
        result.expanded=std::max(0,int(trees[0].nodes.size()+trees[1].nodes.size())-2);
        result.seconds=ctx?ctx->elapsed():0;
        result.diagnostics={{"iterations",iterations},{"sample_attempts",counters.samples},
            {"extensions",counters.extensions},{"nearest_rs_calls",counters.nearestCalls},
            {"parent_checks",counters.parentChecks},{"rewires",counters.rewires},
            {"tree_meetings",counters.meetings},{"seed",seed},
            {"duplicate_candidates_skipped",counters.duplicateCandidates},
            {"selection","minimum common J among validated complete candidates"},
            {"tree_metric","Reeds-Shepp arc length"},{"improve_seconds",improve},
            {"effective",{{"maxIterations",maxIterations},{"maxNodes",maxNodes},
                {"candidateLimit",maxCandidates},{"stepRadius",step/R},
                {"nearGammaRadius",gamma/R},{"improveSeconds",improve},{"seed",seed}}}};
        return result;
    };
    try {
        deadline();
        if(!(R>0 && step>0 && gamma>0)) throw std::runtime_error("invalid RRT geometry settings");
        Pose anchor=advance(s.goal,{s.tail,0,0,1});
        Path tail{{s.tail,0,0,-1}};
        trees[0].nodes.push_back({s.start,-1,0,{},{}});
        trees[1].nodes.push_back({anchor,-1,0,{},{}});
        if(w.collision(s.start) || !w.check(anchor,tail)) {
            result.reason="invalid_endpoint_or_terminal_approach";return finish();
        }
        double xmin=std::min(s.start.x,anchor.x),xmax=std::max(s.start.x,anchor.x),
               ymin=std::min(s.start.y,anchor.y),ymax=std::max(s.start.y,anchor.y);
        for(const Pose&p:w.hull) {
            xmin=std::min(xmin,p.x);xmax=std::max(xmax,p.x);
            ymin=std::min(ymin,p.y);ymax=std::max(ymax,p.y);
        }
        std::uniform_real_distribution<double> ux(xmin,xmax),uy(ymin,ymax),ut(-pi,pi);
        auto submit=[&](int i,int j) {
            Path p=cat(rootPath(trees[0],i),invert(rootPath(trees[1],j)));
            p=cat(std::move(p),tail);
            if(!submitted.insert(signature(p)).second){++counters.duplicateCandidates;return;}
            if(accept(s,w,p,result,"RRT*-Connect",false)) {
                if(solutionAt<0) solutionAt=ctx?ctx->elapsed():started;
            }
        };
        // The initial root connection is a legal CONNECT attempt; collision
        // checking and the common terminal approach are not bypassed.
        Path rootLink=shortest(s.start,anchor,R);
        if(!rootLink.empty() && w.check(s.start,rootLink)) {
            Path full=cat(rootLink,tail);submitted.insert(signature(full));
            accept(s,w,full,result,"RRT*-Connect",false);
            if(result.success) solutionAt=ctx?ctx->elapsed():started;
        }
        for(iterations=0;iterations<maxIterations;++iterations) {
            deadline();
            if(result.success && (result.candidates>=maxCandidates ||
                (ctx && ctx->elapsed()-solutionAt>=improve))) break;
            int active=iterations&1,other=1-active;
            ++counters.samples;
            Pose sample{ux(rng),uy(rng),ut(rng)};
            if(w.collision(sample)) continue;
            Extension a=extend(trees[active],sample,w,R,step,gamma,maxNodes,counters);
            if(a.node<0) continue;
            Extension b;
            int connects=0;
            do {
                deadline();
                b=extend(trees[other],trees[active].nodes[a.node].q,w,R,step,gamma,maxNodes,counters);
                ++connects;
            } while(b.node>=0 && !b.reached && connects<maxNodes);
            if(b.node>=0 && b.reached) {
                int i=active==0?a.node:b.node, j=active==0?b.node:a.node;
                meetings.push_back({i,j});++counters.meetings;
                submit(i,j);
            }
            // Rewiring may improve an existing meeting even without a new connection.
            if(result.success && !meetings.empty() && iterations%8==0) {
                auto best=std::min_element(meetings.begin(),meetings.end(),[&](auto a,auto b){
                    return trees[0].nodes[a.first].cost+trees[1].nodes[a.second].cost <
                           trees[0].nodes[b.first].cost+trees[1].nodes[b.second].cost;});
                submit(best->first,best->second);
            }
        }
        if(!result.success) result.reason="rrt_exhausted";
    } catch(const Timeout&) {
        if(!result.success) result.reason="timeout";
    }
    return finish();
}
} // namespace mp
