// Native BiRRT-HC and directed CC-PRM adapters.
// Search structures adapted from CommonParking d5869fab112a3cd31f052d5d2e497d88e2b3e7b9.
// HC steering: Banzhaf et al., ITSC 2017. CC steering: Fraichard/Scheuer, TRO 2004.
// See third_party/steering_functions for original copyright/license notices.
#include "../include/core.hpp"
#include "steering_functions/hc_cc_state_space/hc00_reeds_shepp_state_space.hpp"
#include "steering_functions/hc_cc_state_space/hc0pm_reeds_shepp_state_space.hpp"
#include "steering_functions/hc_cc_state_space/hcpm0_reeds_shepp_state_space.hpp"
#include "steering_functions/hc_cc_state_space/hcpmpm_reeds_shepp_state_space.hpp"
#include "steering_functions/hc_cc_state_space/cc00_reeds_shepp_state_space.hpp"
#include "../third_party/steering_functions/cc_topological.hpp"
#include <unordered_set>

namespace mp {
namespace sampling {
struct Q { Pose p; double k = 0; };
struct Configuration {
    double R, kappa, ramp, sigma, gamma, goalBias, padding, headingWeight;
    double softClearance, clearanceStep, improvementSeconds;
    std::array<double,4> weights{{1,2,1,1}};
    int maxNodes, maxIterations, neighbours, maxSolutions;
    unsigned seed;
    bool first;
    Configuration(const Scene& s, const json& j, bool hc) {
        R=s.truck.R;
        if (!(R>0)) throw std::invalid_argument("Positive truck turning radius required");
        kappa=1/R;
        ramp=j.value("transition_length_over_radius",4.0/15.0)*R;
        if (!(ramp>0)) throw std::invalid_argument("Positive transition-length ratio required");
        sigma=kappa/ramp;
        gamma=j.value("neighbour_gamma_over_radius",1.8)*R;
        goalBias=j.value("goal_bias_probability",0.05);
        padding=j.value("sampling_padding_over_radius",0.0)*R;
        headingWeight=j.value("heading_metric_weight",1.0);
        softClearance=j.value("soft_clearance_over_radius",0.06)*R;
        clearanceStep=j.value("clearance_step_over_radius",0.05)*R;
        improvementSeconds=j.value("improvement_seconds",0.5);
        maxNodes=j.value("maximum_nodes",j.value("maximum_roadmap_nodes",2500));
        maxIterations=j.value("maximum_iterations",hc?100000:25000);
        neighbours=j.value("nearest_neighbours",16);
        maxSolutions=j.value("maximum_solutions",30);
        first=j.value("return_first_solution",false);
        unsigned base=j.value("seed_base",hc?66000u:2004064u);
        seed=j.value("seed",base+static_cast<unsigned>(s.id));
        if (j.contains("internal_cost_weights") && j["internal_cost_weights"].is_array()
            && j["internal_cost_weights"].size()==4)
            for(int n=0;n<4;++n) weights[n]=j["internal_cost_weights"][n].get<double>();
        if (!(gamma>0 && goalBias>=0 && goalBias<=1 && padding>=0 &&
              headingWeight>=0 && softClearance>0 && clearanceStep>0 &&
              improvementSeconds>=0 && maxNodes>=2 && maxIterations>=1 &&
              neighbours>=1 && maxSolutions>=1))
            throw std::invalid_argument("Invalid sampling configuration");
        for(double a:weights) if(!std::isfinite(a)||a<0)
            throw std::invalid_argument("Sampling weights must be finite and nonnegative");
    }
};
struct Counters {
    std::uint64_t proposals=0, steering=0, edgeChecks=0, rejectedEndpoints=0;
    std::uint64_t rewires=0, bridgeCount=0, roadmapEdges=0;
    int nodesA=1,nodesB=1;
    bool hitDeadline=false;
};
bool closePose(Pose a,Pose b) {
    return distance(a,b)<2e-6 && std::abs(wrap(a.t-b.t))<2e-8;
}
struct Steering {
    double kappa, sigma;
    steering::HC00_Reeds_Shepp_State_Space hc00;
    steering::HC0pm_Reeds_Shepp_State_Space hc0pm;
    steering::HCpm0_Reeds_Shepp_State_Space hcpm0;
    steering::HCpmpm_Reeds_Shepp_State_Space hcpmpm;
    steering::CC00_Reeds_Shepp_State_Space cc00;
    Counters& counts;
    Steering(const Configuration& c,Counters& n)
      :kappa(c.kappa),sigma(c.sigma),
       hc00(kappa,sigma),hc0pm(kappa,sigma),hcpm0(kappa,sigma),
       hcpmpm(kappa,sigma),cc00(kappa,sigma),counts(n) {}
    static steering::State state(Q q) { return {q.p.x,q.p.y,q.p.t,q.k,0}; }
    bool convert(Q a,Q b,const std::vector<steering::Control>& controls,Path& p,bool cc) {
        p.clear();
        for(const auto& u:controls) {
            const double L=std::abs(u.delta_s);
            if (!std::isfinite(L)||!std::isfinite(u.kappa)||!std::isfinite(u.sigma))
                return false;
            if(L<1e-12) continue;
            Piece z{L,u.kappa,u.kappa+u.sigma*L,u.delta_s>=0?1:-1};
            if(std::max(std::abs(z.k0),std::abs(z.k1))>kappa+1e-8) return false;
            // HC may change curvature at cusps; same-direction joins remain continuous.
            if(!p.empty() && (cc||p.back().gear==z.gear) &&
               std::abs(p.back().k1-z.k0)>1e-7) return false;
            p.push_back(z);
        }
        if(p.empty()) return closePose(a.p,b.p)&&std::abs(a.k-b.k)<1e-8;
        if(std::abs(p.front().k0-a.k)>1e-7 || std::abs(p.back().k1-b.k)>1e-7)
            return false;
        return closePose(endpoint(a.p,p),b.p);
    }
    bool link(Q a,Q b,bool cc,Path& p) {
        Scope scope("sampling_steering");
        deadline(); ++counts.steering;
        auto sa=state(a),sb=state(b);
        std::vector<steering::Control> controls;
        if(cc) {
            controls=cc00.get_controls(sa,sb);
            deadline();
            auto topological=cpcc::topological(sa,sb,kappa,sigma);
            if(controls.empty() ||
              (!topological.empty() && cpcc::length(topological)<cpcc::length(controls)))
                controls=std::move(topological);
        } else {
            const bool az=std::abs(a.k)<1e-10,bz=std::abs(b.k)<1e-10;
            if(az&&bz) controls=hc00.get_controls(sa,sb);
            else if(az) controls=hc0pm.get_controls(sa,sb);
            else if(bz) controls=hcpm0.get_controls(sa,sb);
            else controls=hcpmpm.get_controls(sa,sb);
        }
        deadline();
        if(!convert(a,b,controls,p,cc)) { ++counts.rejectedEndpoints; p.clear(); return false; }
        return true;
    }
};
struct Box {
    double xmin=inf,xmax=-inf,ymin=inf,ymax=-inf;
    void add(Pose p) { xmin=std::min(xmin,p.x); xmax=std::max(xmax,p.x);
                      ymin=std::min(ymin,p.y); ymax=std::max(ymax,p.y); }
    Box(const Scene& s,const World& w,Pose anchor,double padding) {
        add(s.start); add(anchor);
        for(auto p:w.hull) add(p);
        if(w.hull.empty()) for(auto p:s.boundary) add(p);
        xmin-=padding; xmax+=padding; ymin-=padding; ymax+=padding;
        if(!(xmax>xmin && ymax>ymin)) throw std::invalid_argument("Invalid sampling bounds");
    }
    Pose sample(std::mt19937& rng)const {
        std::uniform_real_distribution<double> u(0,1);
        return {xmin+(xmax-xmin)*u(rng),ymin+(ymax-ymin)*u(rng),-pi+2*pi*u(rng)};
    }
};
double now() { return ctx?ctx->elapsed():0; }
bool done(const Result& r,const Configuration& c) {
    if(!r.success) return false;
    return c.first || r.candidates>=c.maxSolutions || now()-r.first>=c.improvementSeconds;
}
bool checkEdge(World& w,Q from,const Path& p,Counters& n) {
    deadline(); ++n.edgeChecks;
    return w.check(from.p,p,0,false);
}
Path withTail(Path p,double L) { if(L>1e-12) p.push_back({L,0,0,-1}); return p; }

// Complete-path statistics preserve the source's non-additive curvature and clearance terms.
struct Stats { double L=0,integral=0,clearance=inf; int cusps=0,first=0,last=0; };
Stats append(const Stats& a,const Stats& b) {
    if(a.L<1e-12) return b;
    if(b.L<1e-12) return a;
    return {a.L+b.L,a.integral+b.integral,std::min(a.clearance,b.clearance),
            a.cusps+b.cusps+(a.last!=b.first),a.first,b.last};
}
Stats reversed(Stats a) { std::swap(a.first,a.last);a.first=-a.first;a.last=-a.last;return a; }
Stats edgeStats(Q q,const Path& p,World& w,const Configuration& c) {
    Stats s; s.clearance=c.softClearance;
    for(const auto& piece:p) {
        deadline();
        if(s.first==0) s.first=piece.gear;
        if(s.last!=0 && s.last!=piece.gear) ++s.cusps;
        s.last=piece.gear; s.L+=piece.L;
        const double a=piece.k0,b=piece.k1;
        s.integral += a*b<0 ? piece.L*(a*a+b*b)/(2*(std::abs(a)+std::abs(b)))
                            : 0.5*piece.L*(std::abs(a)+std::abs(b));
        // Clearance is a soft ranking term only, not an additional hard buffer.
        // Estimate minimum extra body expansion at samples; hard safety uses w.check.
        if(c.weights[3]>0 && s.clearance>1e-5) {
            const int n=std::max(1,int(std::ceil(piece.L/c.clearanceStep)));
            for(int j=0;j<=n;++j) {
                deadline();
                Pose z=advance(q.p,piece,piece.L*j/n);
                if(!w.collision(z,s.clearance)) continue;
                double lo=0,hi=s.clearance;
                for(int bisection=0;bisection<5;++bisection) {
                    deadline();
                    const double m=(lo+hi)/2;
                    if(w.collision(z,m)) hi=m; else lo=m;
                }
                s.clearance=lo;
            }
        }
        q.p=advance(q.p,piece);
    }
    return s;
}
double cost(const Stats& s,const Configuration& c) {
    return c.weights[0]*s.L/c.R+c.weights[1]*s.cusps
        +c.weights[2]*s.integral/(c.kappa*std::max(s.L,1e-12))
        +c.weights[3]*(1-std::min(c.softClearance,std::max(0.0,s.clearance))/c.softClearance);
}
struct TreeNode {
    Q q; int parent=-1; Path incoming; Stats edge,total;
    std::vector<int> children;
    std::uint64_t version=0;
};
using Tree=std::vector<TreeNode>;
Path branch(const Tree& t,int id) {
    std::vector<int> order;
    while(id>0) { deadline();order.push_back(id);id=t[id].parent;
        if(order.size()>t.size()) throw std::runtime_error("Sampling tree cycle"); }
    Path out;
    for(auto i=order.rbegin();i!=order.rend();++i)
        out.insert(out.end(),t[*i].incoming.begin(),t[*i].incoming.end());
    return out;
}
struct Link { int node; Path p; double L; };
std::vector<Link> nearestLinks(const Tree& t,Q q,Steering& steering,const Configuration& c) {
    const int n=int(t.size());
    const double radius=c.gamma*std::pow(std::log(n+1.0)/(n+1.0),1.0/3.0);
    std::vector<std::pair<double,int>> bound;bound.reserve(n);
    for(int i=0;i<n;++i) {
        if((i&63)==0) deadline();
        const double lb=std::max(distance(t[i].q.p,q.p),
                                  c.R*std::abs(wrap(t[i].q.p.t-q.p.t)));
        bound.push_back({lb,i});
    }
    std::sort(bound.begin(),bound.end());
    std::vector<Link> links; double nearest=inf;int nearestIndex=-1;
    for(auto b:bound) {
        deadline();
        if(b.first>std::max(radius,nearest)+1e-9) break;
        Path p;
        if(!steering.link(t[b.second].q,q,false,p)) continue;
        const double L=length(p);
        if(L<1e-7) continue;
        if(L<nearest) { nearest=L;nearestIndex=b.second; }
        links.push_back({b.second,std::move(p),L});
    }
    links.erase(std::remove_if(links.begin(),links.end(),[&](const Link& a){
        return a.node!=nearestIndex && a.L>radius+1e-9;}),links.end());
    return links;
}
struct Bridge {
    int a,b;Path p;Stats stats;
    std::uint64_t versionA=std::numeric_limits<std::uint64_t>::max();
    std::uint64_t versionB=std::numeric_limits<std::uint64_t>::max();
};
void updateBridges(const Scene& s,World& w,const Configuration& c,Tree& a,Tree& b,
                   std::vector<Bridge>& bridges,Result& r) {
    for(auto& bridge:bridges) {
        deadline();
        if(bridge.versionA==a[bridge.a].version && bridge.versionB==b[bridge.b].version) continue;
        Path p=cat(cat(branch(a,bridge.a),bridge.p),invert(branch(b,bridge.b)));
        // Mark evaluated only after validation/profile returns; cancellation preserves old incumbent.
        accept(s,w,withTail(std::move(p),s.tail),r,"BiRRT-HC",false);
        bridge.versionA=a[bridge.a].version;bridge.versionB=b[bridge.b].version;
        if(done(r,c)) return;
    }
}
void biRRT(const Scene& s,World& w,const Configuration& c,Steering& steer,const Box& box,
           Pose anchor,Counters& count,Result& result) {
    Scope scope("sampling_bidirectional_search");
    Tree trees[2];
    TreeNode start;start.q={s.start,0};trees[0].push_back(start);
    TreeNode goal;goal.q={anchor,0};trees[1].push_back(goal);
    std::vector<Bridge> bridges;
    std::uint64_t version=0;
    Path direct;
    if(steer.link(trees[0][0].q,trees[1][0].q,false,direct) &&
       checkEdge(w,trees[0][0].q,direct,count)) {
        Bridge b;b.a=0;b.b=0;b.p=direct;
        bridges.push_back(std::move(b));++count.bridgeCount;
        updateBridges(s,w,c,trees[0],trees[1],bridges,result);
        if(done(result,c)) return;
    }
    std::mt19937 rng(c.seed);
    std::uniform_real_distribution<double> uniform(0,1);
    for(int iteration=0;iteration<c.maxIterations &&
            int(trees[0].size()+trees[1].size())<c.maxNodes;++iteration) {
        deadline();if(done(result,c)) break;
        ++count.proposals;result.expanded=iteration+1;
        const int side=iteration%2,other=1-side;
        Tree& t=trees[side];Tree& u=trees[other];
        Q q;
        q.p=uniform(rng)<c.goalBias ? u[0].q.p : box.sample(rng);
        q.k=uniform(rng)<0.5 ? -c.kappa : c.kappa;
        if(w.collision(q.p)) continue;
        auto links=nearestLinks(t,q,steer,c);
        int parent=-1;double best=inf;Path incoming;Stats chosenEdge,chosenTotal;
        for(auto& link:links) {
            deadline();
            if(!checkEdge(w,t[link.node].q,link.p,count)) continue;
            Stats es=edgeStats(t[link.node].q,link.p,w,c);
            Stats complete=append(t[link.node].total,es);
            double candidate=cost(complete,c);
            if(candidate<best) {
                best=candidate;parent=link.node;incoming=link.p;
                chosenEdge=es;chosenTotal=complete;
            }
        }
        if(parent<0) continue;
        TreeNode node;node.q=q;node.parent=parent;node.incoming=std::move(incoming);
        node.edge=chosenEdge;node.total=chosenTotal;node.version=++version;
        int current=int(t.size());t.push_back(std::move(node));t[parent].children.push_back(current);
        std::unordered_set<int> ancestors;
        for(int id=current;id>=0;id=t[id].parent) { deadline();ancestors.insert(id); }
        for(auto& link:links) {
            deadline();int id=link.node;
            if(ancestors.count(id)) continue;
            Path reverse=invert(link.p);
            if(!checkEdge(w,q,reverse,count)) continue;
            Stats es=edgeStats(q,reverse,w,c),complete=append(t[current].total,es);
            if(cost(complete,c)+1e-10>=cost(t[id].total,c)) continue;
            auto& children=t[t[id].parent].children;
            children.erase(std::remove(children.begin(),children.end(),id),children.end());
            t[id].parent=current;t[id].incoming=std::move(reverse);t[id].edge=es;
            t[id].total=complete;t[id].version=++version;t[current].children.push_back(id);
            ++count.rewires;
            std::vector<int> queue{id};
            for(size_t j=0;j<queue.size();++j) {
                deadline();
                for(int child:t[queue[j]].children) {
                    t[child].total=append(t[queue[j]].total,t[child].edge);
                    t[child].version=++version;queue.push_back(child);
                }
            }
        }
        auto otherLinks=nearestLinks(u,q,steer,c);
        for(auto& link:otherLinks) {
            deadline();
            if(!checkEdge(w,u[link.node].q,link.p,count)) continue;
            Bridge b;
            if(side==0) {b.a=current;b.b=link.node;b.p=invert(link.p);}
            else {b.a=link.node;b.b=current;b.p=std::move(link.p);}
            bridges.push_back(std::move(b));++count.bridgeCount;
        }
        count.nodesA=int(trees[0].size());count.nodesB=int(trees[1].size());
        updateBridges(s,w,c,trees[0],trees[1],bridges,result);
    }
}
struct RoadEdge {int from,to;double weight;Path p;};
void prm(const Scene& s,World& w,const Configuration& c,Steering& steer,const Box& box,
         Pose anchor,Counters& count,Result& result) {
    Scope scope("sampling_roadmap_search");
    count.nodesA=2;count.nodesB=0;
    std::vector<Q> nodes{{s.start,0},{anchor,0}};
    std::vector<RoadEdge> edges;
    std::vector<std::vector<int>> adjacency(2);
    std::vector<double> distances{0,inf};
    std::vector<int> predecessor(2,-1);
    using Entry=std::pair<double,int>;
    std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> queue;
    double lastGoal=inf;
    auto propagate=[&]() {
        while(!queue.empty()) {
            deadline();
            auto [d,u]=queue.top();queue.pop();
            if(d>distances[u]+1e-10) continue;
            for(int id:adjacency[u]) {
                deadline();const auto& e=edges[id];double proposed=d+e.weight;
                if(proposed+1e-10<distances[e.to]) {
                    distances[e.to]=proposed;predecessor[e.to]=id;
                    queue.push({proposed,e.to});
                }
            }
        }
        if(distances[1]+1e-8<lastGoal) {
            std::vector<int> ids;int at=1;
            while(at!=0) {
                deadline();int id=predecessor[at];
                if(id<0 || ids.size()>nodes.size()) return;
                ids.push_back(id);at=edges[id].from;
            }
            Path p;
            for(auto it=ids.rbegin();it!=ids.rend();++it)
                p.insert(p.end(),edges[*it].p.begin(),edges[*it].p.end());
            accept(s,w,withTail(std::move(p),s.tail),result,"CC-PRM",false);
            lastGoal=distances[1];
        }
    };
    auto add=[&](int from,int to) {
        deadline();Path p;
        if(!steer.link(nodes[from],nodes[to],true,p)||p.empty() ||
           !checkEdge(w,nodes[from],p,count)) return;
        const int id=int(edges.size());double L=length(p);
        edges.push_back({from,to,L,std::move(p)});adjacency[from].push_back(id);
        ++count.roadmapEdges;
        if(distances[from]+L+1e-10<distances[to]) {
            distances[to]=distances[from]+L;predecessor[to]=id;
            queue.push({distances[to],to});propagate();
        }
    };
    add(0,1);if(done(result,c)) return;
    add(1,0);if(done(result,c)) return;
    std::mt19937 rng(c.seed);
    for(int sample=0;sample<c.maxIterations&&int(nodes.size())<c.maxNodes;++sample) {
        deadline();if(done(result,c)) break;
        ++count.proposals;result.expanded=sample+1;
        Q q{box.sample(rng),0};
        if(w.collision(q.p)) continue;
        std::vector<std::pair<double,int>> near;near.reserve(nodes.size());
        for(int i=0;i<int(nodes.size());++i) {
            if((i&63)==0) deadline();
            double dx=nodes[i].p.x-q.p.x,dy=nodes[i].p.y-q.p.y;
            double angle=c.headingWeight*c.R*wrap(nodes[i].p.t-q.p.t);
            near.push_back({dx*dx+dy*dy+angle*angle,i});
        }
        int n=std::min(c.neighbours,int(near.size()));
        std::partial_sort(near.begin(),near.begin()+n,near.end());
        int id=int(nodes.size());nodes.push_back(q);adjacency.emplace_back();
        distances.push_back(inf);predecessor.push_back(-1);
        count.nodesA=int(nodes.size());count.nodesB=0;
        for(int k=0;k<n;++k) {
            deadline();add(near[k].second,id);if(done(result,c)) return;
            add(id,near[k].second);if(done(result,c)) return;
        }
    }
}
// Own a context only for standalone callers; never reset an existing query clock.
struct ContextOwner {
    Context* old;
    std::unique_ptr<Context> owned;
    ContextOwner(const Scene& s,const Params& p):old(ctx) {
        if(!ctx) {owned=std::make_unique<Context>(p.deadline,p.reserve);
                  owned->original=&s;ctx=owned.get();}
    }
    ~ContextOwner(){ctx=old;}
};
} // namespace sampling

Result externalSampling(const Scene& s,World& w,const Options&,const std::string& method,
                        const json& settings) {
    sampling::ContextOwner context(s,w.params);
    Result r;sampling::Counters n;
    try {
        Scope scope("external_sampling");
        deadline();
        bool hc=method=="BiRRT-HC";
        if(!hc && method!="CC-PRM") throw std::invalid_argument("Unknown sampling method: "+method);
        sampling::Configuration c(s,settings,hc);
        Pose anchor{s.goal.x+s.tail*std::cos(s.goal.t),
                    s.goal.y+s.tail*std::sin(s.goal.t),s.goal.t};
        sampling::Box box(s,w,anchor,c.padding);
        r.diagnostics={{"seed",c.seed},{"radius",c.R},{"transition_length",c.ramp},
            {"sharpness",c.sigma},{"improvement_seconds",c.improvementSeconds},
            {"maximum_solutions",c.maxSolutions},{"return_first_solution",c.first},
            {"sampling_bounds",{box.xmin,box.xmax,box.ymin,box.ymax}}};
        r.diagnostics["effective_parameters"]={
            {"transition_length_over_radius",c.ramp/c.R},{"radius",c.R},
            {"kappa_max",c.kappa},{"sharpness",c.sigma},
            {"neighbour_gamma_over_radius",c.gamma/c.R},{"neighbour_gamma",c.gamma},
            {"goal_bias_probability",c.goalBias},{"sampling_padding_over_radius",c.padding/c.R},
            {"heading_metric_weight",c.headingWeight},
            {"soft_clearance_over_radius",c.softClearance/c.R},
            {"clearance_step_over_radius",c.clearanceStep/c.R},
            {"internal_cost_weights",c.weights},{"internal_length_unit",c.R},
            {"maximum_nodes",c.maxNodes},{"maximum_iterations",c.maxIterations},
            {"nearest_neighbours",c.neighbours},{"seed",c.seed},
            {"return_first_solution",c.first},{"improvement_seconds",c.improvementSeconds},
            {"maximum_solutions",c.maxSolutions},{"terminal_reverse_straight",s.tail},
            {"shared_deadline_seconds",w.params.deadline},
            {"shared_return_reserve_seconds",w.params.reserve},
            {"shared_margin",w.params.margin},{"shared_collision_step",w.params.step},
            {"shared_verification_step",w.params.verifyStep},{"shared_timing_step",w.params.ds}};
        if(w.collision(s.start)||w.collision(anchor)||
            !w.check(anchor,sampling::withTail({},s.tail),0,false)) {
            r.reason="endpoint_or_reverse_tail_collision";
        } else {
            sampling::Steering steering(c,n);
            if(hc) sampling::biRRT(s,w,c,steering,box,anchor,n,r);
            else sampling::prm(s,w,c,steering,box,anchor,n,r);
        }
    } catch(const Timeout&) {
        n.hitDeadline=true;
        if(!r.success) r.reason="timeout";
    }
    r.seconds=sampling::now();
    r.diagnostics["sampling"]={{"proposals",n.proposals},{"steering_calls",n.steering},
        {"edge_checks",n.edgeChecks},{"endpoint_rejections",n.rejectedEndpoints},
        {"rewires",n.rewires},{"bridges",n.bridgeCount},{"roadmap_edges",n.roadmapEdges},
        {"nodes_start",n.nodesA},{"nodes_goal",n.nodesB},{"deadline_reached",n.hitDeadline}};
    return r;
}
} // namespace mp
