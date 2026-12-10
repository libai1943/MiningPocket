#include "../src/external_rrt.cpp"
#include "../src/external_cg.cpp"
int main() {
    using namespace mp;
    using namespace external_cg_detail;
    Scene s;s.id=1;s.start={35,30,.2};s.goal={-15,-10,-.5};s.tail=12.54;
    for(int i=-100;i<=100;++i) {
        s.boundary.push_back({double(i),-100,0});s.boundary.push_back({double(i),100,0});
        s.boundary.push_back({-100,double(i),0});s.boundary.push_back({100,double(i),0});
    }
    Params p;World w(s,p);int failures=0;
    // Analytical objective gradient against central differences.
    Scene gs=s;gs.boundary.push_back({4,4,0});World gw(gs,p);
    Config c;c.curvatureTarget=.05;c.obstacleRange=5;c.voronoiRange=10;
    Field field;field.points={{1,2},{4,2},{8,2}};
    std::vector<V>P{{0,0},{2,1},{4,.8},{6.1,1.6},{8,1.2}};
    std::vector<int>gear{1,1,1,1};std::vector<V>G;Stats stats;
    objective(P,gear,gw,field,c,G,inf,stats);
    double maxGradientRelative=0;
    for(size_t i=0;i<P.size();++i)for(int dim=0;dim<2;++dim) {
        double&v=dim?P[i].y:P[i].x;double old=v,h=1e-6;std::vector<V>dummy;
        v=old+h;double plus=objective(P,gear,gw,field,c,dummy,inf,stats);
        v=old-h;double minus=objective(P,gear,gw,field,c,dummy,inf,stats);v=old;
        double numerical=(plus-minus)/(2*h),analytical=dim?G[i].y:G[i].x;
        maxGradientRelative=std::max(maxGradientRelative,
            std::abs(numerical-analytical)/std::max({1.,std::abs(numerical),std::abs(analytical)}));
    }
    if(maxGradientRelative>1e-6)++failures;
    // Arc lift identity and both direction conventions.
    double maxBiarcPosition=0,maxBiarcHeading=0;int biarcs=0;
    for(int g:{-1,1})for(double k:{-.06,-.03,0.,.03,.06})for(double L:{.2,2.,8.}) {
        Pose a{3,4,.3},b=advance(a,{L,k,k,g});Path bp;
        if(!biarc(a,b,g,s.truck.R,bp)){++failures;continue;}
        Pose end=endpoint(a,bp);maxBiarcPosition=std::max(maxBiarcPosition,distance(end,b));
        maxBiarcHeading=std::max(maxBiarcHeading,std::abs(wrap(end.t-b.t)));++biarcs;
    }
    // Rewiring invariant: each node cost equals parent's cost plus edge length.
    external_rrt_detail::Tree tree;
    tree.nodes.push_back({{0,0,0},-1,0,{},{}});
    external_rrt_detail::Counters counts;
    std::mt19937 rng(1729);std::uniform_real_distribution<double>pos(-65,65),angle(-pi,pi);
    for(int i=0;i<180;++i)
        external_rrt_detail::extend(tree,{pos(rng),pos(rng),angle(rng)},w,15,22.5,75,300,counts);
    double maxCostError=0,maxTreePosition=0,maxTreeHeading=0;
    for(size_t i=1;i<tree.nodes.size();++i) {
        auto n=tree.nodes[i];auto parent=tree.nodes[n.parent];
        maxCostError=std::max(maxCostError,std::abs(n.cost-parent.cost-length(n.edge)));
        Pose end=endpoint(parent.q,n.edge);
        maxTreePosition=std::max(maxTreePosition,distance(end,n.q));
        maxTreeHeading=std::max(maxTreeHeading,std::abs(wrap(end.t-n.q.t)));
    }
    if(maxCostError>1e-6||maxTreePosition>1e-6||maxTreeHeading>1e-7||counts.rewires==0)++failures;
    // Whole-query smoke checks. Their durations are not benchmark measurements.
    Context context(5,.05);ctx=&context;context.original=&s;
    Options o;
    Result rr=externalRRT(s,w,o,{{"improveSeconds",.02},{"maxIterations",100}});
    bool rrtValid=rr.success&&validate(s,w,rr.pieces);
    if(!rrtValid)++failures;
    Pose anchor=advance(s.goal,{s.tail,0,0,1});
    auto words=rsWords(s.start,anchor,s.truck.R);
    auto shortest=std::min_element(words.begin(),words.end(),[](const Path&a,const Path&b){return length(a)<length(b);});
    Result initial;accept(s,w,cat(*shortest,{{s.tail,0,0,-1}}),initial,"test-seed");
    Result smooth=externalCG(s,w,o,initial,{{"maxSeconds",.7},{"maxIterations",60},{"maxAnchorPasses",4}});
    bool cgValid=smooth.success&&validate(s,w,smooth.pieces)&&smooth.timing.J<=initial.timing.J+1e-8;
    if(!cgValid)++failures;
    Path continuous;json fitDetails;
    bool fitOk=transcribe(s.start,initial.pieces,s.truck.R,1.8,.25,2.45,inf,continuous,fitDetails);
    double fitPosition=0,fitHeading=0,fitJump=0;
    if(fitOk) {
        Pose end=endpoint(s.start,continuous);
        fitPosition=distance(end,s.goal);fitHeading=std::abs(wrap(end.t-s.goal.t));
        for(size_t i=1;i<continuous.size();++i)
            if(continuous[i].gear==continuous[i-1].gear)
                fitJump=std::max(fitJump,std::abs(continuous[i].k0-continuous[i-1].k1));
        if(fitPosition>1e-5||fitHeading>1e-7||fitJump>1e-12)++failures;
    } else ++failures;
    Context expired(0,0);ctx=&expired;expired.original=&s;
    Result retained=externalCG(s,w,o,initial,{{"maxSeconds",.7}});
    bool timeoutRetains=retained.success&&std::abs(retained.timing.J-initial.timing.J)<1e-12;
    if(!timeoutRetains)++failures;
    bool dedupEquivalent=external_rrt_detail::signature({{2,.01,.01,1},{3,.01,.01,1}})==
                         external_rrt_detail::signature({{5,.01,.01,1}});
    if(!dedupEquivalent)++failures;
    ctx=nullptr;
    json report={{"purpose","RRT/CG numerical and geometry selftest; not formal benchmark"},
        {"failures",failures},{"objective_gradient_max_relative_error",maxGradientRelative},
        {"biarc_checked",biarcs},{"biarc_max_position_error",maxBiarcPosition},
        {"biarc_max_heading_error",maxBiarcHeading},{"rrt_nodes",tree.nodes.size()},
        {"rrt_rewires",counts.rewires},{"rrt_max_parent_cost_error",maxCostError},
        {"rrt_max_edge_position_error",maxTreePosition},{"rrt_max_edge_heading_error",maxTreeHeading},
        {"rrt_complete_path_valid",rrtValid},{"cg_complete_path_valid",cgValid},
        {"continuous_transcription_valid",fitOk},
        {"transcription_position_error",fitPosition},{"transcription_heading_error",fitHeading},
        {"transcription_same_gear_curvature_jump",fitJump},
        {"cg_timeout_retains_verified_incumbent",timeoutRetains},
        {"rrt_subdivision_dedup",dedupEquivalent},
        {"cg_status",smooth.diagnostics["status"]},{"cg_iterations",smooth.diagnostics["cg_iterations"]}};
    std::cout<<report.dump(2)<<std::endl;return failures?1:0;
}
