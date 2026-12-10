#include "../src/external_sampling.cpp"
#include <iostream>
int main() {
    using namespace mp;
    Scene scene;scene.id=1;scene.truck=Truck{};scene.start={0,0,0};scene.goal={30,20,1};
    scene.tail=12.54;
    sampling::Counters count;
    sampling::Configuration cfg(scene,json::object(),true);
    sampling::Steering connector(cfg,count);
    std::mt19937 gen(20261210);
    std::uniform_real_distribution<double> pos(-75,75),angle(-pi,pi);
    double maxPos=0,maxAngle=0,maxK=0,maxReverse=0;
    int checked=0,rejected=0,failures=0;
    const double ks[3]={0,-1.0/15,1.0/15};
    for(bool cc:{false,true}) {
      for(int i=0;i<160;++i) {
        sampling::Q a{{pos(gen),pos(gen),angle(gen)},cc?0:ks[i%3]};
        sampling::Q b{{pos(gen),pos(gen),angle(gen)},cc?0:ks[(i/3)%3]};
        Path p;
        if(!connector.link(a,b,cc,p)) {++rejected;continue;}
        if(p.empty()) {++failures;continue;}
        Pose end=endpoint(a.p,p),back=endpoint(b.p,invert(p));
        double ep=distance(end,b.p),et=std::abs(wrap(end.t-b.p.t));
        double ek=std::max(std::abs(p.front().k0-a.k),std::abs(p.back().k1-b.k));
        double eb=distance(back,a.p);
        maxPos=std::max(maxPos,ep);maxAngle=std::max(maxAngle,et);
        maxK=std::max(maxK,ek);maxReverse=std::max(maxReverse,eb);
        if(ep>1e-5||et>1e-7||ek>1e-7||eb>1e-5) ++failures;
        for(size_t n=1;n<p.size();++n)
          if((cc||p[n].gear==p[n-1].gear)&&std::abs(p[n].k0-p[n-1].k1)>1e-7)
            ++failures;
        Timing timing=profile(p,scene.truck,Params{});
        if(!timing.valid||!std::isfinite(timing.J)) ++failures;
        ++checked;
      }
    }
    json interfaceTests=json::array();
    for(bool blocked:{false,true}) for(const std::string method:{"BiRRT-HC","CC-PRM"}) {
        Scene query;query.id=17;query.truck=Truck{};query.tail=12.54;
        query.start={blocked?40.0:0.0,0,0};query.goal={-40,0,0};
        for(int a=-100;a<=100;a+=2) {
            query.boundary.push_back({double(a),-100,0});
            query.boundary.push_back({double(a),100,0});
            query.boundary.push_back({-100,double(a),0});
            query.boundary.push_back({100,double(a),0});
        }
        if(blocked) for(int a=-20;a<=20;++a) query.boundary.push_back({0,double(a),0});
        Params parameters;parameters.deadline=blocked?0.7:0.3;parameters.reserve=0.02;
        World world(query,parameters);
        json settings={{"improvement_seconds",20},{"maximum_solutions",100000},
            {"maximum_nodes",600},{"maximum_iterations",20000},
            {"internal_cost_weights",{1,2,1,0}}};
        Result result=externalSampling(query,world,Options{},method,settings);
        bool verified=!result.success||validate(query,world,result.pieces,false,parameters.verifyStep);
        bool incumbentPreserved=blocked||result.success;
        if(!verified||!incumbentPreserved||result.seconds>parameters.deadline+0.025) ++failures;
        interfaceTests.push_back({{"method",method},{"blocked",blocked},
            {"success",result.success},{"verified",verified},{"returned_seconds",result.seconds},
            {"deadline_seconds",parameters.deadline},{"reason",result.reason},
            {"search",result.diagnostics["sampling"]}});
    }
    json j={{"purpose","geometry_interface_selftest_not_benchmark"},
      {"checked",checked},{"rejected",rejected},{"failures",failures},
      {"max_position_error",maxPos},{"max_heading_error",maxAngle},
      {"max_endpoint_curvature_error",maxK},{"max_reverse_position_error",maxReverse}};
    j["interface_tests"]=interfaceTests;
    std::cout<<j.dump(2)<<std::endl;
    return failures||rejected?1:0;
}
