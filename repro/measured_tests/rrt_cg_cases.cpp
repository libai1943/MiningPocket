#include "../src/external_rrt.cpp"
#include "../src/external_cg.cpp"
int main() {
    using namespace mp;
    Options options;
    std::ifstream f("D:/Chanwo/ExternalComparison/config/native_settings.json");
    if(f)f>>options.external;
    Params params=readParams("D:/Chanwo/MiningPocketCpp/benchmark/parameters.json");
    params.deadline=10;
    for(int id:{1,46,100}) {
        std::ostringstream file;file<<"D:/Chanwo/MiningPocketCpp/benchmark/case_"<<std::setw(3)<<std::setfill('0')<<id<<".json";
        Scene scene=readScene(file.str());
        Context context(params.deadline,params.reserve);context.original=&scene;ctx=&context;
        World world(scene,params);Result initial=search(scene,world,"HA",options);
        Result result=externalCG(scene,world,options,initial,{{"maxSeconds",3.}});
        json record={{"purpose","CG candidate diagnosis, not formal timing"},{"case",id},
            {"initial_J",initial.timing.J},{"final_J",result.timing.J},
            {"diagnostics",result.diagnostics}};
        ctx=nullptr;
        std::cout<<record.dump()<<std::endl;
    }
}
