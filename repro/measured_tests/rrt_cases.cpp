#include "../src/external_rrt.cpp"
int main() {
    using namespace mp;
    Params params=readParams("D:/Chanwo/MiningPocketCpp/benchmark/parameters.json");
    params.deadline=10;Options options;
    for(int id:{1,46,100})for(int mode:{0,1}) {
        std::ostringstream file;file<<"D:/Chanwo/MiningPocketCpp/benchmark/case_"<<std::setw(3)<<std::setfill('0')<<id<<".json";
        Scene scene=readScene(file.str());
        Context context(params.deadline,params.reserve);context.original=&scene;ctx=&context;
        World world(scene,params);
        Result result=externalRRT(scene,world,options,
            mode?json{{"improveSeconds",1.},{"candidateLimit",100}}:json::object());
        bool valid=result.success&&validate(scene,world,result.pieces);
        ctx=nullptr;
        std::cout<<json{{"purpose","RRT dedup/continuation diagnosis, not formal timing"},
            {"case",id},{"mode",mode?"one_second_100_candidates":"default"},
            {"J",result.timing.J},{"valid",valid},{"candidates",result.candidates},
            {"diagnostics",result.diagnostics}}.dump()<<std::endl;
    }
}
