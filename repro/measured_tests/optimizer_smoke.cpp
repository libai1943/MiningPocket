#include "../src/external_optimization.cpp"
using namespace mp;
int main(int argc,char**argv){
 try {
  std::wstring module(32768,L'\0');auto moduleSize=GetModuleFileNameW(nullptr,module.data(),DWORD(module.size()));module.resize(moduleSize);
  auto base=std::filesystem::path(module).parent_path().parent_path().parent_path();
  auto taskRoot=base.parent_path()/"MiningPocketCpp";
  int id=argc>1?std::stoi(argv[1]):1;
  std::string method=argc>2?argv[2]:"HA+LIOM";
  std::ostringstream fn;fn<<(taskRoot/"benchmark/case_").u8string()<<std::setw(3)<<std::setfill('0')<<id<<".json";
  Scene s=readScene(fn.str());Params p=readParams((taskRoot/"benchmark/parameters.json").u8string());
  World w(s,p);std::ifstream input(base/"results"/("optimizer_initial_case"+std::to_string(id)+".jsonl"));
  json rec;input>>rec;Result init;init.pieces=path(rec["path"]);init.success=true;init.timing=profile(init.pieces,s.truck,p);init.first=0;
  json settings={{"print_level",0}};
  if(argc>3){std::ifstream sf(argv[3]);sf>>settings;}
  if(argc>4&&std::string(argv[4])=="debug"){
   Context cc(p.deadline,p.reserve);cc.original=&s;ctx=&cc;
   optnative::Model m(s,w,settings,method=="HA+LIOM",init.pieces);
   optnative::Ipopt api((base/"native/runtime/ipopt").u8string());
   auto report=optnative::solve(m,api);ctx=nullptr;m.cached=false;m.evaluate(m.x.data());
   json violations=json::array();
   for(size_t i=0;i<m.rows.size();i++){
    auto&r=m.rows[i];double bad=std::max({r.lo-r.v,r.v-r.hi,0.});
    if(bad>1e-4)violations.push_back({{"row",i},{"value",r.v},{"lo",r.lo},{"hi",r.hi},{"columns",r.c}});
   }
   report["violations"]=violations;report["path"]=jpath(m.output(m.x));
   std::ofstream file(base/"results"/("optimizer_debug_case"+std::to_string(id)+".json"));file<<report.dump(2);
   report.erase("path");std::cout<<report.dump()<<std::endl;return 0;
  }
  if(argc>4&&(std::string(argv[4])=="jac"||std::string(argv[4])=="jac-cuts")){
   optnative::Model m(s,w,settings,method=="HA+LIOM",init.pieces);
   if(std::string(argv[4])=="jac-cuts"){
    for(int segment:{0,(m.n-1)/3,2*(m.n-1)/3}){
     for(double fraction:{.23,.71}){
      Pose reference=advance(m.seed.q[segment],m.seed.parts[segment],m.seed.parts[segment].L*fraction);
      m.cuts.push_back({segment,fraction,m.corridorAt(reference)});
     }
    }
   }
   m.evaluate(m.x.data());auto g=m.gradient;auto rows=m.rows;double worstF=0,worstG=0;int tested=0;
   for(int j=0;j<m.nv;j++){
    if(m.fixed(j))continue;
    double h=std::max(1e-7,std::abs(m.x[j])*1e-6);
    auto plus=m.x,minus=m.x;plus[j]+=h;minus[j]-=h;
    m.evaluate(plus.data());double fp=m.objective;auto rp=m.rows;
    m.evaluate(minus.data());double fm=m.objective;auto rm=m.rows;
    worstF=std::max(worstF,std::abs((fp-fm)/(2*h)-g[j])/(1+std::abs(g[j])));
    for(size_t r=0;r<rows.size();r++){
     double analytic=0;for(size_t k=0;k<rows[r].c.size();k++)if(rows[r].c[k]==j)analytic=rows[r].g[k];
     worstG=std::max(worstG,std::abs((rp[r].v-rm[r].v)/(2*h)-analytic)/(1+std::abs(analytic)));
    }
    tested++;
   }
   std::cout<<json({{"kind","derivative_check"},{"columns",tested},{"collision_cuts",m.cuts.size()},{"objective_relative_error",worstF},{"constraint_relative_error",worstG}}).dump()<<std::endl;return 0;
  }
  bool interfaceTest=argc>4&&std::string(argv[4])=="interface";
  if(interfaceTest){settings["max_iterations"]=3;settings["outer_iterations"]=1;settings["collision_refinement_iterations"]=1;init.expanded=77;init.candidates=7;init.first=.001;}
  Context context(p.deadline,p.reserve);context.original=&s;ctx=&context;
  Result out=externalOptimize(s,w,Options{},method,init,settings);double seconds=context.elapsed();ctx=nullptr;
  bool valid=out.success&&validate(s,w,out.pieces,false,p.verifyStep);
  auto e=endpoint(s.start,out.pieces);
  json result={{"test_only",true},{"case",id},{"method",method},{"initial_J",init.timing.J},{"returned_J",out.timing.J},
   {"seconds_excluding_frontend",seconds},{"expanded",out.expanded},{"candidates",out.candidates},{"first",out.first},{"public_validation",valid},{"path_changed",jpath(out.pieces)!=jpath(init.pieces)},
   {"position_error",distance(e,s.goal)},{"heading_error",std::abs(wrap(e.t-s.goal.t))},{"diagnostics",out.diagnostics},{"path",jpath(out.pieces)}};
  std::ofstream report(base/"results"/("optimizer_test_case"+std::to_string(id)+"_"+(method=="HA+LIOM"?"LIOM":"CMINLP")+".json"));report<<result.dump(2);
  result.erase("path");std::cout<<result.dump()<<std::endl;
  return valid?0:2;
 }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}
}
