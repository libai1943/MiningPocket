"""Recompute publication statistics from the 1900 frozen records; no planning."""
from pathlib import Path
import argparse, json, statistics, math
ROOT=Path(__file__).resolve().parents[1]
ap=argparse.ArgumentParser()
ap.add_argument("--out",type=Path)
args=ap.parse_args()
rows=[json.loads(s) for s in (ROOT/"results/publication/queries.jsonl").read_text().splitlines() if s]
display=json.loads((ROOT/"config/display_names.json").read_text())
methods=list(display)
by={(r["case"],r["method"],r["configuration"]):r for r in rows}
common=[i for i in range(1,101) if all(by[i,m,"full"]["success"] for m in methods)]
bestJ={i:min(by[i,m,"full"]["J"] for m in methods if by[i,m,"full"]["success"]) for i in range(1,101)}
bestT={i:min(by[i,m,"full"]["planning_seconds"] for m in methods if by[i,m,"full"]["success"]) for i in range(1,101)}
mean=lambda values:statistics.mean(values) if values else None
def p95(values):
    a=sorted(values);i=.95*(len(a)-1);lo=math.floor(i);hi=math.ceil(i)
    return a[lo]+(a[hi]-a[lo])*(i-lo)
comparison=[]
for m in methods:
    rr=[by[i,m,"full"] for i in range(1,101)]
    cc=[by[i,m,"full"] for i in common]
    comparison.append(dict(method=m,display_name=display[m],attempts=100,
        successes=sum(r["success"] for r in rr),failed_cases=[r["case"] for r in rr if not r["success"]],
        mean_planning_seconds_all=mean([r["planning_seconds"] for r in rr]),
        median_planning_seconds_all=statistics.median(r["planning_seconds"] for r in rr),
        maximum_planning_seconds_all=max(r["planning_seconds"] for r in rr),
        p95_planning_seconds_all=p95([r["planning_seconds"] for r in rr]),
        mean_J_own_success=mean([r["J"] for r in rr if r["success"]]),
        mean_execution_seconds_own_success=mean([r["execution_seconds"] for r in rr if r["success"]]),
        mean_extra_stops_own_success=mean([r["extra_stops"] for r in rr if r["success"]]),
        quality_common_count=len(cc),mean_J_common=mean([r["J"] for r in cc]),
        mean_execution_seconds_common=mean([r["execution_seconds"] for r in cc]),
        mean_extra_stops_common=mean([r["extra_stops"] for r in cc]),
        mean_cost_gap_percent_common=mean([100*(r["J"]/bestJ[r["case"]]-1) for r in cc]),
        mean_computation_overhead_percent_common=mean([100*(r["planning_seconds"]/bestT[r["case"]]-1) for r in cc]),
        best_count_all100=sum(r["success"] and abs(r["J"]-bestJ[r["case"]])<=1e-6 for r in rr)))
ablations=[]
for c in json.loads((ROOT/"config/ablations.json").read_text())["configurations"]:
    rr=[by[i,"BRS",c["id"]] for i in range(1,101)]
    pairs=[(by[r["case"],"BRS","full"],r) for r in rr if r["success"] and by[r["case"],"BRS","full"]["success"]]
    ablations.append(dict(configuration=c["id"],display_name=c["display_name"],attempts=100,
        successes=sum(r["success"] for r in rr),failed_cases=[r["case"] for r in rr if not r["success"]],
        paired_common_count=len(pairs),mean_J_variant_common=mean([b["J"] for a,b in pairs]),
        mean_J_BRS_common=mean([a["J"] for a,b in pairs]),
        mean_J_difference=mean([b["J"]-a["J"] for a,b in pairs]),
        variant_wins=sum(b["J"]<a["J"]-1e-6 for a,b in pairs),
        ties=sum(abs(b["J"]-a["J"])<=1e-6 for a,b in pairs),
        BRS_wins=sum(a["J"]<b["J"]-1e-6 for a,b in pairs),
        mean_planning_seconds_all=mean([r["planning_seconds"] for r in rr]),
        median_planning_seconds_all=statistics.median(r["planning_seconds"] for r in rr),
        maximum_planning_seconds_all=max(r["planning_seconds"] for r in rr)))
brs=[by[i,"BRS","full"] for i in range(1,101)]
report={"authoritative_queries":len(rows),"BRS_all100":{"mean_J":mean([r["J"] for r in brs]),"mean_execution_seconds":mean([r["execution_seconds"] for r in brs]),"mean_extra_stops":mean([r["extra_stops"] for r in brs])},"BRS_reference":"external/full; one record per case",
        "comparison_common_success_cases":common,"comparison":comparison,"ablations":ablations,
        "tie_absolute_J_tolerance":1e-6,
        "quality_scope":"Common-success external set; pair-specific common-success sets for ablations",
        "runtime_scope":"All 100 attempts for absolute runtime statistics"}
text=json.dumps(report,indent=2)
if args.out:
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(text+"\n",encoding="utf-8")
else:print(text)
