"""Run a new sequential study. This script never modifies supplied result records."""
from pathlib import Path
import argparse, datetime, hashlib, json, os, platform, subprocess, time
import psutil

ROOT=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def snapshot():
    out={}
    for proc in psutil.process_iter(["pid","name","cpu_times","num_threads"]):
        try:
            v=proc.info;c=v["cpu_times"]
            out[v["pid"]]={"name":v["name"],"cpu":c.user+c.system,"threads":v["num_threads"]}
        except (psutil.Error,TypeError):pass
    return out

ap=argparse.ArgumentParser()
ap.add_argument("--exe",required=True,type=Path)
ap.add_argument("--destination",required=True,type=Path)
ap.add_argument("--settings",type=Path,default=ROOT/"config/formal_settings.json")
ap.add_argument("--study",choices=["all","external","ablation"],default="all")
ap.add_argument("--cpu",type=int)
a=ap.parse_args()
exe=a.exe.resolve();dest=a.destination.resolve();settings=a.settings.resolve()
if not exe.is_file():raise SystemExit("Executable not found.")
if dest.exists() and any(dest.iterdir()):raise SystemExit("Use a new empty result directory.")
if dest==ROOT/"results/publication" or ROOT/"results/evidence" in dest.parents:
    raise SystemExit("Recorded evidence is read-only.")
dest.mkdir(parents=True,exist_ok=True)
names=json.loads((ROOT/"config/display_names.json").read_text())
ab=json.loads((ROOT/"config/ablations.json").read_text())["configurations"]
queries=[]
if a.study in ("all","external"):
    queries += [{"method":m,"configuration":"full","prefixes":True,"arguments":[]} for m in names]
if a.study == "ablation":
    queries.append({"method":"BRS","configuration":"full","prefixes":True,"arguments":[]})
if a.study in ("all","ablation"):
    queries += ab
settings_obj=json.loads(settings.read_text(encoding="utf-8-sig"))
params=json.loads((ROOT/"benchmark/parameters.json").read_text())
if params["deadline_seconds"]!=10:raise SystemExit("The declared study requires the shared 10-second limit.")
if a.cpu is not None:psutil.Process().cpu_affinity([a.cpu])
manifest={
    "timestamp":datetime.datetime.now().astimezone().isoformat(),
    "kind":"fresh study","schedule":a.study,"queries":100*len(queries),"cases":list(range(1,101)),
    "order":"cyclic query-group rotation across cases; serial processes",
    "query_groups":queries,"settings":settings_obj,"settings_sha256":sha(settings),
    "executable_sha256":sha(exe),"runner_sha256":sha(Path(__file__)),
    "platform":platform.platform(),"logical_cpus":psutil.cpu_count(),
    "physical_cpus":psutil.cpu_count(logical=False),"memory_bytes":psutil.virtual_memory().total,
    "affinity":psutil.Process().cpu_affinity(),
    "source_sha256":{p.relative_to(ROOT/"native").as_posix():sha(p) for p in (ROOT/"native").rglob("*")
                     if p.is_file() and p.suffix in (".cpp",".hpp",".h") and "build" not in p.parts},
    "benchmark_sha256":{p.name:sha(p) for p in (ROOT/"benchmark").glob("*.json")},
    "timing":"native query wall time; excludes process startup and JSON file I/O",
    "threads":{"OMP_NUM_THREADS":"1","OPENBLAS_NUM_THREADS":"1","MKL_NUM_THREADS":"1"}}
(dest/"manifest.json").write_text(json.dumps(manifest,indent=2),encoding="utf-8")
env=os.environ.copy();env.update(manifest["threads"])
psutil.cpu_percent(interval=None)
with (dest/"queries.jsonl").open("w",encoding="utf-8") as output,(dest/"process_interference.jsonl").open("w",encoding="utf-8") as monitor:
    for case in range(1,101):
        offset=(case-1)%len(queries);order=queries[offset:]+queries[:offset]
        for group in order:
            if sha(exe)!=manifest["executable_sha256"] or sha(settings)!=manifest["settings_sha256"]:
                raise RuntimeError("Executable/settings changed during measurement.")
            cmd=[str(exe),"run",str(ROOT),"--case",str(case),"--method",group["method"],
                 "--settings",str(settings),*group["arguments"]]
            if a.cpu is not None:cmd += ["--cpu",str(a.cpu)]
            before=snapshot();start=time.perf_counter()
            result=subprocess.run(cmd,capture_output=True,text=True,encoding="utf-8",env=env,timeout=25)
            elapsed=time.perf_counter()-start;after=snapshot()
            if result.returncode:
                raise RuntimeError("Query process failed: "+str((case,group["method"],group["configuration"]))+"\n"+result.stderr[-2000:])
            lines=[s for s in result.stdout.splitlines() if s.startswith("{")]
            if len(lines)!=1:raise RuntimeError("Expected one native JSON record.")
            rec=json.loads(lines[0])
            assert rec["case"]==case and rec["method"]==group["method"]
            assert rec["configuration"]==group["configuration"]
            if rec["success"]:assert rec["planning_seconds"]<=10
            if group["configuration"] in ("only_I","only_II","only_III"):
                assert not group["prefixes"] and rec["prefix_depth"]==0 and "--no-prefix" in cmd
            rec.update(prefixes_enabled=group["prefixes"],command=cmd,study_kind="fresh")
            output.write(json.dumps(rec,separators=(",",":"))+"\n");output.flush()
            busy=[]
            for pid,v in after.items():
                if pid in before and pid not in (0,4,os.getpid()):
                    used=v["cpu"]-before[pid]["cpu"]
                    if used>.05:busy.append({"pid":pid,"name":v["name"],"cpu_seconds":used})
            busy.sort(key=lambda x:-x["cpu_seconds"])
            monitor.write(json.dumps({"case":case,"method":group["method"],"configuration":group["configuration"],
                "process_wall_seconds":elapsed,"total_cpu_percent":psutil.cpu_percent(interval=None),"background":busy[:12]})+"\n")
            monitor.flush()
        print("Completed case",case,flush=True)
print(dest/"queries.jsonl")
