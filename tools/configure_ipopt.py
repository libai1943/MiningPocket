"""Write a local runtime-path override without modifying frozen method parameters."""
from pathlib import Path
import argparse,json
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser()
p.add_argument("--runtime",required=True,type=Path)
p.add_argument("--out",required=True,type=Path)
p.add_argument("--linear-solver",default="ma27")
a=p.parse_args()
runtime=a.runtime.resolve()
if not (runtime/"libipopt-3.dll").is_file():raise SystemExit("The runtime directory must contain libipopt-3.dll.")
target=a.out.resolve()
if target==(ROOT/"config/formal_settings.json").resolve():raise SystemExit("Keep formal_settings.json unchanged.")
if target.exists():raise SystemExit("Choose a new local settings filename.")
j=json.loads((ROOT/"config/formal_settings.json").read_text())
for name in ("HA+LIOM","C-MINLP"):
    j["methods"][name]["ipopt_runtime"]=str(runtime)
    j["methods"][name]["linear_solver"]=a.linear_solver
target.parent.mkdir(parents=True,exist_ok=True)
target.write_text(json.dumps(j,indent=2)+"\n",encoding="utf-8")
print(target)
