"""Verify the frozen artifact using only file reads and Python's standard library."""
from pathlib import Path
from collections import Counter
import hashlib, json, math, sys

ROOT = Path(__file__).resolve().parents[1]
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p): return json.loads(p.read_text(encoding="utf-8-sig"))
def rows(p): return [json.loads(s) for s in p.read_text(encoding="utf-8-sig").splitlines() if s]
errors = []
def require(condition, message):
    if not condition: errors.append(message)

manifest = read(ROOT / "RELEASE_SHA256.json")
for rel, expected in manifest["files"].items():
    p = ROOT / rel
    require(p.is_file(), "Missing release file: " + rel)
    if p.is_file(): require(sha(p) == expected, "Release hash mismatch: " + rel)

pub = rows(ROOT / "results/publication/queries.jsonl")
ext = rows(ROOT / "results/evidence/external/queries.jsonl")
internal = rows(ROOT / "results/evidence/internal/queries.jsonl")
expected = ext + [r for r in internal if r["configuration"] != "full"]
require(pub == expected, "Publication rows differ from their preserved source rows")
require(len(pub) == 1900, "Expected 1900 authoritative records")
counts = Counter((r["method"], r["configuration"]) for r in pub)
require(len(counts) == 19 and set(counts.values()) == {100}, "Expected 19 groups of 100")
keys = [(r["case"], r["method"], r["configuration"]) for r in pub]
require(len(keys) == len(set(keys)), "Duplicate authoritative query keys")
require(counts[("BRS", "full")] == 100, "BRS must appear once per case")
for group in counts:
    require({r["case"] for r in pub if (r["method"],r["configuration"]) == group} == set(range(1,101)), "Incomplete group: " + str(group))

for r in pub:
    ident = str((r["case"], r["method"], r["configuration"]))
    require(r["deadline_seconds"] == 10, "Unexpected deadline: " + ident)
    require(math.isfinite(r["planning_seconds"]) and r["planning_seconds"] >= 0, "Invalid runtime: " + ident)
    if r["success"]:
        require(r["planning_seconds"] <= 10, "Successful query exceeds deadline: " + ident)
        first = r.get("first_feasible_seconds")
        require(first is not None and 0 <= first <= r["planning_seconds"] + 1e-9, "Invalid first/final time: " + ident)
        require(abs(r["J"] - r["execution_seconds"] - 10*r["extra_stops"]) <= 1e-7, "Cost identity failed: " + ident)
        require(bool(r.get("path")), "Successful query has no path: " + ident)
    if r["configuration"] in ("only_I","only_II","only_III"):
        require(r.get("prefixes_enabled") is False, "Single-branch prefixes enabled: " + ident)
        require("--no-prefix" in r.get("command", []), "Single-branch command lacks --no-prefix: " + ident)
        require(r["prefix_depth"] == 0, "Single-branch recursive result: " + ident)

fm = read(ROOT / "results/evidence/external/manifest.json")
require(sha(ROOT/"config/formal_settings.json") == fm["settings_sha256"], "Formal settings hash differs")
require(sha(ROOT/"repro/measured_runners/external_run.py")==fm["runner_sha256"], "Measured external runner mismatch")
for name, h in fm["benchmark_sha256"].items():
    require(sha(ROOT/"benchmark"/name) == h, "Formal input hash mismatch: " + name)
excluded_source_keys=[]
for name, h in fm["source_sha256"].items():
    name=name.replace(chr(92),"/")
    # The acquisition manifest included this unused search-only development stub.
    # The full binary's recorded compile commands do not compile it.
    if name == "build/optimization_unavailable.cpp":
        excluded_source_keys.append(name)
        continue
    p=ROOT/"repro/measured_tests"/name[6:] if name.startswith("tests/") else ROOT/"native"/name
    require(p.is_file() and sha(p)==h, "Formal native source mismatch: "+name)

overlay = read(ROOT/"repro/internal_source_manifest.json")
env = read(ROOT/"results/evidence/internal/environment/internal_ablation_environment.json")
for name, h in env["source_manifest"].items():
    if name.startswith("benchmark/"):
        p=ROOT/name
    elif name in overlay:
        p=ROOT/overlay[name]["released_path"]
    else:
        errors.append("Unmapped internal fingerprint: "+name)
        continue
    require(p.is_file() and sha(p)==h, "Internal measured source/input mismatch: "+name)
for name, item in overlay.items():
    require(sha(ROOT/item["released_path"])==item["sha256"], "Overlay mismatch: "+name)

by={(r["case"],r["method"]):r for r in ext}
for case in range(1,101):
    base=by[case,"HA"]
    for method in ("HA+CG","HA+LIOM"):
        front=by[case,method]["diagnostics"]
        require(front["frontend_path"]==base.get("path",[]), "HA front-end path mismatch: "+str((case,method)))
        require(front["shared_ha_settings"]==fm["settings"]["common_ha"], "HA parameter mismatch: "+method)
require(len(list((ROOT/"benchmark").glob("case_*.json")))==100, "Expected exactly 100 case files")
for c in read(ROOT/"config/ablations.json")["configurations"]:
    if c["id"] in ("only_I","only_II","only_III"):
        require("--no-prefix" in c["arguments"], "Published ablation lacks --no-prefix: "+c["id"])

report={"ok":not errors,"authoritative_queries":len(pub),"groups":len(counts),
        "successful_authoritative_queries":sum(r["success"] for r in pub),
        "source_batches":{"external":len(ext),"internal":len(internal)},
        "case_files":100,"brs_reference_queries":counts[("BRS","full")],
        "excluded_unused_source_manifest_entries":excluded_source_keys,
        "errors":errors,
        "scope":"File identity and recorded-data checks; no planner or new geometric evaluation was run."}
print(json.dumps(report,indent=2))
sys.exit(0 if not errors else 1)
