"""Reconstruct the measured internal source tree from shared source plus its overlay."""
from pathlib import Path
import argparse,hashlib,json,shutil
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument("--out",required=True,type=Path);a=p.parse_args()
out=a.out.resolve()
if out.exists() and any(out.iterdir()):raise SystemExit("Use an empty output directory.")
mapping=json.loads((ROOT/"repro/internal_source_manifest.json").read_text())
for rel,item in mapping.items():
    src=ROOT/item["released_path"]
    if hashlib.sha256(src.read_bytes()).hexdigest()!=item["sha256"]:raise SystemExit("Source hash mismatch: "+rel)
    dest=out/rel;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,dest)
for name in ("json.hpp","json.LICENSE"):
    dest=out/"third_party"/name;dest.parent.mkdir(parents=True,exist_ok=True)
    shutil.copy2(ROOT/"native/third_party"/name,dest)
cmake='''cmake_minimum_required(VERSION 3.18)
project(MiningPocketInternal LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_executable(miningpocket src/main.cpp src/brs.cpp src/reverse_only.cpp src/evaluation.cpp src/geometry.cpp src/search.cpp src/rs.cpp)
if(MSVC)
 target_compile_options(miningpocket PRIVATE /O2 /DNDEBUG)
else()
 target_compile_options(miningpocket PRIVATE -O3 -DNDEBUG)
 if(MINGW)
  target_link_options(miningpocket PRIVATE -static)
 endif()
endif()
'''
(out/"CMakeLists.txt").write_text(cmake,encoding="utf-8")
print("Source-only reconstruction complete:",out)
print("Build this directory, then pass the common repository root as the run command's ROOT argument.")
