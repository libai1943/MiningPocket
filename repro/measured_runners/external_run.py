"""Sequential native comparison runner. Parsing/writing/monitoring are outside query timing."""
import argparse, json, subprocess, time, hashlib, os, platform, csv, statistics
from pathlib import Path
import psutil
import winreg
BASE=Path(__file__).resolve().parents[1]
EXE=BASE/'native/build/comparison.exe'
BENCH=Path(r'D:\Chanwo\MiningPocketCpp')
def digest(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def snapshot():
    out={}
    for p in psutil.process_iter(['pid','name','cpu_times','num_threads']):
        try:
            v=p.info; c=v['cpu_times'];out[v['pid']]={'name':v['name'],'cpu':c.user+c.system,'threads':v['num_threads']}
        except (psutil.Error,TypeError):pass
    return out

def main():
    global EXE
    ap=argparse.ArgumentParser();ap.add_argument('--cpu',type=int,default=2);ap.add_argument('--exe',default=str(EXE));ap.add_argument('--label',required=True);ap.add_argument('--methods',nargs='+',required=True);ap.add_argument('--cases',nargs='+',type=int);ap.add_argument('--settings',default=str(BASE/'config/native_settings.json'));ap.add_argument('--formal',action='store_true');ap.add_argument('--resume',action='store_true');a=ap.parse_args();EXE=Path(a.exe)
    cases=a.cases or list(range(1,101)); folder=BASE/'results'/a.label;folder.mkdir(parents=True,exist_ok=True)
    output=folder/'queries.jsonl';settings=Path(a.settings)
    if output.exists() and not a.resume:raise RuntimeError('Existing run; use a new label or explicit --resume')
    config=json.loads(settings.read_text(encoding='utf-8-sig'))
    if a.formal and (config.get('status')!='frozen' or cases!=list(range(1,101))):raise RuntimeError('Formal requires frozen settings and all100 cases')
    source={str(p.relative_to(BASE/'native')):digest(p) for p in (BASE/'native').rglob('*') if p.is_file() and p.suffix in ['.cpp','.hpp','.h']}
    cpu_key=winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE,r'HARDWARE\DESCRIPTION\System\CentralProcessor\0')
    cpu_model=winreg.QueryValueEx(cpu_key,'ProcessorNameString')[0].strip();winreg.CloseKey(cpu_key)
    manifest={'runner_sha256':digest(Path(__file__)), 'build':json.loads(EXE.with_name(EXE.stem+'_build.json').read_text()),'cpu_model':cpu_model,'kind':'formal' if a.formal else 'tuning','methods':a.methods,'cases':cases,'settings':config,'settings_sha256':digest(settings),'exe_sha256':digest(EXE),'source_sha256':source,'benchmark_sha256':{p.name:digest(p) for p in (BENCH/'benchmark').glob('*.json')},'platform':platform.platform(),'cpu_topology':json.loads((BASE/'config/cpu_topology.json').read_text()),'method_order':'cyclic rotation across cases in formal study','pinned_logical_cpu':a.cpu,'logical_cpus':psutil.cpu_count(),'physical_cpus':psutil.cpu_count(logical=False),'memory_bytes':psutil.virtual_memory().total,'timestamp':time.strftime('%Y-%m-%dT%H:%M:%S%z'),'execution':'one query process at a time; OMP/MKL/OPENBLAS threads=1; query wall time measured internally including preprocessing and validation; file I/O excluded','selection':'tuning settings are task-wide; no per-case tuning'}
    if not a.resume:(folder/'manifest.json').write_text(json.dumps(manifest,indent=2))
    else:
        old=json.loads((folder/'manifest.json').read_text());assert old['exe_sha256']==manifest['exe_sha256'] and old['settings_sha256']==manifest['settings_sha256'],'Resume requires exact binary and settings'
    done={(r['case'],r['method']) for r in (json.loads(x) for x in output.read_text().splitlines())} if output.exists() else set()
    env=os.environ.copy();env.update({'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1','VECLIB_MAXIMUM_THREADS':'1','TEMP':r'D:\Chanwo\tmp','TMP':r'D:\Chanwo\tmp'})
    before=snapshot();psutil.cpu_percent(interval=None);started=time.perf_counter()
    with output.open('a',encoding='utf-8') as f,(folder/'process_interference.jsonl').open('a',encoding='utf-8') as pf:
        for i in cases:
            order=a.methods[(i-1)%len(a.methods):]+a.methods[:(i-1)%len(a.methods)] if a.formal else a.methods
            for method in order:
                if (i,method) in done:continue
                if digest(EXE)!=manifest['exe_sha256'] or digest(settings)!=manifest['settings_sha256']:raise RuntimeError('Binary/config changed during study')
                t=time.perf_counter();pre=snapshot()
                proc=subprocess.run([str(EXE),'run',str(BENCH),'--case',str(i),'--method',method,'--settings',str(settings),'--cpu',str(a.cpu)],capture_output=True,text=True,encoding='utf-8',env=env,timeout=25)
                wall=time.perf_counter()-t
                if proc.returncode:raise RuntimeError(f'{method} case{i} code{proc.returncode}: {proc.stderr[-2000:]}')
                lines=[x for x in proc.stdout.splitlines() if x.startswith('{')]
                if len(lines)!=1:raise RuntimeError(f'Expected one query result, got {len(lines)}')
                r=json.loads(lines[0]);assert r['case']==i and r['method']==method
                r['study_kind']=manifest['kind'];f.write(json.dumps(r,separators=(',',':'))+'\n');f.flush()
                post=snapshot();busy=[]
                for pid,v in post.items():
                    if pid in pre and pid not in [0,4,os.getpid()]:
                        cpu=v['cpu']-pre[pid]['cpu']
                        if cpu>.05:busy.append({'pid':pid,'name':v['name'],'cpu_seconds':round(cpu,3),'single_core_percent':round(100*cpu/max(.001,wall),1)})
                busy.sort(key=lambda x:-x['cpu_seconds'])
                pf.write(json.dumps({'case':i,'method':method,'process_wall_seconds':wall,'total_cpu_percent':psutil.cpu_percent(interval=None),'background':busy[:12]})+'\n');pf.flush()
                if not a.formal or method==order[-1] or not r['success']: print(json.dumps({'case':i,'method':method,'success':r['success'],'seconds':round(r['planning_seconds'],3),'J':round(r.get('J',0),3),'reason':r['reason']},ensure_ascii=False),flush=True)
    rows=[json.loads(x) for x in output.read_text().splitlines()]
    summary={}
    for method in a.methods:
        rr=[r for r in rows if r['method']==method];ok=[r for r in rr if r['success']]
        summary[method]={'n':len(rr),'success':len(ok),'failed':[r['case'] for r in rr if not r['success']],'mean_seconds_all':statistics.mean(r['planning_seconds'] for r in rr),'median_seconds_all':statistics.median(r['planning_seconds'] for r in rr),'mean_J_own_success':statistics.mean(r['J'] for r in ok) if ok else None}
    (folder/'summary.json').write_text(json.dumps({'elapsed_seconds':time.perf_counter()-started,'methods':summary},indent=2))
    print(json.dumps(summary),flush=True)
if __name__=='__main__':main()
