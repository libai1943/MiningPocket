#!/usr/bin/env python3
"""Render the 100 archived BRS trajectories; this program never invokes a planner.

Repository use: python tools/render_brs_gallery.py
Dependencies: numpy, matplotlib, and installed Times New Roman fonts.
An alternate destination can be passed with --output and --fragment.
"""
from pathlib import Path
import argparse, hashlib, json, math, os

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--repo',type=Path,default=Path(__file__).resolve().parents[1])
parser.add_argument('--output',type=Path,help='Defaults to REPO/docs/gallery/brs100')
parser.add_argument('--fragment',type=Path,help='README fragment output; defaults to OUTPUT/README_fragment.md')
parser.add_argument('--font-dir',type=Path,help='Optional directory containing licensed Times New Roman TTF files')
args=parser.parse_args()
REPO=args.repo.resolve()
OUT=(args.output or REPO/'docs/gallery/brs100').resolve()
OUT.mkdir(parents=True,exist_ok=True)
os.environ.setdefault('MPLCONFIGDIR',str(OUT/'_mplcache'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon
from matplotlib.collections import PolyCollection
from matplotlib.ticker import MaxNLocator
font_dir=args.font_dir or (Path(os.environ.get('WINDIR','C:/Windows'))/'Fonts')
for name in ['times.ttf','timesbd.ttf','timesi.ttf','timesbi.ttf']:
    if (font_dir/name).is_file():font_manager.fontManager.addfont(str(font_dir/name))
font_manager.findfont('Times New Roman',fallback_to_default=False)
plt.rcParams.update({'font.family':'Times New Roman','mathtext.fontset':'custom',
 'mathtext.rm':'Times New Roman','mathtext.it':'Times New Roman:italic','mathtext.bf':'Times New Roman:bold',
 'mathtext.fallback':None,'pdf.fonttype':42,'ps.fonttype':42,'axes.spines.top':False,
 'axes.spines.right':False,'axes.labelsize':12,'xtick.labelsize':11,'ytick.labelsize':11,
 'font.size':12,'axes.linewidth':.7})
BLUE='#3f48cc'; DARKRED='#880015'; OBSTACLE='#b97a57'; PALE='#f4e3df'; GRAY='#7f7f7f'; RED='#ed1c24'
BRANCH={'I-direct':'Direct reverse','I-reverse-search':'Reverse-only search','II-fan':'Goal-side maneuver','III-fan':'Start-side maneuver','prefix+I-direct':'Prefix + reverse closure','prefix+II-fan':'Prefix + goal-side maneuver','II-direct':'Forward approach + reverse'}
N,W=np.polynomial.legendre.leggauss(16)
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def advance(q,p,u):
    L,k0,k1,g=p;u=np.atleast_1d(np.asarray(u,float));k=g*k0;sig=g*(k1-k0)/L
    a=u[:,None]*(N[None,:]+1)/2;th=q[2]+k*a+.5*sig*a*a
    return np.c_[q[0]+g*u/2*(np.cos(th)@W),q[1]+g*u/2*(np.sin(th)@W),q[2]+k*u+.5*sig*u*u]
def replay(s,path,step=.16):
    q=np.array(s['start'],float);curves=[];states=[q.copy()];cum=[0.]
    for p in path:
        t=np.linspace(0,p[0],max(3,int(np.ceil(p[0]/step))+1));c=advance(q,p,t)
        curves.append(c);q=c[-1];states.append(q.copy());cum.append(cum[-1]+p[0])
    pos=float(np.linalg.norm(q[:2]-s['goal'][:2]));yaw=abs(math.atan2(math.sin(q[2]-s['goal'][2]),math.cos(q[2]-s['goal'][2])))
    assert pos<1e-5 and yaw<1e-7,(s['id'],pos,yaw)
    return curves,np.array(states),np.array(cum),pos,yaw

def pose_at(distance,path,states,cum):
    i=min(int(np.searchsorted(cum,distance,side='right')-1),len(path)-1)
    return advance(states[i],path[i],[distance-cum[i]])[0]
def corners(q,t,margin=0):
    xy=np.array([[t['front']+margin,t['width']/2+margin],[t['front']+margin,-t['width']/2-margin],[-t['rear']-margin,-t['width']/2-margin],[-t['rear']-margin,t['width']/2+margin]])
    c,z=np.cos(q[2]),np.sin(q[2]);return xy@np.array([[c,z],[-z,c]])+q[:2]
def hull(points):
    pts=sorted(set(map(tuple,np.asarray(points,float))));cross=lambda o,a,b:(a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    low=[]
    for p in pts:
        while len(low)>1 and cross(low[-2],low[-1],p)<=0:low.pop()
        low.append(p)
    high=[]
    for p in reversed(pts):
        while len(high)>1 and cross(high[-2],high[-1],p)<=0:high.pop()
        high.append(p)
    return np.array(low[:-1]+high[:-1])
class Frame:
    def __init__(self,s,curves,footprints):
        self.origin=np.array(s['goal'][:2]);pts=np.vstack([np.vstack(curves)[:,:2]]+[corners(q,s['truck'],.5) for q in footprints]+[corners(np.array(s['start']),s['truck'],.5),corners(np.array(s['goal']),s['truck'],.5)])
        best=None
        for a in np.linspace(-np.pi,np.pi,361):
            c,z=np.cos(a),np.sin(a);R=np.array([[c,z],[-z,c]]);xy=(pts-self.origin)@R.T
            lo,hi=xy.min(0)-7,xy.max(0)+7;extent=hi-lo;side=max(extent)
            st=(np.array(s['start'][:2])-self.origin)@R.T
            score=side*side*(1+(0.00001 if st[1]<0 else 0))
            if best is None or score<best[0]:best=(score,a,R,(lo+hi)/2,side)
        _,self.angle,self.R,centre,side=best
        self.limits=[centre[0]-side/2,centre[0]+side/2,centre[1]-side/2,centre[1]+side/2]
        # Reserve vertical room for labels below the true start and goal bodies.
        bottoms=[self.xy(corners(np.array(s[k]),s['truck'],.5))[:,1].min() for k in ['start','goal']]
        low=min(min(bottoms)-.12*side,self.limits[2]);height=self.limits[3]-low
        self.limits=[centre[0]-height/2,centre[0]+height/2,low,self.limits[3]]
    def xy(self,a):return (np.asarray(a)[...,:2]-self.origin)@self.R.T
    def pose(self,q):
        v=np.array(q,float);v[:2]=self.xy(v);v[2]=math.atan2(math.sin(v[2]-self.angle),math.cos(v[2]-self.angle));return v
    def matrix(self):
        m=np.eye(3);m[:2,:2]=self.R;m[:2,2]=-self.R@self.origin;return m.tolist()

def car(ax,q,t,color,fill=.10,linewidth=.8,zorder=6,margin=0):
    c=corners(q,t,margin);ax.add_patch(Polygon(c,closed=True,facecolor=matplotlib.colors.to_rgba(color,fill) if fill else 'none',edgecolor=color,linewidth=linewidth,linestyle=(0,(1,1.8)) if margin else '-',zorder=zorder))
    if not margin:
        ax.plot(c[:2,0],c[:2,1],color=color,lw=linewidth*1.6,zorder=zorder+.1)
        head=q[:2]+min(5.5,t['front']*.7)*np.array([np.cos(q[2]),np.sin(q[2])])
        ax.annotate('',head,q[:2],arrowprops={'arrowstyle':'-|>','color':color,'lw':linewidth,'mutation_scale':7},zorder=zorder+.2)

def draw(ax,item,single=False):
    s,r,curves,states,cum,footprints,v=item['scene'],item['row'],item['curves'],item['states'],item['cum'],item['footprints'],item['frame']
    ax.set_facecolor(PALE);h=v.xy(hull(s['boundary']))
    ax.add_patch(Polygon(h,closed=True,fc='white',ec=OBSTACLE,lw=.65,ls=(0,(5,2)),zorder=0))
    points=v.xy(s['boundary']);ax.scatter(points[:,0],points[:,1],s=2.1,c=OBSTACLE,alpha=.83,linewidths=0,rasterized=True,zorder=2)
    parked=np.asarray(s['parkedTruck'],float)
    if parked.size:
        for q in parked.reshape(-1,3):car(ax,v.pose(q),s['truck'],GRAY,.42,.8,zorder=3)
    polys=[corners(v.pose(q),s['truck']) for q in footprints]
    pc=PolyCollection(polys,closed=True,facecolor=matplotlib.colors.to_rgba(BLUE,.035),edgecolor=matplotlib.colors.to_rgba(BLUE,.42),linewidth=.65,zorder=4)
    ax.add_collection(pc)
    for q in footprints:
        q=v.pose(q);head=q[:2]+4*np.array([np.cos(q[2]),np.sin(q[2])])
        ax.annotate('',head,q[:2],arrowprops={'arrowstyle':'-|>','color':matplotlib.colors.to_rgba(BLUE,.52),'lw':.7,'mutation_scale':5},zorder=4.2)
    for p,q in zip(r['path'],curves):
        xy=v.xy(q);ax.plot(xy[:,0],xy[:,1],c=BLUE,lw=1.65,ls='-' if p[3]>0 else (0,(4,1.8)),solid_capstyle='round',dash_capstyle='round',zorder=5)
    for n in range(1,len(curves)):
        if r['path'][n-1][3]!=r['path'][n][3]:
            p=v.xy(states[n]);ax.plot(*p,'s',ms=5.1,color=RED,mec='white',mew=.7,zorder=9)
    for key,label,color in [('start','S',BLUE),('goal','G',DARKRED)]:
        q=v.pose(s[key]);car(ax,q,s['truck'],color,.22,1.2,zorder=7)
        car(ax,q,s['truck'],color,0,.7,zorder=6.8,margin=.5)
        c=corners(q,s['truck'],.5)
        ax.annotate(label,(c[:,0].mean(),c[:,1].min()),xytext=(0,-4),textcoords='offset points',ha='center',va='top',fontsize=12,fontweight='bold',color=color,zorder=10,bbox={'facecolor':'white','alpha':.88,'edgecolor':'none','pad':.6})
    ax.set_xlim(v.limits[:2]);ax.set_ylim(v.limits[2:]);ax.set_aspect('equal')
    ax.set_xlabel('x (m)',labelpad=2);ax.set_ylabel('y (m)',labelpad=2)
    ax.xaxis.set_major_locator(MaxNLocator(4));ax.yaxis.set_major_locator(MaxNLocator(4));ax.grid(c='#e9e9e9',lw=.55,zorder=.1)
    ax.tick_params(length=3,pad=3)
    caption=f"Case #{r['case']}     J = {r['J']:.2f}"
    subtitle=f"{BRANCH[r['branch']]}"
    ax.annotate(caption,(.5,0),xycoords='axes fraction',xytext=(0,-39),textcoords='offset points',ha='center',va='top',fontsize=14,fontweight='bold')
    ax.annotate(subtitle,(.5,0),xycoords='axes fraction',xytext=(0,-56),textcoords='offset points',ha='center',va='top',fontsize=11)


def main():
    records=REPO/'results/publication/queries.jsonl'
    benchmark=REPO/'benchmark'
    selected={}
    for raw in records.read_bytes().splitlines():
        if not raw.strip():continue
        row=json.loads(raw)
        if row.get('method')!='BRS' or row.get('configuration')!='full':continue
        i=row['case']
        if i in selected:raise ValueError(f'Duplicate BRS full record: {i}')
        selected[i]=(row,hashlib.sha256(raw).hexdigest())
    assert set(selected)==set(range(1,101)), 'Expected one BRS full record for each Case #1-100'
    entries=[]
    for i in range(1,101):
        row,record_hash=selected[i]
        assert row['success'], f'Case {i} is not successful'
        expected=row['execution_seconds']+10*row['extra_stops']
        assert abs(row['J']-expected)<1e-8, (i,row['J'],expected)
        scene_path=benchmark/f'case_{i:03}.json'
        scene=json.loads(scene_path.read_text(encoding='utf8'))
        assert scene['id']==i
        curves,states,cum,pos,yaw=replay(scene,row['path'])
        assert abs(cum[-1]-row['length'])<1e-7
        spacing=max(8.,cum[-1]/18)
        distances=np.arange(spacing,cum[-1]-spacing*.4,spacing)
        footprint=[pose_at(d,row['path'],states,cum) for d in distances]
        frame=Frame(scene,curves,footprint)
        angle=abs(math.atan2(math.sin(scene['start'][2]-scene['goal'][2]),math.cos(scene['start'][2]-scene['goal'][2])))*180/math.pi
        item=dict(scene=scene,row=row,curves=curves,states=states,cum=cum,footprints=footprint,frame=frame,angle=angle)
        name=f'case_{i:03}.png'
        fig,ax=plt.subplots(figsize=(7.04,7.04))
        fig.subplots_adjust(left=.13,right=.975,bottom=.185,top=.965)
        draw(ax,item,True)
        fig.savefig(OUT/name,dpi=125,metadata={'Title':f"BRS Case #{i}; J={row['J']:.2f}",'Description':'Replay of the archived BRS full result; no replanning.'})
        plt.close(fig)
        entries.append({'case':i,'method':'BRS','configuration':'full','J':row['J'],
          'execution_seconds':row['execution_seconds'],'extra_stops':row['extra_stops'],
          'cost_formula_residual':row['J']-expected,'branch':row['branch'],
          'record_sha256':record_hash,'input_file':f'benchmark/case_{i:03}.json','input_sha256':sha(scene_path),
          'image':f'docs/gallery/brs100/{name}','image_sha256':sha(OUT/name),'image_width':880,'image_height':880,
          'path_endpoint_error_m':pos,'path_endpoint_heading_error_rad':yaw,
          'frame':{'units':'metres','kind':'rigid planar display transform; no scaling',
              'original_start':scene['start'],'original_goal':scene['goal'],
              'display_start':frame.pose(scene['start']).tolist(),'display_goal':frame.pose(scene['goal']).tolist(),
              'world_to_display_3x3':frame.matrix(),'frame_angle_rad':frame.angle,
              'display_limits_xyxy_m':[frame.limits[0],frame.limits[2],frame.limits[1],frame.limits[3]]}})
        if i%10==0:print(f'Rendered {i}/100',flush=True)
    manifest={'schema':1,'records_file':'results/publication/queries.jsonl','records_sha256':sha(records),
      'record_hash_scope':'SHA256 of the original UTF-8 JSON record excluding its line terminator',
      'record_selection':{'method':'BRS','configuration':'full','cases':[1,100],'count':100},
      'cost_definition':'J = execution_seconds + 10 * extra_stops; same values as README case tables',
      'layout':{'rows':25,'columns':4,'order':'Case #1 through Case #100, row major'},
      'font':'Times New Roman','image_size_pixels':[880,880],
      'rendering':'Archived path replay only; no planner, time profile, or new experiment is run.',
      'map_display':'Boundary is an unordered occupied-point set, drawn as points. Its convex hull is the recorded workspace limit; only the hull exterior is tinted. Parked bodies are rectangles. No unrecorded solid obstacle interiors are inferred.',
      'trajectory_display':'All paths are blue: solid forward, dashed reverse. Red squares indicate gear changes. Pale footprints use the original physical truck dimensions. Arrows point toward the vehicle front. S/G label start/goal; their dotted contours show the original 0.5 m margin.',
      'coordinate_display':'Rigid translation and rotation applied together to all scene and vehicle elements; no scaling. Distant unused parts of each map are cropped.',
      'optimality_scope':'Recorded BRS feasible trajectories, not a global-optimality claim.',
      'max_endpoint_error_m':max(e['path_endpoint_error_m'] for e in entries),
      'max_endpoint_heading_error_rad':max(e['path_endpoint_heading_error_rad'] for e in entries),
      'max_cost_formula_residual':max(abs(e['cost_formula_residual']) for e in entries),'cases':entries}
    (OUT/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    fragment=['<!-- BEGIN GENERATED BRS GALLERY -->','## BRS trajectories: all 100 tasks',
      'The images replay the same BRS records used in the tables above. '
      '`J = T_f + 10 N_s`. Click an image to enlarge it.',
      'Blue paths show forward (solid) and reverse (dashed) travel; red squares mark gear changes. '
      'S/G denote the start/goal and arrows show vehicle heading. Pale outlines show sampled physical footprints. '
      'Brown dots are occupied map samples, gray bodies are parked obstacles, and pale pink denotes the exterior of the workspace hull. '
      'Axes are in metres; each scene is rigidly rotated and cropped to show its active region.',
      '| | | | |','| :---: | :---: | :---: | :---: |']
    for row in range(25):
        cells=[]
        for entry in entries[row*4:row*4+4]:
            i=entry['case'];image=entry['image'];cost=entry['J']
            cells.append(f'<a href="{image}"><img src="{image}" alt="BRS Case #{i}; J = {cost:.2f}" width="200"></a><br>**Case #{i}** · J = {cost:.2f}')
        fragment.append('| '+' | '.join(cells)+' |')
    fragment+=['','[Gallery source and checksums](docs/gallery/brs100/manifest.json) · [Reproduction script](tools/render_brs_gallery.py)','<!-- END GENERATED BRS GALLERY -->','']
    fragment_path=args.fragment or OUT/'README_fragment.md'
    fragment_path.parent.mkdir(parents=True,exist_ok=True)
    fragment_path.write_text('\n\n'.join(fragment[:4])+'\n\n'+'\n'.join(fragment[4:]),encoding='utf8')
    print(json.dumps({k:manifest[k] for k in ['max_endpoint_error_m','max_endpoint_heading_error_rad','max_cost_formula_residual']},indent=2))

if __name__=='__main__':main()
