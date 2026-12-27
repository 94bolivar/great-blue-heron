from argparse import ArgumentParser
from pathlib import Path
from collections import Counter
from dataclasses import replace
from itertools import product
from math import ceil,sqrt,cos,sin,pi
import json,runpy
import numpy as np
from heron_layout import codec,holds,model as m
from heron_layout._route_plan import _port
from heron_layout._route_motion import _Wire
from heron_layout._route_clearance import add,scale,shifted,unit
from heron_layout.geometry import point,length

root=Path(__file__).parent
j=runpy.run_path(str(root/'final-join-6d6b.py'));q=j['q'];refine=runpy.run_path(str(root/'wg-refine-6d6b.py'))

def prep(r,opts,cid):
    src=next(t for t in r.plans[cid].terminals if t.ref.instance_id=='lvd'); a=_port(src,r.surplus)
    p=r.plans[cid]; names=(*q['WG'],'hv-nine')
    data=[]
    for k in names:
        xyz=[]; rr=[]
        for e in opts[k].entries:
            for t in np.linspace(0.,1.,max(3,ceil(length(e.piece)/.10))):
                pt=point(e.piece,t)
                if abs(pt[2]-a.point[2])<42 and abs(pt[1]-a.point[1])<40 and abs(pt[0]-a.point[0])<50:
                    xyz.append(pt);rr.append(e.radius+p.radius+r.gap)
        if xyz:data.append((k,np.array(xyz),np.array(rr)))
    return p,src,a,data


def union(p,a,data,du,dv,step=.095,width=19.):
    centre=np.array(a.point)+np.array((du,dv,0.));best=None
    offsets=np.arange(0.,min(p.bend,width),.15) if step>=.05 else np.arange(11.8,13.5,.025)
    for s in a.relief+offsets:
        # A transverse y/z disk is a superset of all attainable paths.
        radius=p.bend-sqrt(p.bend*p.bend-(s-a.relief)*(s-a.relief));x=centre[0]-s
        pad=step/sqrt(2)+1.e-7
        axis=np.arange(-radius-step,radius+2*step,step)
        yy,zz=np.meshgrid(axis,axis); nodes=np.column_stack((yy.ravel(),zz.ravel()))
        nodes=nodes[np.linalg.norm(nodes,axis=1)<=radius+pad]+centre[1:]
        if len(nodes)==0:continue
        dist=np.full(len(nodes),30.); seen=np.full(len(nodes),-1)
        for k,(_,points,req) in enumerate(data):
            dx=np.abs(points[:,0]-x); active=dx<req+pad+.2
            if not active.any():continue
            d=nodes[None,:,:]-points[active,1:][:,None,:]
            current=(np.sqrt(np.sum(d*d,axis=2)+dx[active,None]*dx[active,None])-req[active,None]).min(axis=0)
            improve=current<dist;dist[improve]=current[improve];seen[improve]=k
        index=dist.argmax(); cap=dist[index]+pad
        if best is None or cap<best[0]:
            best=(float(cap),float(x),float(radius),[float(x),*map(float,nodes[index])],dict(Counter(data[k][0] for k in seen if k>=0)))
    return best


def scan(a):
    holds.require_clear(); frozen=q['approved'](); raw=json.loads(a.draft.read_bytes()); r,base,opts,serial,rows=j['assess'](frozen,raw,m.RouteConfig(2000,0,0,(6.,5.,4.),3))
    p,src,port,cloud=prep(r,opts,a.wire); current=base.placement; best=[]
    # Pure u translations preserve every LVD port on its original ray.
    moves=[tuple(map(float,t.split(','))) for t in a.moves.split(';')]
    for du,dv in moves[:a.limit]:
        dest=refine['moved'](current,(('lvd',du,dv),)); screened=refine['_screen'](frozen.inputs,dest,rank=False)
        if screened.rejected:
            print('LVD screen rejected',du,dv,[(x.code,x.subject_ids,x.observed) for x in screened.issues[:2]],flush=True);continue
        cut=union(p,port,cloud,du,dv,a.step)
        best.append((du,dv,cut)); print('LVD disk',du,dv,cut,flush=True)
        if cut[0]>=0.:
            path=root/('lvd-fine-'+str(du).replace('.','p')+'-'+str(dv).replace('.','p')+'.json');path.write_bytes(codec.canonical_bytes(dest))
    a.output.write_bytes(codec.canonical_bytes(best))

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('draft',type=Path);a.add_argument('output',type=Path);a.add_argument('--limit',type=int,default=18)
    a.add_argument('--moves',default='0,0;0,0.25;0,0.50;0,0.75;0.25,0.25;0.25,0.5;0.25,0.75;0.25,-2;0.25,-1.75;0,-2;0.5,-2')
    a.add_argument('--step',type=float,default=.095);a.add_argument('--wire',default='lvd-gnd');scan(a.parse_args())
