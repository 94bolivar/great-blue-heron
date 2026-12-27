from argparse import ArgumentParser
from pathlib import Path
from math import ceil,sqrt
from collections import Counter
from time import perf_counter
import json,runpy
import numpy as np
from heron_layout import codec,holds,model as m
from heron_layout._route_plan import _port,_wire_size
from heron_layout.geometry import point,length
from heron_layout.scene import add_splices

root=Path(__file__).parent
w=runpy.run_path(str(root/'final-join-6d6b.py')); q=w['q']

def analyse(f,defaults,file):
    raw=json.loads(file.read_bytes());r,base,_=q['setup'](f.inputs,q['decode'](m.Placement,raw['placement']),defaults,m.RouteConfig(120,0,0,(6.,5.,4.),4))
    cid='hv-nine'; plan=r.plans[cid]; a=_port(plan.a,r.surplus); tube,R=_wire_size(f.inputs,plan.spec.profile_id.value,cid)
    ids=[c for c in q['WG'] if c in raw['routes']]; sites={k:q['decode'](m.SplicePlacement,raw['splices'][k]) for c in ids if (k:='splice:'+c) in raw['splices']}; world=add_splices(base,sites)
    clouds=[]
    for c in ids:
        o=r._option(q['decode'](m.Route,raw['routes'][c]),1,sites.get('splice:'+c),world)
        locations=[]; radii=[]
        for e in o.entries:
            for z in np.linspace(0.,1.,max(3,ceil(length(e.piece)/.18))):
                where=point(e.piece,z)
                if abs(where[0]-a.point[0])<25 and abs(where[2]-a.point[2])<25 and abs(where[1]-a.point[1])<38:
                    locations.append(where);radii.append(e.radius+tube+r.gap)
        if locations:clouds.append((c,np.array(locations),np.array(radii)))
    best=None
    for s in a.relief+np.arange(4.,min(R,16.),.15):
        b=s-a.relief;rad=R-sqrt(R*R-b*b); y=a.point[1]-s
        dy=.06;safety=dy*sqrt(2)/2+1.e-8
        axis=np.arange(-rad-dy,rad+2*dy,dy)
        xx,zz=np.meshgrid(axis,axis); lattice=np.stack([xx.ravel(),zz.ravel()],axis=1)
        lattice=lattice[np.linalg.norm(lattice,axis=1)<=rad+safety]+np.array((a.point[0],a.point[2]))
        if not len(lattice):continue
        lower=np.full(len(lattice),np.inf); closest=np.full(len(lattice),-1)
        for j,(owner,points,req) in enumerate(clouds):
            ys=np.abs(points[:,1]-y); active=ys<req+safety+.2
            if not active.any():continue
            cross=points[active][:,[0,2]]; rr=req[active]; ys=ys[active]
            delta=lattice[None,:,:]-cross[:,None,:]; M=(np.sqrt(np.sum(delta*delta,axis=2)+(ys*ys)[:,None])-rr[:,None]).min(axis=0)
            fresh=M<lower; lower[fresh]=M[fresh];closest[fresh]=j
        worst=lower.argmax(); cap=lower[worst]+safety
        if best is None or cap<best[0]:
            best=(float(cap),float(y),float(rad),[float(lattice[worst,0]),float(y),float(lattice[worst,1])],
                  dict(Counter(clouds[j][0] for j in closest if j>=0)))
    return best

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('--from-prefix',default='v');a.add_argument('--count',type=int,default=12);args=a.parse_args()
    holds.require_clear(); f=q['approved'](); defaults=json.loads(q['CHECKPOINT'].read_bytes());results={};begin=perf_counter()
    for file in sorted((root/'fine-seeds').glob(args.from_prefix+'*-draft.json'))[:args.count]:
        result=analyse(f,defaults,file); results[file.stem]=result;print('union cut',file.stem,result,'elapsed',round(perf_counter()-begin,2),flush=True)
    (root/('union-cut-'+args.from_prefix+'.json')).write_bytes(codec.canonical_bytes(results))
