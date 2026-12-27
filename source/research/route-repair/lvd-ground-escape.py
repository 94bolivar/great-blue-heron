from argparse import ArgumentParser
from dataclasses import replace
from itertools import product
from math import acos,cos,sin,pi,dist
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,cross,dot,scale,shifted,sub,unit
from heron_layout._route_motion import _Wire
from heron_layout._route_plan import _port,_reversed
from heron_layout._route_search import Port
from heron_layout._route_guided import _diagnose
from heron_layout.geometry import point,length,tangent
from heron_layout.scene import build_scene,add_splices
from heron_layout.router import _Router

h=Path(__file__).parent
pack=runpy.run_path(str(h/'final-join-6d6b.py'));q=pack['q']; pose=runpy.run_path(str(h/'lvd-pose-exact-join.py'))
C='lvd-gnd';ids=set(pose['ids'])

def paths(r,live,start,existing):
    def legal(p,terminal=()):
        return not r.hits_solid(live,p,complete=True,terminals=terminal) and not r._wires_near(_Wire(C,live.radius,p),r.wires)
    phi_axis=start.axis; pivot=start.point; R=live.bend+1.e-6; vertical=(0.,0.,1.); sideways=cross(phi_axis,vertical)
    eligible=[]
    for extra in (.002,.04,.09,.15,.25,.5,.75,1.,1.5,2.):
        s=shifted(pivot,phi_axis,start.relief+extra); before=m.Straight(pivot,s)
        if not legal(before,(live.a,)):break
        for sweep,heading in product((30.,35.,27.5,40.,45.,25.,50.,60.,75.,20.),range(0,360,2)):
            a=heading*pi/180.;direction=unit(add(scale(vertical,cos(a)),scale(sideways,sin(a))));
            arc=m.Arc(shifted(s,direction,R),scale(direction,-1.),phi_axis,R,sweep*pi/180.)
            if not legal(arc):continue
            p=point(arc,1.);v=tangent(arc,1.);
            eligible.append((sweep,heading,extra,before,arc,p,v))
    print('GROUND open first bends',len(eligible),'leading',[(s,a,d,tuple(round(x,3) for x in p)) for s,a,d,b,c,p,v in sorted(eligible,key=lambda x:-x[0])[:12]],flush=True)
    candidates=[]
    for sweep,heading,extra,before,arc,p,v in sorted(eligible,key=lambda x:(-x[0],x[2]))[:450]:
        for run in (.002,.25,.75,1.5,3.,5.,8.,12.,18.):
            t=shifted(p,v,run); stem=m.Straight(p,t)
            if not legal(stem):break
            for axis in ((-1.,0.,0.),(0.,-1.,0.),(0.,0.,1.),(0.,1.,0.),(1.,0.,0.)):
                tilt=acos(max(-1.,min(1.,dot(axis,v))))
                if tilt>1.5708 or tilt<1.e-5:continue
                n=unit(sub(axis,scale(v,dot(v,axis)))); swing=m.Arc(shifted(t,n,R),scale(n,-1.),v,R,tilt)
                if not legal(swing):continue
                end=point(swing,1.);last=m.Straight(end,shifted(end,axis,.05))
                if legal(last):candidates.append((before,arc,stem,swing,last))
            if run>=.25:candidates.append((before,arc,stem))
    return candidates


def main(a):
    holds.require_clear();started=perf_counter(); f=q['approved'](); raw=json.loads(a.source.read_bytes()); cfg=m.RouteConfig(a.work,0,0,(5.5,4.6,3.7),22)
    old,base,opts,serial,issues=pack['assess'](f,raw,cfg)
    target=codec.decode(m.Placement,a.placement.read_bytes()); dest=build_scene(f.inputs,target,{})
    r=_Router(dest,cfg,a.seed);r.preflight();r.loop_shapes.update(old.loop_shapes);r.fanouts.update(old.fanouts);r.fixed=r._fixed_loops()
    sites={o.splice.id:o.splice for o in opts.values() if o.splice};world=add_splices(dest,sites);r._use_scene(world)
    held={k:r._option(o.route,next(serial),o.splice,world) for k,o in opts.items() if k not in ids}
    r._install_choice(held,dest); active=r.plans[C]; reverse=active.a.ref.instance_id!='lvd';live=replace(active,a=active.b,b=active.a,leads=active.leads[::-1],reverse=False) if reverse else active
    start,end=_port(live.a,r.surplus),_port(live.b,r.surplus)
    candidates=paths(r,live,start,held)
    if not candidates:return
    previous=opts[C].route.spans[0]; pieces=tuple(_reversed(p) for p in reversed(previous.pieces)) if previous.a.instance_id!='lvd' else previous.pieces
    anchors=[]
    for k,e in enumerate(pieces):
        if not isinstance(e,m.Straight) or length(e)<6.:continue
        if k<8:continue
        at=point(e,.2); axis=tangent(e,0.); anchors.append((Port(at,scale(axis,-1.),.002),k))
    anchors=anchors[::max(1,len(anchors)//7)]+[(end,-1)]
    print('GROUND continuation',len(candidates),'ends',[(p.point,k) for p,k in anchors],flush=True)
    unique={}
    for pieces0 in candidates:
        p=pieces0[-1];axis=tangent(p,0.); at=p.b_mm
        k=(tuple(round(x/2.) for x in at),tuple(round(x*4.) for x in axis))
        if k not in unique:unique[k]=pieces0
    ranked=sorted(unique.values(),key=lambda z:(-len(z),-point(z[-1],1.)[2],-length(z[1])))
    for j0,(prefix,(target,k)) in enumerate(product(ranked[:a.launches],anchors)):
        if r.budget.order_work>=r.budget.limit-100:return
        last=prefix[-1]; a0=Port(last.b_mm,tangent(last,1.),.002)
        stop=min(r.budget.limit,r.budget.order_work+a.per_link);r.graph_end=r.budget.probe_stop=stop;r.best,r.hits=None,{}
        try:
            path=(next(r.connections(live,a0,target,work_end=stop),()) if a.tree else r._field_connection(live,a0,target,stop,pitch=(4.6,5.5,3.7)[j0%3]))
        finally:r.budget.probe_stop=None
        if not path:continue
        ps=(*prefix[:-1],m.Straight(last.a_mm,path[0].b_mm),*path[1:]);
        if k>=0:ps=(*ps[:-1],m.Straight(ps[-1].a_mm,pieces[k].b_mm),*pieces[k+1:]);
        if r._static(live,ps):continue
        order=tuple(_reversed(x) for x in reversed(ps)) if reverse else ps
        wire=replace(opts[C].route,spans=(replace(previous,pieces=order),))
        proof=r._option(wire,next(serial),None,world)
        full={**held,C:proof}; contacts=_diagnose(r,full,dest)
        if contacts:continue
        # Keep the exact new ground span and all admitted fixed-scene rows.
        out=a.output; out.write_bytes(codec.canonical_bytes({'placement':dest.placement,'routes':{k:o.route for k,o in full.items()},'splices':sites}));
        print('GROUND EXACT JOIN',str(out),'work',r.budget.work,'elapsed',round(perf_counter()-started,2),flush=True)
        pack['write'](f,r,dest,full,(),a.folder,'certified exact LVD-ground escape and 39 fixed wires',sorted(full));return
    print('GROUND no join in tested families','work',r.budget.work,'seconds',round(perf_counter()-started,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('source',type=Path);a.add_argument('placement',type=Path);a.add_argument('output',type=Path);a.add_argument('folder',type=Path)
    a.add_argument('--work',type=int,default=45000);a.add_argument('--seed',type=int,default=31);a.add_argument('--per-link',type=int,default=1500);a.add_argument('--launches',type=int,default=45);a.add_argument('--tree',action='store_true');main(a.parse_args())
