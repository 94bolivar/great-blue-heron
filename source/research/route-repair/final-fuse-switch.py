from argparse import ArgumentParser
from dataclasses import replace
from itertools import product
from math import acos,cos,sin,pi,dist
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,cross,dot,scale,shifted,sub,unit
from heron_layout._route_guided import _diagnose,_members
from heron_layout._route_motion import _Wire
from heron_layout._route_plan import _port,_reversed
from heron_layout._route_search import Port
from heron_layout.geometry import point,length,tangent

h=Path(__file__).parent
pack=runpy.run_path(str(h/'final-join-6d6b.py'));q=pack['q']; C='fuse-switch'

def run(a):
    holds.require_clear(); at=perf_counter();f=q['approved']();raw=json.loads(a.draft.read_bytes()); cfg=m.RouteConfig(a.work,0,0,(5.5,4.6,3.7),16); r,base,opts,serial,_=pack['assess'](f,raw,cfg)
    C=a.wire
    hold={k:o for k,o in opts.items() if k!=C};r._install_choice(hold,base); plan=r.plans[C]; first=replace(plan,a=plan.b,b=plan.a,leads=plan.leads[::-1],reverse=False); R=first.bend+1.e-6;start,end=_port(first.a,r.surplus),_port(first.b,r.surplus)
    oldr=q['decode'](m.Route,json.loads(a.original.read_bytes())['routes'][C]); shape=tuple(_reversed(p) for p in reversed(oldr.spans[0].pieces));
    def ok(p,term=()):
        return not r.hits_solid(first,p,complete=True,terminals=term) and not r._wires_near(_Wire(C,first.radius,p),r.wires)
    candidates=[]
    for run,tilt,angle in product((.002,.05,.15,.25,.5,.75,1.,1.5,2.),(-22.,-25.,-29.,-32.,-35.,-39.,-42.,-47.,-50.,-55.,-60.,-70.,0.,15.,30.),(90.,75.,65.,55.,45.,38.,30.,22.5)):
        d=start.axis; o=start.point; x=shifted(o,d,start.relief+run); left=m.Straight(o,x)
        if not ok(left,(first.a,)):continue
        s=tilt*pi/180.; up=(0.,0.,1.); lateral=scale(cross(d,up),-1. if C=='fuse-switch' else 1.)
        n=add(scale(lateral,cos(s)),scale(up,sin(s))); p=m.Arc(shifted(x,n,R),scale(n,-1.),d,R,angle*pi/180.)
        if not ok(p):continue
        c=point(p,1.); w=tangent(p,1.)
        for more in (.002,.75,2.,4.,6.,9.,15.,22.):
            v=shifted(c,w,more); middle=m.Straight(c,v)
            if not ok(middle):break
            for axis in (lateral,d,(0.,0.,1.),(0.,0.,-1.)):
                a2=acos(max(-1.,min(1.,dot(w,axis))))
                if not 1.e-7<a2<=pi/2:continue
                n2=unit(sub(axis,scale(w,dot(w,axis)))); turn=m.Arc(shifted(v,n2,R),scale(n2,-1.),w,R,a2)
                if not ok(turn):continue
                z=point(turn,1.); tail=m.Straight(z,shifted(z,axis,.05))
                if ok(tail):candidates.append((left,p,middle,turn,tail))
            candidates.append((left,p,middle))
    seen={}
    for s in candidates:
        p=s[-1]; key=(tuple(round(v/2.) for v in p.b_mm),tuple(round(v*6) for v in tangent(p,0.)))
        if key not in seen:seen[key]=s
    ranked=sorted(seen.values(),key=lambda s:(-len(s),-s[-1].b_mm[0],-length(s[1])))
    ends=[]
    for j,p in enumerate(shape):
        if not isinstance(p,m.Straight) or length(p)<4. or j<4:continue
        if any(not ok(obj,(first.b,) if obj is shape[-1] else ()) for obj in shape[j:]):continue
        ends.append((Port(point(p,.3),scale(tangent(p,0.),-1.),.002),j))
    ends=ends[::max(1,len(ends)//8)]+[(end,-1)];
    print('FUSE-SWITCH clear oblique launches',len(seen),'axis',sum(len(ps)>3 for ps in ranked),'target anchors',len(ends),'seconds',round(perf_counter()-at,2),flush=True)
    for j,(prefix,(target,k)) in enumerate(product(ranked[:a.launches],ends)):
        if r.budget.order_work>=r.budget.limit-100:return
        last=prefix[-1]; a0=Port(last.b_mm,tangent(last,0.),.002)
        stop=min(r.budget.limit,r.budget.order_work+a.link);r.graph_end=r.budget.probe_stop=stop;r.best,r.hits=None,{}
        try:
            path=(next(r.connections(first,a0,target,work_end=stop),()) if a.tree else r._field_connection(first,a0,target,stop,pitch=(4.6,5.5,3.7)[j%3]))
        finally:r.budget.probe_stop=None
        if not path:continue
        ps=(*prefix[:-1],m.Straight(last.a_mm,path[0].b_mm),*path[1:]);
        if k>=0:ps=(*ps[:-1],m.Straight(ps[-1].a_mm,shape[k].b_mm),*shape[k+1:]);
        if r._static(first,ps):continue
        final=replace(oldr,spans=(replace(oldr.spans[0],pieces=tuple(_reversed(p) for p in reversed(ps))),)); op=r._option(final,next(serial),None,base)
        all_={**hold,C:op}; residual=_diagnose(r,all_,base)
        if any(C in _members(all_,key,w.blocker) for key,w in residual):continue
        a.output.write_bytes(codec.canonical_bytes({'placement':base.placement,'routes':{k:v.route for k,v in all_.items()},'splices':{v.splice.id:v.splice for v in all_.values() if v.splice}}));
        print('FUSE-SWITCH EXACT JOIN',len(all_),a.output,'seconds',round(perf_counter()-at,2),flush=True);return
    print('FUSE-SWITCH bounded alternatives exhausted','work',r.budget.work,'seconds',round(perf_counter()-at,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('draft',type=Path);a.add_argument('original',type=Path);a.add_argument('output',type=Path)
    a.add_argument('--work',type=int,default=44000);a.add_argument('--link',type=int,default=1200);a.add_argument('--launches',type=int,default=30);a.add_argument('--tree',action='store_true')
    a.add_argument('--wire',default='fuse-switch');run(a.parse_args())
