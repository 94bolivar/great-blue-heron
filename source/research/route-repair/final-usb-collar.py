from argparse import ArgumentParser
from dataclasses import replace
from itertools import product
from math import acos,cos,pi,sin,sqrt
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,cross,dot,scale,shifted,sub,unit
from heron_layout._route_guided import _diagnose
from heron_layout._route_motion import _Wire
from heron_layout._route_plan import _port,_reversed
from heron_layout._route_search import Port,fillet
from heron_layout.geometry import point,tangent,length
h=Path(__file__).parent
u=runpy.run_path(str(h/'final-join-6d6b.py'));q=u['q'];C='usb-data'


def bump(x,D,d,n,R,H,run,head):
    a=acos(1.-H/(2*R)); lead=2*R*sin(a)
    trail=D-head-2*lead-run
    if trail<=.001:return
    out=[]
    def line(dist):
        nonlocal x
        y=shifted(x,d,dist);out.append(m.Straight(x,y));x=y
    def turn(D,n,a):
        nonlocal x
        arc=m.Arc(shifted(x,n,R),scale(n,-1.),D,R,a);out.append(arc);x=point(arc,1.);return tangent(arc,1.)
    line(head); t=turn(d,n,a); turn(t,add(scale(d,sin(a)),scale(n,-cos(a))),a);line(run)
    nn=scale(n,-1.);t=turn(d,nn,a);turn(t,add(scale(d,sin(a)),scale(nn,-cos(a))),a);line(trail)
    return tuple(out)


def run(a):
    holds.require_clear();at=perf_counter(); f=q['approved']();raw=json.loads(a.state.read_bytes()); r,b,opts,s,_=u['assess'](f,raw,m.RouteConfig(a.work,0,0,(5.,4.2,3.75),32));r._install_choice(opts,b);r.bank_seed=r.rng.getrandbits(64); plan=r.plans[C];tree=replace(plan,bend=plan.bend+1.e-6)
    old=q['decode'](m.Route,json.loads(a.old.read_bytes())['routes'][C]);pcs=old.spans[0].pieces;left,right=plan.terminals;V=(0.,0.,1.);R=tree.bend
    def clear(p,ts=()):
        return not r.hits_solid(tree,p,complete=True,terminals=ts) and not r._wires_near(_Wire(C,plan.radius,p),r.wires)
    def accept(parts):
        route=replace(old,spans=(replace(old.spans[0],pieces=parts),)); choice=r._option(route,next(s),None,b); all_={**opts,C:choice}; rows=_diagnose(r,all_,b)
        if rows:return False
        a.out.write_bytes(codec.canonical_bytes({'placement':b.placement,'routes':{k:o.route for k,o in all_.items()},'splices':{o.splice.id:o.splice for o in all_.values() if o.splice}})); u['write'](f,r,b,all_,rows,a.folder,'certified exact USB collar repair');return True
    for j,ang,H,run0,dist in product((22,),(180.,0.,150.,210.,30.,330.,90.,270.,135.,225.,45.,315.),(4.25,4.,4.5,3.75,3.5,3.,2.5,2.,1.5,1.,.75,.5),(.002,1.,2.,3.,5.),(.002,.5,1.,2.,3.,4.,5.,6.,7.,8.)):
        if a.patch_only:break
        line=pcs[j];d=tangent(line,0.);rad=ang*pi/180.;n=add(scale(V,cos(rad)),scale(cross(d,V),sin(rad)))
        patch=bump(line.a_mm,length(line),d,n,R,H,run0,dist)
        if patch and all(clear(p) for p in patch) and accept((*pcs[:j],*patch,*pcs[j+1:])):print('USB bump exact',H,ang,dist,round(perf_counter()-at,2),flush=True);return
    print('USB simple bump exhausted',round(perf_counter()-at,2),flush=True)
    start=[]
    for j in (20,18,16,14,12,10,8):
        p=pcs[j];d=tangent(p,0.);
        if not isinstance(p,m.Straight) or length(p)<=.001:continue
        for t in (.8,.55,.3,.1):
            x=point(p,t);prefix=(*pcs[:j],m.Straight(p.a_mm,x));
            if all(clear(k,(left,) if i==0 else ()) for i,k in enumerate(prefix)):
                start.append((j,Port(x,d,.002),prefix))
    end=_port(right,r.surplus);rev=replace(tree,a=right,b=left)
    launches=[]
    for yaw,angle,s0 in product((180.,165.,195.,150.,210.,135.,225.,120.,240.,90.,270.,45.,315.,0.),(30.,45.,60.,75.,90.,20.,85.),(.002,1.,3.,6.)):
        d=end.axis; x=shifted(end.point,d,end.relief+s0); first=m.Straight(end.point,x);rad=yaw*pi/180.;n=add(scale((-1.,0.,0.),cos(rad)),scale(V,sin(rad)));p=m.Arc(shifted(x,n,R),scale(n,-1.),d,R,angle*pi/180.)
        if not (clear(first,(right,)) and clear(p)):continue
        s1=point(p,1.);axis=tangent(p,1.);
        for e in (.002,2.,6.,12.):
            t=shifted(s1,axis,e); middle=m.Straight(s1,t)
            if not clear(middle):break
            launches.append((yaw,angle,Port(t,axis,.002),(first,p,middle)))
    print('USB patch launches',len(start),len(launches),'scanned in',round(perf_counter()-at,2),flush=True)
    close=sorted(((s0,e0) for s0 in start for e0 in launches),key=lambda v:(abs(v[1][0]),abs(75-v[1][1]),-v[0][0],sum((x-y)**2 for x,y in zip(v[0][1].point,v[1][2].point))))
    def connect(s0,e0,field=False):
        _,target,pref=s0;_,_,src,suff=e0; end_=Port(target.point,scale(target.axis,-1.),target.relief)
        if field:
            stop=min(r.budget.limit,r.budget.order_work+1800); r.budget.probe_stop=r.graph_end=stop
            try:options=(r._field_connection(rev,src,end_,stop,pitch=4.1),)
            finally:r.budget.probe_stop=r.graph_end=None
        else:
            stop=min(r.budget.limit,r.budget.order_work+28)
            options=r.connections(rev,src,end_,graph=False,work_end=stop)
        for pieces in options:
            if len(pieces)<2 or not isinstance(pieces[0],m.Straight) or not isinstance(pieces[-1],m.Straight):continue
            revp=tuple(_reversed(p) for p in reversed(pieces)); tail=tuple(_reversed(p) for p in reversed(suff));
            result=(*pref[:-1],m.Straight(pref[-1].a_mm,revp[0].b_mm),*revp[1:-1],m.Straight(revp[-1].a_mm,tail[0].b_mm),*tail[1:]);
            if accept(result):print('USB exact patch',a.out,round(perf_counter()-at,2),flush=True);return True
        return False
    for s0,e0 in close:
        if connect(s0,e0):return
    for j,(s0,e0) in enumerate(close[::max(1,len(close)//56)]):
        if r.budget.order_work>=a.work-1800:break
        if connect(s0,e0,True):return
        if j%8==0:print('USB fields',j,r.budget.work,round(perf_counter()-at,2),flush=True)
    print('USB finite collar search exhausted',r.budget.work,round(perf_counter()-at,2),flush=True)

if __name__=='__main__':
    p=ArgumentParser();p.add_argument('state',type=Path);p.add_argument('old',type=Path);p.add_argument('out',type=Path);p.add_argument('folder',type=Path);p.add_argument('--work',type=int,default=69000);p.add_argument('--patch-only',action='store_true');run(p.parse_args())
