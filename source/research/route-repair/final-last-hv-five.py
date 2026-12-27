from argparse import ArgumentParser
from dataclasses import replace
from itertools import product
from math import asin,cos,pi,sin
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,scale,shifted,sub
from heron_layout._route_guided import _diagnose,_certify_options
from heron_layout._route_motion import _Wire
from heron_layout._route_plan import _port
from heron_layout.geometry import point,tangent,length
h=Path(__file__).parent
u=runpy.run_path(str(h/'final-join-6d6b.py'));q=u['q'];warm=runpy.run_path(str(h/'final-chain-warm.py')); C='hv-five'

def run(a):
    holds.require_clear(); at=perf_counter(); f=q['approved']();cfg=m.RouteConfig(90000,0,0,(6.,5.,4.),12)
    r,b,o,serial,rows=u['assess'](f,json.loads(a.state.read_bytes()),cfg)
    old=o[C]; route=old.route; ep,stock=route.spans; ps=ep.pieces; plan=r.plans[C]; fixed={k:z for k,z in o.items() if k!=C};r._install_choice(fixed,b)
    site=replace(old.splice,origin_mm=shifted(old.splice.origin_mm,old.splice.basis[0],a.barrel))
    world=q['add_splices'](b,{**{z.splice.id:z.splice for z in fixed.values() if z.splice},site.id:site});r._use_scene(world);live=r._splice_plans(plan,ep,site.id)
    p0=ps[0]; lift,finish=ps[1],ps[3]; zstar=point(finish,1.)[2]; theta=asin(tangent(lift,1.)[0]); R=live.bend+1.e-6
    stock_p=r._splice_plans(plan,stock,site.id)
    if len(stock.pieces)==1 and isinstance(stock.pieces[0],m.Straight):
        stock=replace(stock,pieces=(m.Straight(stock_p.a.point_mm,stock_p.b.point_mm),))
    bad=r._static(stock_p,stock.pieces)
    print('LAST HV-FIVE exact stock',bad,stock.pieces[0], 'reliefs',_port(stock_p.a,r.surplus).relief,_port(stock_p.b,r.surplus).relief,'old extension final straight',length(ps[-1]), 'new end',live.b.point_mm,flush=True)
    if bad:return
    print('LAST HV-FIVE residuals',[(k,x.blocker,x.upper) for k,x in rows], 'initial tilt',theta*180./pi,'R',R,flush=True)
    best=min((x.upper for k,x in rows if x.upper is not None),default=0.)
    rowset=set()
    for pitch,run in product((1.5,1.8,2.,2.35,2.7,3.,3.5,4.,5.,6.,7.,8.,1.25,1.,.82,.55,.44,.35,.28,.2,.13,-.2,-.35,-.6,-1.),(0.,.2,.55,1.,1.5,-.0008)):
        ang=theta+pitch*pi/180.; D=(0.,-1.,0.); U=(sin(ang),0.,cos(ang)); N=(-cos(ang),0.,sin(ang));
        start=shifted(p0.b_mm,D,run); a0=m.Arc(shifted(start,U,R),scale(U,-1.),D,R,pi/2.); tip=point(a0,1.)
        long=(zstar-tip[2]-R*sin(ang))/cos(ang);
        if long<=0.:continue
        pre=shifted(tip,U,long); a1=m.Arc(shifted(pre,N,R),scale(N,-1.),U,R,ang); dv=sub(point(a1,1.),point(finish,1.));
        prefix=(m.Straight(p0.a_mm,start),a0,m.Straight(tip,pre),a1)
        def hit(p,terms=()):return r.hits_solid(live,p,complete=True,terminals=terms) or r._wires_near(_Wire(C,live.radius,p),r.wires)
        if issue:=next((x for j,z in enumerate(prefix) if (x:=hit(z,(live.a,) if j==0 else ()))),None):
            if issue.upper is not None and issue.upper>best:
                best=issue.upper;print('LAST HV-FIVE wider clearance',pitch,run,issue,flush=True)
            continue
        print('LAST HV-FIVE prefix clear',pitch,run,dv,flush=True)
        last=14
        marked=tuple(warm['moved'](p,dv) for p in ps[4:last])
        for end in warm['rejoin'](ps[last:],dv,(0.,0.,0.),R):
            tail=(*marked,*end)
            if isinstance(tail[-1],m.Straight):
                tail=(*tail[:-1],m.Straight(tail[-1].a_mm,live.b.point_mm))
            pieces=prefix+tail
            if r._static(live,pieces) or any(hit(p,(live.b,) if j==len(tail)-1 else ()) for j,p in enumerate(tail)):continue
            replacement=replace(route,spans=(replace(ep,pieces=pieces),stock)); new={**o,C:r._option(replacement,next(serial),site,world)}
            hits=_diagnose(r,new,b);r._install_choice(fixed,b);r._use_scene(world)
            if hits:
                newrows=tuple((k,x.blocker,x.upper,x.where,x.detail) for k,x in hits)
                if newrows not in rowset:
                    rowset.add(newrows);print('LAST HV-FIVE remaining',pitch,run,newrows,flush=True)
                continue
            a.out.write_bytes(codec.canonical_bytes({'placement':b.placement,'routes':{k:z.route for k,z in new.items()},'splices':{z.splice.id:z.splice for z in new.values() if z.splice}}));
            trial=_certify_options(r,b,new,serial)
            if trial.result.failure is not None or trial.violations:
                print('LAST HV-FIVE final proof refused',trial.result.failure,trial.violations,flush=True);return
            u['write'](f,r,b,new,(),a.folder,'full certified 43-wire flip with tangent-preserving HV-five ascent',sorted(new));print('LAST HV-FIVE COMPLETE',a.out,'seconds',round(perf_counter()-at,2),flush=True);return
    print('LAST HV-FIVE finite family exhausted',round(perf_counter()-at,2),flush=True)

if __name__=='__main__':
    p=ArgumentParser();p.add_argument('state',type=Path);p.add_argument('out',type=Path);p.add_argument('folder',type=Path);p.add_argument('--barrel',type=float,default=3.25);run(p.parse_args())
