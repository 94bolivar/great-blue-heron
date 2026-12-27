from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from itertools import chain,islice,product
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import scale,shifted,sub
from heron_layout._route_guided import _diagnose,_members
from heron_layout._route_motion import _Wire
from heron_layout._route_plan import _port
from heron_layout._route_search import Port,direct,fillet
from heron_layout._route_unfused import analytic_paths
from heron_layout.geometry import bounds,length,point,tangent

h=Path(__file__).parent
j=runpy.run_path(str(h/'final-join-6d6b.py'));q=j['q']; micro=runpy.run_path(str(h/'lvd-pose-exact-join.py'))
C='wg-block';z=(0.,0.,1.)

def main(a):
    holds.require_clear(); start=perf_counter(); f=q['approved'](); raw=json.loads(a.source.read_bytes()); r,base,opts,serial,rows=j['assess'](f,raw,m.RouteConfig(a.work,0,0,(5.5,4.6,3.7),18));
    old=opts[C]; fixed={k:o for k,o in opts.items() if k!=C and k not in a.relax.split(',')}; s0,s1=old.route.spans; p,q0=s0.pieces[:2]; bend_radius=q0.radius_mm
    assert isinstance(p,m.Straight) and isinstance(q0,m.Arc) and s0.a.instance_id=='wg'
    best=j['score'](r,opts,rows); origin=old.splice.origin_mm; candidates=[];blockers=Counter();sites={o.splice.id:o.splice for o in fixed.values() if o.splice}
    dxs=(0.,1.,2.,3.,4.,-.5,-1.,-1.5)
    dys=(-6.,-7.,-8.,-9.,-10.,-11.,-12.,-13.,-14.,-15.,-16.)
    dzs=(8.,10.,12.,14.,16.,18.,20.,22.,24.)
    shifts=sorted(product(dxs,dys,dzs),key=lambda p:(abs(p[0])+abs(p[1]+11.)+abs(p[2]-16.)/2,abs(p[0]),p))
    for dx,dy,dz in shifts[:a.sites]:
        r._install_choice(fixed,base)
        target=(origin[0]+dx,origin[1]+dy,origin[2]+dz)
        site=replace(old.splice,origin_mm=target); world=q['add_splices'](base,{**sites,site.id:site});r._use_scene(world)
        n0,n1=(world.terminals[t] for t in (s0.b,s1.a));r.best,r.hits=None,{}
        if not r._splice_space((v for v in world.solids.values() if v.owner==site.id),C):
            blockers[r.best.blocker if r.best else 'splice geometry']+=1;continue
        p0=r._splice_plans(r.plans[C],s0,site.id); p1=r._splice_plans(r.plans[C],s1,site.id)
        for delta_x in (0.,.5,-.5,1.,-1.,1.5,-1.5,2.,-2.,2.5,3.):
            axis=tangent(p,0.);before=m.Straight(p.a_mm,shifted(p.b_mm,axis,delta_x)); arc=replace(q0,centre_mm=shifted(q0.centre_mm,axis,delta_x))
            offset=shifted(n0.point_mm,z,-_port(n0,r.surplus).relief-.002)
            path=micro['shunt'](point(arc,1.),offset,z,bend_radius)
            if not path:continue
            tail=m.Straight(path[-1].a_mm,n0.point_mm); stem=(before,arc,*path[:-1],tail)
            if x:=r._static(p0,stem):blockers[x.blocker]+=1;continue
            if x:=next((x for p in stem if (x:=r._wires_near(_Wire(C,p0.radius,p),r.wires))),None):blockers[x.blocker]+=1;continue
            candidates.append((dx,dy,dz,delta_x,replace(s0,pieces=stem),site));break
        if len(candidates)>=a.count:break
    print('WG BLOCK STAGGER available',len(candidates),'blockers',blockers.most_common(12),'time',round(perf_counter()-start,2),flush=True)
    for dx,dy,dz,slide,pre,site in candidates:
        if r.budget.order_work>=r.budget.limit-100:break
        r._install_choice(fixed,base);world=q['add_splices'](base,{**sites,site.id:site});r._use_scene(world)
        front=r._splice_plans(r.plans[C],pre,site.id);tail=r._splice_plans(r.plans[C],s1,site.id)
        begin,end=_port(tail.a,r.surplus),_port(tail.b,r.surplus); target=tuple((Port(point(p,.7),scale(tangent(p,0.),-1.),.002),k) for k,p in enumerate(s1.pieces[:22]) if isinstance(p,m.Straight) and k>0 and length(p)>=4.)+((end,-1),)
        for b,k in target:
            stop=min(r.budget.limit,r.budget.order_work+a.link);r.graph_end=r.budget.probe_stop=stop
            def proposals():
                yield from (fillet(x,begin,b,tail.bend,r.turn) for x in islice(direct(begin,b,tail.bend,r.turn),20))
                yield from islice(analytic_paths(begin,b,tail.bend,r.turn,430.),30)
                for pitch in (4.6,5.5,3.7):
                    if path:=r._field_connection(tail,begin,b,stop,pitch=pitch):yield path
                yield from islice(r.connections(tail,begin,b,work_end=stop,templates=False),3)
            try:
                for path in proposals():
                    if not path:continue
                    if not r.budget.spend():return
                    if k>=0:
                        last=m.Straight(path[-1].a_mm,s1.pieces[k].b_mm);path=(*path[:-1],last,*s1.pieces[k+1:])
                    if r._static(tail,path) or r._splice_gap(front,tail,pre.pieces,path):continue
                    final=replace(old.route,spans=(pre,replace(s1,pieces=path)));o=r._option(final,next(serial),site,world)
                    combined={**opts,C:o}; tests=_diagnose(r,combined,base);score=j['score'](r,combined,tests)
                    if not any(C in _members(combined,x,e.blocker) and x not in a.relax.split(',') for x,e in tests):
                        out=a.source.with_name(f'final-upright-block-fix-{int((dy+10)*100)}.json');out.write_bytes(codec.canonical_bytes({'placement':base.placement,'routes':{k:o.route for k,o in combined.items()},'splices':{o.splice.id:o.splice for o in combined.values() if o.splice}}));
                        print('WG BLOCK STAGGER certificate',dx,dy,dz,slide,'score',score,'output',out,'seconds',round(perf_counter()-start,2),flush=True)
                        j['write'](f,r,base,combined,tests,a.folder,'certified staggered upright WG-block barrel');return
                    r._install_choice(fixed,base);r._use_scene(world)
            finally:r.budget.probe_stop=None
        print('WG BLOCK STAGGER tried',dx,dy,dz,'work',r.budget.work,'time',round(perf_counter()-start,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('source',type=Path);a.add_argument('folder',type=Path);a.add_argument('--work',type=int,default=42000);a.add_argument('--count',type=int,default=15)
    a.add_argument('--sites',type=int,default=560);a.add_argument('--link',type=int,default=400);a.add_argument('--relax',default='lvd-gnd,lvd-hv,switch-lvd,usb-data,leg-data');main(a.parse_args())
