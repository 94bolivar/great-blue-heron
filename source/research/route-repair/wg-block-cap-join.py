from argparse import ArgumentParser
from dataclasses import replace
from itertools import islice
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_plan import _port
from heron_layout._route_clearance import shifted
from heron_layout._route_search import Port,direct,fillet
from heron_layout._route_unfused import analytic_paths
from heron_layout._route_stock import stock_slews
from heron_layout._route_guided import _diagnose
from heron_layout.geometry import point,length,tangent

h=Path(__file__).parent
pack=runpy.run_path(str(h/'final-join-6d6b.py'));q=pack['q']


def main(a):
    holds.require_clear();t0=perf_counter();f=q['approved']();raw=json.loads(a.input.read_bytes());r,base,opts,serial,rows=pack['assess'](f,raw,m.RouteConfig(a.work,0,0,(5.5,4.65,3.7),12)); cid='wg-block'
    old=opts[cid]; left,right=old.route.spans; p=left.pieces[-1];axis=tangent(p,1.)
    held={k:o for k,o in opts.items() if k!=cid};sites={o.splice.id:o.splice for o in held.values() if o.splice};
    for step in (.125,.25,.375,.5,.75,1.,1.5,2.,2.5,3.,4.,5.,6.):
        if r.budget.order_work>=a.work-200:return
        r._install_choice(held,base)
        new_site=replace(old.splice,origin_mm=shifted(old.splice.origin_mm,axis,step))
        world=q['add_splices'](base,{**sites,new_site.id:new_site});r._use_scene(world);r.best,r.hits=None,{}
        if not r._splice_space((x for x in world.solids.values() if x.owner==new_site.id),cid):
            print('barrel refused',step,r.best,flush=True);continue
        n0,n1=(world.terminals[t] for t in (left.b,right.a))
        near=replace(left,pieces=(*left.pieces[:-1],m.Straight(p.a_mm,n0.point_mm)))
        plan=r.plans[cid]; p0=r._splice_plans(plan,near,new_site.id)
        if bad:=r._static(p0,near.pieces):print('factory span refused',step,bad,flush=True);continue
        live=r._splice_plans(plan,right,new_site.id); begin=_port(n1,r.surplus)
        count=0
        for k,w in enumerate(right.pieces[:19]):
            if not isinstance(w,m.Straight) or length(w)<2.5 or k==0:continue
            attach=point(w,.75);target=Port(attach,tuple(-x for x in tangent(w,0.)),.002)
            limit=min(r.budget.limit,r.budget.order_work+3100);r.graph_end=r.budget.probe_stop=limit
            def candidates():
                yield from (fillet(points,begin,target,live.bend,r.turn) for points in islice(direct(begin,target,live.bend,r.turn),32))
                yield from islice(analytic_paths(begin,target,live.bend,r.turn,200.),50)
                yield from islice(stock_slews(begin,target,live.bend,r.turn,180.),35)
                if result:=r._field_connection(live,begin,target,limit,pitch=4.65):yield result
            try:
                for paths in candidates():
                    if not paths:continue
                    count+=1
                    if not r.budget.spend():return
                    if not isinstance(paths[-1],m.Straight):continue
                    last=m.Straight(paths[-1].a_mm,w.b_mm)
                    far=replace(right,pieces=(*paths[:-1],last,*right.pieces[k+1:]))
                    if r._static(live,far.pieces) or r._splice_gap(p0,live,near.pieces,far.pieces):continue
                    route=replace(old.route,spans=(near,far)); opt=r._option(route,next(serial),new_site,world)
                    combined={**opts,cid:opt};problems=_diagnose(r,combined,base)
                    if pack['score'](r,combined,problems)<pack['score'](r,opts,rows):
                        print('CRIMP JOIN',step,'work',r.budget.work,'seconds',round(perf_counter()-t0,2),flush=True)
                        pack['write'](f,r,base,combined,problems,a.folder,'shifted WG-block barrel and certified extension');return
                    r._install_choice(held,base);r._use_scene(world)
            finally:r.budget.probe_stop=None
        print('barrel trial',step,'paths',count,'work',r.budget.work,'elapsed',round(perf_counter()-t0,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('input',type=Path);a.add_argument('folder',type=Path);a.add_argument('--work',type=int,default=38000);main(a.parse_args())
