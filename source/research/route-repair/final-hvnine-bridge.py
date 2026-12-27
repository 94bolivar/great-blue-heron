from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from itertools import islice,product
from math import pi
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import scale,shifted
from heron_layout._route_guided import _diagnose,_members
from heron_layout._route_motion import _Wire
from heron_layout._route_plan import _port,_reversed
from heron_layout._route_search import Port,fillet
from heron_layout.geometry import point,tangent,length
from heron_layout.scene import add_splices
h=Path(__file__).parent;x=runpy.run_path(str(h/'hvnine-exact-join.py'));u=x['u'];q=x['q'];C='hv-nine'

def run(a):
    holds.require_clear(); at=perf_counter(); f=q['approved']();cfg=m.RouteConfig(a.work,0,0,(5.5,4.6,3.72),23)
    C=a.wire
    r,b,o,ser,_=u['assess'](f,json.loads(a.state.read_bytes()),cfg); hold={k:z for k,z in o.items() if k not in a.relax.split(',') and k!=C}; r._install_choice(hold,b);plan=r.plans[C]
    old=json.loads(a.prior.read_bytes()); route=q['decode'](m.Route,old['routes'][C]); site=q['decode'](m.SplicePlacement,old['splices']['splice:'+C]);
    r._use_scene(add_splices(r.scene,{site.id:site})); world=r.scene
    owner=next(plan.terminals[i].ref.instance_id for i,w in enumerate(plan.leads) if w is not None)
    factory=next(i for i,s in enumerate(route.spans) if s.a.instance_id==owner or s.b.instance_id==owner); stock=route.spans[factory]; ext=route.spans[1-factory];endref=next(z for z in (ext.a,ext.b) if z.instance_id==site.id)
    lead=r._splice_plans(plan,stock,site.id); cap=r._static(lead,stock.pieces)
    print('NINE BRIDGE factory proof',cap,'barrel',r._splice_space((z for z in world.solids.values() if z.owner==site.id),C),'elapsed',round(perf_counter()-at,2),flush=True)
    if cap or not r._splice_space((z for z in world.solids.values() if z.owner==site.id),C):return
    rev=ext.a.instance_id==site.id; old_p=tuple(_reversed(p) for p in reversed(ext.pieces)) if rev else ext.pieces
    physical=next(t.ref for t in plan.terminals if t.ref.instance_id!=owner)
    ext=replace(ext,b=physical) if rev else replace(ext,a=physical)
    live,rows,stubs,issues=x['launch_candidates'](r,plan,hold); live=replace(live,b=world.terminals[endref]);
    counts=Counter(); examples={}
    def legal(p,ts=()):
        refusal=r.hits_solid(live,p,complete=True,terminals=ts) or r._wires_near(_Wire(C,live.radius,p),r.wires)
        if refusal:
            counts[refusal.blocker]+=1
            if refusal.blocker not in examples:examples[refusal.blocker]=refusal.where
        return not refusal
    end=_port(live.b,r.surplus); anchors=[(end,None,())]; report=[]
    for i in range(len(old_p)-1,-1,-1):
        p=old_p[i];bad=not legal(p,(live.b,) if i==len(old_p)-1 else ())
        if bad:report.append(i);break
        if not isinstance(p,m.Straight) or length(p)<2.:continue
        d=tangent(p,0.); t=point(p,.35); anchors.append((Port(t,scale(d,-1.),.002),m.Straight(t,p.b_mm),old_p[i+1:]))
    anchors=anchors[:1]+anchors[2::max(1,len(anchors)//8)]+anchors[-2:]; starts=[]
    for run,ps in rows[:3]:
        for az,turn,prefix in ps:
            if az%12 or turn<75.:continue
            for extra in (7.,19.,.05):
                l=prefix[-1]; axis=tangent(l,0.); t=shifted(l.a_mm,axis,extra); last=m.Straight(l.a_mm,t)
                if legal(last):starts.append((az,turn,Port(t,axis,.002),(*prefix[:-1],last)))
    def order(data):
        (az,ang,s0,_),(e0,_,_)=data
        if a.north:
            return (e0.point[1]<90.,e0.point[2]<110.,az not in (0,12,24,348),ang<89.,-e0.point[2],-s0.point[2])
        return (az not in (0,348,12,24,336),ang<89.,sum((r-t)**2 for r,t in zip(s0.point,e0.point)))
    pairs=sorted(product(starts,anchors),key=order); print('NINE BRIDGE starts',len(starts),'anchors',len(anchors),'suffix first refusal',report,'stub',stubs,'bend',issues.most_common(4),flush=True)
    best=u['score'](r,o,());found=0
    checked={}
    def clear(ps):
        return all(checked.setdefault(p,legal(p)) if p not in checked else checked[p] for p in ps)
    def terrace(src,dst):
        if src.axis[2]<.9:
            return
        for ht,lead,street in product((126.,138.,148.,155.,119.,165.,111.,103.,93.),(25.,42.,60.,82.,110.,155.),(None,-117.,-136.,-160.,-83.,-25.,30.)):
            dz=(ht-src.point[2])/src.axis[2]
            if dz<10.:continue
            north=shifted(src.point,src.axis,dz); approach=shifted(dst.point,dst.axis,lead)
            if sum((k-l)**2 for k,l in zip(north,approach))<700.:continue
            high=(approach[0],approach[1],ht)
            mids=(() if street is None else ((street,north[1],ht),(street,approach[1],ht)))
            candidates=[(north,*mids,approach),(north,*mids,high,approach)] if abs(approach[2]-ht)>3. else [(north,*mids,approach)]
            if street is None:
                for y in (-17.,5.,28.,54.,85.):
                    endcap=(north[0],y,ht)
                    bridge=(approach[0],y,ht)
                    slope=(approach[0],(y+approach[1])*.5,approach[2])
                    candidates.extend(((north,endcap,approach),(north,endcap,bridge,approach),(north,endcap,bridge,slope,approach)))
                if dst.point[1]>50. and ht>120.:
                    for west,passes in product((-101.,-81.,-65.,-53.,-28.),(65.,82.,100.,118.)):
                        corner=(west,passes,ht); before=(approach[0]+21.,passes,ht)
                        candidates.extend(((north,corner,approach),(north,corner,before,approach)))
            for site in candidates:
                ps=fillet((src.point,*site,dst.point),src,dst,live.bend,r.turn)
                if ps and (dst is end and clear(ps[:-1]) and legal(ps[-1],(live.b,)) or dst is not end and clear(ps)):
                    yield ps
    for j,((az,angle,src,pref),(dst,neck,tail)) in enumerate(pairs[:a.trials]):
        if r.budget.order_work>=a.work-100:return
        stop=min(a.work,r.budget.order_work+1300);r.graph_end=r.budget.probe_stop=stop;r.best,r.hits=None,{}
        if j%9==0:print('NINE BRIDGE GEOMETRY',j,az,angle,src.point,dst.point,r.best,r.budget.work,round(perf_counter()-at,2),flush=True)
        if a.terrace:
            ps=next(terrace(src,dst),None)
        else:
            for pitch in (4.65,6.2,3.72):
                ps=r._field_connection(live,src,dst,stop,pitch=pitch)
                if ps:break
        if not ps:continue
        ps=(*pref[:-1],m.Straight(pref[-1].a_mm,ps[0].b_mm),*ps[1:]);
        if neck:ps=(*ps[:-1],m.Straight(ps[-1].a_mm,neck.b_mm),*tail)
        if r._static(live,ps):continue
        if rev:ps=tuple(_reversed(p) for p in reversed(ps));
        sh=(replace(ext,pieces=ps),stock) if not factory==0 else (stock,replace(ext,pieces=ps)); c=r._option(replace(route,spans=sh),next(ser),site,world); all_={**o,C:c}; bad=_diagnose(r,all_,b); score=u['score'](r,all_,bad)
        r._install_choice(hold,b);r._use_scene(world)
        if any(not _members(all_,k,w.blocker).intersection(a.relax.split(',')) for k,w in bad):continue
        found+=1
        if found==1 or score<best:
            best=score; print('NINE BRIDGE GAIN',j,best,[(k,w.blocker,w.upper) for k,w in bad],round(perf_counter()-at,2),flush=True)
            a.output.write_bytes(codec.canonical_bytes({'placement':b.placement,'routes':{k:z.route for k,z in all_.items()},'splices':{z.splice.id:z.splice for z in all_.values() if z.splice}}));u['write'](f,r,b,all_,bad,a.folder,'exact HV-nine bridge')
            if not bad or a.first:return
    print('NINE BRIDGE end',found,r.budget.work,round(perf_counter()-at,2),[(k,v,examples[k]) for k,v in counts.most_common(12)], flush=True)

if __name__=='__main__':
    p=ArgumentParser();p.add_argument('state',type=Path);p.add_argument('prior',type=Path);p.add_argument('output',type=Path);p.add_argument('folder',type=Path);p.add_argument('--relax',default='wg-input-return,fan-supply,nine-input-return');p.add_argument('--trials',type=int,default=80);p.add_argument('--work',type=int,default=90000);p.add_argument('--first',action='store_true');p.add_argument('--terrace',action='store_true');p.add_argument('--north',action='store_true')
    p.add_argument('--wire',default=C);run(p.parse_args())
