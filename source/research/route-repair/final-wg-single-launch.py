from argparse import ArgumentParser
from collections import Counter
from itertools import islice,product
from math import cos,pi,sin
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,cross,scale,shifted,unit
from heron_layout._route_guided import _diagnose
from heron_layout._route_motion import _Wire
from heron_layout._route_part_paths import _PlacedFan,_admit_member
from heron_layout._route_part_fan import PartChoice,PartLaunch,_catalogue_banks,_incidence
from heron_layout._route_plan import _port,_wire_size
from heron_layout._route_search import Port
from heron_layout.geometry import bounds,length,point,tangent

h=Path(__file__).parent
pack=runpy.run_path(str(h/'final-join-6d6b.py'));q=pack['q']

def rising_starts(r,scene,cid):
    plan=r.plans[cid]; side=next(j for j,t in enumerate(plan.terminals) if t.ref.instance_id=='wg'); terminal=plan.terminals[side]
    lead=plan.leads[side]; landing=(plan.spec.a_landing_id,plan.spec.b_landing_id)[side]
    spec=scene.inputs.parts['sealed-crimp-class']; near,far=spec.terminals
    siteid='splice:'+cid; n=m.TerminalRef(siteid,near.id,near.options[0].id,near.options[0].slot)
    f=m.TerminalRef(siteid,far.id,far.options[0].id,far.options[0].slot)
    stock=lead.profile_id.value; ext=plan.spec.profile_id.value; tube,R=_wire_size(scene.inputs,stock,cid); R+=1.e-6
    start=_port(terminal,r.surplus); axis=start.axis; v=(0.,0.,1.); transverse=cross(v,axis); 
    cap=lead.available_mm.value-terminal.stock_mm-near.options[0].on_stock_mm.value-r._lead_allowance(plan,terminal)
    exit=far.options[0].required_straight_mm.value+r.surplus
    fit=near.options[0].required_straight_mm.value+r.surplus
    candidates=[]; seen=set(); active=__import__('dataclasses').replace(plan,a=terminal,radius=tube,bend=R,profile=stock)
    def legal(p,ends=()):
        return not (r.hits_solid(active,p,complete=True,terminals=ends) or r._wires_near(_Wire(cid,tube,p),r.wires))
    for angle,tilt,extra in product((26.,34.,42.,50.,58.,66.,74.,82.),(-65.,-50.,-35.,-20.,-10.,0.,10.,20.,35.,50.,65.),
                                     (.002,2.,4.,6.,10.,14.,18.,25.)):
        theta=angle*pi/180; direction=unit(add(scale(v,cos(tilt*pi/180)),scale(transverse,sin(tilt*pi/180))))
        root=shifted(start.point,axis,start.relief+extra); stub=m.Straight(start.point,root)
        if not legal(stub,(terminal,)):continue
        first=m.Arc(shifted(root,direction,R),scale(direction,-1.),axis,R,theta)
        if not legal(first):continue
        end=point(first,1.); h0=tangent(first,1.); reverse=add(scale(direction,-cos(theta)),scale(axis,sin(theta)))
        for cross_run in (0.,2.,6.,10.,16.,23.):
            src=shifted(end,h0,cross_run); cross0=m.Straight(end,src) if cross_run else None
            if cross0 and not legal(cross0):break
            second=m.Arc(shifted(src,reverse,R),scale(reverse,-1.),h0,R,theta)
            if not legal(second):continue
            tip=point(second,1.)
            for run in (fit+.002,fit+3.,fit+8.,fit+14.):
                if length(stub)+2*length(first)+cross_run+run>cap:break
                finish=shifted(tip,axis,run); tail=m.Straight(tip,finish)
                if not legal(tail):break
                centre=shifted(finish,axis,21.); key=tuple(round(w/2.) for w in centre)
                if key in seen:continue
                site=m.SplicePlacement(siteid,cid,spec.id,centre,(axis,transverse,v))
                near_exit=shifted(centre,axis,21.); out=m.Straight(near_exit,shifted(near_exit,axis,exit+.002))
                prefix=(stub,first,cross0,second,tail) if cross0 else (stub,first,second,tail)
                start_2=Port(out.b_mm,axis,.002)
                w=PartLaunch(cid,landing,scene.placement.assignments[landing],side,stock,ext,prefix,out,site,n,f,start_2)
                if candidate:=_admit_member(r,w,scene):
                    candidates.append(candidate);seen.add(key)
                    if len(candidates)>=64:return tuple(candidates)
    return tuple(candidates)


def two_plane_starts(r,scene,cid):
    plan=r.plans[cid]
    side=next(j for j,t in enumerate(plan.terminals) if t.ref.instance_id=='wg')
    t=plan.terminals[side]; factory=plan.leads[side]; landing=(plan.spec.a_landing_id,plan.spec.b_landing_id)[side]
    spec=scene.inputs.parts['sealed-crimp-class']; a,b=spec.terminals; sa,sb=a.options[0],b.options[0]; name='splice:'+cid
    near=m.TerminalRef(name,a.id,sa.id,sa.slot); far=m.TerminalRef(name,b.id,sb.id,sb.slot)
    stock=factory.profile_id.value; ext=plan.spec.profile_id.value; tube,R=_wire_size(scene.inputs,stock,cid); R+=1.e-6
    cap=factory.available_mm.value-t.stock_mm-sa.on_stock_mm.value-r._lead_allowance(plan,t)
    z=(0.,0.,1.); at=_port(t,r.surplus); d=at.axis; y=cross(z,d)
    terminal=__import__('dataclasses').replace(plan,a=t,radius=tube,bend=R,profile=stock)
    relief=sa.required_straight_mm.value+r.surplus; exit=sb.required_straight_mm.value+r.surplus
    result=[]; seen=set(); lost=Counter()
    def block(p,terms=()):
        return r.hits_solid(terminal,p,complete=True,terminals=terms) or r._wires_near(_Wire(cid,tube,p),r.wires)
    for advance,swing,direction in product((4.,8.,12.,16.,20.,24.,28.,32.,.002,2.,6.,10.,14.,18.),
                                           (30.,45.,60.,75.,90.,20.),(y,scale(y,-1.))):
        start=shifted(at.point,d,at.relief+advance); nose=m.Straight(at.point,start)
        if b0:=block(nose,(t,)):
            lost[b0.blocker]+=1;continue
        turn=m.Arc(shifted(start,direction,R),scale(direction,-1.),d,R,swing*pi/180.)
        if b0:=block(turn):
            lost[b0.blocker]+=1;continue
        tip=point(turn,1.);tangent0=tangent(turn,1.);
        for forward,extra,roll in product((18.,30.,42.,54.,66.,79.,90.),(.002,2.,5.,9.,14.),(0.,-15.,15.,-30.,30.)):
            phi=forward*pi/180.;rn=roll*pi/180.; normal=unit(add(scale(z,cos(rn)),scale(cross(tangent0,z),sin(rn))))
            src=shifted(tip,tangent0,extra);mid=m.Straight(tip,src);bend=m.Arc(shifted(src,normal,R),scale(normal,-1.),tangent0,R,phi)
            if length(nose)+length(turn)+extra+length(bend)+relief>cap:continue
            if b0:=block(mid) or block(bend):
                lost[b0.blocker]+=1;continue
            next_tip=point(bend,1.); axis=tangent(bend,1.);side_axis=unit(cross(axis,tangent0));
            for run in (relief+.002,relief+3.,relief+7.,relief+12.):
                if length(nose)+length(turn)+extra+length(bend)+run>cap:break
                station=shifted(next_tip,axis,run); last=m.Straight(next_tip,station)
                if b0:=block(last):
                    lost[b0.blocker]+=1;break
                centre=shifted(station,axis,21.); k=tuple(round(v/3.) for v in centre),tuple(round(v*5.) for v in axis)
                if k in seen:continue
                site=m.SplicePlacement(name,cid,spec.id,centre,(axis,side_axis,cross(axis,side_axis)))
                start_ext=shifted(centre,axis,21.);out=m.Straight(start_ext,shifted(start_ext,axis,exit+.002))
                p=PartLaunch(cid,landing,scene.placement.assignments[landing],side,stock,ext,(nose,turn,mid,bend,last),out,site,near,far,Port(out.b_mm,axis,.002))
                candidate=_admit_member(r,p,scene)
                if candidate:
                    seen.add(k);result.append(candidate)
                    if len(result)>=80:
                        print('two-plane prefix blockers',cid,lost.most_common(6),flush=True)
                        return tuple(result)
                elif r.best:
                    lost[r.best.blocker]+=1
    print('two-plane prefix blockers',cid,lost.most_common(8),flush=True)
    return tuple(result)


def main(a):
    holds.require_clear();at=perf_counter(); f=q['approved']();raw=json.loads(a.source.read_bytes());r,base,opts,serial,rows=pack['assess'](f,raw,m.RouteConfig(a.work,0,0,(5.5,4.6,3.7),24)); cid=a.wire
    owner=a.owner
    free={x for x in a.relax.split(',') if x and x in opts}; held={k:o for k,o in opts.items() if k!=cid and k not in free}
    r._install_choice(held,base); start=r.scene
    def blocker(candidate):
        for area,w in candidate.wires:
            if x:=r._wires_near(w,r.wires,area):return x.blocker
        return None
    def badness(candidate):
        answers=[]
        for k in sorted(free):
            for area,w in candidate.wires:
                for b in opts[k].entries:
                    if x:=r._pair(w,b,area):answers.append((k,x.upper if x.upper is not None else -.001))
        return (sum(k==a.prefer for k,_ in answers),len({k for k,_ in answers}),sum(-x for _,x in answers))
    coins=[]; reasons=Counter()
    if a.catalogue:
        saved=dict(r.permissions)
        orders=_incidence(f.inputs,owner)
        try: starts=tuple(x for group in _catalogue_banks(r,f.inputs,owner,{cid:orders[cid]}) for x in group)
        finally:r.permissions=saved
    elif a.two_plane:starts=two_plane_starts(r,start,cid)
    else:starts=rising_starts(r,start,cid) if a.s_rise else q['vertical_starts'](r,start,owner,cid)
    for q0 in starts:
        after=blocker(q0)
        if after:reasons[after]+=1;continue
        coins.append((badness(q0),length(q0.launch.out) if q0.launch.out is not None else 0.,q0))
    ordinal=Counter()
    ranked=[]
    for cost,length0,entry in coins:
        key=entry.launch.prefix[:2]
        ranked.append((ordinal[key],cost,length0,entry))
        ordinal[key]+=1
    coins=[(cost,length0,entry) for round_,cost,length0,entry in sorted(ranked,key=lambda x:(x[1],x[0],x[2]))]
    print('NEW LAUNCHES',cid,len(starts),'fully clear prefixes',len(coins),'disturbed',reasons,'leading',[(x[0],x[2].launch.end.point) for x in coins[:8]],'seconds',round(perf_counter()-at,2),flush=True)
    best=pack['score'](r,opts,rows)
    for j,(estimated,ll,candidate) in enumerate(coins[:a.count]):
        if r.budget.order_work>=r.budget.limit-100:break
        w=candidate.launch; choose=PartChoice((w,),(),(),bounds(w.out or w.prefix[-1])); fan=_PlacedFan(owner,choose,(candidate,),r._fan_reach(choose))
        r._install_choice(held,base);r._fan_apply({owner:fan},r.scene)
        r.best,r.hits=None,{};stop=min(r.budget.limit,r.budget.order_work+a.per_wire);r.graph_end=r.budget.probe_stop=stop
        paths=r._fan_continuations(r.plans[cid],stop,field_only=False)
        try:
            for wire,site,world in islice(paths,4):
                o=r._option(wire,next(serial),site,world); hard={**held,cid:o};clr=_diagnose(r,hard,base)
                if any(cid in pack['guided']._members(hard,k,h.blocker) for k,h in clr):
                    r._install_choice(held,base);r._fan_apply({owner:fan},r.scene);continue
                full={**opts,cid:o}; hits=_diagnose(r,full,base); score=pack['score'](r,full,hits)
                if score<best or a.prefer and not any(a.prefer in pack['guided']._members(full,k,h.blocker) for k,h in hits):
                    best=score; print('NEW LAUNCH GAIN',cid,j,score,'elapsed',round(perf_counter()-at,2),flush=True)
                    pack['write'](f,r,base,full,hits,a.folder,f'exact replacement {cid} stem and complete span')
                    out=h/f'final-complete-new-{cid}-{j:03d}.json';out.write_bytes(codec.canonical_bytes({'placement':base.placement,'routes':{k:v.route for k,v in full.items()},'splices':{v.splice.id:v.splice for v in full.values() if v.splice}}))
                    if cid not in opts and not hits and a.first:return
                r._install_choice(held,base);r._fan_apply({owner:fan},r.scene)
        finally:paths.close();r.budget.probe_stop=None
        print('NEW LAUNCH trial',cid,j,estimated,'work',r.budget.work,'elapsed',round(perf_counter()-at,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('source',type=Path);a.add_argument('folder',type=Path);a.add_argument('wire');a.add_argument('--work',type=int,default=42000)
    a.add_argument('--relax',default='lvd-gnd,lvd-hv,switch-lvd');a.add_argument('--count',type=int,default=20);a.add_argument('--per-wire',type=int,default=2500)
    a.add_argument('--prefer',default='');a.add_argument('--s-rise',action='store_true');a.add_argument('--catalogue',action='store_true')
    a.add_argument('--first',action='store_true');a.add_argument('--two-plane',action='store_true');a.add_argument('--owner',default='wg');main(a.parse_args())
