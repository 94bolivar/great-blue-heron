from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from itertools import count
from math import dist
from pathlib import Path
from time import perf_counter
import json
import runpy

from heron_layout import _route_guided as guided, codec, holds, model as m
from heron_layout.geometry import point,tangent
from heron_layout._route_clearance import dot,scale,sub
from heron_layout._route_isolation import _binding
from heron_layout._route_plan import _loop_interval,_reversed
from heron_layout._route_negotiation import _severity
from heron_layout.router import _Router
from heron_layout.scene import add_splices


here=Path(__file__).parent
bank_util=runpy.run_path(str(here/'wg-complete.py'))
repair_util=runpy.run_path(str(here/'repair-candidate.py'))


class PinnedCampaign(_Router):
    def _seed_fans(self,base,order,serial,share):
        return {}

    def _initial_banks(self,order,serial,share):
        out={}; misses={}
        for cid in order:
            if cid not in self.prior:
                out[cid]=[]
                if result:=self._grow_bank(cid,out[cid],serial,share,1):
                    misses[cid]=result
                print('pinned cold',cid,len(out[cid]),'work',self.budget.work,
                      'cause',misses[cid] if cid in misses else None,flush=True)
            else:
                old=self.prior[cid]
                world=add_splices(self.bare,{old.splice.id:old.splice}) if old.splice else None
                out[cid]=[self._option(old.route,next(serial),old.splice,world)]
        return out,misses

    def _nonoverlap(self,chosen,edges,locked):
        score=(len(edges),sum(map(len,edges.values())),sum(_severity(h) for hits in edges.values() for _,h in hits))
        if self.best_state is None or score<self.best_state[0]:
            self.best_state=score,dict(chosen)
        print('pinned round',len(self.rounds),score,'coverage',len(chosen),
              'work',self.budget.work,'seconds',round(perf_counter()-self.at,2),flush=True)
        return super()._nonoverlap(chosen,edges,locked)


def axial_retarget(r,route):
    """Keep the proof's bends and barrel while adapting translated axial ends."""
    p=r.plans[route.conductor_id]
    a,b=p.terminals[::-1] if p.reverse else p.terminals
    spans=list(route.spans)
    for side,new in ((0,a),(1,b)):
        j=0 if side==0 else len(spans)-1
        ps=list(spans[j].pieces); k=0 if side==0 else len(ps)-1
        piece=ps[k]
        if not isinstance(piece,m.Straight):return None
        h=tangent(piece,0.); axis=h if side==0 else scale(h,-1.)
        old=piece.a_mm if side==0 else piece.b_mm
        d=sub(new.point_mm,old)
        if dist(new.outward_axis,axis)>1.e-8 or dist(d,scale(h,dot(d,h)))>1.e-8:return None
        ps[k]=m.Straight(new.point_mm,piece.b_mm) if side==0 else m.Straight(piece.a_mm,new.point_mm)
        if dot(sub(ps[k].b_mm,ps[k].a_mm),h)+1.e-8<new.required_straight_mm+r.surplus:return None
        spans[j]=replace(spans[j],pieces=tuple(ps),**({'a':new.ref} if side==0 else {'b':new.ref}))
    adjusted=replace(route,spans=tuple(spans))
    if adjusted.splice_ids:
        return adjusted
    stored=spans[0].pieces
    travel=tuple(_reversed(piece) for piece in reversed(stored)) if p.reverse else stored
    lanes,error=r._bundle_intervals(p,travel)
    if error or r._static(p,travel):return None
    normative=r._oriented_result(p,travel,(),lanes)
    loops=[]
    for witness in route.loop_witnesses:
        spec=next(x for x in p.loops if x.id==witness.loop.id)
        reserve=r._loop_space(p,spec)[1]
        interval=_loop_interval(stored,witness.translating_piece_indices,reserve)
        if interval is None:return None
        loops.append(replace(witness,loop=replace(witness.loop,s0_mm=interval[0],s1_mm=interval[1])))
    candidate=replace(adjusted,bundle_intervals=normative.bundle_intervals,loop_witnesses=tuple(loops))
    return candidate if r._loop_measure(p,candidate) is None else None


def endpoints_match(r,route):
    plan=r.plans[route.conductor_id]
    a,b=plan.terminals[::-1] if plan.reverse else plan.terminals
    first,last=route.spans[0],route.spans[-1]
    return (first.a==a.ref and last.b==b.ref and dist(point(first.pieces[0],0.),a.point_mm)<1.e-8
            and dist(point(last.pieces[-1],1.),b.point_mm)<1.e-8)


def run(args):
    holds.require_clear()
    at=perf_counter()
    frozen=bank_util['approved']()
    incumbent=json.loads((here/'c0-13-round10-lift.json').read_bytes())
    bank=json.loads(args.bank.read_bytes())['quartets']
    assert bank,'no completed quartets to pin'
    cfg=m.RouteConfig(args.work,0,args.rounds,(6.,5.,4.),24)
    trials=[]
    for j,item in enumerate(bank[:args.compare]):
        quartet=set(item['routes'])
        if len(quartet)!=4:
            raise m.SchemaError('expected complete WG quartets')
        placement=bank_util['decode'](m.Placement,item['placement'])
        points,_,_=bank_util['setup'](frozen.inputs,placement,incumbent,cfg)
        kept={}
        moved=[]
        for cid,raw in incumbent['routes'].items():
            if cid in quartet:
                continue
            old=bank_util['decode'](m.Route,raw)
            if endpoints_match(points,old):
                kept[cid]=raw
            elif (new:=axial_retarget(points,old)) is not None:
                moved.append(cid)
                kept[cid]=json.loads(codec.canonical_bytes(new))
        raw={**incumbent,'placement':item['placement'],'routes':{**kept,**item['routes']},
             'splices':{**{k:v for k,v in incumbent['splices'].items() if v['conductor_id'] in kept},**item['splices']}}
        r,base,options,serial=repair_util['load_options'](frozen,raw,cfg,31)
        r.pinned.update(quartet|{'bat-fuse'})
        rows=guided._diagnose(r,options,base)
        score=len(r.plans)-len(options),*guided._score(options,rows)
        print('pinned seed',j,score,'axially retargeted',moved,'needs rebound',sorted(r.plans.keys()-options.keys()),flush=True)
        trials.append((score,j,r,base,options,serial))
    results=[]
    best_rest=None
    for _ in range(min(args.try_count,len(trials))):
        if best_rest is None:
            pick=min(trials,key=lambda x:(x[0],x[1]))
            options=pick[4]
        else:
            candidates=[]
            for item in trials:
                _,j,r,base,entries,_=item
                compatible={cid:o for cid,o in best_rest.items() if endpoints_match(r,o.route)}
                combined={**entries,**compatible}
                problems=guided._diagnose(r,combined,base)
                candidates.append(((len(r.plans)-len(combined),*guided._score(combined,problems)),j,item,combined))
            score,_,pick,options=min(candidates,key=lambda x:x[:2])
            print('switch scope to quartet',pick[1],'with same 39 retained routes','residual',score,flush=True)
        trials.remove(pick)
        _,j,r,base,_,serial=pick
        trial=PinnedCampaign(base,cfg,31)
        trial.preflight()
        trial.pinned.update(r.pinned)
        trial.loop_shapes.update(r.loop_shapes)
        trial.fanouts.update(r.fanouts)
        trial.fixed=trial._fixed_loops()
        trial.at=perf_counter(); trial.best_state=None; trial.prior=options; trial.bare=base
        trial._install_choice({k:q for k,q in options.items() if k in trial.pinned},base)
        order=tuple(sorted(trial.plans,key=lambda k:(k not in trial.pinned,-trial.plans[k].radius,k)))
        route=trial._negotiate(order)
        if route.failure is None:
            print('pinned negotiation independently clear',j,flush=True)
        picked=trial.best_state[1] if trial.best_state is not None else options
        best_rest={cid:o for cid,o in picked.items() if cid not in trial.pinned or cid=='bat-fuse'}
        if not set(picked)==set(trial.plans):
            print('still missing after pinned negotiations',sorted(trial.plans.keys()-picked.keys()),route.failure,flush=True)
            results.append((j,base.placement,route,(),()))
            continue
        remaining=max(8000,args.work-trial.budget.work)
        native=_Router(base,replace(cfg,max_expansions=remaining,max_ripups=args.lift_rounds),31)
        native.preflight(); native.pinned.update(trial.pinned); native.loop_shapes.update(trial.loop_shapes); native.fanouts.update(trial.fanouts)
        native.fixed=native._fixed_loops()
        fixed_serial=count(max(o.serial for o in picked.values())+1)
        args.output.with_suffix('.draft.json').write_bytes(codec.canonical_bytes({
            'placement':base.placement,'routes':{k:o.route for k,o in picked.items()},
            'splices':{o.splice.id:o.splice for o in picked.values() if o.splice}}))
        lift=guided._certify_options(native,base,picked,fixed_serial)
        print('pinned+lift',j,'failure',lift.result.failure,'repairs',lift.repairs,'witnesses',len(lift.violations),flush=True)
        results.append((j,lift.placement,lift.result,lift.violations,lift.repairs))
        if lift.result.failure is None:
            break
    args.output.write_bytes(codec.canonical_bytes({'results':results,'seconds':round(perf_counter()-at,2)}))


if __name__=='__main__':
    cli=ArgumentParser(); cli.add_argument('bank',type=Path); cli.add_argument('output',type=Path)
    cli.add_argument('--compare',type=int,default=8); cli.add_argument('--try-count',type=int,default=2)
    cli.add_argument('--work',type=int,default=50000); cli.add_argument('--rounds',type=int,default=10)
    cli.add_argument('--lift-rounds',type=int,default=8)
    run(cli.parse_args())
