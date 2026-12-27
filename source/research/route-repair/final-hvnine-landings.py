from argparse import ArgumentParser
from dataclasses import replace
from hashlib import sha256
from itertools import product
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_guided import _diagnose
from heron_layout.router import _Router
from heron_layout.scene import build_scene

h=Path(__file__).parent
u=runpy.run_path(str(h/'final-join-6d6b.py')); q=u['q']
warm=runpy.run_path(str(h/'final-chain-warm.py')); filt=runpy.run_path(str(h/'wg-refine-6d6b.py'))
C='hv-nine'; L=C+'-a'


def hv_options(inputs,p,mode):
    tab=inputs.schedule.landings
    by_stud={s.terminal_id:k for k,s in p.assignments.items() if k!=L and s.slot==0 and tab[k].instance_id=='hv'}
    orig=p.assignments[L]
    for s in tab[L].choices.value:
        if s==orig:continue
        partner=by_stud.get(s.terminal_id)
        if partner is None:
            if mode in ('free','all'):
                yield ((L,s),),()
            continue
        if mode=='free':continue
        for alt in tab[partner].choices.value:
            if alt.terminal_id==orig.terminal_id and alt.slot==orig.slot:
                yield ((L,s),(partner,alt)),(next(k for k,x in inputs.schedule.conductors.items() if partner in (x.a_landing_id,x.b_landing_id)),)


def case(f,old,old_base,old_o,serial,selection,pend,placement,cfg,a):
    t0=perf_counter(); inp=f.inputs; prep={**placement.assignments,**dict(selection)}; p=replace(placement,assignments=prep)
    key=sha256(codec.canonical_bytes(p)).hexdigest()[:12]; screen=filt['_screen'](inp,p,rank=False)
    if screen.rejected:
        print('HV LANDING screen refusal',a.mode,key,selection,screen.issues,flush=True);return
    base=build_scene(inp,p,{}); r=_Router(base,cfg,a.seed); r.loop_shapes.update(old.loop_shapes);r.fanouts.update(old.fanouts)
    try:r.preflight()
    except filt['_Refusal'] as problem:
        print('HV LANDING exact departure refusal',a.mode,key,selection,problem.failure,flush=True);return
    r.fixed=r._fixed_loops();r.bank_seed=r.rng.getrandbits(64);keep={k:o for k,o in old_o.items() if k not in pend};rows=_diagnose(r,keep,base)
    missing=set(r.plans)-set(keep)
    if rows:
        print('HV LANDING changed fixed geometry',key,selection,[(k,w.blocker,w.upper,w.where) for k,w in rows],flush=True);return
    print('HV LANDING eligible',a.mode,key,selection,'pins',len(keep),flush=True)
    orders=((C,*pend),(*pend,C)) if pend else ((C,),)
    for order in orders:
        if r.budget.order_work>=a.work-100:break
        chose=dict(keep)
        for cid in order:
            r._install_choice(chose,base); bank=[]; refusal=r._grow_bank(cid,bank,serial,min(a.per,a.work-r.budget.order_work),2,field_only=False)
            print('HV LANDING candidate',key,order,cid,len(bank),'work',r.budget.work,'s',round(perf_counter()-t0,2),refusal,flush=True)
            if not bank:break
            scores=[]
            for op in bank:
                draft={**chose,cid:op}; rows=_diagnose(r,draft,base)
                if not rows:scores.append((op.splice is not None,op))
            if not scores:break
            chose[cid]=min(scores,key=lambda z:z[0])[1]
            path=h/f'final-hvnine-lan-{key}-{len(chose)}.json'
            path.write_bytes(codec.canonical_bytes({'placement':p,'routes':{c:o.route for c,o in chose.items()},'splices':{o.splice.id:o.splice for o in chose.values() if o.splice}}))
        if len(chose)==len(r.plans):
            u['write'](f,r,base,chose,(),a.folder,'all routes joined by an admitted equivalent HV landing'); return True


def main(a):
    holds.require_clear(); at=perf_counter();f=q['approved']();cfg=m.RouteConfig(a.work,0,0,(5.5,4.6,3.7),24)
    old,b,op,serial,issues=u['assess'](f,json.loads(a.state.read_bytes()),cfg)
    if issues:raise ValueError(('seed is not jointly clean',issues))
    opts=tuple(hv_options(f.inputs,b.placement,a.mode)); print('HV LANDING choices',a.mode,len(opts),flush=True)
    if a.hand:
        names=set(a.hand.split(','));opts=tuple(o for o in opts if o[1] and o[1][0] in names)
    for selection,pend in opts:
        if case(f,old,b,op,serial,selection,pend,b.placement,cfg,a):return
    print('HV LANDING finite sweep ended',a.mode,'elapsed',round(perf_counter()-at,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('state',type=Path);a.add_argument('folder',type=Path);a.add_argument('mode',choices=('free','swap','all'))
    a.add_argument('--hand',default='');a.add_argument('--work',type=int,default=75000);a.add_argument('--per',type=int,default=23000);a.add_argument('--seed',type=int,default=31);main(a.parse_args())
