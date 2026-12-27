from argparse import ArgumentParser
from pathlib import Path
from itertools import count
from time import perf_counter
import json,runpy
from heron_layout import _route_guided as g,codec,holds,model as m
from heron_layout._route_lift import _lift
from heron_layout._route_negotiation import _severity

here=Path(__file__).parent
pack=runpy.run_path(str(here/'final-join-6d6b.py'));q=pack['q']

def main(a):
    holds.require_clear(); begin=perf_counter();f=q['approved']();raw=json.loads(a.draft.read_bytes());cfg=m.RouteConfig(a.work,0,a.rounds,(5.6,4.65,3.72,3.),24)
    r,base,options,serial,rows=pack['assess'](f,raw,cfg);r.pinned.update(('bat-fuse',*q['WG'],*a.pins.split(',')));r.bank_seed=r.rng.getrandbits(64)
    wanted=tuple(s for s in a.order.split(',') if s)
    def save(source):
        root=a.folder;root.mkdir(parents=True,exist_ok=True);lock=root/'.writer'
        draft=a.draft.with_name(a.draft.stem+'.ordered-'+str(a.seed)+'.json')
        draft.write_bytes(codec.canonical_bytes({'placement':base.placement,'routes':{k:v.route for k,v in options.items()},'splices':{v.splice.id:v.splice for v in options.values() if v.splice}}))
        try:lock.mkdir()
        except FileExistsError:return
        try:pack['write'](f,r,base,options,rows,root,source)
        finally:lock.rmdir()
    def test(candidate):
        nonlocal options,rows
        if candidate is None:return False
        new=g._diagnose(r,candidate,base)
        if pack['score'](r,candidate,new)>=pack['score'](r,options,rows):return False
        options,rows=candidate,new
        print('ORDERED GAIN',pack['score'](r,options,rows),'remaining',sorted(r.plans.keys()-options.keys()),'work',r.budget.work,'time',round(perf_counter()-begin,2),flush=True)
        save(a.draft.name+f' ordered seed {a.seed}');return True
    for cid in wanted:
        if r.budget.order_work>=r.budget.limit:break
        fixed={k:v for k,v in options.items() if k!=cid}
        hits=[h for c,h in rows if cid in g._members(options,c,h.blocker)]
        if not hits and cid in options:continue
        print('ORDERED start',cid,[(h.blocker,h.upper) for h in hits],flush=True)
        if hits and cid in options and _severity(hits[0])<.8:
            if test(_lift(r,options,base,(cid,),hits[0],serial,fine=True)):continue
        for keep in (fixed,{k:v for k,v in fixed.items() if k in r.pinned or k not in {b for c,h in rows for b in g._members(options,c,h.blocker)}}):
            if r.budget.order_work>=r.budget.limit-200:break
            r._install_choice(keep,base);r.best,r.hits=None,{};bank=[]
            failure=r._grow_bank(cid,bank,serial,a.per_wire,3,field_only=False)
            print('ORDERED bank',cid,len(bank),'fixed',len(keep),'failure',failure,'work',r.budget.work,'time',round(perf_counter()-begin,2),flush=True)
            if any(test({**options,cid:o}) for o in bank):break
    print('ORDERED done',pack['score'](r,options,rows),'elapsed',round(perf_counter()-begin,2),flush=True)

if __name__=='__main__':
    p=ArgumentParser();p.add_argument('draft',type=Path);p.add_argument('folder',type=Path);p.add_argument('--seed',type=int,default=31)
    p.add_argument('--work',type=int,default=45000);p.add_argument('--rounds',type=int,default=10);p.add_argument('--per-wire',type=int,default=4200)
    p.add_argument('--pins',default='hv-nine')
    p.add_argument('--order',default='usb-data,lvd-gnd,hv-nine,leg-data,mast-spk-minus,nano-star-return,lvd-hv,switch-lvd,five-input-protected');main(p.parse_args())
