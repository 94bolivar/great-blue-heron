from argparse import ArgumentParser
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_guided import _diagnose

h=Path(__file__).parent
p=runpy.run_path(str(h/'final-join-6d6b.py'));q=p['q']; geometry=runpy.run_path(str(h/'wg-outlet-repair.py'))

def main(a):
    holds.require_clear();t0=perf_counter();f=q['approved']();raw=json.loads(a.input.read_bytes());r,base,opts,serial,issues=p['assess'](f,raw,m.RouteConfig(a.work,0,0,(5.5,4.6,3.7),12));
    for cid in a.order.split(','):
        if r.budget.order_work>=r.budget.limit-60:break
        selected=list(geometry['tilted'].__defaults__[1]); selected+=list(sum(((float(x),-float(x)) for x in (7,9,12,16,22,30,45)),()))
        old=opts[cid]; movable={k:o for k,o in opts.items() if k!=cid}
        r._install_choice(movable,base); scene=r.scene
        until=min(r.budget.limit-20,r.budget.order_work+a.per_wire)
        passed=0;gain=False
        for route in geometry['tilted'](r,old,until,owner='lvd',angles=selected):
            passed+=1; opt=r._option(route,next(serial),old.splice,scene); new={**opts,cid:opt}; rows=_diagnose(r,new,base)
            if p['score'](r,new,rows)<p['score'](r,opts,issues):
                opts,issues=new,rows;print('LVD TILT GAIN',cid,p['score'](r,opts,issues),'passed',passed,'elapsed',round(perf_counter()-t0,2),flush=True)
                p['write'](f,r,base,opts,issues,a.folder,f'certified local LVD first-bend tilt of {cid}')
                gain=True;break
            r._install_choice(movable,base)
        if not gain:print('LVD TILT refused',cid,'admitted variants',passed,'work',r.budget.work,'elapsed',round(perf_counter()-t0,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('input',type=Path);a.add_argument('folder',type=Path);a.add_argument('--work',type=int,default=24000)
    a.add_argument('--per-wire',type=int,default=10000);a.add_argument('--order',default='switch-lvd,lvd-hv');main(a.parse_args())
