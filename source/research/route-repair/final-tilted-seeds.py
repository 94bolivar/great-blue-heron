from argparse import ArgumentParser
from itertools import count,product
from math import cos,sin,pi
from pathlib import Path
from time import perf_counter
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_clearance import add,cross,scale,shifted,unit
from heron_layout._route_motion import _Wire
from heron_layout._route_plan import _port,_wire_size
from heron_layout.geometry import point
from heron_layout.scene import add_splices

home=Path(__file__).parent
u=runpy.run_path(str(home/'final-join-6d6b.py')); tilt=runpy.run_path(str(home/'wg-outlet-repair.py')); q=u['q']


def path_seeds(r,plan,fixed):
    a=_port(plan.a,r.surplus); tube,R=_wire_size(r.scene.inputs,plan.spec.profile_id.value,plan.id)
    R+=.000001; o=a.point; d=a.axis; up=(0.,0.,1.); west=cross(d,up);
    live=__import__('dataclasses').replace(plan,radius=tube,bend=R,profile=plan.spec.profile_id.value)
    entries=[e for opt in fixed.values() for e in opt.entries]
    def clear(p,end=()):
        if r.hits_solid(live,p,complete=True,terminals=end):return False
        line=_Wire(live.id,live.radius,p)
        return not any(r._pair(line,e) for e in entries)
    for extra in (.002,.35,.75,1.25):
        anchor=shifted(o,d,a.relief+extra); stub=m.Straight(o,anchor)
        if not clear(stub,(plan.a,)):continue
        for phi in (89.,82.,75.,70.,65.,50.,40.,30.,22.5):
            for heading in (230,245,215,255,200,270,285,180,300,155,120,90,60,30,0,330):
                normal=unit(add(scale(up,cos(heading*pi/180)),scale(west,sin(heading*pi/180))))
                piece=m.Arc(shifted(anchor,normal,R),scale(normal,-1.),d,R,phi*pi/180)
                if clear(piece):yield (phi,heading,extra,(stub,piece))


def save_seeds(args):
    holds.require_clear(); t0=perf_counter(); f=q['approved'](); raw=json.loads(args.draft.read_bytes()); defaults=json.loads(q['CHECKPOINT'].read_bytes());
    cfg=m.RouteConfig(args.work,0,0,(6.,5.,4.),16)
    r,base,opts,serial=u['rep']['load_options'](f,{**defaults,**raw},cfg,args.seed)
    moving='wg-output-return'; old=opts[moving]; pinned={k:o for k,o in opts.items() if k in q['WG'] or k=='bat-fuse'}
    past={k:o for k,o in pinned.items() if k!=moving}; sites={o.splice.id:o.splice for o in pinned.values() if o.splice}
    r._install_choice(past,base); world=add_splices(base,sites); r._use_scene(world)
    plan=r.plans['hv-nine']; wins=0; total=0; max_angle=0.0; saved=set()
    for candidate in tilt['tilted'](r,old,r.budget.limit-100):
        total+=1; part=r._option(candidate,next(serial),old.splice,world)
        if part.route in saved:continue
        saved.add(part.route)
        branch={**past,moving:part}
        if bad:=q['physical_routes'](r,base,{k:o for k,o in past.items() if k=='bat-fuse'}, {k:o for k,o in branch.items() if k in q['WG']}):
            r._install_choice(past,base);r._use_scene(world);continue
        r._use_scene(world)
        escape=next(path_seeds(r,plan,branch),None)
        r._install_choice(past,base);r._use_scene(world)
        if not escape:continue
        max_angle=max(max_angle,escape[0]); wins+=1
        routes={**opts,moving:part}; prefix=args.output.with_name(args.output.name+f'-{wins:02d}')
        c={k:o.route for k,o in routes.items()}; h={o.splice.id:o.splice for o in routes.values() if o.splice}
        prefix.with_name(prefix.name+'-draft.json').write_bytes(codec.canonical_bytes({'placement':base.placement,'routes':c,'splices':h,'escape':escape}));
        prefix.with_name(prefix.name+'-proofs.json').write_bytes(codec.canonical_bytes({'proofs':{k:(o.route,o.splice) for k,o in routes.items()}}));
        print('TILTED EXACT SEED',prefix.name,'HV nine continuation angle',escape[:3], 'end',point(escape[-1][-1],1.),'tested',total,'work',r.budget.work,'seconds',round(perf_counter()-t0,2),flush=True)
        if wins>=args.count:break
    print('tilted seeds finished',wins,total,max_angle,'work',r.budget.work,'seconds',round(perf_counter()-t0,2),flush=True)

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('draft',type=Path);a.add_argument('output',type=Path);a.add_argument('--work',type=int,default=12000);a.add_argument('--count',type=int,default=4);a.add_argument('--seed',type=int,default=31);save_seeds(a.parse_args())
