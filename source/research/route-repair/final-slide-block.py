from argparse import ArgumentParser
from pathlib import Path
import json,runpy
from heron_layout import codec,holds,model as m
from heron_layout._route_lift import _slide_barrel
from heron_layout._route_guided import _diagnose

root=Path(__file__).parent
p=runpy.run_path(str(root/'final-join-6d6b.py')); q=p['q']

def main(a):
    holds.require_clear();f=q['approved']();raw=json.loads(a.input.read_bytes());r,base,opts,serial,rows=p['assess'](f,raw,m.RouteConfig(26000,0,0,(6.,5.,4.),6)); cid='wg-block'
    old=opts[cid]; hit=next((h for k,h in rows if k==cid and h.blocker=='leg-data'),None)
    if hit is None:print('No targeted crimp witness');return
    r._install_choice({k:x for k,x in opts.items() if k!=cid},base)
    r._use_scene(q['add_splices'](r.scene,{old.splice.id:old.splice}))
    accepted=[]
    for route,site,world in _slide_barrel(r,r.plans[cid],old,base,hit):
        option=r._option(route,next(serial),site,world)
        new={**opts,cid:option}; problems=_diagnose(r,new,base); score=p['score'](r,new,problems)
        accepted.append((score,new,problems,site));
        r._install_choice({k:x for k,x in opts.items() if k!=cid},base)
        r._use_scene(q['add_splices'](r.scene,{old.splice.id:old.splice}))
    if not accepted:print('No clear axial barrel adjustment');return
    score,new,problems,site=min(accepted,key=lambda v:v[0]);print('Best barrel move',old.splice.origin_mm,site.origin_mm,score,flush=True)
    if score<p['score'](r,opts,rows):p['write'](f,r,base,new,problems,a.folder,'minimally shifted WG-block barrel')

if __name__=='__main__':
    a=ArgumentParser();a.add_argument('input',type=Path);a.add_argument('folder',type=Path);main(a.parse_args())
