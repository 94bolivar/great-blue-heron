from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
from os import environ
import json,pickle,runpy

from heron_layout import codec
from heron_layout.geometry import length, point
from heron_layout._engine import pieces_in
from heron_layout._route_clearance import AXES,ZERO,sub,unit
from heron_layout._route_part_fan import _make_choice
from heron_layout._route_plan import _wire_size
from heron_layout.model import Frame,Placement
from heron_layout.scene import build_scene

root=Path(environ['TEMP'])/'routerbuilder-r33'; origin=root.parent/'heron-anneal/r32-joint-solver'
util=runpy.run_path(str(root/'wg-complete.py'))


def export(args):
    inputs=util['approved']().inputs
    placement=codec.decode(Placement,args.placement.read_bytes())
    world=build_scene(inputs,placement,{})
    template=json.loads((origin/f'joint-r33-barrel-{placement.up_side}.json').read_bytes())
    guide=template['guide']; owner=guide['part'].index('wg'); family=next(row for row in guide['partFans'] if row['owner']==owner)
    previous=family['variants'][0]; stubs={guide['byWire'][e['wire']]:e['stub'] for e in previous['launches']}
    wires={cid:j for j,cid in enumerate(guide['byWire'])}
    frame=Frame(ZERO,AXES); variants=[]
    for i,(_,spec) in enumerate(pickle.loads(args.cache.read_bytes())):
        c=_make_choice(spec.rows,world.frames['wg'])
        boxes=[[wires[cid],flag,*box.lo_mm,*box.hi_mm] for flag,group in enumerate((c.swept,c.access)) for cid,box in group]
        launches=[]
        for w in c.launches:
            if w.splice is None:
                site=None
            else:
                a,b=w.near,w.far
                near,far=point(w.prefix[-1],1.),w.out.a_mm
                site=dict(part=w.splice.part_id,near=near,far=far,axis=unit(sub(far,near)),rollAxis=w.splice.basis[1],
                          nearTerminal=(a.terminal_id,a.option_id,a.slot),farTerminal=(b.terminal_id,b.option_id,b.slot))
            def size(profile):
                tube,bend=_wire_size(inputs,profile,w.conductor_id)
                return {'bend':bend,'tube':tube}
            launches.append(dict(wire=wires[w.conductor_id],stub=stubs[w.conductor_id],point=w.end.point,axis=w.end.axis,
                                 relief=w.end.relief,prefix=pieces_in(frame,w.prefix),out=pieces_in(frame,() if w.out is None else (w.out,)),
                                 site=site,stockMm=sum(map(length,w.prefix)),source=size(w.factory_profile),extension=size(w.extension_profile)))
        variants.append(dict(index=i,footprint=(*c.footprint.lo_mm,*c.footprint.hi_mm),boxes=boxes,picks=previous['picks'],
                             branches=previous['branches'],launches=launches))
    family['variants']=variants
    template['nativeWgProposalPrefixProof']={'placement':sha256(args.placement.read_bytes()).hexdigest(),
                                              'fan_cache':sha256(args.cache.read_bytes()).hexdigest()}
    args.output.write_bytes(codec.canonical_bytes(template))
    print('exported WG variants',len(variants),args.output,flush=True)


if __name__=='__main__':
    p=ArgumentParser(); p.add_argument('placement',type=Path); p.add_argument('cache',type=Path); p.add_argument('output',type=Path)
    export(p.parse_args())
