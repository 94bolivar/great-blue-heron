from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from functools import lru_cache
from hashlib import sha256
from itertools import combinations, count, islice, permutations, product
from math import cos, dist, pi, prod, sin
from os import environ
from pathlib import Path
from time import perf_counter
import json
import pickle

from heron_layout import codec, holds, model as m
from heron_layout.catalogue import load_inputs,require_freeze
from heron_layout.geometry import bounds, length, point, tangent
from heron_layout._route_clearance import AXES, add, cross, dot, scale, shifted, sub, unit
from heron_layout._route_isolation import _binding
from heron_layout._route_negotiation import _Congestion, _severity
from heron_layout._route_part_fan import PartChoice, PartLaunch, choices, transformed, _catalogue_banks, _compatible, _incidence
from heron_layout._route_part_paths import _PlacedFan, _admit_member, _departure_trap
from heron_layout._route_plan import _Refusal, _port, _reversed, _wire_size
from heron_layout._route_search import EPS, Port
from heron_layout.router import _Router
from heron_layout.scene import add_splices,build_scene

TMP=Path(environ['TEMP']); HOME=TMP/'routerbuilder-r33'; CHECKPOINT=HOME/'c0-13-round10-input.json'
WG=('hv-wg','wg-block','wg-input-return','wg-output-return')
LVD=('bat-lvd','lvd-gnd','lvd-hv')


def decode(cls,value):
    return codec.decode(cls,codec.canonical_bytes(value))


def approved():
    i=load_inputs(Path('data')); d=codec.approval_payload_sha256(i.schema_version,(i.catalogue_sha256,i.schedule_sha256,i.rules_sha256))
    assert d=='7596d9d3fe8ab91bcb96c021c123ce3630970d5d8cb8653ea25a7dd67736f168',d
    return require_freeze(replace(i,approval=replace(i.approval,frozen=True,payload_sha256=d)))


def setup(i,p,snap,config,seed=31):
    base=build_scene(i,p,{})
    r=_Router(base,config,seed); r.preflight()
    for cid,row in snap['loop_shapes'].items():
        r.loop_shapes[cid]=tuple(decode(m.Arc if v['tag']=='arc' else m.Straight,v) for v in row)
    for cid in r.loop_shapes:
        route=decode(m.Route,snap['routes'][cid]); plan=r.plans[cid]
        ps=route.spans[0].pieces; j=route.loop_witnesses[0].payout_straight_index
        if plan.reverse:
            ps=tuple(_reversed(q) for q in reversed(ps)); j=len(ps)-1-j
        portal,_=r._loop_space(plan,plan.loops[0]); leg=ps[j]
        tail=(m.Straight(portal.centre,leg.b_mm),) if dist(portal.centre,leg.b_mm)>EPS else ()
        r.fanouts[cid]=(*tail,*ps[j+1:])
    r.fixed=r._fixed_loops()
    fixed=decode(m.Route,snap['routes']['bat-fuse']); bound=_binding(r,fixed.conductor_id,fixed,None)
    assert bound is not None
    pinned={fixed.conductor_id:r._option(bound,-1)}
    r._install_choice(pinned,base)
    return r,base,pinned


def physical_routes(r,base,pinned,opts):
    r._install_choice({**pinned,**opts},base)
    if error:=r._finish():
        return (error[0],error[1].blocker,error[1].text())
    for cid,choice in opts.items():
        for area,wire in ((bounds(w.piece),w) for w in choice.entries):
            if conflict:=r._wires_near(wire,r.fixed,area):
                return (cid,conflict.blocker,conflict.text())
        if choice.splice is not None:
            hardware=(v for v in r.scene.solids.values() if v.owner==choice.splice.id)
            r.best,r.hits=None,{}
            if not r._splice_space(hardware,cid):
                return (cid,r.best.blocker,r.best.text())
    return None


def borrow(group,snap):
    for tag in ('c0-6d6b','ca-6d6b','cb-6d6b'):
        root=TMP/'heron-long'/tag/'out'
        if path:=(root/'isolated-paths.json') if (root/'isolated-paths.json').is_file() else None:
            banks,_=json.loads(path.read_bytes())
            for cid in group:
                for route,splice in banks.get(cid,()):
                    yield (cid,route,splice,tag+'-bank')
        path=root/'partial.json'
        if path.is_file():
            routes,splices,*_=json.loads(path.read_bytes())
            for cid in group:
                if cid in routes:
                    yield cid,routes[cid],splices.get('splice:'+cid),tag+'-partial'
    for path in (CHECKPOINT,HOME/'c0-13-input.json',HOME/'c0-13-round10-lift.json'):
        state=snap if path==CHECKPOINT else json.loads(path.read_bytes())
        for cid in group:
            if cid in state['routes']:
                yield cid,state['routes'][cid],state['splices'].get('splice:'+cid),path.stem


def seed(r,base,pinned,group,snap,serial,failures):
    banks={c:[] for c in group}; seen=set()
    for cid,raw,s,source in borrow(group,snap):
        route=decode(m.Route,raw); splice=None if s is None else decode(m.SplicePlacement,s)
        signature=route,splice
        if signature in seen:
            continue
        seen.add(signature)
        if _binding(r,cid,route,splice) is None:
            failures[cid,'wrong-landing']+=1
            continue
        world=add_splices(base,{splice.id:splice}) if splice else base
        o=r._option(route,next(serial),splice,world)
        if hit:=physical_routes(r,base,pinned,{cid:o}):
            failures[hit[:2]]+=1
        else:
            banks[cid].append(o)
    r._install_choice(pinned,base)
    print('seed coverage',{k:len(v) for k,v in banks.items()},'failed',failures.most_common(10),flush=True)
    return banks


def volume(option):
    def v(box, pad=0.):
        return prod(max(0.,min(12.,b+pad)-max(-82.,a-pad)) if i==0 else
                    max(0.,min(-6.,b+pad)-max(-82.,a-pad)) if i==1 else b-a+2.*pad
                    for i,(a,b) in enumerate(zip(box.lo_mm,box.hi_mm)))
    return sum(v(b,w.radius) for b,w in option.rest.entries)+sum(v(b) for b,_ in option.hardware)


def rank(options):
    return (sum(volume(o) for o in options.values()),sum(o.cost for o in options.values()),
            tuple(sorted(o.serial for o in options.values())))


def joint(r,base,pinned,banks,proofs,failures,limit=50):
    prices=_Congestion(r,{})
    pose_hash=sha256(codec.canonical_bytes(base.placement)).hexdigest()
    order=tuple(sorted(banks,key=lambda k:(len(banks[k]),k)))
    chosen={}
    def walk(depth):
        if len(proofs)>=limit:
            return
        if depth==len(order):
            signature=pose_hash,tuple((chosen[k].route,chosen[k].splice) for k in sorted(chosen))
            if signature in proofs:
                return
            if hit:=physical_routes(r,base,pinned,chosen):
                failures[hit[:2]]+=1
                return
            proofs[signature]=base.placement,dict(chosen)
            return
        k=order[depth]
        for o in sorted(banks[k],key=lambda w:(volume(w),w.cost)):
            if all(not prices.overlaps(o,p) for p in chosen.values()):
                chosen[k]=o
                walk(depth+1)
                del chosen[k]
    walk(0)
    r._install_choice(pinned,base)


def borrowed_starts(r,base,owner,group,snap):
    seen=set()
    for cid,raw,source_splice,_ in borrow(group,snap):
        route=decode(m.Route,raw)
        p=r.plans[cid]
        if p.a.ref.instance_id==owner:
            side,lid=0,p.spec.a_landing_id
        elif p.b.ref.instance_id==owner:
            side,lid=1,p.spec.b_landing_id
        else:
            continue
        selection=base.placement.assignments[lid]
        factory=route.spans[0 if side==0 else -1]
        raw_prefix=factory.pieces if side==0 else tuple(_reversed(v) for v in reversed(factory.pieces))
        if source_splice is not None:
            splice=decode(m.SplicePlacement,source_splice)
            extension=route.spans[1 if side==0 else 0]
            other=extension.pieces if side==0 else tuple(_reversed(v) for v in reversed(extension.pieces))
            if not isinstance(other[0],m.Straight):
                continue
            near=factory.b if side==0 else factory.a
            far=extension.a if side==0 else extension.b
            for run in (12.,18.,27.,40.):
                a=other[0]
                if length(a)+EPS<run:
                    continue
                line=m.Straight(a.a_mm,point(a,run/length(a)))
                launch=PartLaunch(cid,lid,selection,side,factory.profile_id,extension.profile_id,raw_prefix,line,
                                  splice,near,far,Port(line.b_mm,tangent(line,0.),.002))
                if launch not in seen:
                    seen.add(launch)
                    yield launch
        else:
            for j,piece in enumerate(raw_prefix):
                if not isinstance(piece,m.Straight) or j>4:
                    continue
                for run in (20.,32.,53.):
                    if length(piece)+EPS<run:
                        continue
                    line=m.Straight(piece.a_mm,point(piece,run/length(piece)))
                    launch=PartLaunch(cid,lid,selection,side,factory.profile_id,factory.profile_id,(*raw_prefix[:j],line),
                                      None,None,None,None,Port(line.b_mm,tangent(line,0.),.002))
                    if launch not in seen:
                        seen.add(launch)
                        yield launch


def vertical_starts(r,base,owner,cid):
    p=r.plans[cid]
    side=0 if p.a.ref.instance_id==owner else 1
    t=p.terminals[side]; landing=(p.spec.a_landing_id,p.spec.b_landing_id)[side]
    lead=p.leads[side]
    if lead is None:
        return
    spec=base.inputs.parts['sealed-crimp-class']
    first,last=spec.terminals
    near,far=first.options[0],last.options[0]
    identifier=f'splice:{cid}'
    n=m.TerminalRef(identifier,first.id,near.id,near.slot); f=m.TerminalRef(identifier,last.id,far.id,far.slot)
    cap=lead.available_mm.value-t.stock_mm-near.on_stock_mm.value-r._lead_allowance(p,t)
    port=_port(t,r.surplus); axis=port.axis
    tail=near.required_straight_mm.value+r.surplus
    free=max(12.,far.required_straight_mm.value+r.surplus)
    radius,bend=_wire_size(base.inputs,lead.profile_id.value,cid)
    bend += 1.e-6
    ext=p.spec.profile_id.value
    proto=r._splice_volumes(spec.id,identifier,cid)
    vertical=AXES[2] if abs(axis[2])<.99 else AXES[1]
    up=unit(sub(vertical,scale(axis,dot(axis,vertical))))
    across=cross(axis,up)
    live=replace(p,a=t,radius=radius,bend=bend,profile=lead.profile_id.value)
    rows=[]; shape=set()
    for tilt,angle,advance in product((0.,3.,-3.,6.,-6.,10.,-10.,16.,-16.,23.,-23.,34.,-34.,48.,-48.),
                                       (90.,82.,72.,60.,45.),(.002,1.5,3.,4.5,6.,8.,10.,13.,16.,20.,24.)):
        d=add(scale(up,cos(tilt*pi/180)),scale(across,sin(tilt*pi/180)))
        phi=angle*pi/180
        heading=d if angle==90. else unit(add(scale(axis,cos(phi)),scale(d,sin(phi))))
        start=shifted(port.point,axis,port.relief+advance)
        stub=m.Straight(port.point,start)
        arc=m.Arc(shifted(start,d,bend),scale(d,-1.),axis,bend,phi)
        if r.hits_solid(live,stub,complete=True,terminals=(t,)) or r.hits_solid(live,arc,complete=True,terminals=()):
            continue
        entry=point(arc,1.)
        side_axis=unit(cross(heading,axis))
        basis=(heading,side_axis,cross(heading,side_axis))
        for run in (0.002,2.,4.,6.,8.,10.,12.,14.,18.,22.,27.,32.,38.,44.):
            n0=tail+run
            if length(stub)+length(arc)+n0>cap:
                break
            tip=shifted(entry,heading,n0); head=shifted(tip,heading,21.)
            if r.hits_solid(live,m.Straight(entry,tip),complete=True,terminals=()):
                break
            signature=tuple(round(x/2.) for x in head),tuple(round(h*5.) for h in heading)
            if signature in shape:
                continue
            splice=m.SplicePlacement(identifier,cid,spec.id,head,basis)
            if not r._splice_space(r._splice_hardware(splice,proto),cid):
                continue
            far_pos=shifted(head,heading,21.)
            out=m.Straight(far_pos,shifted(far_pos,heading,free))
            w=PartLaunch(cid,landing,base.placement.assignments[landing],side,lead.profile_id.value,ext,
                         (stub,arc,m.Straight(entry,tip)),out,splice,n,f,Port(out.b_mm,heading,.002))
            if (row:=_admit_member(r,w,base)) is not None:
                shape.add(signature); rows.append(row)
                if len(rows)>=120:
                    return tuple(rows)
    return tuple(rows)


def fan_variants(r,base,pinned,owner,group,failures,snap,*,live=False,analytic=False):
    frame=base.frames[owner]
    cached={}; variants=[]; singles={cid:{} for cid in group}
    for ordinal,local in enumerate(choices(base.inputs,owner)):
        full=transformed(local,frame)
        rows=[]
        for launch in full.launches:
            if launch.conductor_id not in group:
                continue
            if launch not in cached:
                r.best,r.hits=None,{}
                cached[launch]=_admit_member(r,launch,base)
                if cached[launch] is None:
                    failures[launch.conductor_id,r.best.blocker if r.best else 'stock or assigned terminal']+=1
            if (row:=cached[launch]) is not None:
                rows.append(row)
                singles[launch.conductor_id][launch]=row
        if len(rows)==len(group) and all(_compatible(r,a,b) for j,a in enumerate(rows) for b in rows[:j]):
            choice=full if len(full.launches)==len(group) else replace(full,launches=tuple(q.launch for q in rows))
            variants.append((str(ordinal),_PlacedFan(owner,choice,tuple(rows),r._fan_reach(choice))))
    for launch in borrowed_starts(r,base,owner,group,snap):
        if launch in cached:
            continue
        r.best,r.hits=None,{}
        if (row:=_admit_member(r,launch,base)) is not None:
            singles[launch.conductor_id][launch]=row
        else:
            failures[launch.conductor_id,r.best.blocker if r.best else 'borrowed launch not admitted']+=1
    if live:
        ends={cid:row for cid,row in _incidence(base.inputs,owner).items() if cid in group}
        permissions=dict(r.permissions)
        try:
            for bank in _catalogue_banks(r,base.inputs,owner,ends):
                for row in bank:
                    w=row.launch
                    if w not in singles[w.conductor_id] and (q:=_admit_member(r,w,base)) is not None:
                        singles[w.conductor_id][w]=q
                if bank:
                    print('live starts',bank[0].launch.conductor_id,'geometry',len(bank),
                          'admitted',len(singles[bank[0].launch.conductor_id]),flush=True)
        finally:
            r.permissions=permissions
    if analytic:
        for cid in group:
            bank=vertical_starts(r,base,owner,cid)
            singles[cid].update((w.launch,w) for w in bank)
            print('analytic starts',cid,'admitted',len(bank),flush=True)
    def footprint(rows):
        areas=tuple(b for q in rows for b,_ in (*q.wires,*q.hardware))
        return m.Box(tuple(min(b.lo_mm[k] for b in areas) for k in range(3)),tuple(max(b.hi_mm[k] for b in areas) for k in range(3)))
    rows=tuple(tuple(singles[cid].values()) for cid in group)

    @lru_cache(maxsize=None)
    def pair(a,b):
        u,v=rows[a[0]][a[1]],rows[b[0]][b[1]]
        if not _compatible(r,u,v):
            return False
        if hit:=(_departure_trap(r,u,v) or _departure_trap(r,v,u)):
            failures[hit.blocker,hit.detail]+=1
            return False
        return True

    def combos(remaining):
        if not remaining:
            yield ()
            return
        i=min(remaining,key=lambda k:(len(remaining[k]),k))
        for k in remaining[i]:
            first=i,k
            rest={j:tuple(n for n in options if pair(*sorted((first,(j,n)))))
                  for j,options in remaining.items() if j!=i}
            if all(rest.values()):
                for tails in combos(rest):
                    yield (rows[i][k],*tails)
    seen={tuple(sorted(v.choice.launches,key=lambda q:q.conductor_id)) for _,v in variants}
    use=Counter(w for _,v in variants for w in v.choice.launches)
    members=sorted(range(len(rows)),key=lambda i:(len(rows[i]),i))
    def spread():
        remaining={i:tuple(range(len(bank))) for i,bank in enumerate(rows)}
        for k in range(max(map(len,rows),default=0)):
            for i in members:
                if k>=len(rows[i]) or use[rows[i][k].launch]:
                    continue
                ordered={j: tuple(sorted(options,key=lambda n:(use[rows[j][n].launch],n)))
                         for j,options in remaining.items()}
                ordered[i]=(k,)
                option=next(combos(ordered),None)
                if option is not None:
                    yield option
        yield from combos(remaining)
    for j,parts in enumerate(spread()):
        launches=tuple(sorted((q.launch for q in parts),key=lambda q:q.conductor_id))
        if launches in seen:
            continue
        seen.add(launches); use.update(launches)
        option=PartChoice(launches,(),(),footprint(parts))
        variants.append((f'm{j}',_PlacedFan(owner,option,parts,r._fan_reach(option))))
        if len(variants)>=140:
            break
    ranked=sorted(variants,key=lambda row:(row[1].choice.splice_count, row[1].reach,
                       prod(b-a for a,b in zip(row[1].choice.footprint.lo_mm,row[1].choice.footprint.hi_mm)),row[0]))
    print('fans admitted',owner,'variants',len(ranked),'partial starts',{k:len(v) for k,v in singles.items()},
          'joint distinct',{cid:len({w for _,f in ranked for w in f.choice.launches if w.conductor_id==cid}) for cid in group},
          'top blockers',failures.most_common(10),flush=True)
    return ranked


def continuations(r,base,pinned,fan,group,serial,members,per_wire,failures):
    banks={}; held=dict(pinned)
    r._fan_apply({fan.owner:fan},base)
    for cid in members:
        r.routes={k:o.route for k,o in held.items()}
        r.reindex()
        r.best,r.hits=None,{}
        stop=min(r.budget.limit,r.budget.order_work+per_wire)
        if stop-r.budget.order_work<20:
            break
        r.graph_end=r.budget.probe_stop=stop
        plan=r.plans[cid]
        seen=set(); bank=banks[cid]=[]
        paths=r._fan_continuations(plan,stop,field_only=True)
        try:
            for route,splice,world in paths:
                signature=r._bank_signature(route,splice)
                if signature not in seen:
                    seen.add(signature)
                    option=r._option(route,next(serial),splice,world)
                    bank.append(option)
                    if len(bank)==group:
                        break
        finally:
            paths.close()
            r.budget.probe_stop=None
        if not bank:
            k=r.best.blocker if r.best else 'no complete field route'
            failures[cid,k]+=1
            if group==1:
                break
        if group==1:
            held[cid]=bank[0]
    r._fan_apply({},base); r._install_choice(pinned,base)
    return banks


def pair_table(r,banks):
    price=_Congestion(r,{})
    return {f'{a}/{b}':sum(not price.overlaps(x,y) for x,y in product(banks[a],banks[b]))
            for a,b in combinations(banks,2)}


def free_quartets(r,base,pinned,banks,proofs,failures,serial,args):
    started=perf_counter()
    order=tuple(sorted(banks,key=lambda k:(len(banks[k]),k)))
    if r.budget.order_work>=r.budget.limit:
        return
    r.bank_seed=r.rng.getrandbits(64)
    prices=_Congestion(r,{})
    def grow(cid,held,allowance,target,*,priced=None,fields=True):
        r._install_choice({**pinned,**held},base)
        bank=[]
        if r.budget.order_work+24>=r.budget.limit:
            return bank
        refusal=r._grow_bank(cid,bank,serial,allowance,target,field_only=fields,price=priced)
        if refusal:
            failures[cid,refusal.blocker_ids[0] if refusal.blocker_ids else 'no geometry']+=1
        added=[]
        known={(q.route,q.splice) for q in banks[cid]}
        for q in bank:
            if (q.route,q.splice) not in known:
                known.add((q.route,q.splice))
                banks[cid].append(q)
                added.append(q)
        return added
    def compatible(q,held):
        return all(not prices.overlaps(q,v) for v in held.values())
    def compatible_count(q):
        return sum(compatible(w,{q.id:q}) for c in banks if c!=q.id for w in banks[c])
    print('full seed combinations',pair_table(r,banks),flush=True)
    per=max(480,args.per_wire)
    for cid in order:
        if not banks[cid]:
            grow(cid,{},2*per,3)
    # Price the crowded neighboring tubes, but certify each new route with no
    # assumed clearance from that preference. Keep all starts for hard lifting.
    for turn in range(args.free):
        if len(proofs)>=args.count or r.budget.order_work>=r.budget.limit:
            break
        for cid in order:
            rest={}
            for c in order:
                if c==cid or not banks[c]:
                    continue
                rest[c]=max(banks[c],key=lambda q:(compatible_count(q),-q.cost))
            if not rest:
                continue
            guide=_Congestion(r,rest).guide(cid,30.+20.*turn)
            grow(cid,{},per,2,priced=guide)
        joint(r,base,pinned,banks,proofs,failures,args.count)
        if len(proofs)>=args.count:
            break
        def score(q,held):
            clearance=sum(_severity(h) for other in held.values() for _,h in prices.overlaps(q,other))
            return clearance,volume(q),q.cost
        for walk in islice(permutations(order),args.orders):
            saved={}
            for j,cid in enumerate(walk):
                good=[q for q in banks[cid] if compatible(q,saved)]
                if not good:
                    good=grow(cid,saved,per*(1 if j==len(walk)-1 else 2),2,fields=turn<2)
                if not good:
                    break
                good.sort(key=lambda q:score(q,saved))
                saved[cid]=good[turn%len(good)]
            else:
                joint(r,base,pinned,{c:[q] for c,q in saved.items()},proofs,failures,args.count)
            if r.budget.order_work>=r.budget.limit or len(proofs)>=args.count:
                break
        print('hard free quartet round',turn,'quartets',len(proofs),'bank',{k:len(banks[k]) for k in banks},
              'work',r.budget.work,'seconds',round(perf_counter()-started,1),'blockers',failures.most_common(8),flush=True)
    r._install_choice(pinned,base)


def allowed_choices(base,group):
    i=base.inputs
    used={(i.schedule.landings[lid].instance_id,s.terminal_id,s.slot):lid for lid,s in base.placement.assignments.items()}
    out=[]
    for cid in group:
        c=i.schedule.conductors[cid]
        for lid in (c.a_landing_id,c.b_landing_id):
            landing=i.schedule.landings[lid]
            before=base.placement.assignments[lid]
            available=[s for s in (landing.choices.value or ()) if
                       used.get((landing.instance_id,s.terminal_id,s.slot),lid)==lid]
            if len(available)<2:
                continue
            sorted_choices=sorted(available,key=lambda s:(s!=before,s.terminal_id!=before.terminal_id,
                                                           s.exit_option_id!=before.exit_option_id,s.terminal_id,s.slot,s.exit_option_id))
            out.append((lid,sorted_choices))
    return tuple(out)


def variants_for_assignment(base,group):
    changes=allowed_choices(base,group)
    offset_choices=tuple(tuple(enumerate(options)) for _,options in changes)
    for combo in sorted(product(*offset_choices),key=lambda row:(sum(x!=0 for x,_ in row),sum(x for x,_ in row))):
        if not any(index for index,_ in combo):
            continue
        assignments={**base.placement.assignments,**{lid:choice for (lid,_),(_,choice) in zip(changes,combo)}}
        landings=base.inputs.schedule.landings
        slots=tuple((landings[lid].instance_id,s.terminal_id,s.slot) for lid,s in assignments.items())
        if len(set(slots))==len(slots):
            yield replace(base.placement,assignments=assignments)


def write_proofs(path,ranked,base,failures,seconds):
    rows=[]
    for placement,options in sorted(ranked,key=lambda row:rank(row[1])):
        rows.append({'score':rank(options)[:2],'routes':{k:o.route for k,o in options.items()},
                     'splices':{o.splice.id:o.splice for o in options.values() if o.splice is not None},
                     'placement':placement})
    out={'kind':'native-certified-scoped-quartets','quartets':rows,'failed':[(k,n) for k,n in failures.most_common(25)],'seconds':seconds}
    pending=path.with_suffix('.next'); pending.write_bytes(codec.canonical_bytes(out)); pending.replace(path)


def main(args):
    holds.require_clear()
    at=perf_counter(); snap=json.loads(CHECKPOINT.read_bytes()); frozen=approved(); i=frozen.inputs
    p=decode(m.Placement,snap['placement']) if args.placement is None else codec.decode(m.Placement,args.placement.read_bytes())
    cfg=m.RouteConfig(args.work,0,0,(6.,5.,4.),24)
    r,base,pinned=setup(i,p,snap,cfg,args.seed); serial=count(); failures=Counter(); proofs={}
    group=WG if args.part=='wg' else LVD
    choices=tuple((lid,len(rows)) for lid,rows in allowed_choices(base,group))
    print('free landing choices',choices,flush=True)
    if args.assignments or args.assignment_start:
        placements=tuple(islice(variants_for_assignment(base,group),args.assignment_start,args.assignment_start+args.assignments))
    else:
        placements=(p,)
    for q in placements:
        if q!=p:
            try:
                r,base,pinned=setup(i,q,snap,cfg,args.seed)
            except _Refusal as refusal:
                f=refusal.failure
                failures[f.conductor_id,tuple(f.blocker_ids)]+=1
                print('assignment refused',f,flush=True)
                continue
        banks=seed(r,base,pinned,group,snap,serial,failures)
        joint(r,base,pinned,banks,proofs,failures,args.count)
        if len(proofs):
            write_proofs(args.report,proofs.values(),base,failures,round(perf_counter()-at,2))
        if args.free:
            free_quartets(r,base,pinned,banks,proofs,failures,serial,args)
            if len(proofs):
                write_proofs(args.report,proofs.values(),base,failures,round(perf_counter()-at,2))
            if len(proofs)>=args.count:
                break
        if not args.fans:
            continue
        key=sha256(codec.canonical_bytes(('spread-v3-exit-proof',i.catalogue_sha256,i.rules_sha256,q,args.part,args.live,args.analytic))).hexdigest()[:16]
        cache=HOME/f'wg-scoped-fans-{key}.pickle'
        if cache.is_file():
            variants=pickle.loads(cache.read_bytes())
            print('fans admitted from regeneration cache',len(variants),flush=True)
        else:
            variants=fan_variants(r,base,pinned,args.part,group,failures,snap,live=args.live,analytic=args.analytic)
            pending=cache.with_suffix('.next')
            pending.write_bytes(pickle.dumps(variants))
            pending.replace(cache)
        for ix,(label,fan) in enumerate(islice(variants,args.fan_start,args.fan_start+args.fans)):
            if r.budget.order_work>=r.budget.limit:
                break
            before=len(proofs)
            misses=Counter()
            backs=continuations(r,base,pinned,fan,2,serial,group,args.per_wire,misses)
            failures.update(misses)
            if len(backs)==len(group) and all(backs.values()):
                joint(r,base,pinned,backs,proofs,failures,args.count)
                for order in islice(permutations(sorted(group,key=lambda cid:(len(backs[cid]),cid))),args.orders):
                    if r.budget.order_work>=r.budget.limit or len(proofs)>=args.count:
                        break
                    branch=continuations(r,base,pinned,fan,1,serial,order,args.per_wire,failures)
                    if len(branch)==len(group) and all(branch.values()):
                        joint(r,base,pinned,branch,proofs,failures,args.count)
                if len(proofs)>before:
                    write_proofs(args.report,proofs.values(),base,failures,round(perf_counter()-at,2))
            print('fan',label,'scope',ix,'complete quartets',len(proofs),'work',r.budget.work,'elapsed',round(perf_counter()-at,2),
                  'full continuations',{k:len(v) for k,v in backs.items()},'missing',misses.most_common(),flush=True)
            if len(proofs)>=args.count:
                break
        if len(proofs)>=args.count:
            break
    write_proofs(args.report,proofs.values(),base,failures,round(perf_counter()-at,2))
    print('quartets complete',len(proofs),'time',round(perf_counter()-at,2),flush=True)


if __name__=='__main__':
    ap=ArgumentParser(); ap.add_argument('report',type=Path); ap.add_argument('--part',default='wg',choices=('wg','lvd'))
    ap.add_argument('--work',type=int,default=70000); ap.add_argument('--count',type=int,default=40); ap.add_argument('--seed',type=int,default=31)
    ap.add_argument('--fans',type=int,default=0); ap.add_argument('--fan-start',type=int,default=0)
    ap.add_argument('--per-wire',type=int,default=480); ap.add_argument('--orders',type=int,default=24)
    ap.add_argument('--free',type=int,default=0); ap.add_argument('--live',action='store_true')
    ap.add_argument('--analytic',action='store_true')
    ap.add_argument('--assignments',type=int,default=0); ap.add_argument('--assignment-start',type=int,default=0)
    ap.add_argument('--placement',type=Path)
    main(ap.parse_args())
