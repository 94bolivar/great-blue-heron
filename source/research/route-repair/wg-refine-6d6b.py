from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from hashlib import sha256
from itertools import combinations, count, islice, permutations, product
from math import ceil, hypot, sqrt
from pathlib import Path
from time import perf_counter
import json,pickle,runpy

from heron_layout import codec,holds,model as m
from heron_layout.geometry import bounds,length,point,transform
from heron_layout._route_clearance import box_far,dot,scale,shifted,solid_contact,sub,unit
from heron_layout._route_part_fan import _make_choice,transformed
from heron_layout._route_part_paths import _PlacedFan,_admit_member,_departure_trap
from heron_layout._route_plan import _Refusal,_axis,_port,_wire_size
from heron_layout._search_screen import _screen

root=Path(__file__).parent
q=runpy.run_path(str(root/'wg-complete.py'))
parts=('hv','branch-block','lvd','wg')


def offsets():
    for mm in range(2,13,2):
        for du,dv in ((mm,0),(-mm,0),(0,mm),(0,-mm)):
            for k in parts:
                yield k,du,dv


def moved(p,moves):
    poses=dict(p.poses)
    for part,du,dv in moves:
        members=(part,'fan') if part=='wg' and p.poses['fan'].mount_id==p.poses['wg'].mount_id else (part,)
        for owner in members:
            prev=poses[owner]; poses[owner]=replace(prev,u_mm=prev.u_mm+du,v_mm=prev.v_mm+dv)
    return replace(p,poses=poses)


def fine_moves(mode,tandem):
    u=tuple(i/4 for i in range(-12,13))
    v=tuple(i/4 for i in range(-4,8))
    target=.081 if mode=='v-first' else 1.225
    dv_gain=.372 if mode=='v-first' else .242
    def rank(moves):
        shift=next((a,b) for k,a,b in moves if k=='hv')
        du,dv=shift
        failed=max(0.,target-.926*du-dv_gain*dv)
        other=sum(abs(a)+abs(b) for k,a,b in moves if k!='hv')
        # A v-only nudge preserves the inline five-input pigtail alignment.
        return (failed>0.,other,abs(du)>0. if mode=='v-first' else abs(dv)>0.,
                abs(du)+abs(dv),failed,moves)
    singles=[(('hv',a,b),) for a,b in product(u,v) if a!=0. or b!=0.]
    pairs=[]
    if tandem:
        shifts=tuple(i/4 for i in range(1,9))
        for du,dv in ((0.,.25),(0.,.5),(0.,.75),(0.,1.),(0.,1.25),(0.,1.5),(0.,1.75),
                      (.25,0.),(.5,0.),(1.,0.),(1.5,0.),(1.75,0.),(2.,0.),(2.25,0.),(2.5,0.),(3.,0.)):
            for t in shifts:
                for part,a,b in (('branch-block',0.,t),('lvd',0.,-t),('branch-block',t,0.),('lvd',-t,0.)):
                    pairs.append((('hv',du,dv),(part,a,b)))
            for x,y in ((.25,0.),(-.25,0.),(0.,.25),(0.,-.25),(.5,0.),(-.5,0.),(0.,.5),(0.,-.5)):
                pairs.append((('hv',du,dv),('wg',x,y)))
    return sorted(singles,key=rank),sorted(pairs,key=rank)


def hv_sets(inp,p,base,r):
    landings=tuple(sorted(k for k,l in inp.schedule.landings.items() if l.instance_id=='hv'))
    plate=base.frames['hv']; dock=inp.parts[inp.schedule.instances['hv'].part_id.value]
    docs={(t.id,b.id,b.slot):b for t in dock.terminals for b in t.options}
    neighbours=tuple((bounds(s),s) for s in base.solids.values() if s.owner!='hv' and s.kind=='body')
    owner={l:c for c in inp.schedule.conductors.values() for l in (c.a_landing_id,c.b_landing_id)}
    eligible={}; cut=[]
    for lid in landings:
        available=[]
        for sel in inp.schedule.landings[lid].choices.value or ():
            c=owner.get(lid)
            if c is not None:
                plan=r.plans[c.id]; profiles={c.profile_id.value}|{v.profile_id.value for v in plan.leads if v is not None}
                low=min(_wire_size(inp,k,c.id)[0] for k in profiles)
                opt=docs[sel.terminal_id,sel.exit_option_id,sel.slot]
                at=transform(plate,opt.wire_exit_mm.value)
                pdir=_axis(plate,opt.outward_axis.value)
                stub=m.Straight(at,shifted(at,pdir,opt.required_straight_mm.value+r.surplus))
                area=bounds(stub)
                for box,solid in neighbours:
                    if not box_far(area,box,low) and (hit:=solid_contact(stub,low,solid)) and hit[1] is not None and hit[1]<-1.e-6:
                        cut.append((lid,sel,solid.key,hit[0],hit[1]));break
                else:
                    available.append(sel)
                    continue
                continue
            available.append(sel)
        eligible[lid]=tuple(available)
    print('HV option necessary-proof cuts',len(cut),'retained',{k:len(v) for k,v in eligible.items()},'blocks',
          Counter((k,body) for k,_,body,_,_ in cut),flush=True)
    options=[]; old=tuple(p.assignments[k] for k in landings)
    for values in product(*(eligible[k] for k in landings)):
        if values==old or len({(x.terminal_id,x.slot) for x in values})<len(values):
            continue
        if values[landings.index('hv-wg-a')]==p.assignments['hv-wg-a']:
            continue
        delta=tuple((k,v) for k,v,s in zip(landings,values,old) if v!=s)
        options.append((delta,replace(p,assignments={**p.assignments,**dict(delta)})))
    options.sort(key=lambda a:(len(a[0]),tuple((k,s.terminal_id,s.exit_option_id,s.slot) for k,s in a[0])))
    print('HV legally unique assignments changing WG landing after necessary screen',len(options),flush=True)
    return options,cut


def route_exits(r,plan):
    # The straight barrel axis can be inserted into the centreline only
    # when all admitted splice designs have opposed, co-axial terminals.
    for part_id in plan.spec.splice_part_ids.value or ():
        part=r.scene.inputs.parts[part_id]
        if len(part.terminals)!=2:return ()
        for a,b in product(*(t.options for t in part.terminals)):
            axis=unit(sub(b.wire_exit_mm.value,a.wire_exit_mm.value))
            if dot(axis,a.outward_axis.value)>-1.+1.e-8 or dot(axis,b.outward_axis.value)<1.-1.e-8:
                return ()
    profiles={plan.profile,plan.spec.profile_id.value}|{v.profile_id.value for v in plan.leads if v is not None}
    radii=tuple(_wire_size(r.scene.inputs,k,plan.id) for k in profiles)
    tube=min(row[0] for row in radii); bend=min(row[1] for row in radii)
    out=[]
    for a,b in (plan.terminals,plan.terminals[::-1]):
        far,mate=_port(a,r.surplus),_port(b,r.surplus)
        end=dot(sub(mate.point,far.point),far.axis)
        forwards=dot(scale(mate.axis,-1.),far.axis)
        box=bounds(m.Straight(far.point,shifted(far.point,far.axis,far.relief+bend)))
        out.append((far,tube,bend,end,forwards,box))
    return out


def return_cut(r,exits,other):
    for far,tube,bend,end,forwards,window in exits:
        for area,wire in other.wires:
            gap=tube+wire.radius+r.gap
            if box_far(window,area,gap):continue
            for k in range((n:=max(1,ceil(length(wire.piece))))+1):
                at=point(wire.piece,k/n); d=sub(at,far.point); s=dot(d,far.axis)
                if not 0.<=s<far.relief+bend-1.e-8:continue
                run=max(0.,s-far.relief); normal=sqrt(bend*bend-run*run)
                if run>0. and end<s+1.e-8 and forwards>=normal/bend-1.e-8:continue
                mm=hypot(*sub(d,scale(far.axis,s)))+bend-normal-gap+1.e-8
                if mm<0.:return wire.conductor,at,mm
    return None


def census(r,base,locals_,max_keep,failures,*,check_rest=False):
    frame=base.frames['wg']; starts={}; caught=set(); admitted=[]; cuts={}
    checks={k:route_exits(r,p) for k,p in r.plans.items() if check_rest and k not in q['WG']
            and any(t.ref.instance_id in ('hv','lvd','branch-block') for t in p.terminals)}
    for name,part in locals_:
        part=transformed(part,frame)
        rows=[]
        for w in part.launches:
            if w not in starts:
                r.best,r.hits=None,{}
                starts[w]=_admit_member(r,w,base)
                if starts[w] is None:
                    hit=r.best
                    if hit is not None:
                        caught.add((w.conductor_id,hit.blocker,hit.where,hit.upper,hit.detail))
                    else:
                        caught.add((w.conductor_id,'stock or selected landing',None,None,'assigned endpoint or stock'))
            u=starts[w]
            if u is None:
                break
            for v in rows:
                if hit:=(_departure_trap(r,u,v) or _departure_trap(r,v,u)):
                    caught.add((w.conductor_id,hit.blocker,hit.where,hit.upper,hit.detail))
                    break
            else:
                rows.append(u); continue
            break
        if len(rows)==len(part.launches):
            blocked=False
            for row in rows:
                if row.launch not in cuts:
                    cuts[row.launch]=tuple((cid,*h) for cid,exits in checks.items() if (h:=return_cut(r,exits,row)) is not None)
                for cid,blocker,point,mm in cuts[row.launch]:
                    caught.add((cid,blocker,point,mm,'pinned WG start covers the non-WG exit disk'))
                    blocked=True
            if not blocked:
                admitted.append((name,_PlacedFan('wg',part,tuple(rows),r._fan_reach(part))))
                if len(admitted)==max_keep:
                    break
    failures.update((cid,body) for cid,body,*_ in caught)
    return admitted,sorted(caught,key=lambda t:(t[3] is None,t[3] or 0,t[0],t[1]))


def record(path,data):
    tmp=path.with_suffix('.next'); tmp.write_bytes(codec.canonical_bytes(data)); tmp.replace(path)


def main(args):
    holds.require_clear(); at=perf_counter()
    f=q['approved'](); inp=f.inputs; snap=json.loads(q['CHECKPOINT'].read_bytes()); p=q['decode'](m.Placement,snap['placement']); cfg=m.RouteConfig(args.work,0,0,(6.,5.,4.),24)
    r0,base0,_=q['setup'](inp,p,snap,cfg); ref=base0.frames['wg']
    # Starts are namespaced by the scoped-generation cache and de-duplicated by exact geometry.
    cache=[args.cache] if args.cache else sorted(root.glob('wg-scoped-fans-*.pickle'))
    locals_=[]; sig=set()
    for path in cache:
        for label,fan in pickle.loads(path.read_bytes()):
            key=tuple(sorted((w.launch for w in fan.rows),key=lambda t:t.conductor_id))
            if key not in sig:
                sig.add(key); locals_.append((path.stem[-4:]+'-'+label,_make_choice(fan.rows,ref)))
    print('closed native WG source groups',len(locals_),flush=True)
    assert locals_
    failures=Counter(); phase=[]; rejects=[]; choices=[]; probes=[]; proven={}; first_output=False; serial=count(); cut=[]
    if args.mode=='hv':
        candidates,cut=hv_sets(inp,p,base0,r0)
    else:
        origin=p if args.from_child is None else codec.decode(m.Placement,args.from_child.read_bytes())
        moves=tuple(mv for mv in offsets() if args.part is None or mv[0]==args.part)
        candidates=[((mv,),moved(origin,(mv,))) for mv in moves]
        if args.fine:
            singles,paired=fine_moves(args.fine,args.tandem)
            candidates=[(v,moved(origin,v)) for v in (*singles[:args.fine_limit],*paired[:args.tandem])]
        elif args.tandem:
            paired=[]
            for d,e in product(range(2,13,2),repeat=2):
                paired.extend(((('hv',0,d),('branch-block',0,e)),(('hv',0,-d),('lvd',0,-e)),
                               (('hv',d,0),('branch-block',d,0)),(('hv',d,0),('lvd',0,-e))))
            ranked=sorted(set(paired),key=lambda x:(sum(abs(a)+abs(b) for _,a,b in x),x))
            candidates.extend((mv,moved(origin,mv)) for mv in ranked[:args.tandem])
    checked=set(); passed_moves=set(); admitted=[]
    def scan(rows):
        for label,child in rows:
            digest=sha256(codec.canonical_bytes(child)).hexdigest()[:16]
            if args.only_child is not None and digest!=args.only_child:continue
            if digest in checked:continue
            checked.add(digest)
            gate=_screen(inp,child,rank=False)
            if gate.rejected:
                failures.update((j.code,j.subject_ids) for j in gate.issues)
                rejects.append((label,digest,gate.issues))
                continue
            try:r,base,pinned=q['setup'](inp,child,snap,cfg,args.seed)
            except _Refusal as error:
                hit=error.failure;failures[hit.conductor_id,hit.blocker_ids]+=1;rejects.append((label,digest,[hit]));continue
            passed_moves.add(label)
            groups,blocked=census(r,base,locals_,args.groups,failures,check_rest=args.check_rest)
            probes.append((label,digest,len(groups),blocked[:5]))
            if groups:
                admitted.append((len(groups),label,digest,child,groups))
                with (root/f'c0-wg-child-{digest}.pickle').open('wb') as handle:
                    pickle.dump((child,groups),handle)
                record(root/f'c0-wg-child-{digest}.json',child)
                print('screened child',label,digest,'open quartets',len(groups),flush=True)
            elif len(probes)%12==0:
                print('screened census',len(probes),'screen rejected',len(rejects),'extendible children',len(admitted),flush=True)
    scan(candidates)
    if args.mode=='pose' and (not admitted or args.pairs>0):
        rejected={label[0] for label,_,_ in rejects if len(label)==1}
        combo=sorted(((a,b) for a,b in combinations(moves,2) if a[0]!=b[0] and (a in rejected or b in rejected)),
                     key=lambda v:(sum(abs(a)+abs(b) for _,a,b in v),v))
        scan((v,moved(origin,v)) for v in islice(combo,args.pairs))
    totals={'searched':len(checked),'rejected':rejects,'screened':probes,'eligible':[(n,m,k) for n,m,k,_,_ in admitted],
            'static_option_proofs':cut,'top_blockers':[(k,n) for k,n in failures.most_common(20)]}
    record(args.report,totals); print('census done',args.mode,'admitted',len(admitted),'screened',len(probes),'refused',len(rejects),'seconds',round(perf_counter()-at,2),flush=True)
    if not args.route:return
    # Compare minimal pose edits first; use the widest same-cost fan bank before routing.
    def metric(row):
        count_,edits,ident,_,_=row
        amount=sum(abs(a)+abs(b) for _,a,b in edits) if args.mode=='pose' else len(edits)
        return amount,-count_,ident
    for _,label,digest,child,groups in sorted(admitted,key=metric)[:args.route]:
        r,base,pin=q['setup'](inp,child,snap,cfg,args.seed); ordinals=tuple(q['WG']); before=len(proven)
        for name,fan in groups:
            bank=q['continuations'](r,base,pin,fan,2,serial,ordinals,args.per_wire,failures)
            print('child WG continuation',digest,name,{k:len(v) for k,v in bank.items()},flush=True)
            if len(bank)!=4 or not all(bank.values()):continue
            q['joint'](r,base,pin,bank,proven,failures,args.count)
            for perm in islice(permutations(sorted(ordinals,key=lambda cid:(len(bank[cid]),cid))),args.orders):
                if len(proven)>=args.count or r.budget.order_work>=r.budget.limit:break
                qbank=q['continuations'](r,base,pin,fan,1,serial,perm,args.per_wire,failures)
                if len(qbank)==4 and all(qbank.values()):q['joint'](r,base,pin,qbank,proven,failures,args.count)
            if len(proven)>before:
                first_output=True
                q['write_proofs'](args.report.with_suffix('.quartets.json'),proven.values(),base,failures,round(perf_counter()-at,2))
                print('CERTIFIED WG CHILD QUARTETS',digest,'count',len(proven),'elapsed',round(perf_counter()-at,2),flush=True)
            if len(proven)>=args.count or r.budget.order_work>=r.budget.limit:break
        if len(proven)>=args.count:break
    if not first_output:q['write_proofs'](args.report.with_suffix('.quartets.json'),(),base0,failures,round(perf_counter()-at,2))
    print('WG child search complete',args.mode,len(proven),'elapsed',round(perf_counter()-at,2),flush=True)


if __name__=='__main__':
    a=ArgumentParser();a.add_argument('report',type=Path);a.add_argument('--mode',choices=('pose','hv'),required=True);a.add_argument('--cache',type=Path)
    a.add_argument('--pairs',type=int,default=0);a.add_argument('--groups',type=int,default=12);a.add_argument('--route',type=int,default=0)
    a.add_argument('--from-child',type=Path);a.add_argument('--part',choices=parts);a.add_argument('--check-rest',action='store_true')
    a.add_argument('--tandem',type=int,default=0)
    a.add_argument('--only-child')
    a.add_argument('--fine',choices=('v-first','u-first'));a.add_argument('--fine-limit',type=int,default=26)
    a.add_argument('--orders',type=int,default=24);a.add_argument('--count',type=int,default=24);a.add_argument('--work',type=int,default=45000)
    a.add_argument('--per-wire',type=int,default=800);a.add_argument('--seed',type=int,default=31)
    main(a.parse_args())
