"""Deterministic staged search; only independent validation admits an archive entry."""

from __future__ import annotations

from collections import Counter
from dataclasses import replace
from hashlib import sha256
from math import floor, fsum, inf, isfinite
from multiprocessing import get_context
from multiprocessing.connection import wait
import os
from pathlib import Path
from time import monotonic
import zlib

from . import catalogue, checkpoint as store, codec, holds, model as m, router, starts, validator
from ._search_screen import _issue, _screen
from .model import (FrozenInputs, ID, Layout, Placement, RunIdentity, ScreenResult, SearchConfig, SearchResult,
                    StartProvenance, StartRecipe, ValidationReport)

_MIN_CAMPAIGN = 1000
_BATCH = 12
_MAX_WORKERS = 6
_GUIDED_REFINEMENT_MM = 5.
# The best starts of the first few hundred are routed at once, until this many different starts have a layout.
_EARLY_STARTS, _WANTED = 240, 5
_REFINEMENT_ROUNDS=15
_D12_SCOPE = m.ExceptionScope('operating_vdc','input','range',None,'wg-manual',(27.,42.))
_D12_DOCUMENTED = m.IntervalBound(18.,40.)
_BLAS = ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','BLIS_NUM_THREADS','VECLIB_MAXIMUM_THREADS')


def _hash(value):
    return sha256(codec.canonical_bytes(value)).hexdigest()


def _check_config(config):
    if (type(config.seed) is not int or not 0<=config.seed<1<<64 or
            any(type(x) is not int or x<0 for x in (config.min_starts,config.max_attempts,
                config.full_route_limit,config.validation_refinement_limit)) or config.max_attempts>=1<<63):
        raise m.SchemaError('search seed or attempt budgets are out of range')
    if not (config.full_route_limit<=120 and config.validation_refinement_limit<=120):
        raise m.SchemaError('search shortlist and refinement budgets may not exceed 120 each')
    r=config.route
    if not (0<=r.max_expansions<=500000 and 0<=r.max_reorders<4 and 0<=r.max_ripups<=60 and r.candidate_limit>=1
            and r.grid_pitches_mm and all(isfinite(x) and x>0 for x in r.grid_pitches_mm)):
        raise m.SchemaError('route work exceeds campaign bounds or has an invalid grid pitch')
    d=config.diversity
    if not (d.cell_mm>=15. and d.board_cell_mm>=5. and d.min_changed>=3 and d.min_body_changed>=1):
        raise m.SchemaError('campaign diversity may not be weaker than the structural-motion guards')
    if not config.generators:
        raise m.SchemaError('search needs at least one versioned start generator')
    for spec in config.generators:
        starts._parameters(spec.generator,spec.version,spec.parameters)
        if type(spec.share) is not int or spec.share<=0:
            raise m.SchemaError('generator shares must be positive integers')


def default_config(seed: int, scenario_id: ID) -> SearchConfig:
    config=m.SearchConfig(seed,_MIN_CAMPAIGN,6000,72,24,
        m.RouteConfig(500000,0,60,(25.,14.),8),m.DiversityPolicy(15.,5.,3,1),
        (m.GeneratorSpec(starts._GUIDED_GENERATOR,starts._GUIDED_VERSION,{'moves':4000,'wire_moves':4000},1),),scenario_id)
    _check_config(config)
    return config


def bind_config(frozen: FrozenInputs, config: SearchConfig) -> SearchConfig:
    """Pin the guided problem and runtime before deriving or recording recipe seeds."""
    holds.require_clear()
    _check_config(config)
    if not any(spec.generator==starts._GUIDED_GENERATOR for spec in config.generators):
        return config
    from . import _engine

    pins=_engine.pins(frozen)
    generators=[]
    for spec in config.generators:
        if spec.generator!=starts._GUIDED_GENERATOR:
            generators.append(spec)
            continue
        if any(k in spec.parameters and spec.parameters[k]!=v for k,v in pins.items()):
            raise m.ApprovalError('guided configuration does not match the frozen problem and Node.js runtime')
        generators.append(replace(spec,parameters=dict(spec.parameters)|pins))
    return replace(config,generators=tuple(generators))


def _seed(*parts):
    return int.from_bytes(sha256(codec.canonical_bytes(parts)).digest()[:16],'big')


def _recipe(identity, config, index):
    slot=index%sum(x.share for x in config.generators)
    for spec in config.generators:
        if slot<spec.share:
            return StartRecipe(index,spec.generator,spec.version,spec.parameters,
                               _seed(config.seed,spec.generator,spec.version,index),identity)
        slot-=spec.share


def start_recipe(identity: RunIdentity, config: SearchConfig, index: int) -> StartRecipe:
    _check_config(config)
    if type(index) is not int or index<0:
        raise m.SchemaError('start index must be a nonnegative integer')
    return _recipe(identity,config,index)


def screen(frozen: FrozenInputs, placement: Placement) -> ScreenResult:
    holds.require_clear()
    codec.run_identity(frozen)
    return _screen(frozen.inputs,placement)


def _verify_identity(frozen, expected, boundary):
    if codec.run_identity(frozen)!=expected:
        raise m.ApprovalError(f'{boundary} identity differs from the admitted campaign')


def _job(id,index,parent,stage):
    return m.JobRecord(id,index,parent,stage,'pending',None,0)


def _finished(job,state,value,work=0):
    return replace(job,state=state,payload=codec.canonical_bytes(value),work=work)


def _start(frozen, config, identity, job):
    recipe=_recipe(identity,config,job.start_index)
    try:
        p=starts.generate_start(frozen,recipe)
    except m.StartConstructionError as error:
        issue=_issue('h3_legalisation_exhausted','V-2',(job.id,),str(error))
        return None,_finished(job,'rejected',issue),None
    collect=bool(config.validation_refinement_limit and recipe.generator==starts._GUIDED_GENERATOR)
    sr=_screen(frozen.inputs,p,collect=collect)
    provenance=m.StartProvenance(recipe,sha256(codec.encode_placement(p)).hexdigest())
    screened=_job(f'{job.id}-screen',job.start_index,job.id,'screen')
    return provenance,_finished(job,'done',p),_finished(screened,'rejected' if sr.rejected else 'done',sr)


def _route_placement(frozen,config,job_id,placement,provenance):
    from ._search_repair import isolate, isolation_failure
    seed=_seed(provenance.recipe.seed,job_id)
    isolated=isolate(frozen.inputs,placement,config.route,max_misses=2)
    if (failure:=isolation_failure(isolated)) is not None:
        return m.RouteResult({}, {}, failure, isolated.work)
    remaining=replace(config.route,max_expansions=max(0,config.route.max_expansions-isolated.work))
    routed=router.route_layout(frozen,placement,remaining,seed)
    return replace(routed,work=routed.work+isolated.work)


def _route_issue(failure):
    from ._search_repair import ISOLATION_PREFIX
    subjects=(*(() if failure.conductor_id is None else (failure.conductor_id,)),*failure.blocker_ids)
    code=('route_isolation_incomplete' if failure.kind=='work_limit' and failure.detail.startswith(ISOLATION_PREFIX)
          else f'route_{failure.kind}')
    return _issue(code,'V-5',subjects,failure.detail,point=failure.position_mm)


def _route(frozen,config,identity,job,placement,provenance,runtime):
    start=monotonic()
    # Nothing is routed on the word of a stored start: its recipe must rebuild the recorded bytes.
    starts.replay_start(frozen,provenance)
    routed=_route_placement(frozen,config,job.id,placement,provenance)
    if routed.failure is not None:
        failure=routed.failure
        return _finished(job,'rejected' if failure.kind=='no_path' else 'blocked',_route_issue(failure),routed.work)
    if routed.routes.keys()!=frozen.inputs.schedule.conductors.keys():
        raise m.SchemaError('router returned a partial result without a failure witness')
    info=m.RunInfo(identity,config.scenario_id,config.seed,provenance,runtime+monotonic()-start,job.id,_hash(config))
    return _finished(job,'done',m.Layout(1,placement,routed.routes,routed.splices,info),routed.work)


def _validate(frozen,job,layout):
    report=validator.validate(frozen.inputs,layout)
    if report.layout_sha256!=codec.layout_sha256(layout) or report.identity!=layout.run.identity:
        raise m.ApprovalError('validator result is not bound to the worker layout')
    state='rejected' if report.layout_grade=='failed' else 'blocked' if report.layout_grade=='blocked' else 'done'
    return _finished(job,state,report,1)


def _locked_parts(inputs,start,provenance) -> frozenset[ID]:
    if provenance.recipe.generator!=starts._GUIDED_GENERATOR:
        return frozenset()
    from ._route_unfused import choices
    group=next((c for c in choices(inputs) if c.up_side==start.up_side
                and all(start.poses.get(id)==p for id,p in c.poses)
                and all(start.assignments.get(id)==s for id,s in c.assignments)),None)
    if group is None:
        return frozenset()
    return (frozenset(id for id,_ in group.poses)
            | frozenset(inputs.schedule.landings[id].instance_id for id,_ in group.assignments))


def _moves(inputs,job_id,start,provenance,*,locked=None):
    """Unwitnessed neighbours seeded from the recorded start."""
    rng=starts._Random(_seed(provenance.recipe.seed,'refinement',job_id))
    mounts=starts._mounts(inputs)
    locked=_locked_parts(inputs,start,provenance) if locked is None else locked
    movable=[id for id,p in sorted(start.poses.items()) if id not in locked and mounts[p.mount_id][1].kind in ('plate','board')]
    pitch=provenance.recipe.parameters.get('pitch_mm',_GUIDED_REFINEMENT_MM)
    for id in rng.order(movable)[:8]:
        p=start.poses[id]
        dim=rng.integer(2)
        offset=pitch if rng.integer(2) else -pitch
        pose=replace(p,u_mm=p.u_mm+offset) if dim==0 else replace(p,v_mm=p.v_mm+offset)
        yield replace(start,poses={**start.poses,id:pose})


def _repair_witness(inputs, issue):
    if isinstance(issue,m.Issue) and issue.code in ('route_no_path','route_work_limit','route_isolation_incomplete') and issue.subject_ids:
        conductor,*obstacles=issue.subject_ids
        if conductor in inputs.schedule.conductors:
            kind='no_path' if issue.code=='route_no_path' else 'work_limit'
            return m.RouteFailure(kind,conductor,tuple(obstacles),issue.point_mm,issue.message)
    return None


def _refine(frozen,job,start,provenance,original_priority,refusal=None,rounds=_REFINEMENT_ROUNDS,*,route_config=None):
    from . import _search_repair
    inputs=frozen.inputs
    screened=refusal if isinstance(refusal,m.ScreenResult) else None
    witness=_repair_witness(inputs,refusal)
    if screened is not None or witness is not None:
        # A repaired screen refusal is a placement proposal, not a routing certificate.
        # Every descendant goes through _route_placement's isolation gate before detailed routing.
        isolation_gate=screened is None and refusal.message.startswith(_search_repair.ISOLATION_PREFIX)
        result=_search_repair.repair(inputs,start,route_config,_seed(provenance.recipe.seed,'witness',job.id),
                                     locked=_locked_parts(inputs,start,provenance),witnessed=witness,
                                     root_screen=screened,limit=rounds,stop_at_preflight=screened is not None or isolation_gate,
                                     require_isolated=isolation_gate)
        if result.proof.ready and result.placement!=start:
            return _finished(job,'done',result.placement,result.rounds)
        issue=_issue('refinement_not_improved','V-9',(job.id,),
                     'no witnessed improvement reached a strictly screened placement with the required routing evidence')
        return _finished(job,'rejected',issue,result.rounds)
    work=0
    for work,trial in enumerate(_moves(inputs,job.id,start,provenance),1):
        sr=_screen(inputs,trial)
        if not sr.rejected and sr.priority<original_priority:
            return _finished(job,'done',trial,work)
    issue=_issue('refinement_not_improved','V-9',(job.id,),'no bounded repair or priority improvement passed the screen')
    return _finished(job,'rejected',issue,work)


def _work(frozen,config,identity,job,args):
    if job.stage=='start':
        return _start(frozen,config,identity,job)
    if job.stage=='route':
        return _route(frozen,config,identity,job,*args)
    if job.stage=='validate':
        return _validate(frozen,job,*args)
    if job.stage=='refine':
        return _refine(frozen,job,*args,route_config=config.route)
    raise m.SchemaError(f'invalid work stage {job.stage}')


def _worker(connection,frozen,config,identity,problem=None):
    holds.require_clear()
    from . import _engine

    try:
        _verify_identity(frozen,identity,'worker')
        if problem is not None:
            _engine.prime(frozen,problem)
        while True:
            request=connection.recv()
            if request is None:
                return
            job,args=request
            value=_work(frozen,config,identity,job,args)
            connection.send((job.id,value))
    except (m.ApprovalError,m.SchemaError) as error:
        connection.send((None,error))
    finally:
        _engine.close()


class _Pool:
    def __init__(self,frozen,config,identity,n):
        self.children=[]
        self.context=get_context('spawn')
        self.arguments=(frozen,config,identity)
        if any(spec.generator==starts._GUIDED_GENERATOR for spec in config.generators):
            from . import _engine

            self.arguments=(*self.arguments,_engine.problem(frozen))
            _engine.close()
        self.n=n

    def _open(self,n):
        environment={k:os.environ.get(k) for k in _BLAS}
        try:
            os.environ.update(dict.fromkeys(_BLAS,'1'))
            for _ in range(n-len(self.children)):
                parent,child=self.context.Pipe()
                process=self.context.Process(target=_worker,args=(child,*self.arguments))
                try:
                    process.start()
                    self.children.append((process,parent))
                finally:
                    child.close()
                    if process.pid is None:
                        parent.close()
        finally:
            for k,v in environment.items():
                if v is None:
                    os.environ.pop(k,None)
                else:
                    os.environ[k]=v

    def batch(self,requests,deadline):
        self._open(min(self.n,len(requests)))
        queue=iter(requests)
        active={}
        output=[]
        for process,conn in self.children[:len(requests)]:
            request=next(queue)
            conn.send(request)
            active[conn]=process
        while active:
            left=None if deadline is None else max(0.,deadline-monotonic())
            if left==0.:
                return None
            handles=(*active,*(p.sentinel for p in active.values()))
            ready=wait(handles,left)
            if not ready:
                return None
            for conn in tuple(active):
                if conn in ready:
                    try:
                        id,result=conn.recv()
                    except EOFError as error:
                        raise RuntimeError('search worker exited before returning its result') from error
                    if id is None:
                        raise result
                    output.append((id,result))
                    request=next(queue,None)
                    if request is None:
                        del active[conn]
                    else:
                        conn.send(request)
                elif active[conn].sentinel in ready:
                    raise RuntimeError(f'search worker exited with code {active[conn].exitcode}')
        return output

    def close(self):
        for process,conn in self.children:
            if process.is_alive():
                process.terminate()
            conn.close()
        for process,_ in self.children:
            process.join()
            process.close()


def _covered_rating(inputs,result):
    if result.code!='rating_conformance':
        return False
    failures=tuple(x.rating for x in result.evidence if x.rating.outcome=='fail')
    if not failures:
        return False
    for x in failures:
        if x.scope!=_D12_SCOPE or x.required!=m.IntervalBound(27.,42.) or x.documented!=_D12_DOCUMENTED:
            return False
        if catalogue.match_exception(inputs,x.instance_id,x.scope) is None:
            return False
        inst=inputs.schedule.instances[x.instance_id]
        part=inputs.parts[inst.part_id.value]
        operating=next((r for r in part.ratings.values() if (r.quantity,r.applies_to,r.purpose)==
                        ('operating_vdc','input','limit')),None)
        dc=next((r for r in part.ratings.values() if r.quantity=='continuous_limit_vdc' and r.applies_to=='input'
                 and r.purpose=='limit'),None)
        if (operating is None or operating.min is None or operating.max is None or
                (operating.min.value,operating.max.value)!=(x.documented.lo,x.documented.hi) or
                dc is None or dc.max is None or dc.max.value is None or dc.max.value<42.):
            return False
    return True


def _partition(inputs, report):
    if (not report.layout_results or report.layout_grade not in ('layout_valid','layout_provisional') or
        any(x.outcome in ('blocked','fail') for x in report.layout_results) or
        tuple(x.code for x in report.evidence_results)!=m.EVIDENCE_CODES):
        return None
    # Every rating issue must say which rating it graded; a plain one could hide an unrelated failure.
    if any(x.code=='rating_conformance' and any(i.rating is None for i in x.evidence) for x in report.evidence_results):
        return None
    outcomes=tuple(x.outcome for x in (*report.layout_results,*report.evidence_results))
    if any(x.outcome=='fail' and not _covered_rating(inputs,x) for x in report.evidence_results):
        return None
    if 'blocked' in outcomes or 'fail' in outcomes:
        return 'diagnostic' if report.engineering_grade==('failed' if 'fail' in outcomes else 'blocked') else None
    if 'provisional' in outcomes:
        return 'provisional' if report.engineering_grade=='provisional' else None
    return 'ranked' if report.engineering_grade=='feasible' else None


def _score(candidate_id,report):
    mtr=report.metrics
    if mtr is None:
        return (inf,)*8+(candidate_id,)
    def clearance(value):
        return inf if value is None else -round(value,3)
    return (clearance(mtr.service_min_mm),round(fsum(v.hi for v in mtr.hot_zone_mm.values()),3),
            clearance(mtr.body_gap_inflated_min_mm),clearance(mtr.body_gap_inflated_mean_mm),
            round(mtr.wire_total_mm,3),mtr.bends,mtr.plan_crossings,mtr.splice_count,candidate_id)


class _Frontier:
    """What planning and the archive need of a campaign. Jobs are kept without their payload, and layouts and
    reports, a hundred times larger than the rest, stay packed until one is routed on or returned."""

    def __init__(self, inputs, identity, config, next_index, runtime):
        self.inputs,self.config,self.identity=inputs,config,identity
        self.next_index,self.runtime=next_index,runtime
        self.starts={}
        self.jobs={}
        self.data={}
        self.packed={}
        self.verdicts={}
        self.qualified=[]

    def add(self,provenances,jobs):
        self.admit(provenances,((j,store._payload(j)) for j in jobs))

    def admit(self,provenances,records):
        for p in provenances:
            if p.recipe!=_recipe(self.identity,self.config,p.recipe.index):
                raise m.ApprovalError(f'checkpoint start {p.recipe.index} does not have its configured recipe')
            self.starts[p.recipe.index]=p
        for j,value in records:
            self.jobs[j.id]=replace(j,payload=None)
            if j.stage=='screen':
                self.qualified.append(j.id)
            if isinstance(value,m.ValidationReport):
                key=_partition(self.inputs,value)
                if key is None:
                    continue
                self.verdicts[j.id]=key,_score(j.parent_id,value)
            if isinstance(value,(m.Layout,m.ValidationReport)):
                self.packed[j.id]=zlib.compress(j.payload)
            else:
                self.data[j.id]=value

    def unpacked(self,id):
        return codec.decode(store._TYPES[self.jobs[id].stage],zlib.decompress(self.packed[id]))

    def placement(self,job):
        if job.stage=='screen':
            return self.data[job.parent_id]
        return self.data[job.id]

    def shortlist(self, budget):
        """Screened starts still to be routed, best first, within what is left of the route budget."""
        routed={j.parent_id for j in self.jobs.values() if j.stage=='route' and self.jobs[j.parent_id].stage=='screen'}
        limit=budget-len(routed)
        if limit<=0:
            return ()
        order=sorted((self.jobs[id] for id in self.qualified if id not in routed and self.jobs[id].state=='done'),
                     key=lambda j:(self.data[j.id].priority,j.id))
        return tuple(order[:limit])

    def early(self):
        """Offer no more than a quarter of the primary budget before every start has been screened."""
        cap=self.config.full_route_limit//4
        if not cap or len(self.qualified)<_EARLY_STARTS or len({self.jobs[id].start_index for id in self.verdicts})>=_WANTED:
            return ()
        return self.shortlist(cap)

    def plan(self):
        pending=sorted((j for j in self.jobs.values() if j.state=='pending'),key=lambda j:j.id)
        if pending:
            return self.next_index,tuple(pending[:_BATCH]),False
        target=max(_MIN_CAMPAIGN,self.config.min_starts)
        more_starts=len(self.qualified)<target and self.next_index<self.config.max_attempts
        # Every routed layout is judged before anything new is begun, so an interrupted run has its best answers on record.
        for stage in ('validate','start','route','refine','reroute'):
            options=[]
            if stage=='start':
                if not more_starts:
                    continue
                early=self.early()
                if early:
                    return self.next_index,tuple(_job(f'{s.parent_id}-route',s.start_index,s.id,'route') for s in early[:_BATCH]),True
                end=min(self.config.max_attempts,self.next_index+min(_BATCH,target-len(self.qualified)))
                return end,tuple(_job(f'start-{i:019d}',i,None,'start') for i in range(self.next_index,end)),True
            if stage=='route':
                options=[_job(f'{s.parent_id}-route',s.start_index,s.id,'route') for s in self.shortlist(self.config.full_route_limit)]
            for id,j in sorted(self.jobs.items()):
                if stage=='validate' and j.stage=='route' and j.state=='done':
                    child=f'{id}-validate'
                elif stage=='refine' and self._may_refine(j):
                    child=f'{id}-refine'
                elif stage=='reroute' and j.stage=='refine' and j.state=='done':
                    child=f'{id}-route'
                else:
                    continue
                if child not in self.jobs:
                    options.append(_job(child,j.start_index,id,'route' if stage=='reroute' else stage))
            limit=_BATCH
            if stage=='refine':
                limit=min(limit,self.config.validation_refinement_limit-sum(j.stage=='refine' for j in self.jobs.values()))
                def priority(job):
                    parent=self.jobs[job.parent_id]
                    root,_=self._repair_origin(parent)
                    screened=self.data[root.id]
                    tier=0 if parent.id in self.verdicts else (2 if parent.stage=='screen' else 1)
                    return tier,len(screened.issues),screened.priority,job.id
                options.sort(key=priority)
            if options and limit>0:
                return self.next_index,tuple(options[:limit]),True
        return self.next_index,(),False

    def _repair_origin(self,job):
        rounds=0
        while job.stage!='screen':
            parent=self.jobs[job.parent_id]
            if job.stage=='refine' and (parent.stage=='screen' or _repair_witness(self.inputs,self.data.get(parent.id))):
                rounds+=job.work
            job=parent
        return job,rounds

    def _may_refine(self,job):
        from ._search_repair import eligible
        if job.stage=='screen':
            screened=self.data.get(job.id)
            return job.state=='rejected' and isinstance(screened,m.ScreenResult) and eligible(screened)
        if job.stage=='validate' or job.stage=='route' and job.state in ('blocked','rejected'):
            route=self.jobs[job.parent_id] if job.stage=='validate' else job
            root,rounds=self._repair_origin(route)
            return (root.id in self.qualified and rounds<_REFINEMENT_ROUNDS and
                    (route.parent_id==root.id or _repair_witness(self.inputs,self.data.get(route.id)) is not None))
        return False

    def arguments(self,job,runtime):
        if job.stage=='start':
            return ()
        parent=self.jobs[job.parent_id]
        if job.stage=='route':
            return self.placement(parent),self.starts[job.start_index],runtime
        if job.stage=='validate':
            return (self.unpacked(parent.id),)
        _,spent=self._repair_origin(parent)
        available=_REFINEMENT_ROUNDS-spent
        provenance=self.starts[job.start_index]
        if parent.stage=='screen':
            return self.placement(parent),provenance,(),self.data[parent.id],available
        route=self.jobs[parent.parent_id] if parent.stage=='validate' else parent
        source=self.jobs[route.parent_id]
        placement=self.placement(source)
        refusal=self.data[route.id] if route.state in ('rejected','blocked') else None
        priority=self.data[source.id].priority if source.stage=='screen' else ()
        return placement,provenance,priority,refusal,available

    def archive(self,path,runtime,stop):
        buckets={key:[] for key in ('ranked','provisional','diagnostic')}
        for id,(key,score) in self.verdicts.items():
            buckets[key].append((score,id))
        ancestors=set()
        placements=[]
        archive={}
        reports=[]
        for key,options in buckets.items():
            chosen=[]
            for _,id in sorted(options):
                route=self.jobs[self.jobs[id].parent_id]
                placement=self.placement(self.jobs[route.parent_id])
                if route.start_index in ancestors or not all(starts.is_distinct(self.inputs,placement,p,self.config.diversity)
                                                            for p in placements):
                    continue
                ancestors.add(route.start_index)
                placements.append(placement)
                chosen.append(self.unpacked(route.id))
                reports.append(self.unpacked(id))
            archive[key]=tuple(chosen)
        stages=Counter(f'{j.stage}:{j.state}' for j in self.jobs.values())
        attempted={j.start_index for j in self.jobs.values() if j.stage=='route' and j.state!='pending'}
        stages['route:attempted_starts']=len(attempted)
        stages['route:highest_start_index']=max(attempted,default=-1)
        for j in self.jobs.values():
            stages[f'{j.stage}:work']+=j.work
        mounts=starts._mounts(self.inputs)
        coverage={kind:set() for kind in ('wall','part','pcb','terminal','branch')}
        for id in self.qualified:
            p=self.placement(self.jobs[id])
            for iid,pose in p.poses.items():
                kind=mounts[pose.mount_id][1].kind
                key=('pcb' if kind=='board' else 'wall' if kind=='wall' else 'part')
                pitch=self.config.diversity.board_cell_mm if key=='pcb' else self.config.diversity.cell_mm
                part=self.inputs.parts[self.inputs.schedule.instances[iid].part_id.value]
                period=part.rotation_period_turns.value
                coverage[key].add((iid,pose.mount_id,floor(pose.u_mm/pitch),floor(pose.v_mm/pitch),pose.turn%(period or 4)))
            coverage['terminal'].add(tuple(sorted(p.assignments.items())))
            coverage['branch'].add(tuple(sorted(p.branch_pairs.items())))
        stages.update({f'coverage:{key}':len(values) for key,values in coverage.items()})
        return (SearchResult(archive['ranked'],archive['provisional'],archive['diagnostic'],len(self.qualified),
                             dict(sorted(stages.items())),runtime,path,stop),tuple(reports))


def _checked_frontier(frozen,identity,db,*,revalidate=False):
    _check_config(db.config)
    next_index,runtime,_=db._frontier()
    frontier=_Frontier(frozen.inputs,identity,db.config,next_index,runtime)
    for provenance,family in db.families():
        if revalidate:
            values={j.id:(j,value) for j,value in family}
            for j,value in family:
                if isinstance(value,ValidationReport):
                    _revalidate_verdict(frozen.inputs,values[j.parent_id][1],value)
            completed=tuple((j,value) for j,value in family if j.stage=='refine' and j.state=='done')
            for job,_ in completed:
                if job.id+'-route' not in values or values[job.id+'-route'][0].state=='pending':
                    chain=_ordered_refinements(values,job.id)
                    _refinement_placement(frozen,db.config,provenance,values,chain,job.id,wires=False)
        frontier.admit(() if provenance is None else (provenance,),family)
    return frontier


def _snapshot(frozen):
    """The five source documents as canonical bytes, kept with the run; digest claims are not part of them."""
    return codec.canonical_bytes(codec.input_documents(frozen.inputs))


def _resume_config(frozen: FrozenInputs, checkpoint: Path) -> SearchConfig:
    holds.require_clear()
    identity=codec.run_identity(frozen)
    db=store._open(checkpoint,identity,None,resume=True,snapshot=_snapshot(frozen),verify_snapshot=True)
    try:
        return db.config
    finally:
        db.close()


def run(
    frozen: FrozenInputs, config: SearchConfig, checkpoint: Path, *, workers: int = 6,
    wall_budget_s: float | None = None, resume: bool = False,
) -> SearchResult:
    holds.require_clear()
    start=monotonic()
    _check_config(config)
    if type(workers) is not int or not 1<=workers<=_MAX_WORKERS or (
            wall_budget_s is not None and (not isfinite(wall_budget_s) or wall_budget_s<0.)):
        raise m.SchemaError('invalid campaign execution limits')
    if config.scenario_id!=frozen.inputs.rules.id:
        raise m.SchemaError('search scenario does not match the frozen rules ID')
    identity=codec.run_identity(frozen)
    private=catalogue.require_freeze(frozen.inputs)
    _verify_identity(private,identity,'private snapshot')
    config=bind_config(private,config)
    db=store._open(checkpoint,identity,config,resume=resume,snapshot=_snapshot(private),verify_snapshot=resume)
    pool=_Pool(private,config,identity,workers)
    try:
        frontier=_checked_frontier(private,identity,db,revalidate=resume)
        base=frontier.runtime
        deadline=None if wall_budget_s is None else start+wall_budget_s

        def commit(end,provenances,jobs,stop='interrupted'):
            _verify_identity(frozen,identity,'coordinator batch')
            frontier.next_index,frontier.runtime=end,base+monotonic()-start
            db.stop=stop
            db.commit_batch(end,provenances,jobs,frontier.runtime)

        placements=[frontier.placement(frontier.jobs[id]) for id in frontier.qualified]
        # Results wait here only until the next batch is planned; both then land in one transaction.
        proven,finished=(),()
        try:
            while True:
                end,pending,new=frontier.plan()
                if new:
                    frontier.add((),pending)
                if new or finished:
                    commit(end,proven,(*finished,*(pending if new else ())))
                    proven,finished=(),()
                if not pending:
                    stop='complete' if len(placements)>=max(_MIN_CAMPAIGN,config.min_starts) else 'attempt_budget'
                    break
                if deadline is not None and monotonic()>=deadline:
                    stop='wall_budget'
                    break
                replies=pool.batch(tuple((j,frontier.arguments(j,frontier.runtime)) for j in pending),deadline)
                if replies is None:
                    stop='wall_budget'
                    break
                values=[value for _,value in sorted(replies,key=lambda reply:reply[0])]
                if pending[0].stage=='start':
                    proven=tuple(ancestor for ancestor,_,_ in values if ancestor is not None)
                    finished=tuple(j for _,j,_ in values)
                    frontier.add(proven,finished)
                    counted=[]
                    for ancestor,j,s in values:
                        # A legal start too like an earlier one keeps its record but is neither screened in nor counted.
                        if ancestor is not None and all(starts.is_distinct(private.inputs,frontier.data[j.id],other,config.diversity)
                                                        for other in placements):
                            placements.append(frontier.data[j.id])
                            counted.append(s)
                    frontier.add((),counted)
                    finished+=tuple(counted)
                else:
                    finished=tuple(values)
                    frontier.add((),finished)
        except KeyboardInterrupt:
            stop='interrupted'
        commit(frontier.next_index,proven,finished,stop)
        return frontier.archive(checkpoint,frontier.runtime,stop)[0]
    finally:
        pool.close()
        db.close()


def load_result(frozen: FrozenInputs, checkpoint: Path) -> tuple[SearchResult, tuple[ValidationReport, ...]]:
    holds.require_clear()
    identity=codec.run_identity(frozen)
    db=store._open(checkpoint,identity,None,resume=True,snapshot=_snapshot(frozen),verify_snapshot=True)
    try:
        frontier=_checked_frontier(frozen,identity,db)
        _verify_identity(frozen,identity,'archive read')
        # The stop word has no digest, so the recorded jobs must bear it out.
        if db.stop=='complete' and (frontier.plan()[1] or len(frontier.qualified)<max(_MIN_CAMPAIGN,frontier.config.min_starts)):
            raise m.SchemaError('checkpoint claims a complete campaign but work is missing')
        return frontier.archive(checkpoint,frontier.runtime,db.stop)
    finally:
        db.close()


def _revalidate_verdict(inputs,layout,recorded):
    current=validator.validate(inputs,layout)
    if codec.canonical_bytes(current)!=codec.canonical_bytes(recorded):
        raise m.ApprovalError(f'checkpoint verdict differs from fresh validation for {layout.run.candidate_id}')
    return current


def _revalidate_archive(
    frozen: FrozenInputs, result: SearchResult, reports: tuple[ValidationReport, ...],
) -> tuple[ValidationReport, ...]:
    holds.require_clear()
    return tuple(_revalidate_verdict(frozen.inputs,layout,recorded) for layout,recorded in
                 zip((*result.ranked,*result.provisional,*result.diagnostic),reports,strict=True))


def _replay_refinement(frozen,config,job,recorded,start,provenance,refusal,rounds,*,wires):
    if isinstance(refusal,m.ScreenResult) or _repair_witness(frozen.inputs,refusal) is not None:
        if isinstance(refusal,m.ScreenResult) and _screen(frozen.inputs,start,rank=False,collect=True)!=refusal:
            raise m.ApprovalError(f'replayed screen differs from recorded witness for {job.id}')
        replayed=_refine(frozen,job,start,provenance,(),refusal,rounds,route_config=config.route)
        if replayed==job:
            return recorded
    elif wires:
        screen=_screen(frozen.inputs,start)
        if not screen.rejected and _refine(frozen,job,start,provenance,screen.priority)==job:
            return recorded
    else:
        for step,trial in enumerate(_moves(frozen.inputs,job.id,start,provenance),1):
            if step==job.work and trial==recorded:
                return trial
    raise m.ApprovalError(f'refined placement {job.id} does not follow from its recorded start')


def _ordered_refinements(recorded, end):
    chain=[]
    job,value=recorded[end]
    while job.stage!='start':
        if job.stage=='refine':
            chain.append((job,value))
        job,value=recorded[job.parent_id]
    return tuple(reversed(chain))


def _refinement_placement(frozen,config,provenance,recorded,chain,end,*,wires):
    if len(chain)>_REFINEMENT_ROUNDS or len(chain)>config.validation_refinement_limit:
        raise m.ApprovalError(f'checkpoint exceeds the refinement budget for {end}')
    placement=starts.replay_start(frozen,provenance)
    spent=0
    for parent,value in chain:
        source,refusal=recorded[parent.parent_id]
        if source.stage!='screen' and not (source.stage=='route' and source.state in ('rejected','blocked')):
            refusal=None
        witnessed=_repair_witness(frozen.inputs,refusal)
        if wires and witnessed is not None:
            replayed=_route_placement(frozen,config,source.id,placement,provenance)
            if replayed.failure is None or _route_issue(replayed.failure)!=refusal or replayed.work!=source.work:
                raise m.ApprovalError(f'replayed route refusal differs from recorded witness {source.id}')
        available=_REFINEMENT_ROUNDS-spent
        if isinstance(refusal,m.ScreenResult) or witnessed is not None:
            if not 1<=parent.work<=available:
                raise m.ApprovalError(f'checkpoint exceeds the refinement round budget for {end}')
            spent+=parent.work
        placement=_replay_refinement(frozen,config,parent,value,placement,provenance,refusal,available,wires=wires)
    return placement


def verify_lineage(frozen: FrozenInputs, layout: Layout, checkpoint: Path, *, wires: bool = False) -> StartProvenance:
    """Check the recorded start's origin and, optionally, regenerate the final layout from it."""
    holds.require_clear()
    identity=codec.run_identity(frozen)
    if layout.run.identity!=identity:
        raise m.ApprovalError('layout identity differs from the current frozen run')
    db=store._open(checkpoint,identity,None,resume=True,snapshot=_snapshot(frozen),verify_snapshot=True)
    try:
        _check_config(db.config)
        provenance,recorded=db.chain(layout.run.candidate_id)
        digest=codec.layout_sha256(layout)
        if not any(j.stage=='validate' and j.parent_id==layout.run.candidate_id and isinstance(report,m.ValidationReport)
                   and report.layout_sha256==digest for j,report in recorded.values()):
            raise m.ApprovalError('layout has no matching recorded validation-stage digest')
        if provenance!=layout.run.start or provenance.recipe!=_recipe(identity,db.config,provenance.recipe.index):
            raise m.ApprovalError('layout names a different checkpoint ancestor or an unconfigured recipe')
        route=recorded[layout.run.candidate_id][0]
        chain=_ordered_refinements(recorded,route.id)
        config=db.config
    finally:
        db.close()
    placement=_refinement_placement(frozen,config,provenance,recorded,chain,route.id,wires=wires)
    if wires:
        routed=_route_placement(frozen,config,route.id,placement,provenance)
        replayed=m.Layout(1,placement,routed.routes,routed.splices,layout.run)
        if routed.failure is not None or codec.layout_sha256(replayed)!=digest:
            raise m.ApprovalError(f'replayed wires differ from recorded layout {route.id}')
    _verify_identity(frozen,identity,'lineage replay')
    return provenance
