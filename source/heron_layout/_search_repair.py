"""Bounded, replayable placement repairs; map costs propose, exact checks decide."""
from __future__ import annotations

from dataclasses import replace
from hashlib import sha256
from typing import NamedTuple

from . import codec, model as m, router, scene, starts
from ._route_repairs import refinements
from ._search_screen import _issue, _screen

ROUNDS=15
_ISOLATION_EXPANSIONS=8000
ISOLATION_PREFIX='individual routing: '
_FIXED={'screen_body_gap','screen_board_overhang','screen_containment','screen_wall_margin',
        'screen_tool','screen_reserve','screen_loop','screen_wall_rim'}
_NEAR=_FIXED|{'screen_exit_straight','screen_passage_straight','screen_first_bend',
              'screen_factory_lead_short','v6_screen_all_assignments_long'}


class Assessment(NamedTuple):
    score: tuple[int,int,int]
    screen: m.ScreenResult
    diagnostic: router.RouteDiagnostic | None
    preflight: tuple[m.RouteFailure,...]=()
    isolation: router.IsolationResult | None=None

    @property
    def ready(self) -> bool:
        return (self.diagnostic is not None and self.diagnostic.preflight_ok
                and (self.isolation is None or isolation_complete(self.isolation)))


class RepairResult(NamedTuple):
    placement: m.Placement
    proof: Assessment
    rounds: int


def _fixed(screen: m.ScreenResult) -> int:
    return len({(i.code,i.subject_ids) for i in screen.issues if i.code in _FIXED})


def eligible(screen: m.ScreenResult) -> bool:
    return (screen.rejected and bool(screen.issues) and all(i.code in _NEAR for i in screen.issues)
            and _fixed(screen)<=2)


def route_witness(inputs: m.Inputs, issue: m.Issue) -> m.RouteFailure | None:
    if not issue.subject_ids:
        return None
    id,*obstacles=issue.subject_ids
    if id not in inputs.schedule.conductors:
        return None
    if issue.code in ('route_no_path','screen_first_bend','screen_exit_straight','screen_passage_straight'):
        kind='no_path'
    elif issue.code=='route_work_limit':
        kind='work_limit'
    else:
        return None
    return m.RouteFailure(kind,id,tuple(obstacles),issue.point_mm,issue.message)


def isolate(inputs: m.Inputs, placement: m.Placement, config: m.RouteConfig,
            *, max_misses: int | None=None, prior=None) -> router.IsolationResult:
    budget=replace(config,max_expansions=min(_ISOLATION_EXPANSIONS,config.max_expansions),
                   max_reorders=0,max_ripups=0,candidate_limit=min(4,config.candidate_limit))
    # Repair and dispatch must not get different gate outcomes just because they
    # submit the same placement under different jobs.
    seed=int.from_bytes(sha256(codec.encode_placement(placement)).digest()[:16],'big')
    return router._route_isolated(inputs,placement,budget,seed,max_misses=max_misses,field_only=True,prior=prior)


def isolation_complete(result: router.IsolationResult) -> bool:
    return result.preflight_ok and len(result.isolated)==result.total and not result.failures and not result.untested


def isolation_failure(result: router.IsolationResult) -> m.RouteFailure | None:
    count=len(result.isolated)
    if isolation_complete(result):
        return None
    first=next(iter(result.failures),None)
    names=tuple(dict.fromkeys(x.conductor_id for x in result.failures if x.conductor_id is not None))
    summary=f'{ISOLATION_PREFIX}{count}/{result.total} certified alone'
    if names:
        summary+='; not certified: '+', '.join(names)
    if result.untested:
        summary+=f'; {len(result.untested)} not tested'
    if first is None:
        return m.RouteFailure('work_limit',None,(),None,summary)
    kind='work_limit' if result.preflight_ok else first.kind
    return m.RouteFailure(kind,first.conductor_id,first.blocker_ids,first.position_mm,
                          f'{summary}; {first.detail}')


def assess(inputs: m.Inputs, placement: m.Placement, config: m.RouteConfig, seed: int,
           screen: m.ScreenResult | None=None, *, require_isolated: bool=False, prior=None) -> Assessment:
    if screen is None:
        screen=_screen(inputs,placement,rank=False,collect=True)
    total=len(inputs.schedule.conductors)
    if screen.rejected:
        traps={i.subject_ids for i in screen.issues if i.code=='screen_first_bend'}
        misses={(i.code,i.subject_ids) for i in screen.issues if i.code!='screen_first_bend'}
        return Assessment((len(traps),total,len(misses)),screen,None)
    if require_isolated:
        isolated=isolate(inputs,placement,config,prior=prior)
        failure=isolation_failure(isolated)
        misses=max(total-len(isolated.isolated),int(failure is not None))
        probe=router.RouteDiagnostic(len(isolated.isolated),isolated.preflight_ok,failure,isolated.work)
        return Assessment((0,misses,0),screen,probe,isolation=isolated)
    probe=router._route_diagnostic(inputs,placement,config,seed)
    # Preflight can expose stricter route-specific obstacles omitted from the cheap screen.
    failures=() if probe.preflight_ok else router._preflight_failures(scene.build_scene(inputs,placement,{}))
    misses=len({(p.conductor_id,p.blocker_ids) for p in failures})
    return Assessment((0,max(total-probe.routed_count,int(probe.failure is not None)),max(misses,int(not probe.preflight_ok))),
                      screen,probe,failures)


def _proposals(inputs, start, evidence, witnessed, seed, locked, round_number):
    issues=tuple(sorted(evidence.screen.issues,key=lambda i:i.code!='screen_first_bend'))
    if len(issues)>1 and round_number%3:
        issues=(issues[((round_number-1)//3*2+(round_number-1)%3)%len(issues)],)
    failures=[]
    if witnessed is not None:
        failures.append(witnessed)
    for issue in issues:
        if (failure:=route_witness(inputs,issue)) is not None and failure not in failures:
            failures.append(failure)
    isolated_failures=() if evidence.isolation is None else evidence.isolation.failures
    missed=isolated_failures or evidence.preflight
    if missed:
        selected=(round_number-1)%len(missed)
        failures.extend(missed if round_number%3==0 else (missed[selected],))
    elif evidence.diagnostic is not None and evidence.diagnostic.failure is not None:
        failures.append(evidence.diagnostic.failure)
    failures=tuple(dict.fromkeys(failures))
    proposals=[]
    for failure in failures:
        proposals.extend(move.apply(start) for move in refinements(inputs,start,failure,locked=locked))
    mounts=starts._mounts(inputs)
    owners=sorted({key.partition(':')[0] for issue in issues for key in issue.subject_ids}
                  .union(key.partition(':')[0] for failure in failures for key in failure.blocker_ids)
                  .intersection(start.poses)-locked)
    steps=(.5,2.5,5.)
    for owner in owners:
        p=start.poses[owner]
        mount=mounts[p.mount_id][1]
        if mount.kind not in ('wall','plate','board'):
            continue
        outline=mount.support_outline.value
        for step in ((2.54,5.08) if mount.kind=='board' else steps):
            for u,v in ((step,0.),(-step,0.),(0.,step),(0.,-step)):
                pose=replace(p,u_mm=p.u_mm+u,v_mm=p.v_mm+v)
                if starts._inside((pose.u_mm,pose.v_mm),outline):
                    proposals.append(replace(start,poses={**start.poses,owner:pose}))
    distinct={codec.encode_placement(candidate):candidate for candidate in proposals}
    for key in starts._Random(seed).order(distinct)[:24]:
        yield distinct[key]


def repair(inputs: m.Inputs, start: m.Placement, config: m.RouteConfig, seed: int, *,
           locked: frozenset[m.ID]=frozenset(), witnessed: m.RouteFailure | None=None,
           root_screen: m.ScreenResult | None=None, limit: int=ROUNDS,
           stop_at_preflight: bool=False, require_isolated: bool=False) -> RepairResult:
    probe_budget=_ISOLATION_EXPANSIONS if require_isolated else 0 if stop_at_preflight else 8192
    budget=replace(config,max_expansions=min(probe_budget,config.max_expansions),max_reorders=0,
                   max_ripups=0,candidate_limit=min(4,config.candidate_limit))
    current=start
    proof=assess(inputs,current,budget,seed,root_screen,require_isolated=require_isolated)
    if (any(i.code not in _NEAR for i in proof.screen.issues) or proof.ready and stop_at_preflight
            or proof.score==(0,0,0) and witnessed is None):
        return RepairResult(current,proof,0)
    stagnant=0
    visited=[current]
    source,source_proof=current,proof
    for rnd in range(1,limit+1):
        round_seed=int.from_bytes(sha256(codec.canonical_bytes((seed,rnd))).digest()[:16],'big')
        best=pivot=None
        old={i.subject_ids for i in source_proof.screen.issues}
        cap=max(2,_fixed(proof.screen))
        isolation_probes=0
        prior=None if source_proof.isolation is None else source_proof.isolation.proofs
        for candidate in _proposals(inputs,source,source_proof,witnessed,round_seed,locked,rnd):
            if candidate in visited:
                continue
            visited.append(candidate)
            step=assess(inputs,candidate,budget,seed,require_isolated=require_isolated,prior=prior)
            isolation_probes+=int(step.isolation is not None)
            if any(i.code not in _NEAR for i in step.screen.issues) or _fixed(step.screen)>cap:
                continue
            if step.score<proof.score and step.score[0]+step.score[2]<=proof.score[0]+proof.score[2]:
                if step.ready and (stop_at_preflight or step.score==(0,0,0)):
                    return RepairResult(candidate,step,rnd)
                if best is None or step.score<best[1].score:
                    best=candidate,step
                if isolation_probes>=2:
                    break
                continue
            remaining={i.subject_ids for i in step.screen.issues}
            if (source is current and remaining!=old and step.score[0]<=proof.score[0]+2
                    and step.score[0]+step.score[2]<=proof.score[0]+proof.score[2]+2):
                depth=sum(max(0.,i.limit-i.observed.hi) for i in step.screen.issues
                          if i.limit is not None and i.observed is not None)
                key=len(remaining & old),step.score,depth
                if pivot is None or key<pivot[0]:
                    pivot=key,candidate,step
            if isolation_probes>=2:
                break
        if best is not None:
            current,proof=best
            source,source_proof=best
            stagnant=0
            witnessed=None
            continue
        stagnant+=1
        close=proof.score[0]+proof.score[2]<=3
        if stagnant>=(4 if close else 2):
            return RepairResult(current,proof,rnd)
        # One temporary probe can expose a coupled move even if the first change creates a conflict.
        source,source_proof=(current,proof) if pivot is None else pivot[1:]
    return RepairResult(current,proof,limit)
