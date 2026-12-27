"""Deterministic descendant-placement proposals for a geometric route witness."""
from __future__ import annotations

from dataclasses import dataclass, replace

from . import holds, model as m
from .scene import build_scene
from ._route_clearance import solid_contact
from ._route_plan import _Refusal, _wire_size
from ._route_unfused import pair_ids


@dataclass(frozen=True, slots=True)
class CorridorWitness:
    conductor_id: m.ID
    blocker_ids: tuple[m.ID, ...]
    box: m.Box


def corridor_witness(inputs: m.Inputs, placement: m.Placement, failure: m.RouteFailure) -> CorridorWitness | None:
    """Reserve local room around a collision point; not a proof of global obstruction."""
    holds.require_clear()
    p = failure.position_mm
    c = inputs.schedule.conductors.get(failure.conductor_id)
    if (p is None or c is None or c.role.value is None or
        failure.kind not in ('no_path','work_limit') or 'clearance upper bound' not in failure.detail):
        return None
    try:
        world = build_scene(inputs,placement,{})
        radius,bend = _wire_size(inputs,c.profile_id.value,c.id)
        station = m.Straight(p,p)
        bodies = tuple(k for k in failure.blocker_ids if k in world.solids and
                       solid_contact(station,radius,world.solids[k]) is not None)
        if not bodies:
            return None
        # This is a local placement perturbation. Reserving the whole possible
        # bend disk would also forbid occupied space that the trial never used.
        pad = radius+bend/4
        return CorridorWitness(c.id,bodies,m.Box(tuple(x-pad for x in p),tuple(x+pad for x in p)))
    except (m.SchemaError,_Refusal):
        return None


@dataclass(frozen=True, slots=True)
class RouteRepair:
    assignments: tuple[tuple[m.ID,m.Selection], ...] = ()
    poses: tuple[tuple[m.ID,m.Pose], ...] = ()

    def apply(self,placement: m.Placement) -> m.Placement:
        return replace(placement,assignments={**placement.assignments,**dict(self.assignments)},
                       poses={**placement.poses,**dict(self.poses)})


def refinements(inputs: m.Inputs, placement: m.Placement, failure: m.RouteFailure, *,
                locked: frozenset[m.ID] = frozenset(), step_mm: float = 2.5) -> tuple[RouteRepair,...]:
    """Propose precise changes; only screened and rerouted descendants may be kept."""
    holds.require_clear()
    if failure.kind != 'no_path' or failure.conductor_id is None:
        return ()
    from .router import _fixed_passage_failure

    schedule = inputs.schedule
    by_mount = {d.id:d for d in inputs.enclosure.fixed_mounts}
    for id in sorted(placement.poses):
        instance = schedule.instances[id]
        if instance.part_id.value is not None:
            by_mount.update((f'{id}:{d.id}',d) for d in inputs.parts[instance.part_id.value].mounts)
    used = {(schedule.landings[k].instance_id,s.terminal_id,s.slot):k for k,s in placement.assignments.items()}
    fixed_positive,_ = pair_ids(inputs)
    candidates = []
    for id in dict.fromkeys((failure.conductor_id,*failure.blocker_ids)):
        c = schedule.conductors.get(id)
        if c is None or c.role.value is None or id == fixed_positive and locked:
            continue
        for lid in (c.a_landing_id,c.b_landing_id):
            landing = schedule.landings[lid]
            current = placement.assignments.get(lid)
            if landing.instance_id in locked or current is None:
                continue
            for s in sorted(landing.choices.value or (),key=lambda s:(s.terminal_id!=current.terminal_id,
                                                                     s.slot!=current.slot,s.terminal_id,s.slot,s.exit_option_id)):
                if s != current and used.get((landing.instance_id,s.terminal_id,s.slot),lid) == lid:
                    candidates.append(RouteRepair(assignments=((lid,s),)))
    for blocker in failure.blocker_ids:
        id = blocker.partition(':')[0]
        if id not in placement.poses or id in locked:
            continue
        p = placement.poses[id]
        mount = by_mount[p.mount_id]
        if mount.kind not in ('plate','board') or mount.support_outline.value is None or len(mount.support_outline.value) < 3:
            continue
        for factor in (.1,1.,2.):
            step = step_mm*factor
            for u,v in ((step,0.),(-step,0.),(0.,step),(0.,-step)):
                q = replace(p,u_mm=p.u_mm+u,v_mm=p.v_mm+v)
                sides = tuple((b[0]-a[0])*(q.v_mm-a[1])-(b[1]-a[1])*(q.u_mm-a[0])
                              for a,b in zip(mount.support_outline.value,(*mount.support_outline.value[1:],mount.support_outline.value[0])))
                if min(sides) >= 0. or max(sides) <= 0.:
                    candidates.append(RouteRepair(poses=((id,q),)))
    repairs = []
    for delta in dict.fromkeys(candidates):
        try:
            world = build_scene(inputs,delta.apply(placement),{})
            if _fixed_passage_failure(world) is None:
                repairs.append(delta)
        except (m.SchemaError,_Refusal):
            # The witness is advisory; a malformed or no-longer-admitted
            # descendant must never be handed to search as a usable repair.
            continue
    return tuple(repairs)
