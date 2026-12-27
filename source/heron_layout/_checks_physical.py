"""Independent provenance, mounted solids, cooling, sealing and panel checks."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import fields, is_dataclass, replace
from functools import partial
from itertools import combinations
from math import acos, asin, atan2, fsum, hypot
import re

from . import catalogue, geometry as g, model as m
from .scene import build_scene
from ._checks_common import (
    BODY, HARD, QUALIFIED, RESIDUAL, Clearances, enclosure_id, fact_refs, is_known, mount_for, mounting_datum, one_assembly, own_seat, part,
    part_ref, pointer, refs_of, relief_jacket, role, rule_limit, settle, shared_state, solids, wall_at, wall_shell,
)
from ._checks_electrical import current_traceability, limit as rating_limit

_ZERO = (0.,0.,0.)
_BASIS = ((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
_WORLD = m.Frame(_ZERO,_BASIS)
# Reach of a half-space box, well past any solid in the model.
_BEYOND = 1e5
_FORCED_FACES = {"gland_mast":"up","gland_leg":"down"}
_LOWER = {"body_nominal_gap_mm":3.,"body_inflated_gap_mm":2.,"floor_wall_margin_mm":5.,"board_gap_mm":1.27,
          "straight_surplus_mm":2.,"wire_gap_mm":.25,"bend_od_multiple":6.,"main_fuse_min_vdc":58.,
          "switch_min_switching_a":25.,"switch_min_switching_vdc":42.,"wg_test_s":600.,"inner_wall_datum_allowance_mm":0.}
_UPPER = {"max_turn_rad":1.5707963267948966,"unfused_battery_plus_mm":178.,"mast_clamp_max_mm":100.,
          "wg_case_limit_c":60.,"battery_continuous_max_a":7.}
_FACES = {"X_NEG":(-1.,0.,0.),"X_POS":(1.,0.,0.),"Y_NEG":(0.,-1.,0.),"Y_POS":(0.,1.,0.),
          "FLOOR":(0.,0.,-1.),"LID":(0.,0.,1.)}


def _down(root,path):
    value = root
    for tok in path.split("/")[1:]:
        key = tok.replace("~1","/").replace("~0","~")
        if isinstance(value,Mapping):
            if key not in value:
                return None,False
            value = value[key]
        elif isinstance(value,tuple):
            if not key.isascii() or not key.isdecimal() or int(key)>=len(value):
                return None,False
            value = value[int(key)]
        elif is_dataclass(value) and any(f.name == key for f in fields(value)):
            value = getattr(value,key)
        else:
            return None,False
    return value,True


def _leaves(obj,path):
    if isinstance(obj,m.Fact):
        yield path,obj
    elif is_dataclass(obj):
        for f in fields(obj):
            yield from _leaves(getattr(obj,f.name),path+pointer(f.name))
    elif isinstance(obj,Mapping):
        for key in sorted(obj):
            yield from _leaves(obj[key],path+pointer(key))
    elif isinstance(obj,tuple):
        for i,item in enumerate(obj):
            yield from _leaves(item,path+pointer(i))


def _restated_limits(ctx,a):
    """A typed limit that repeats a guarded one may not be looser than the guard."""
    rules = ctx.inputs.rules
    clamp,case_limit,duration = (rules.limits[key].value for key in ("mast_clamp_max_mm","wg_case_limit_c","wg_test_s"))
    if None in (clamp,case_limit,duration):
        return
    for id,loop in sorted(rules.loops.items()):
        if role(ctx,loop.gland_id) != "gland_mast":
            continue
        path = "rules.json#"+pointer("loops",id,"clamp_max_mm")
        own = a.fact(loop.clamp_max_mm,path,id)
        if own is not None and own != clamp:
            a.add("fail",id,"mast clamp limit differs from its guarded limit",observed=own,limit=clamp,unit="mm",refs=(path,))
    converters = {f"{id}:case" for id,i in ctx.inputs.schedule.instances.items() if i.role == "conv_24v"}
    for id,step in sorted(rules.thermal.steps.items()):
        if step.kind != "legacy_10min":
            continue
        path = "rules.json#/thermal"+pointer("steps",id)
        held = a.fact(step.duration_s,path+"/duration_s",id)
        if held is not None and held < duration:
            a.add("fail",id,"thermal step is shorter than the guarded test",observed=held,limit=duration,unit="s",refs=(path+"/duration_s",))
        limits = [(step.abort_case_c,path+"/abort_case_c")]
        limits.extend((step.target_limits[key],path+pointer("target_limits",key)) for key in sorted(converters & set(step.target_limits)))
        for fact,where in limits:
            value = a.fact(fact,where,id)
            if value is not None and value > case_limit:
                a.add("fail",id,"thermal step allows a hotter case than the guarded limit",observed=value,limit=case_limit,unit="C",refs=(where,))
    for id,pen in sorted(rules.penetrations.items()):
        forced = _FORCED_FACES.get(pen.role)
        path = "rules.json#"+pointer("penetrations",id,"permitted_worn_faces")
        faces = a.fact(pen.permitted_worn_faces,path,id) if forced is not None else None
        if faces is not None and set(faces) != {forced}:
            a.add("fail",id,f"gland may only be permitted on worn face {forced}",refs=(path,))


def traceability(ctx,a):
    # Whether a source may stand behind a fact is asked of every fact; only a limit used here depends on its value.
    inputs = ctx.source.inputs
    roots = {"parts.json":{"enclosure":inputs.enclosure,"parts":inputs.parts,"wire_profiles":inputs.wire_profiles},
             "sources.json":{"sources":inputs.sources},"schedule.json":inputs.schedule,"rules.json":inputs.rules,
             "approval.json":inputs.approval}
    graph = {}
    def subject(path):
        components = path.split("/")
        return components[2] if len(components)>2 and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.:+-]*",components[2]) else "provenance"

    def visit(path,fact):
        id = subject(path)
        refs = fact_refs(fact,path)
        source = inputs.sources.get(fact.source_id)
        if source is None or source.id != fact.source_id:
            a.add("fail",id,"fact has an orphan source",refs=refs)
        elif fact.status == "measured" and source.kind != "measurement":
            a.add("fail",id,"measurement fact does not cite a measurement source",refs=refs)
        elif fact.status == "user_reported" and (source.kind != "user_statement" or
                not re.search(r"(?:^|[/\\])0[06][^/\\]*",source.locator) or
                not re.search(r"\d{4}-\d\d-\d\d",source.locator+source.note+(source.revision or ""))):
            a.add("fail",id,"user-reported fact is not a dated direct quote",refs=refs)
        graph[path] = []
        for link in fact.inputs:
            file, marker, target = link.partition("#")
            if not marker or not target.startswith("/") or re.search(r"~(?![01])",target):
                a.add("fail",id,"fact has an invalid provenance pointer",refs=refs)
                continue
            if file in roots:
                _, found = _down(roots[file],target)
                if not found:
                    a.add("fail",id,"fact has a stale provenance pointer",refs=refs)
                graph[path].append(link.removesuffix("/value"))
            elif not any(s.locator.split("#",1)[0] == file for s in inputs.sources.values()):
                a.add("fail",id,"fact points to an undeclared source artefact",refs=refs)
    for file,root in roots.items():
        for path,fact in _leaves(root,file+"#"):
            visit(path,fact)
    done, visiting = set(),set()
    def acyclic(node):
        if node in visiting:
            a.add("fail",subject(node),"fact has a cyclic provenance pointer",refs=(node,))
            return
        if node in done:
            return
        visiting.add(node)
        for neighbor in graph.get(node,()):
            acyclic(neighbor)
        visiting.remove(node)
        done.add(node)
    for node in graph:
        acyclic(node)
    for id,p in sorted(inputs.parts.items()):
        seen = set()
        for key,r in sorted(p.ratings.items()):
            if r.purpose != "limit":
                continue
            scope = (r.quantity,r.applies_to)
            path = part_ref(id,"ratings",key)
            if scope in seen or scope not in m.RATING_CONSUMERS or not any(f is not None for f in (r.min,r.max,r.code)):
                a.add("fail",(id,key),"duplicate, unconsumed or empty rating limit",refs=(path,))
            seen.add(scope)
        for terminal,lead in sorted(p.lead_specs.items()):
            f = lead.available_mm
            if f is not None and f.value is not None and f.status not in QUALIFIED:
                a.fact(f,part_ref(id,"lead_specs",terminal,"available_mm"),(id,terminal),label="lead length")
    for key,minimum in _LOWER.items():
        val = a.fact(ctx.inputs.rules.limits.get(key),"rules.json#"+pointer("limits",key),key)
        if val is not None and val < minimum:
            a.add("fail",key,"non-relaxable minimum was lowered",observed=val,limit=minimum)
    for key,maximum in _UPPER.items():
        val = a.fact(ctx.inputs.rules.limits.get(key),"rules.json#"+pointer("limits",key),key)
        if val is not None and val > maximum:
            a.add("fail",key,"non-relaxable maximum was raised",observed=val,limit=maximum)
    val = a.fact(ctx.inputs.rules.limits.get("main_fuse_a"),"rules.json#/limits/main_fuse_a","main_fuse_a")
    if val is not None and val != 10.:
        a.add("fail","main_fuse_a","main fuse must remain exactly 10 A",observed=val,limit=10.,unit="A")
    p = ctx.inputs.rules.protection
    plan = "rules.json#/protection"
    max_a = inputs.rules.limits.get("battery_continuous_max_a")
    design_a = a.fact(p.continuous_design_a,plan+"/continuous_design_a",p.main_fuse_instance_id)
    if max_a is not None and max_a.value is not None and design_a is not None and design_a > max_a.value:
        a.add("fail",p.main_fuse_instance_id,"continuous design exceeds battery ceiling",observed=design_a,limit=max_a.value,unit="A")
    factor = a.fact(p.layout_derate_factor,plan+"/layout_derate_factor","layout_derate_factor")
    if factor is not None and not 0 < factor <= .7:
        a.add("fail","layout_derate_factor","layout derate factor exceeds the 0.7 ceiling or is not positive",observed=factor,limit=.7)
    for id,profile in sorted(inputs.wire_profiles.items()):
        f = profile.bend_multiplier
        if f is not None and f.value is not None and f.value < 6.:
            a.add("fail",id,"profile cannot weaken the six-OD bend radius",observed=f.value,limit=6.,
                  refs=fact_refs(f,"parts.json#"+pointer("wire_profiles",id,"bend_multiplier")))
    decisions = {inputs.approval.assumed_panel_fit.get(id) for id in inputs.rules.penetrations}
    covered = bool(decisions) and all(
        decision in inputs.approval.written_source_ids and decision in inputs.sources
        and inputs.sources[decision].kind == "decision" for decision in decisions)
    for id, wall in sorted(ctx.inputs.enclosure.walls.items()):
        if wall.thickness_mm.value is None:
            path = "parts.json#" + pointer("enclosure", "walls", id, "thickness_mm")
            refs = fact_refs(wall.thickness_mm, path)
            if covered:
                a.accept_null(path)
                refs += tuple("sources.json#" + pointer("sources", decision) for decision in sorted(decisions))
            a.add("provisional" if covered else "blocked", id, "wall thickness unknown", refs=refs)
    for id,pen in sorted(inputs.rules.penetrations.items()):
        wall = wall_at(ctx,id)
        path = "rules.json#"+pointer("penetrations",id,"installed_interior_mm")
        dimensions = [(pen.installed_interior_mm,path)]
        if wall is not None:
            dimensions.append((wall.thickness_mm,"parts.json#"+pointer("enclosure","walls",wall.id,"thickness_mm")))
        for f,pth in dimensions:
            if f.value is not None and (f.status != "measured" and not (f is pen.installed_interior_mm and f.status == "datasheet")):
                a.add("fail",id,"installed wall dimension is not a qualified measurement or exact envelope",refs=fact_refs(f,pth))
    in_scope = set(inputs.schedule.instances) | {inputs.rules.thermal.id}
    for conductor in inputs.schedule.conductors.values():
        in_scope.update(conductor.splice_part_ids.value or ())
    for id in sorted(in_scope):
        source = inputs.approval.selection_approvals.get(id)
        if source not in inputs.approval.written_source_ids or source not in inputs.sources:
            a.add("fail",id,"missing written selection approval",refs=("approval.json#"+pointer("selection_approvals",id),))
    for key,exception in sorted(inputs.approval.exceptions.items()):
        if not exception.scopes or any(catalogue.match_exception(inputs,exception.instance_id,s) != exception for s in exception.scopes):
            a.add("fail",exception.instance_id,"stale or out-of-scope exception",refs=("approval.json#"+pointer("exceptions",key),))
    _restated_limits(ctx,a)
    current_traceability(ctx.source,a)


def _root_mount(ctx,owner):
    """The enclosure mount at the end of an instance's mount chain, and the instance posed on it."""
    parent,mount = mount_for(ctx,owner)
    while mount is not None and parent != enclosure_id(ctx):
        owner = parent
        parent,mount = mount_for(ctx,owner)
    return (None,None) if mount is None else (mount,owner)


def _wall_of(ctx,owner):
    """The wall whose thickness carries an instance, and the fitting on that wall."""
    mount,root = _root_mount(ctx,owner)
    return (None,None) if mount is None else (wall_at(ctx,root),root)


def _inner_planes(ctx,a):
    """Outward normal, offset and outer half-space of each inner plane of the closed box."""
    faces = [(id,wall.inner_surface.origin_mm,wall.inner_surface.basis,"parts.json#"+pointer("enclosure","walls",id,"inner_surface"))
             for id,wall in sorted(ctx.inputs.enclosure.walls.items())]
    lids = [(mount.id,mount.frame.origin_mm,mount.frame.basis,"parts.json#"+pointer("enclosure","fixed_mounts",i,"frame"))
            for i,mount in enumerate(ctx.inputs.enclosure.fixed_mounts) if mount.kind == "lid"]
    planes = [("floor",_WORLD)]
    for id,origin,basis,path in (*faces,*lids):
        origin,basis = a.fact(origin,path+"/origin_mm",id),a.fact(basis,path+"/basis",id)
        if origin is not None and basis is not None:
            planes.append((id,m.Frame(origin,basis)))
    lid_cells = {f"{enclosure_id(ctx)}:{c.id}" for c in ctx.inputs.enclosure.lid_free_cells}
    tops = [g._extent(v,_BASIS[2])[1] for v in ctx.scene.free_cells if v.key in lid_cells]
    if not lids and tops:
        planes.append(("lid",m.Frame((0.,0.,max(tops)),((1.,0.,0.),(0.,-1.,0.),(0.,0.,-1.)))))
    elif not lids:
        a.add("blocked","enclosure","closed lid plane is unknown")
    outside = m.Box((-_BEYOND,-_BEYOND,-_BEYOND),(_BEYOND,_BEYOND,0.))
    return [(g._scale(frame.basis[2],-1),-g._dot(frame.origin_mm,frame.basis[2]),m.PlacedVolume(f"beyond-{id}",id,"free",frame,outside,_ZERO,(),()))
            for id,frame in planes]


def _cutouts(ctx,owner):
    pen = ctx.inputs.rules.penetrations.get(owner)
    keys = () if pen is None else (f"{owner}:{pen.cutout_id}",f"{owner}:cutout-flat")
    return tuple(ctx.scene.solids[key] for key in keys if key in ctx.scene.solids)


def _through_wall(ctx,a,volume,shell,cutouts):
    """Certify that a fitting passes a wall shell only inside its own cutout."""
    margin = g._passage_margin(volume,shell,cutouts) if cutouts else None
    if margin is not None and margin.lo >= -RESIDUAL:
        return True
    message = "wall cutout geometry is unknown" if margin is None else "fitting passes through its wall outside its own cutout"
    a.add("blocked" if margin is None or margin.hi >= -RESIDUAL else "fail",(volume.key,shell.key),message,observed=margin,
          limit=-RESIDUAL if margin is not None else None,unit="mm",refs=refs_of(volume,shell,*cutouts),point=volume.frame.origin_mm)
    return False


def _outside_shells(ctx,a,volume,shells):
    """The part of a solid beyond an inner plane may pass the box only through its owner's own cutout."""
    wall,root = _wall_of(ctx,volume.owner)
    clear = True
    for shell in shells:
        riding = wall_shell(ctx,wall,shell)
        one,two = _thick(ctx,a,volume,shell) if riding else (volume,shell)
        gap = settle(g._volume_steps(one,two,inflated=False),0.)
        if gap.lo >= 0. or riding and gap.lo >= -RESIDUAL:
            continue
        own = riding and root == volume.owner
        cutouts = _thick(ctx,a,*_cutouts(ctx,volume.owner)) if own else ()
        if own:
            clear &= _through_wall(ctx,a,one,two,cutouts)
        else:
            clear = a.lower(gap,0.,(volume.key,shell.key),"clearance from the enclosure shell",refs=refs_of(volume,shell)) == "pass" and clear
    return clear


def _wall_margin(ctx,a,bodies,shells):
    margin = rule_limit(ctx,a,"floor_wall_margin_mm","enclosure")
    if margin is None:
        return
    walls = {f"{enclosure_id(ctx)}:{local}" for wall in ctx.inputs.enclosure.walls.values() for local in wall.shell_volume_ids.value or ()}
    clearances = Clearances(a,margin,"wall margin","wall_margin")
    for key in sorted(walls-{s.key for s in shells}):
        a.add("blocked",key,"wall shell is unresolved in the closed state")
    for v in bodies:
        for shell in shells:
            if shell.key in walls:
                near = g._aabb_gap(g.bounds(v),g.bounds(shell))
                if near >= margin:
                    clearances.far(near,partial(g._volume_steps,v,shell,inflated=True),(v.key,shell.key),refs=refs_of(v,shell))
                else:
                    clearances.check(g._volume_steps(v,shell,inflated=True),(v.key,shell.key),refs=refs_of(v,shell),point=v.frame.origin_mm)
    clearances.report()


def containment(ctx,a):
    states = a.fact(ctx.inputs.rules.assembly_states,"rules.json#/assembly_states","assembly")
    if not states:
        if states is not None:
            a.add("blocked","assembly","no closed assembly state is named")
        return
    closed,box = states[0],enclosure_id(ctx)
    cells = ctx.scene.free_cells
    unknown = False
    for field in ("base_free_cells","lid_free_cells"):
        for j,definition in enumerate(getattr(ctx.inputs.enclosure,field)):
            key = f"{box}:{definition.id}"
            if key not in {v.key for v in cells}:
                unknown = True
                a.add("blocked",key,"interior free cell is unresolved",refs=("parts.json#"+pointer("enclosure",field,j),))
    if not cells:
        a.add("blocked","enclosure","interior free cells are unknown")
        return
    for id in sorted(ctx.layout.placement.poses):
        p,pen = part(ctx,id),ctx.inputs.rules.penetrations.get(id)
        if p is None:
            a.add("blocked",id,"part geometry is unknown")
        elif pen is not None:
            for i,h in enumerate(p.holes):
                if h.centre_mm.value is None or h.diameter_mm.value is None:
                    a.add("blocked",(id,h.id),"penetration hole is unknown",refs=(part_ref(p.id,"holes",i),))
    planes = _inner_planes(ctx,a)
    volumes = [v for v in solids(ctx,a,BODY | {"lug","fastener"}) if closed in v.states]
    shells = [v for v in volumes if v.owner == box and v.kind in BODY]
    roots = {id:_root_mount(ctx,id) for id in ctx.layout.placement.poses}
    outside = ctx.inputs.enclosure.fixed_poses.keys() | ctx.inputs.enclosure.hand_offs.keys()
    allowed = {id:(mount.id if mount.kind == "lid" or mount.id == "floor" else wall.id if (wall := wall_at(ctx,root)) else None)
               for id,(mount,root) in roots.items() if mount is not None}
    inside = 0
    for v in volumes:
        if v.owner == box:
            continue
        seat = ctx.scene.solids.get(own_seat(ctx,v.owner))
        crossed = []
        for normal,offset,region in planes:
            excess = g._extent(v,normal)[1]-offset
            if excess <= RESIDUAL:
                continue
            if v.owner in outside or allowed.get(v.owner) == region.owner:
                crossed.append(region)
            else:
                a.add("fail",(v.key,region.owner),"solid crosses an inner plane other than its own mount plane",
                      observed=excess,limit=0.,unit="mm",refs=v.fact_refs,point=v.frame.origin_mm)
        free = (*cells,*((seat,) if seat is not None else ()),*crossed)
        bound = settle(g._contained_steps(v,free,inflated=False),0.)
        if bound.lo >= 0.:
            inside += _outside_shells(ctx,a,v,shells)
        elif unknown:
            a.add("blocked",v.key,"unresolved free cells prevent a complete containment proof",refs=v.fact_refs)
        else:
            a.lower(bound,0.,v.key,"inner containment",refs=refs_of(v),point=v.frame.origin_mm)
    a.add("pass","enclosure",f"{inside} solids lie in the free cells, their own seats or their own wall cutouts")
    plate = {id for id,(mount,_) in roots.items() if mount is not None and mount.kind == "plate"}
    _wall_margin(ctx,a,[v for v in volumes if v.owner in plate and v.kind in BODY],shells)


def _interval_walls(ctx):
    return {id:wall for id,wall in ctx.inputs.enclosure.walls.items()
            if is_known(wall.thickness_mm) and wall.thickness_mm.value[0] != wall.thickness_mm.value[1]}


def _thick_solids(ctx):
    """The solids with every interval wall at its thick end, where what rides on a wall keeps its true relation to it."""
    source,enclosure = ctx.source,ctx.source.inputs.enclosure
    walls = {**enclosure.walls}
    for id in _interval_walls(ctx):
        thickness = walls[id].thickness_mm
        walls[id] = replace(walls[id],thickness_mm=replace(thickness,value=(thickness.value[1],)*2))
    return build_scene(replace(source.inputs,enclosure=replace(enclosure,walls=walls)),source.layout.placement,source.layout.splices).solids


def _thick(ctx,a,*volumes):
    """The same solids at the thick end of the wall they all ride on."""
    if not _interval_walls(ctx):
        return volumes
    a.rests_on(*volumes)
    solids = ctx.shared(_thick_solids)
    return tuple(solids[v.key] for v in volumes)


def _riders(ctx,volumes):
    """The interval wall each solid moves with, and the wall fitting it hangs on, None for the shell itself."""
    walls,box = _interval_walls(ctx),enclosure_id(ctx)
    riders = {f"{box}:{local}":(id,None) for id,wall in walls.items() for local in wall.shell_volume_ids.value or ()}
    for owner in {v.owner for v in volumes}:
        wall,root = _wall_of(ctx,owner)
        if wall is not None and wall.id in walls:
            riders.update((v.key,(wall.id,root)) for v in volumes if v.owner == owner)
    return riders


def _ride_together(one,two):
    """Whether two solids keep one relation over the whole thickness interval of a wall."""
    return one is not None and two is not None and one[0] == two[0] and (one[1] == two[1] or None in (one[1],two[1]))


def _coplanar(one,two,axis):
    x,y = g._extent(one,axis),g._extent(two,axis)
    return abs(x[0]-y[1]) <= RESIDUAL or abs(x[1]-y[0]) <= RESIDUAL


def _slot_margin(fastener,seat,point,end,axis,radius):
    """Radial margin inside the capsule swept by the mounting hole's diameter."""
    slot = g._sub(end,point)
    slot = g._sub(slot,g._scale(axis,g._dot(slot,axis)))
    size = g._dot(slot,slot)
    error = g._volume_error(fastener) + g._volume_error(seat) + g._roundoff(*point,*end,radius)
    def radial(p):
        d = g._sub(p,point)
        projected = g._sub(d,g._scale(axis,g._dot(d,axis)))
        t = 0. if size == 0. else min(1.,max(0.,g._dot(projected,slot)/size))
        return hypot(*g._sub(projected,g._scale(slot,t)))
    outside = g._overlap(fastener,seat)
    inside = g._overlap(fastener,seat,False)
    if outside is None:
        return None
    lo = radius-max(map(radial,outside.points()))-error
    hi = max(0.,lo) if inside is None else radius-max(map(radial,inside.points()))+error
    return m.IntervalBound(lo,hi)


def _mounting_passage(ctx,a,fastener,seat,point,index,hole):
    ids = (fastener.key,seat.key)
    definition = part(ctx,fastener.owner)
    path = part_ref(definition.id,"holes",index)
    diameter = a.fact(hole.diameter_mm,path+"/diameter_mm",ids)
    axis = a.fact(hole.axis,path+"/axis",ids)
    slot = None if hole.slot_end_mm is None else a.fact(hole.slot_end_mm,path+"/slot_end_mm",ids)
    if diameter is None or axis is None or hole.slot_end_mm is not None and slot is None:
        return
    frame = ctx.scene.frames[fastener.owner]
    direction = g._unit(g._rotate(frame,axis))
    if slot is None:
        side = g._unit(g._cross(min(_BASIS,key=lambda n:abs(g._dot(n,direction))),direction))
        basis = side,g._cross(direction,side),direction
        bore = m.PlacedVolume(f"{fastener.owner}:{hole.id}",fastener.owner,"cutout",m.Frame(point,basis),
                              m.Cylinder(_ZERO,_BASIS[2],diameter/2),_ZERO,(),())
        margin = g._passage_margin(fastener,seat,(bore,))
    else:
        margin = _slot_margin(fastener,seat,point,g.transform(frame,slot),direction,diameter/2)
    if margin is None:
        a.add("blocked",ids,"mounting fastener passage geometry is unresolved",refs=(path,*refs_of(fastener,seat)),point=point)
    elif margin.lo < -RESIDUAL:
        a.lower(margin,-RESIDUAL,ids,"fastener clearance through its mounting hole",
                refs=(path,*refs_of(fastener,seat)),point=point)


def _mating(ctx,a,one,two,patch,axis,opening=None):
    """Judge a body against its own seat, or two solids that share a declared patch."""
    ids = (one.key,two.key)
    refs = tuple(sorted({*refs_of(one,two),*(patch.fact_refs if patch is not None else ())}))
    fitting = one if two.owner == enclosure_id(ctx) else two
    shell = two if fitting is one else one
    if fitting.owner in ctx.inputs.rules.penetrations and wall_shell(ctx,wall_at(ctx,fitting.owner),shell):
        cutouts = _thick(ctx,a,*_cutouts(ctx,fitting.owner))
        margin = g._passage_margin(fitting,shell,cutouts) if cutouts else None
        if margin is not None and (patch is None or margin.lo >= -RESIDUAL):
            _through_wall(ctx,a,fitting,shell,cutouts)
            return
    for gap in g._volume_steps(one,two,inflated=False):
        if gap.lo > RESIDUAL or gap.hi < -RESIDUAL or gap.lo >= -RESIDUAL and gap.hi <= RESIDUAL:
            break
    if gap.lo > RESIDUAL:
        return
    if gap.lo >= -RESIDUAL and gap.hi <= RESIDUAL:
        if not any(_coplanar(one,two,n) for n in (axis,None if patch is None else patch.normal) if n is not None):
            a.add("fail",ids,"own-seat contact is not coplanar with the mating surface",observed=gap,limit=0.,unit="mm",refs=refs)
        return
    if gap.hi >= -RESIDUAL:
        a.add("blocked",ids,"seat clearance interval straddles zero",observed=gap,limit=0.,unit="mm",refs=refs)
        return
    if opening is not None:
        _mounting_passage(ctx,a,*opening)
        return
    if patch is None:
        a.add("fail",ids,"seat penetration or mating engagement exceeds allowance",observed=gap,limit=0.,unit="mm",refs=refs,
              point=one.frame.origin_mm)
        return
    margin,depth = g._engagement(one,two,patch)
    if depth.lo > patch.max_engagement_mm+RESIDUAL:
        a.add("fail",ids,"seat penetration or mating engagement exceeds allowance",observed=depth,limit=patch.max_engagement_mm,
              unit="mm",refs=refs,point=one.frame.origin_mm)
    elif margin.hi < -RESIDUAL:
        a.add("fail",ids,"penetration extends outside the exact mating patch",observed=margin,limit=0.,unit="mm",refs=refs,
              point=one.frame.origin_mm)
    elif margin.lo < -RESIDUAL or depth.hi > patch.max_engagement_mm+RESIDUAL:
        a.add("blocked",ids,"could not certify the exact mating engagement patch and depth",refs=refs)


def _mean_steps(steps,limit):
    """Decide a gap and measure it closely enough for the descriptive mean."""
    for bound in steps:
        if bound.hi-bound.lo <= .01 and (bound.lo >= limit or bound.hi < limit):
            break
    return bound


def body_gaps(ctx,a):
    nominal = rule_limit(ctx,a,"body_nominal_gap_mm","bodies")
    inflated = rule_limit(ctx,a,"body_inflated_gap_mm","bodies")
    patches = {frozenset((p.a_key,p.b_key)):p for p in ctx.scene.contact_patches}
    volumes,box = solids(ctx,a,HARD),enclosure_id(ctx)
    seats = {id:own_seat(ctx,id) for id in ctx.layout.placement.poses}
    for id,key in sorted(seats.items()):
        if key is not None and key not in ctx.scene.solids:
            a.add("fail",(id,key),"mounted on a seat that is not there",refs=("layout.json#"+pointer("placement","poses",id,"mount_id"),))
    holes = {f"{owner}:{h.fastener_id}":(j,h) for owner,key in seats.items() if key is not None and (p := part(ctx,owner)) is not None
             for j,h in enumerate(p.holes) if h.fastener_id is not None}
    riders,boxes = _riders(ctx,volumes),{v.key:g.bounds(v) for v in volumes}
    nominal_gaps = Clearances(a,nominal,"nominal body gap","body_nominal_gap") if nominal is not None else None
    inflated_gaps = Clearances(a,inflated,"inflated body gap","body_inflated_gap") if inflated is not None else None
    lugs = Clearances(a,0.,"lug or fastener clearance",strict=True)
    boxed = Clearances(a,0.,"clearance from a foreign enclosure seat",strict=True)
    shared = Clearances(a,0.,"clearance between two seats")
    plan = ctx.inputs.rules.protection
    fuse,holder = plan.main_fuse_instance_id,plan.main_holder_instance_id
    if fuse in ctx.scene.frames and not one_assembly(ctx,fuse,holder):
        a.add("fail",(fuse,holder),"main fuse and its holder are not at the mounts the schedule names for them with zero offset",
              refs=("layout.json#"+pointer("placement","poses",fuse),"schedule.json#"+pointer("instances",fuse,"mount_ids")))
    means,contacts = [],0
    own_lid = {f"{box}:{id}" for id in ctx.inputs.enclosure.lid_motion.moving_volume_ids}
    for one,two in combinations(volumes,2):
        if one.owner == two.owner and (
                one.kind != "lug" or two.kind != "lug" or (one.owner == box and (one.key in own_lid) != (two.key in own_lid))):
            continue
        if not shared_state(one,two):
            continue
        if one_assembly(ctx,one.owner,two.owner):
            continue
        ids = (one.key,two.key)
        patch = patches.get(frozenset(ids))
        mover = one if seats.get(one.owner) == two.key else two if seats.get(two.owner) == one.key else None
        opening = None
        if patch is None and mover is not None and mover.kind in ("lug","fastener"):
            seat = two if mover is one else one
            row = holes.get(mover.key) if mover.kind == "fastener" else None
            datum = mounting_datum(ctx,mover.owner,seat,row[1]) if row is not None else None
            if datum is None:
                mover = None
            else:
                opening = mover,seat,datum[0],*row
        together = _ride_together(riders.get(one.key),riders.get(two.key))
        if together:
            one,two = _thick(ctx,a,one,two)
        if patch is not None or mover is not None:
            _mating(ctx,a,one,two,patch,None if mover is None else ctx.scene.frames[mover.owner].basis[2],opening)
            continue
        gap = partial(g._volume_steps,one,two,inflated=False)
        report = {"refs":refs_of(one,two),"point":one.frame.origin_mm}
        seated = [v for v in (one,two) if v.kind == "mount_seat"]
        touch_only = (lugs if one.kind in ("lug","fastener") or two.kind in ("lug","fastener") else
                      shared if len(seated) == 2 else boxed if seated and seated[0].owner == box else None)
        if touch_only is not None:
            apart = 0. if together else g._aabb_gap(boxes[one.key],boxes[two.key])
            if apart > 0.:
                touch_only.far(apart,gap,ids,**report)
            else:
                touch_only.check(gap(),ids,**report)
        else:
            apart = nominal_gaps is not None and nominal_gaps.check(gap(),ids,**report)
            steps = g._volume_steps(one,two,inflated=True)
            bound = _mean_steps(steps,inflated or 0.)
            if inflated_gaps is not None:
                inflated_gaps.check(steps,ids,bound=bound,**report)
            if not seated:
                contacts += not apart and settle(gap(),0.,strict=True).hi <= 0.
                means.append(bound.lo)
    for clearances in (nominal_gaps,inflated_gaps,lugs,boxed,shared):
        if clearances is not None:
            clearances.report()
    if means:
        a.add("pass","bodies","mean certified inflated body gap",observed=fsum(means)/len(means),unit="mm",code="body_inflated_mean")
    a.add("pass","bodies","confirmed non-mating body contacts",observed=contacts,code="body_contact_count")


def _uv_inside(p,outline):
    n = len(outline)
    if n == 1:
        return p == outline[0]
    def cross(x,y):
        return (y[0]-x[0])*(p[1]-x[1])-(y[1]-x[1])*(p[0]-x[0])
    if n == 2:
        x,y = outline
        return cross(x,y) == 0 and all(min(f,g)<=v<=max(f,g) for f,g,v in zip(x,y,p))
    signs = [cross(x,y) for x,y in zip(outline,(*outline[1:],outline[0]))]
    return all(v>=0 for v in signs) or all(v<=0 for v in signs)


def board_mounts(ctx,a):
    children,box = {},enclosure_id(ctx)
    for id,pose in sorted(ctx.layout.placement.poses.items()):
        parent,mount = mount_for(ctx,id)
        if mount is None:
            a.add("fail",id,"pose names an unresolved mount")
            continue
        mounts = ctx.inputs.enclosure.fixed_mounts if parent == box else part(ctx,parent).mounts
        index = next(i for i,x in enumerate(mounts) if x is mount)
        path = "parts.json#"+pointer("enclosure","fixed_mounts",index) if parent == box else part_ref(part(ctx,parent).id,"mounts",index)
        outline = a.fact(mount.support_outline,path+"/support_outline",(id,mount.id),label="mount support")
        if outline is not None and not _uv_inside((pose.u_mm,pose.v_mm),outline):
            a.add("fail",(id,pose.mount_id),"mount datum lies outside its declared support locus",
                  refs=fact_refs(mount.support_outline,path+"/support_outline"))
        if mount.kind != "board":
            continue
        bodies = [v for v in ctx.scene.solids.values() if v.owner == id and v.kind in BODY]
        children.setdefault(parent,[]).extend(bodies)
        seat = ctx.scene.solids.get(f"{parent}:{mount.seat_id}")
        child = ctx.scene.frames.get(id)
        if seat is None or child is None:
            a.add("blocked",(id,mount.id),"physical PCB seat is unknown")
            continue
        for v in bodies:
            spans = [(g._extent(v,axis),g._extent(seat,axis)) for axis in child.basis[:2]]
            over = max(max(outer[0]-inner[0],inner[1]-outer[1]) for inner,outer in spans)
            if over > RESIDUAL:
                a.add("fail",(v.key,seat.key),"PCB child overhangs the physical board support",observed=over,limit=0.,unit="mm",
                      refs=refs_of(v,seat),point=child.origin_mm)
    threshold = rule_limit(ctx,a,"board_gap_mm","boards")
    if threshold is None:
        return
    clearances = Clearances(a,threshold,"PCB assembly gap")
    for group in children.values():
        for x,y in combinations(group,2):
            if x.owner != y.owner:
                clearances.check(g._volume_steps(x,y,inflated=True),(x.key,y.key),refs=refs_of(x,y),point=x.frame.origin_mm)
    clearances.report()


def _axial_midpoint(bodies,axis):
    lo,hi = g._extent(bodies[0],axis)
    for i in range(1,len(bodies)):
        a,b = g._extent(bodies[i],axis)
        lo,hi = min(lo,a),max(hi,b)
    return (lo+hi)/2.


def _fan_inlet(ctx,a,plan,path,host,fan,reserves):
    key = f"{host}:fan-inlet"
    if key not in reserves:
        a.add("fail",key,"fan inlet is not a required thermal reserve",refs=(path+"/required_reserve_ids",))
        return
    inlet = ctx.scene.solids.get(key)
    if inlet is None or inlet.kind != "reserve":
        return  # The missing required reserve is reported by thermal_interfaces.
    host_bodies,fan_bodies = [],[]
    for volume in ctx.scene.solids.values():
        if volume.kind != "body":
            continue
        if volume.owner == host:
            host_bodies.append(volume)
        elif volume.owner == fan:
            fan_bodies.append(volume)
    if not host_bodies or not fan_bodies:
        a.add("blocked",(host,fan),"body geometry for converter airflow is unresolved")
        return
    for body in fan_bodies:
        a.lower(g.contained(body,(inlet,),inflated=False),0.,(body.key,key),"nominal fan body clearance inside the inlet",
                refs=refs_of(body,inlet),point=body.frame.origin_mm)

    axes, axis_refs = {}, []
    for i,check in enumerate(plan.orientation_checks):
        owner = check.instance_id
        if owner not in (host,fan) or owner in axes:
            continue
        relation = check.worn_relation.value
        if (owner == host and relation == "collinear" or owner == fan and relation in ("parallel","antiparallel")):
            ref = path+pointer("orientation_checks",i,"local_axis")
            local = a.fact(check.local_axis,ref,owner)
            axis_refs.append(ref)
            axes[owner] = None if local is None else g._unit(g._rotate(ctx.scene.frames[owner],local))
    if host not in axes or fan not in axes:
        a.add("blocked",(host,fan),"fin channel axis or fan flow axis is not declared",refs=(path+"/orientation_checks",))
        return
    channels,flow = axes[host],axes[fan]
    if channels is None or flow is None:
        return
    cosine = abs(g._dot(channels,flow))
    if cosine < 1.-1e-10:
        angle = atan2(hypot(*g._cross(channels,flow)),cosine)
        a.add("fail",(fan,host),"fan flow axis crosses the fin channels",observed=angle,unit="rad",refs=axis_refs)
        return
    distance = _axial_midpoint(host_bodies,flow)-_axial_midpoint(fan_bodies,flow)
    refs = (*axis_refs,*refs_of(*host_bodies,*fan_bodies))
    if distance < RESIDUAL:
        a.add("fail",(fan,host),"fan flow does not point toward the converter",observed=distance,limit=RESIDUAL,unit="mm",refs=refs)
    else:
        a.add("pass",(fan,host),"fan flow points toward the converter",observed=distance,unit="mm",refs=refs)


def thermal_interfaces(ctx,a):
    t = ctx.inputs.rules.thermal
    path = "rules.json#/thermal"
    installed = a.fact(t.installed_state,path+"/installed_state",t.id)
    required = a.fact(t.required_instance_ids,path+"/required_instance_ids",t.id)
    reserves = a.fact(t.required_reserve_ids,path+"/required_reserve_ids",t.id)
    by_role = {x.role:id for id,x in ctx.inputs.schedule.instances.items()}
    for role in ("conv_24v","fan",*(("thermal_spreader",) if installed=="base_fan_with_spreader" else ())):
        id = by_role.get(role)
        if id is None or required is not None and id not in required:
            a.add("fail",role,"required cooling component is not scheduled and installed")
        elif id not in ctx.scene.frames:
            a.add("blocked",id,"cooling component frame is unknown")
        elif role == "conv_24v":
            _,mount = mount_for(ctx,id)
            frame = ctx.scene.frames[id]
            if mount is None or mount.kind != "plate" or frame.basis[2][2] <= 0.:
                a.add("fail",id,"WG needs its plate mount with fins toward the lid",point=frame.origin_mm)
    for key in reserves or ():
        solid = ctx.scene.solids.get(key)
        if solid is None or solid.kind != "reserve":
            a.add("fail",key,"required thermal reserve is absent",refs=(path+"/required_reserve_ids",))
        else:
            a.rests_on(solid)
    host,fan = by_role.get("conv_24v"),by_role.get("fan")
    if required is not None and reserves is not None and all(id in required and id in ctx.scene.frames for id in (host,fan)):
        _fan_inlet(ctx,a,t,path,host,fan,reserves)
    for i,c in enumerate(t.contact_checks):
        x,y = (ctx.scene.solids.get(k) for k in (c.a_face_id,c.b_face_id))
        cid = (c.a_face_id,c.b_face_id)
        pth = path+pointer("contact_checks",i)
        axis = a.fact(c.match_axis,pth+"/match_axis",cid)
        area = a.fact(c.overlap_min_mm2,pth+"/overlap_min_mm2",cid)
        gap = a.fact(c.gap_range_mm,pth+"/gap_range_mm",cid)
        if x is None or y is None:
            a.add("blocked",cid,"thermal contact face is unknown")
        elif axis is not None and area is not None and gap is not None:
            square = all(isinstance(v.solid,m.Box) and g._cardinal(v.frame) for v in (x,y))
            if not square or axis not in (*_BASIS,*(tuple(-u for u in w) for w in _BASIS)):
                a.add("blocked",cid,"cannot certify rectangular thermal contact in the specified plane",refs=refs_of(x,y))
                continue
            sides = [n for n in _BASIS if g._dot(n,axis)==0.]
            overlaps = [max(0.,min(p[1],q[1])-max(p[0],q[0])) for n in sides for p,q in [(g._extent(x,n),g._extent(y,n))]]
            observed = overlaps[0]*overlaps[1]
            axial = g._extent(y,axis)[0]-g._extent(x,axis)[1]
            if observed < area or not gap[0]<=axial<=gap[1]:
                a.add("fail",cid,"thermal contact area or gap is out of range",observed=observed,limit=area,unit="mm2",refs=refs_of(x,y))


def thermal_orientation(ctx,a):
    worn = ctx.inputs.enclosure.worn_frames.get(ctx.layout.placement.up_side)
    up = None if worn is None or worn.basis.value is None else worn.basis.value[1]
    if up is None:
        a.add("blocked","wearer","worn up direction is unknown")
    for i,c in enumerate(ctx.inputs.rules.thermal.orientation_checks):
        path = "rules.json#/thermal"+pointer("orientation_checks",i)
        id = c.instance_id
        axis = a.fact(c.local_axis,path+"/local_axis",id)
        relation = a.fact(c.worn_relation,path+"/worn_relation",id)
        maximum = a.fact(c.max_deviation_rad,path+"/max_deviation_rad",id)
        frame = ctx.scene.frames.get(id)
        if frame is None:
            a.add("blocked",id,"thermal axis frame is unresolved")
        elif None not in (up,axis,relation,maximum):
            cosine = max(-1.,min(1.,g._dot(g._unit(g._rotate(frame,axis)),g._unit(up))))
            dev = {"parallel":acos(cosine),"antiparallel":acos(-cosine),"collinear":acos(abs(cosine)),
                   "perpendicular":asin(abs(cosine))}[relation]
            a.upper(m.IntervalBound(dev,dev),maximum,id,"thermal orientation",unit="rad",point=frame.origin_mm)


def _panel_rating(ctx,a,id,p,quantity,applies,bound,*,label=None,condition=None,assumed=False):
    """A rating of a fitting; one that is unknown is reported, unless a written assumption already stands in for it."""
    rid,r = rating_limit(p,quantity,applies)
    if r is None:
        if not assumed:
            a.add("blocked",id,f"{quantity} {applies} documentation is missing")
        return None
    f = r.conditions.get(condition) if condition is not None else getattr(r,bound)
    path = part_ref(p.id,"ratings",rid,"conditions",condition) if condition is not None else part_ref(p.id,"ratings",rid,bound)
    if assumed:
        return None if f is None else a.fact(f,path,id,label=label,null=None)
    exception = None
    if f is not None and f.value is None:
        scope = m.ExceptionScope(quantity,applies,"condition" if condition else bound,condition,f.source_id,None)
        exception = catalogue.match_exception(ctx.source.inputs,id,scope)
    if exception is not None:
        a.add("provisional",id,f"{label or quantity} unknown; scoped {exception.decision_source_id} exception",
              refs=fact_refs(f,path),rating=m.RatingFinding(id,scope,None,None,"provisional"))
        return None
    return a.fact(f,path,id,label=label)


def sealing(ctx,a):
    shell = enclosure_id(ctx)
    p = part(ctx,shell)
    if p is not None:
        code = _panel_rating(ctx,a,shell,p,"ingress_code","whole_part","code",label="enclosure sealing code")
        if code is not None and (len(code)<4 or not code.startswith("IP6") or code[3] not in "56789"):
            a.add("fail",shell,"enclosure is not a sealed dust-tight box")
    expected = {f"{id}:{p.cutout_id}" for id,p in ctx.inputs.rules.penetrations.items()}
    expected |= {f"{id}:cutout-flat" for id,p in ctx.inputs.rules.penetrations.items() if p.cutout_flat_u_mm is not None}
    for v in ctx.scene.solids.values():
        if v.kind == "cutout" and v.key not in expected:
            a.add("fail",v.key,"unapproved open slot, vent or shell penetration",refs=v.fact_refs,point=v.frame.origin_mm)
    for key in sorted(expected):
        if key in ctx.scene.solids:
            a.rests_on(ctx.scene.solids[key])
        else:
            a.add("blocked",key,"wall cutout geometry is unknown")
    breather = [id for id,i in ctx.inputs.schedule.instances.items() if i.role=="breather"]
    if len(breather) != 1:
        a.add("fail","enclosure","sealed arrangement requires one membrane breather")
    for id in breather:
        p = part(ctx,id)
        if p is not None:
            v = _panel_rating(ctx,a,id,p,"ingress_code","whole_part","code",label="membrane",condition="membrane")
            if v is not None and not v:
                a.add("fail",id,"breather is an open vent, not a membrane fitting")
    for id,i in sorted(ctx.inputs.schedule.instances.items()):
        if i.role == "fan":
            bodies = tuple(v for v in ctx.scene.solids.values() if v.owner==id and v.kind in BODY)
            for v in bodies:
                inside = settle(g._contained_steps(v,ctx.scene.free_cells,inflated=False),0.)
                a.lower(inside,0.,v.key,"fan must recirculate inside sealed free space",refs=v.fact_refs)


def worn_walls(ctx,a):
    up = _FACES.get(ctx.layout.placement.up_side)
    if up is None or abs(up[2]) > 0.:
        a.add("fail",ctx.layout.placement.up_side,"worn up side must be a perimeter wall")
        return
    right = (up[1],-up[0],0.)
    relation = {up:"up",tuple(-x for x in up):"down",right:"right",tuple(-x for x in right):"left",
                _FACES["LID"]:"lid",_FACES["FLOOR"]:"floor"}
    for id,p in sorted(ctx.inputs.rules.penetrations.items()):
        allowed = a.fact(p.permitted_worn_faces,"rules.json#"+pointer("penetrations",id,"permitted_worn_faces"),id)
        wall = wall_at(ctx,id)
        face = relation.get(_FACES.get(wall.id)) if wall is not None else None
        forced = _FORCED_FACES.get(p.role)
        if face is None or forced is not None and face != forced or allowed is not None and face not in allowed:
            a.add("fail",(id,wall.id if wall is not None else "unmounted"),f"fitting is on forbidden worn face {face}")


def _wall_rim(ctx,a,id,wall,cutouts):
    path = "parts.json#"+pointer("enclosure","walls",wall.id)
    outline = a.fact(wall.drillable_uv,path+"/drillable_uv",id)
    edge = a.fact(wall.min_edge_mm,path+"/min_edge_mm",id)
    basis = a.fact(wall.inner_surface.basis,path+"/inner_surface/basis",id)
    origin = a.fact(wall.inner_surface.origin_mm,path+"/inner_surface/origin_mm",id)
    if None in (outline,edge,basis,origin):
        return
    if len(outline)<3:
        a.add("fail",(id,wall.id),"wall drillable outline is not a polygon",refs=(path+"/drillable_uv",))
        return
    twice_area = fsum(x[0]*y[1]-x[1]*y[0] for x,y in zip(outline,(*outline[1:],outline[0])))
    if not twice_area:
        a.add("fail",(id,wall.id),"wall drillable outline has zero area",refs=(path+"/drillable_uv",))
        return
    for x,y in zip(outline,(*outline[1:],outline[0])):
        dx,dy = (y[0]-x[0],y[1]-x[1])
        if dx==dy==0.:
            continue
        sign = 1. if twice_area > 0 else -1.
        u,v = sign*dy/hypot(dx,dy),-sign*dx/hypot(dx,dy)
        world = tuple(u*p+v*q for p,q in zip(basis[0],basis[1]))
        projections = [g._extent(c,world)[1] for c in cutouts]
        projected = min(projections)
        distance = u*x[0]+v*x[1]+g._dot(origin,world)-projected
        numeric = max(g._volume_error(c) for c in cutouts)+g._roundoff(*origin,*x,*y,projected)
        # Support of an intersection is no greater than either support.
        if distance-numeric >= edge:
            continue
        limiting = min(cutouts,key=lambda c: g._extent(c,world)[1])
        circular = next((c for c in cutouts if isinstance(c.solid,m.Cylinder)),None)
        if len(cutouts)==2 and circular is not None:
            flat = next(c for c in cutouts if c is not circular)
            winding = flat.frame.basis
            d = tuple(g._dot(world,w) for w in winding)
            s = circular.solid
            flat_u = flat.solid.hi_mm[0]
            center_u,center_v = s.a_mm[:2]
            reach = hypot(*d[:2])
            natural = center_u+s.radius_mm*d[0]/reach if reach else center_u
            if natural > flat_u:
                square = s.radius_mm**2-(flat_u-center_u)**2
                error_sq = g._roundoff(s.radius_mm**2,(flat_u-center_u)**2)
                free_v = max(0.,square)**.5
                numeric += (max(0.,square+error_sq)**.5-max(0.,square-error_sq)**.5)*abs(d[1])
                projected = g._dot(flat.frame.origin_mm,world)+flat_u*d[0]+center_v*d[1]+free_v*abs(d[1])
                distance = u*x[0]+v*x[1]+g._dot(origin,world)-projected
        a.lower(g._enclose(distance,distance,numeric),edge,(id,wall.id),"hole-to-wall edge",refs=limiting.fact_refs)


def penetrations(ctx,a):
    placed = {} if ctx.scene is None else ctx.scene.solids
    portals = {} if ctx.scene is None else ctx.scene.portals
    roles = {"gland_mast":"pg16","gland_leg":"pg16","gland_key":"pg16","gland_bat":"pg16",
             "usb_passthrough":"usb_cap","breather":"breather","master_switch":"switch"}
    for id,inst in sorted(ctx.inputs.schedule.instances.items()):
        if inst.role in roles and id not in ctx.inputs.rules.penetrations:
            a.add("fail",id,"required wall penetration is absent")
        if inst.role in ("dt6_box","dt8_box","dt6_harness","dt8_harness"):
            _,mount = mount_for(ctx,id)
            if mount is None or mount.kind == "wall":
                a.add("fail",id,"DT housing must be inline, not bulkhead-mounted")
    for id,p in sorted(ctx.inputs.rules.penetrations.items()):
        path = "rules.json#"+pointer("penetrations",id)
        pdef = part(ctx,id)
        wall = wall_at(ctx,id)
        if wall is None or pdef is None:
            a.add("fail",id,"wall fitting lacks its declared wall mount or part")
            continue
        interface = a.fact(p.interface,path+"/interface",id)
        if interface is not None and roles.get(role(ctx,id)) != interface:
            a.add("fail",id,"fitting uses an incompatible wall interface")
        wall_path = "parts.json#"+pointer("enclosure","walls",wall.id,"thickness_mm")
        decision = ctx.inputs.approval.assumed_panel_fit.get(id)
        unknown = "blocked" if decision is None else None
        accepted = a.fact(p.wall_thickness_mm,path+"/wall_thickness_mm",id,label="accepted panel range",null=unknown)
        thickness = a.fact(wall.thickness_mm,wall_path,(id,wall.id),label="wall thickness",null=unknown)
        assumed = decision is not None and None in (accepted,thickness)
        if assumed:
            a.add("provisional",(id,wall.id),"wall fit not checked",
                  refs=("approval.json#"+pointer("assumed_panel_fit",id),"sources.json#"+pointer("sources",decision),
                        path+"/wall_thickness_mm",wall_path))
        if accepted is not None and thickness is not None and not accepted[0]<=thickness[0]<=thickness[1]<=accepted[1]:
            a.add("fail",(id,wall.id),"documented wall thickness is outside the accepted panel range",
                  observed=m.IntervalBound(*thickness),limit=accepted[0] if thickness[0]<accepted[0] else accepted[1],unit="mm",
                  refs=fact_refs(wall.thickness_mm,wall_path))
        # An assumed fit covers a range the maker does not give either; one the maker does give still has to hold.
        no_range = assumed and accepted is None
        low = _panel_rating(ctx,a,id,pdef,"wall_thickness_mm","panel","min",label="manufacturer panel minimum",assumed=no_range)
        high = _panel_rating(ctx,a,id,pdef,"wall_thickness_mm","panel","max",label="manufacturer panel maximum",assumed=no_range)
        if accepted is None and thickness is not None and (low is not None and thickness[0] < low or high is not None and thickness[1] > high):
            a.add("fail",(id,wall.id),"documented wall thickness is outside the manufacturer limits",
                  observed=m.IntervalBound(*thickness),limit=low if low is not None and thickness[0] < low else high,unit="mm",
                  refs=fact_refs(wall.thickness_mm,wall_path))
        if accepted is not None and (low is not None and low != accepted[0] or high is not None and high != accepted[1]):
            a.add("fail",(id,wall.id),"accepted panel range contradicts the manufacturer limits",observed=m.IntervalBound(*accepted),unit="mm")
        a.fact(p.installed_interior_mm,path+"/installed_interior_mm",id,null="provisional",
               label="modelled fitting is clear; installed nut, seal and relief unchecked")
        for j,hole in enumerate(pdef.holes):
            for field in ("centre_mm","diameter_mm"):
                a.fact(getattr(hole,field),part_ref(pdef.id,"holes",j,field),(id,hole.id),label="penetration hole")
        cut = placed.get(f"{id}:{p.cutout_id}")
        cutouts = [] if cut is None else [cut]
        flat = placed.get(f"{id}:cutout-flat")
        if interface=="usb_cap":
            a.fact(p.cutout_flat_u_mm,path+"/cutout_flat_u_mm",id,label="USB cutout flat")
            if flat is not None:
                cutouts.append(flat)
            else:
                a.add("blocked",id,"USB flat profile is unknown",refs=(path+"/cutout_flat_u_mm",))
        if cut is None:
            a.add("blocked",id,"wall cutout geometry is unknown",refs=(path+"/cutout_id",))
        else:
            _wall_rim(ctx,a,id,wall,cutouts)
            if isinstance(cut.solid,m.Cylinder):
                measured_holes = [(j,h) for j,h in enumerate(pdef.holes) if h.diameter_mm.value is not None]
                for j,h in measured_holes:
                    d = h.diameter_mm.value
                    if cut.solid.radius_mm*2 < d:
                        a.add("fail",(id,h.id),"wall cutout is smaller than the required fitting hole",
                              observed=cut.solid.radius_mm*2,limit=d,unit="mm",
                              refs=(*cut.fact_refs,*fact_refs(h.diameter_mm,part_ref(pdef.id,"holes",j,"diameter_mm"))))
        code = _panel_rating(ctx,a,id,pdef,"ingress_code","whole_part","code",label="fitting ingress code")
        permitted = ("IP68","IP69") if interface=="pg16" else ("IP67","IP68","IP69")
        if code is not None and code not in permitted:
            a.add("fail",id,"fitting ingress rating does not meet its sealing requirement")
        if interface == "usb_cap":
            capped = _panel_rating(ctx,a,id,pdef,"ingress_code","whole_part","code",condition="capped",label="USB cap")
            if capped is False:
                a.add("fail",id,"USB fitting is not capped")
        if interface == "pg16":
            outside = _panel_rating(ctx,a,id,pdef,"clamp_od_mm","contact","max",label="gland maximum jacket OD")
            inside = _panel_rating(ctx,a,id,pdef,"clamp_od_mm","contact","min",label="gland minimum jacket OD")
            if p.portal_id is None or f"{id}:{p.portal_id}" not in portals:
                a.add("blocked",id,"gland passage portal is unknown")
            bundles = tuple(v for v in ctx.inputs.rules.bundles.values() if v.mount_instance_id==id)
            if not bundles:
                a.add("blocked",id,"gland jacket and scheduled passage are unknown")
            for bundle in bundles:
                f = bundle.sleeve_od_mm
                bpath = "rules.json#"+pointer("bundles",bundle.id)
                subjects = (id,bundle.id)
                od = None
                if f is not None:
                    jacket = a.fact(f,bpath+"/sleeve_od_mm",subjects)
                    if jacket is not None:
                        od = (jacket,jacket)
                else:
                    members = a.fact(bundle.member_ids,bpath+"/member_ids",subjects)
                    jacket = relief_jacket(ctx,bundle)
                    if jacket is not None:
                        # K20: a relief lane. The gland clamps the sleeve around these wires, which is judged on its own.
                        a.add("pass",(*subjects,jacket),"relief lane inside a sleeved bundle needs no jacket diameter",refs=(bpath,))
                        continue
                    c = ctx.inputs.schedule.conductors.get(members[0]) if members is not None and len(members)==1 else None
                    profile = ctx.inputs.wire_profiles.get(c.profile_id.value) if c is not None else None
                    if profile is None:
                        a.add("blocked",subjects,"gland clamp needs a known single jacket or sleeve OD")
                    else:
                        ppath = "parts.json#"+pointer("wire_profiles",profile.id)
                        mean = a.fact(profile.od_mm,ppath+"/od_mm",subjects)
                        tolerance = a.fact(profile.od_tolerance_mm,ppath+"/od_tolerance_mm",subjects)
                        if mean is not None and tolerance is not None:
                            od = (mean-tolerance,mean+tolerance)
                if od is not None and inside is not None and outside is not None and not inside<=od[0]<=od[1]<=outside:
                    a.add("fail",subjects,"jacket OD is outside gland clamp limits",observed=m.IntervalBound(*od),
                          limit=inside if od[0]<inside else outside,unit="mm")