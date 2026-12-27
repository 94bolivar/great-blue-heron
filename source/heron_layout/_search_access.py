"""Placement-only proofs for reserves and the fixed hardware in service strokes."""

from __future__ import annotations

from collections import defaultdict
from math import hypot, pi

from . import geometry as g, model as m, starts


_HARD = frozenset((*starts._BODY, 'mount_seat', 'lug', 'fastener'))
_OBSTACLES = _HARD | {'external_keepout'}
_ACCESS = frozenset(('switch_reach', 'dt_hand', 'dt_withdrawal', 'restraint', 'usb_access',
                     'battery_access', 'battery_release', 'strap_access', 'breather_exposure'))
_FUSE = frozenset(('cover_remove', 'carrier_open', 'blade_pull'))
_WITHDRAWAL = _FUSE | {'nano_unplug', 'nano_lift', 'antenna', 'sd_extract', 'lvd_adjust'}
_EPS = 1.e-7


def _proof(steps, limit=0.):
    for bound in steps:
        if bound.lo >= limit or bound.hi < limit:
            return bound
    return bound


def _failure(code, subjects, message, *, bound=None, limit=None, volume=None, refs=(), unit='mm'):
    gate = 'V-2' if code == 'screen_reserve' else 'V-4' if code == 'screen_access' else 'V-7'
    return m.Issue(code, gate, (), tuple(subjects), bound, limit, unit if limit is not None else None,
                   (*refs, *(() if volume is None else volume.fact_refs)),
                   None if volume is None else volume.frame.origin_mm, message, None)


def _resolved(motion):
    return motion is not None and motion.axis != g._ZERO and (
        motion.travel_mm if motion.kind == 'translate' else motion.sweep_rad) is not None


def _pose(volume, changes):
    for keys, frame in changes:
        if volume.key in keys:
            volume = g._move(volume, frame)
    return volume


class _Access:
    def __init__(self, world, hard, seats, assemblies, box):
        self.scene, self.inputs, self.case = world, world.inputs, box
        self.poses, self.seats, self.assemblies = world.placement.poses, seats, assemblies
        self.lid = world.motions.get(f'{box}:{self.inputs.enclosure.lid_motion.id}')
        self.obstacles = (*hard, *((v, g.bounds(v)) for v in world.solids.values() if v.kind == 'external_keepout'))
        self.by_state = {}
        self.poses_at = {}
        self.parts = {id: self.inputs.parts.get(x.part_id.value) for id, x in self.inputs.schedule.instances.items()}
        self.roles = {id: x.role for id, x in self.inputs.schedule.instances.items()}
        self.walls = {w.mount_id: w for w in self.inputs.enclosure.walls.values()}
        self.children = defaultdict(list)
        for id, pose in self.poses.items():
            self.children[pose.mount_id.partition(':')[0]].append(id)
        base = {f'{box}:{v.id}' for v in self.inputs.enclosure.base_free_cells}
        cells = [v for v in world.free_cells if v.key in base]
        self.rim = max((g._extent(v, g._AXES[2])[1] for v in cells), default=None) if len(cells) == len(base) else None

    def order(self, key):
        done, active, order = set(), {key}, []

        def visit(id):
            if id in active or id not in self.scene.services:
                return id
            if id not in done:
                active.add(id)
                for parent in self.scene.services[id].order_after:
                    if (bad := visit(parent)) is not None:
                        return bad
                active.remove(id)
                done.add(id)
                order.append(id)
            return None

        for parent in self.scene.services[key].order_after:
            if (bad := visit(parent)) is not None:
                return tuple(order), bad
        return tuple(order), None

    def location(self, key, predecessors):
        cached = self.poses_at.get(key)
        if cached is not None:
            return cached
        s = self.scene.services[key]
        lid = self.lid
        changes = []
        if s.state == 'lid_open' and _resolved(lid):
            changes.append((frozenset(lid.moving_volume_keys), g._motion_frame(lid, 1.)))
        removed = set()
        for id in predecessors:
            service = self.scene.services[id]
            motion = self.scene.motions.get(service.motion_id)
            if not _resolved(motion):
                continue
            travel = service.min_travel_mm
            if service.kind == 'cover_remove' and motion.kind == 'translate' and (
                    travel is None or travel.value is not None and motion.travel_mm >= travel.value):
                removed.update(motion.moving_volume_keys)
            else:
                changes.append((frozenset(motion.moving_volume_keys), g._motion_frame(motion, 1.)))
        result = tuple(changes), frozenset(removed)
        self.poses_at[key] = result
        return result

    def occupants(self, owner, service):
        if service.kind == 'tool' and service.clear_to == 'datum' and self.roles.get(owner) == 'mount_rail':
            stack = list(self.children[owner]); guests = {owner}
            while stack:
                child = stack.pop()
                if child not in guests:
                    guests.add(child)
                    stack.extend(self.children[child])
            return guests
        if service.kind not in _ACCESS:
            return {owner}
        root = owner
        while root in self.poses and (host := self.poses[root].mount_id.partition(':')[0]) in self.poses:
            root = host
        if service.kind == 'restraint' and root == owner and (self.roles.get(owner) or '').startswith('gland_'):
            return {owner}
        names = {self.assemblies[id] for id in (owner, *self.children[owner]) if id in self.assemblies}
        guests = {owner, *(id for id, name in self.assemblies.items() if name in names)}
        if root in self.inputs.rules.penetrations:
            guests.add(root)
        return guests

    def wall(self, owner):
        p = self.poses.get(owner)
        return self.walls.get(p.mount_id) if p is not None else None

    def bearing(self, reserve, obstacle, service):
        owner = reserve.owner
        if obstacle.owner == self.case and owner in self.inputs.rules.penetrations:
            wall = self.wall(owner)
            if wall is not None and wall.inner_surface.basis.value is not None and (
                    obstacle.key.partition(':')[2] in (wall.shell_volume_ids.value or ())):
                n = g._scale(wall.inner_surface.basis.value[2], -1.)
                if g._extent(reserve, n)[0] >= g._extent(obstacle, n)[1] - _EPS:
                    return n
        if obstacle.key != self.seats.get(owner) or service is not None and service.kind == 'tool':
            return None
        frame = self.scene.frames.get(owner)
        if frame is not None:
            n = frame.basis[2]
            if abs(g._extent(obstacle, n)[1] - g._dot(frame.origin_mm, n)) <= _EPS:
                return n
        return None

    def own_tool_seat(self, column, seat, service):
        if service is None or service.kind != 'tool' or seat.kind != 'mount_seat' or service.axis is None:
            return False
        axis = service.axis.value
        owner, _, local = service.target_id.partition(':')
        part = self.parts.get(owner)
        frame = self.scene.frames.get(owner)
        if axis is None or owner != column.owner or part is None or frame is None:
            return False
        hole = next((h for h in part.holes if local in (h.id, h.fastener_id)), None)
        if hole is None or hole.pilot_only.value is True or hole.centre_mm.value is None:
            return False
        p, n = g.transform(frame, hole.centre_mm.value), frame.basis[2]
        plane = g._dot(frame.origin_mm, n)
        return (g._dot(axis, n) > 0. and abs(g._extent(seat, n)[1] - plane) <= _EPS
                and abs(g._dot(p, n) - plane) <= _EPS and g._point_solid(seat, p, False).hi <= _EPS
                and g._extent(column, n)[0] >= plane - _EPS)

    def still(self, state, changes):
        token = state, changes
        found = self.by_state.get(token)
        if found is None:
            result = []
            for volume, box in self.obstacles:
                if state is not None and state not in volume.states:
                    continue
                moved = _pose(volume, changes)
                result.append((moved, box if moved is volume else g.bounds(moved)))
            found = self.by_state[token] = tuple(result)
        return found

    def reserve(self, volume, *, key=None, order=(), guests=(), bounds=(), code='screen_reserve'):
        s = self.scene.services.get(key)
        changes, removed = self.location(key, order) if s is not None else ((), frozenset())
        installed = self.scene.motions.get(s.motion_id) if s is not None else None
        excluded = set(removed).union(bounds)
        if installed is not None:
            excluded.update(installed.moving_volume_keys)
        allowed = {volume.owner, *guests}
        if s is not None:
            allowed.update(self.occupants(key.partition(':')[0], s))
        v = _pose(volume, changes)
        space = g.bounds(v)
        for w, box in self.still(None if s is None else s.state, changes):
            if (w.key in excluded or w.owner in allowed and w.kind != 'external_keepout'
                    or s is None and not any(state in w.states for state in v.states)
                    or g._aabb_gap(space, box) > 0.):
                continue
            if w.key == self.seats.get(v.owner) and self.own_tool_seat(v, w, s):
                continue
            normal = self.bearing(v, w, s)
            bound = (_proof(g._volume_steps(v, w, inflated=True)) if normal is None
                     else starts._reserve_gap(v, w, normal))
            if bound.hi < 0.:
                return _failure(code, (v.key, w.key), 'unrelated solid occupies the required clearance',
                                volume=v, bound=bound, limit=0., refs=w.fact_refs)
        return None

    def tool(self, key, s, column):
        owner = column.owner
        wall = owner in self.inputs.rules.penetrations and self.wall(owner) is not None
        if s.clear_to == 'exterior' and not wall or (
                s.clear_to == 'datum' and self.roles.get(owner) not in ('enclosure', 'mount_rail') and not wall):
            return _failure('screen_tool', (key, column.key), 'tool has no permitted approach', volume=column)
        axis = None if s.axis is None else s.axis.value
        if axis is None:
            return None
        if axis == g._ZERO:
            return _failure('screen_tool', (key,), 'tool approach has no axis', volume=column)
        if s.clear_to == 'rim':
            if axis[2] <= 0.:
                return _failure('screen_tool', (column.key,), 'tool axis points away from the rim', volume=column)
            top = g._extent(column, g._AXES[2])[1]
            if self.rim is not None and top < self.rim - _EPS:
                return _failure('screen_tool', (column.key,), 'tool column stops below the rim',
                                volume=column, bound=m.IntervalBound(top, top), limit=self.rim)
        part, frame = self.parts.get(owner), self.scene.frames.get(owner)
        host, _, local = s.target_id.partition(':')
        target = self.scene.solids.get(s.target_id)
        terminal, point, hole_axis = None, None, None
        if part is not None and frame is not None and owner == host:
            terminal = next((t for t in part.terminals if t.id == local), None)
            if terminal is not None and terminal.contact_mm.value is not None:
                point = g.transform(frame, terminal.contact_mm.value)
            elif terminal is None:
                hole = next((h for h in part.holes if local in (h.id, h.fastener_id)), None)
                if hole is not None:
                    if hole.centre_mm.value is None:
                        return None
                    point = g.transform(frame, hole.centre_mm.value)
                    if hole.axis.value is not None:
                        hole_axis = g._unit(g._rotate(frame, hole.axis.value))
        fastener = target is not None and target.owner == owner and target.kind == 'fastener'
        if point is None and fastener:
            point = _centre(target)
        if isinstance(column.solid, m.Cylinder):
            a, b = (g.transform(column.frame, p) for p in (column.solid.a_mm, column.solid.b_mm))
            if g._dot(g._sub(b, a), axis) < 0.:
                a, b = b, a
            origin, direction = a, g._unit(g._sub(b, a))
        else:
            direction = g._unit(axis)
            centre = _centre(column)
            origin = g._add(centre, g._scale(direction, g._extent(column, direction)[0] - g._dot(centre, direction)))
        if point is not None:
            if hole_axis is not None and hypot(*g._cross(direction, hole_axis)) > _EPS:
                return _failure('screen_tool', (key, column.key), 'tool column is not parallel to its mounting hole', volume=column)
            if hypot(*g._cross(g._sub(point, origin), direction)) > _EPS:
                return _failure('screen_tool', (key, column.key), 'tool column misses its target axis', volume=column)
        pen = self.inputs.rules.penetrations.get(owner)
        targets = ()
        if wall and s.target_id == f'{owner}:{pen.cutout_id}' and (target is None or target.kind == 'cutout'):
            targets = tuple(v for v, _ in self.obstacles if v.owner == owner and v.kind in _HARD)
        elif target is not None and target.owner == owner and target.kind in _HARD:
            targets = (target,)
        elif terminal is not None:
            keys = {f'{owner}:{part}' for opt in terminal.options for part in opt.occupied_volume_ids}
            targets = tuple(v for v, _ in self.obstacles if v.owner == owner and v.key in keys and v.kind in _HARD)
        if targets:
            reach = tuple(_proof(g._volume_steps(column, v, inflated=False), _EPS) for v in targets)
        else:
            reach = () if point is None else (g._point_solid(column, point, False),)
        if not reach or min(b.lo for b in reach) <= _EPS:
            return None
        if point is not None and (terminal is not None or fastener) and g._point_solid(column, origin, False).hi <= _EPS:
            screw = _centre(target) if fastener else point
            if any(v.owner == owner and v.kind == 'body' and g._point_solid(v, screw, False).hi < 0.
                   and g._point_solid(v, origin, False).hi <= _EPS for v, _ in self.obstacles):
                return None
        return _failure('screen_tool', (key, column.key, s.target_id), 'tool column does not reach its target',
                        volume=column, bound=m.IntervalBound(min(b.lo for b in reach), min(b.hi for b in reach)), limit=0.)

    def sweep(self, label, moving, obstacles, motion, code):
        for item in moving:
            broad = g._swept_box(item, motion)
            at_rest = g.bounds(item) if motion.kind == 'hinge' else None
            for other, box in obstacles:
                if g._aabb_gap(broad, box) > 0.:
                    continue
                if at_rest is not None and _opens_clear(at_rest, box, motion):
                    continue
                if motion.kind == 'translate' and self.seats.get(item.owner) == other.key:
                    axis = self.scene.frames[item.owner].basis[2]
                    if (g._dot(g._unit(motion.axis), axis) * motion.travel_mm >= -_EPS
                            and g._extent(item, axis)[0] >= g._extent(other, axis)[1] - _EPS):
                        continue
                bound = _proof(g._sweep_steps(item, motion, other))
                if bound.hi < 0.:
                    return _failure(code, (label, other.key), 'hardware interrupts required service motion', volume=item,
                                    bound=bound, limit=0., refs=(*motion.fact_refs, *other.fact_refs))
        return None

    def withdrawal(self, key, service, order):
        motion = self.scene.motions.get(service.motion_id)
        if motion is not None and motion.axis == g._ZERO and (
                motion.travel_mm if motion.kind == 'translate' else motion.sweep_rad) is not None:
            return _failure('screen_service', (key,), 'service motion has no axis', refs=motion.fact_refs)
        if not _resolved(motion):
            return None
        travel = None if service.min_travel_mm is None else service.min_travel_mm.value
        if travel is not None and motion.kind == 'translate' and motion.travel_mm < travel:
            return _failure('screen_service', (key,), 'service stroke is shorter than its required travel',
                            bound=m.IntervalBound(motion.travel_mm, motion.travel_mm), limit=travel, refs=motion.fact_refs)
        posed, detached = self.location(key, order)
        movers = set(motion.moving_volume_keys)
        if movers & detached:
            return _failure('screen_service', (key,), 'service attempts to move a detached cover', refs=motion.fact_refs)
        for keys, frame in posed:
            if movers <= keys:
                motion = m.ResolvedMotion(motion.kind, motion.moving_volume_keys, g.transform(frame, motion.origin_mm),
                                          g._rotate(frame, motion.axis), motion.travel_mm, motion.sweep_rad, motion.fact_refs)
            elif movers & keys:
                # The assembled stroke is not resolved when only some movers followed the preceding motion.
                return None
        previous = {id for keys, _ in posed for id in keys} | {self.scene.services[id].target_id for id in order}
        static = self.still(service.state, posed)
        for id in motion.moving_volume_keys:
            original = self.scene.solids.get(id)
            if original is None:
                continue
            item = _pose(original, posed)
            here = g.bounds(item)
            family = self.assemblies.get(item.owner)

            def obstacles():
                for obj, box in static:
                    if obj.key in movers or obj.key in detached:
                        continue
                    if (obj.key not in previous and obj.kind != 'external_keepout'
                            and (obj.owner == item.owner or family is not None and self.assemblies.get(obj.owner) == family)
                            and g._aabb_gap(here, box) <= _EPS
                            and _proof(g._volume_steps(item, obj, inflated=False), _EPS).hi <= _EPS):
                        continue
                    yield obj, box

            if (hit := self.sweep(key, (item,), obstacles(), motion, 'screen_service')) is not None:
                return hit
        return None

    def hinge(self):
        lid = self.lid
        if lid is not None and lid.axis == g._ZERO and (
                lid.travel_mm if lid.kind == 'translate' else lid.sweep_rad) is not None:
            return _failure('screen_lid', ('lid-swing',), 'lid motion has no axis', refs=lid.fact_refs)
        if not _resolved(lid):
            return None
        keys = frozenset(lid.moving_volume_keys)
        own, mounted = [], []
        base, foreign = [], []
        for v, box in self.obstacles:
            maker = v.owner == self.case and v.kind in _HARD
            if v.key in keys:
                continue
            (base if maker else foreign).append((v, box))
        for key in lid.moving_volume_keys:
            v = self.scene.solids.get(key)
            if v is not None:
                (own if v.owner == self.case and v.kind in _HARD else mounted).append(v)
        return (self.sweep('lid-swing', own, foreign, lid, 'screen_lid')
                or self.sweep('lid-swing', mounted, (*foreign, *base), lid, 'screen_lid'))


def _opens_clear(mover_box, obstacle_box, motion):
    """For a horizontal quarter turn, both terms of world height stay above the hinge."""
    x, y, z = motion.axis
    if z != 0. or (abs(x), abs(y)) not in ((1., 0.), (0., 1.)) or not 0. <= motion.sweep_rad <= pi / 2:
        return False
    rim = motion.origin_mm[2]
    if obstacle_box.hi_mm[2] > rim or mover_box.lo_mm[2] < rim:
        return False
    i, sign = (1, x) if x else (0, -y)
    limit = mover_box.lo_mm[i] if sign > 0. else mover_box.hi_mm[i]
    return sign * (limit - motion.origin_mm[i]) >= 0.


def _centre(v):
    solid = v.solid
    if isinstance(solid, m.Cylinder):
        return g.transform(v.frame, g._scale(g._add(solid.a_mm, solid.b_mm), .5))
    if isinstance(solid, m.Box):
        return g.transform(v.frame, g._scale(g._add(solid.lo_mm, solid.hi_mm), .5))
    return tuple(sum(g._extent(v, n))/2 for n in g._AXES)


def check(world, hard, seats, assemblies, case):
    access = _Access(world, hard, seats, assemblies, case)
    inputs = world.inputs
    services = world.services
    named = {r: key for key, s in services.items() for r in s.reserve_ids}
    loops = {f'{loop.gland_id}:{loop.reserve_id}' for loop in inputs.rules.loops.values()}
    hands = {h.reserve_id: id for id, h in inputs.enclosure.hand_offs.items()}
    tools = defaultdict(list)
    orders = {}
    for key, s in sorted(services.items()):
        prior, bad = access.order(key)
        orders[key] = prior
        if bad is not None and (s.reserve_ids or s.kind in _WITHDRAWAL):
            return _failure('screen_tool' if s.kind == 'tool' else 'screen_service_order', (key, bad),
                            'service predecessor is missing or cyclic')
        if s.kind == 'tool':
            tools[s.target_id].append(s)
            if not s.reserve_ids:
                return _failure('screen_tool', (key,), 'required tool column is missing')
            for r in s.reserve_ids:
                if (column := world.solids.get(r)) is not None and (hit := access.tool(key, s, column)) is not None:
                    return hit
    for owner, part in sorted(access.parts.items()):
        if part is None:
            continue
        for h in part.holes:
            if (h.fastener_id is None and owner in inputs.rules.penetrations or h.pilot_only.value is True
                    or h.centre_mm.value is None):
                continue
            key = f'{owner}:{h.fastener_id or h.id}'
            served = tools.get(key, ())
            if (not served or h.diameter_mm.value is not None and h.fastener_id is not None and key not in world.solids):
                return _failure('screen_tool', (owner, h.id), 'known fastener has no tool column')
            for s in served:
                if (missing := next((r for r in s.reserve_ids if r not in world.solids), None)) is not None:
                    return _failure('screen_tool', (owner, h.id, missing), 'known fastener has no tool column')
    for r, v in sorted(world.solids.items()):
        if v.kind != 'reserve' and r not in named and r not in hands and r not in loops:
            continue
        key = named.get(r)
        s = services.get(key)
        fact = inputs.rules.thermal.reserve_occupant_ids.get(r)
        allowed = () if fact is None or fact.value is None or r in loops or r in hands or (
            s is not None and s.kind in _ACCESS | {'tool'}) else fact.value
        exclude = set()
        if r in hands:
            id = hands[r]
            exclude.add(f'{id}:hand-off-envelope')
            for landing, choice in world.placement.assignments.items():
                if inputs.schedule.landings[landing].instance_id == id:
                    t = world.terminals.get(m.TerminalRef(id, choice.terminal_id, choice.exit_option_id, choice.slot))
                    if t is not None:
                        exclude.update(t.volume_keys)
        if s is None or r in loops or r in hands:
            selected, prior = None, ()
            code = 'screen_access' if r in hands else 'screen_reserve'
        else:
            selected, prior = key, orders[key]
            code = ('screen_tool' if s.kind == 'tool' else 'screen_access' if s.kind in _ACCESS else 'screen_reserve')
        if (hit := access.reserve(v, key=selected, order=prior, guests=allowed, bounds=exclude, code=code)) is not None:
            return hit
    kinds = {s.kind for s in services.values()}
    for kind in sorted(_FUSE | {'sd_extract', 'lvd_adjust'}):
        if kind not in kinds:
            return _failure('screen_service', (kind,), 'required service operation is missing')
    for owner, role in sorted(access.roles.items()):
        if role != 'nano':
            continue
        its = {s.kind: key for key, s in services.items() if key.startswith(owner + ':')}
        for kind in ('nano_unplug', 'nano_lift', 'antenna'):
            if kind not in its:
                return _failure('screen_service', (owner, kind), 'required Nano service operation is missing')
        if its['nano_unplug'] not in orders[its['nano_lift']]:
            return _failure('screen_service_order', (owner,), 'Nano must be unplugged before lifting')
    for key, s in sorted(services.items()):
        if s.kind not in _WITHDRAWAL:
            continue
        order = orders[key]
        if s.kind in ('blade_pull', 'carrier_open'):
            owner = key.partition(':')[0]
            p = access.poses.get(owner)
            parent = None if p is None else p.mount_id.partition(':')[0]
            for precursor, definition in sorted(services.items()):
                host = precursor.partition(':')[0]
                if (definition.kind == 'cover_remove' and host == owner or s.kind == 'blade_pull'
                        and definition.kind == 'carrier_open' and host == parent) and precursor not in order:
                    return _failure('screen_service_order', (key, precursor), 'withdrawal precedes cover or carrier clearance')
        if not s.reserve_ids:
            return _failure('screen_service', (key,), 'required service reserve is missing')
        if (hit := access.withdrawal(key, s, order)) is not None:
            return hit
    return access.hinge()
