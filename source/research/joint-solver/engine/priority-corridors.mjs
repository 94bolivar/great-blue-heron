import {WireClearance, pieceChords, spanGap} from './field-clear20.mjs';
import {directions, directPaths, makeArc, pieceLength, straight} from './field-launch20.mjs';

const EPS = 1e-7, SHORT = .002, QUARTER = Math.PI / 2;
// hv-five is checked by the last-seat fuse compound, including tilted crimps.
const PRIORITY = [
  ['lvd-hv', 60, true], ['lvd-gnd', 44], ['hv-wg', 36],
  ['hv-nine', 36], ['bat-lvd', 40], ['leg-return', 32],
  ['nine-input-return', 36], ['five-input-protected', 32], ['wg-input-return', 36],
];
const SWEEPS = [45, 90, 25, 60, 15].map(a => a * Math.PI / 180);
const RUNS = [SHORT, 4, 10, 18, 28, 42];
const shift = (a, b, t) => [a[0] + t*b[0], a[1] + t*b[1], a[2] + t*b[2]];
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
const cross = (a, b) => [a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]];
const norm = a => Math.hypot(...a);
const unit = (a, length = norm(a)) => a.map(x => x/length);
const gap = (a, b) => Math.hypot(a[0]-b[0], a[1]-b[1], a[2]-b[2]);
const length = pieces => pieces.reduce((n, p) => n + pieceLength(p), 0);
const xyz = (xs, i) => [xs[3*i], xs[3*i+1], xs[3*i+2]];
const opposite = a => [-a[0], -a[1], -a[2]];

function bendPlanes(axis, toward) {
  const projected = shift(toward, axis, -dot(toward, axis));
  const ref = directions.slice(0, 3).reduce((a, b) => Math.abs(dot(a, axis)) < Math.abs(dot(b, axis)) ? a : b);
  const first = norm(projected) > EPS ? unit(projected) : unit(shift(ref, axis, -dot(ref, axis)));
  const side = cross(axis, first);
  const a = unit(shift(first, side, 1)), b = unit(shift(first, side, -1));
  return [first, a, b, side, opposite(side), opposite(b), opposite(a), opposite(first)];
}

export class PriorityCorridors {
  constructor(field) {
    this.field = field;
    const {w, meta} = field;
    this.clear = new WireClearance(w, meta);
    this.turn = field.graph.turn;
    this.credit = new Float64Array(w.n);
    this.wires = PRIORITY.flatMap(([id, depth, hard]) => {
      const j = w.p.byWire.indexOf(id);
      return j < 0 ? [] : [{id, j, depth, hard: !!hard}];
    });
  }

  path(j, r, pieces, a, b) {
    for (let i = 0; i < pieces.length; i++) {
      const stub = (i === 0 ? a?.stub : undefined) ?? (i === pieces.length - 1 ? b?.stub : undefined) ?? -1;
      if (!this.clear.run(j, r, pieceChords([pieces[i]]), 0, 0, 0, stub)) return false;
    }
    return true;
  }

  direct(j, a, b, profile, cap) {
    for (let pieces of directPaths(a, b, profile.bend, this.turn)) {
      const mm = length(pieces);
      if (mm > cap + EPS || mm <= EPS) continue;
      if (pieces.length === 1 && a.stub !== undefined && b.stub !== undefined) {
        const mid = shift(a.at, shift(b.at, a.at, -1), .5);
        pieces = [straight(a.at, mid), straight(mid, b.at)];
      }
      if (this.path(j, profile.tube, pieces, a, b)) return {mode: 'direct', pieces, mm};
    }
    return null;
  }

  departure(j, a, toward, profile, depth, cap = Infinity) {
    const {tube, bend} = profile;
    const axis = unit(a.axis), planes = bendPlanes(axis, shift(toward, a.at, -1));
    const target = Math.max(depth, a.relief + 8), minimumRun = Math.max(3, 2*tube);
    let partial = null;
    for (const extra of RUNS) {
      const head = a.relief + extra;
      if (head + minimumRun >= cap) break;
      const line = straight(a.at, shift(a.at, axis, head));
      if (!this.path(j, tube, [line], a)) break;
      for (const sweep of SWEEPS) {
        if (sweep > this.turn || head + bend*sweep + minimumRun > cap + EPS) continue;
        const arcMm = bend*sweep, run = Math.max(minimumRun, target - head - arcMm);
        for (const plane of planes) {
          const arc = makeArc(line.b, axis, plane, bend, sweep);
          if (!this.path(j, tube, [arc])) continue;
          const heading = shift(axis.map(x => x*Math.cos(sweep)), plane, Math.sin(sweep));
          // A straight terminal lead alone is not a witness. The bend must be
          // clear at the actual radius and leave a usable outgoing tangent.
          const available = Math.min(run, cap - head - arcMm);
          const lengths = available > minimumRun + EPS ? [available, minimumRun] : [available];
          for (const tail of lengths) {
            const tip = shift(arc.b, heading, tail), last = straight(arc.b, tip);
            if (!this.path(j, tube, [last])) continue;
            const mm = head + arcMm + tail;
            if (mm + EPS >= target && gap(tip, a.at) >= .65*target)
              return {full: {mm, tip, heading, pieces: [line, arc, last]}, partial: null};
            if (!partial || mm > partial.mm) partial = {mm, tip, heading, pieces: [line, arc, last]};
            break;
          }
        }
      }
    }
    return {full: null, partial};
  }

  pair(j, a, b, profile, depth, cap = Infinity) {
    const direct = this.direct(j, a, b, profile, cap);
    if (direct) return direct;
    const limit = cap - b.relief;
    if (gap(a.at, b.at) > cap + EPS) return {mode: 'missing', reason: 'stock-chord'};
    const from = this.departure(j, a, b.at, profile, depth, limit);
    const to = this.departure(j, b, a.at, profile, depth, cap - a.relief);
    if (from.full && to.full && from.full.mm + to.full.mm + gap(from.full.tip, to.full.tip) <= cap + EPS)
      return {mode: 'departures', from: from.full, to: to.full};
    return {mode: 'missing', reason: from.full && to.full ? 'stock-between-departures' : 'incomplete-departure',
      from: from.full ?? from.partial, to: to.full ?? to.partial};
  }

  *crimps(j, a, stock, options, available) {
    const axis = unit(a.axis);
    for (const part of options) {
      const cap = available - part.onStock;
      for (let h = 0; h < directions.length; h++) {
        const heading = directions[h], facing = dot(axis, heading), sweep = Math.acos(Math.max(-1, Math.min(1, facing)));
        if (sweep > Math.min(this.turn, QUARTER) + EPS) continue;
        const arcMm = stock.bend*sweep, slack = cap - a.relief - arcMm - part.before;
        if (slack < -EPS || sweep > EPS && slack < SHORT) continue;
        const initial = straight(a.at, shift(a.at, axis, a.relief + SHORT));
        const arc = sweep <= EPS ? null : makeArc(initial.b, axis, unit(shift(heading, axis, -facing)), stock.bend, sweep);
        const base = arc?.b ?? a.at;
        for (const fraction of slack > EPS ? [0, .33, .67, .99] : [0]) {
          const run = part.before + (arc ? slack*fraction + SHORT*(1 - fraction) : a.relief + slack*fraction);
          const near = shift(base, heading, run), mm = (arc ? a.relief + SHORT + arcMm : 0) + run;
          const prefix = arc ? [initial, arc, straight(base, near)] : [straight(a.at, near)];
          if (!this.path(j, stock.tube, prefix, a)) continue;
          const lo = Math.min(part.barrel.a[0], part.barrel.b[0]), hi = Math.max(part.barrel.a[0], part.barrel.b[0]);
          const root = shift(near, heading, lo - part.nearOffset[0]);
          const access = part.access ? [part.access[0] - .5*(lo + hi), ...part.access.slice(1)] : null;
          if (!this.clear.spliceSpace(j, root, heading, {...part, length: hi-lo, access})) continue;
          const far = shift(near, heading, part.separation);
          yield {id: part.id, near, far, heading, roll: this.clear.spliceRoll, prefix, mm, after: part.after};
        }
      }
    }
  }

  spliced(j, a, b, sizes, depth) {
    const {w, meta} = this.field, {s, stock, extension} = sizes;
    const options = meta.splices[j].filter(p => (p.factory === undefined || p.factory === s%2) &&
      (!p.profiles || p.profiles.includes(stock.profile)));
    const cap = w.cap[s] - w.stock[s] - (meta.spliceAllowance[j] ?? 0);
    const to = this.departure(j, b, a.at, extension, depth);
    let partial = null;
    for (const site of this.crimps(j, a, stock, options, cap)) {
      const tip = {at: site.far, axis: site.heading, relief: site.after};
      const clearOfStock = pieces => spanGap(site.prefix, pieces, stock.tube + extension.tube + meta.gap);
      const direct = this.direct(j, tip, b, extension, Infinity);
      if (direct && clearOfStock(direct.pieces)) return {mode: 'splice-direct', site, extension: direct};
      const from = this.departure(j, tip, b.at, extension, depth);
      if (from.full && to.full && clearOfStock(from.full.pieces) && clearOfStock(to.full.pieces))
        return {mode: 'splice-departures', site, from: from.full, to: to.full};
      partial ??= {site, from: from.full ?? from.partial, to: to.full ?? to.partial};
    }
    return {mode: 'missing', reason: partial ? 'splice-extension-departure' : 'crimp-space', ...partial};
  }

  scoped(owner, check) {
    this.clear.prefixPermissions = this.field.prefixPermissions(owner);
    try { return check(); }
    finally { this.clear.prefixPermissions = null; }
  }

  passages(j, ends, profile, depth) {
    const {w, meta, segments} = this.field;
    if (meta.reverse[j]) ends = ends.toReversed();
    const spans = [], legs = [];
    let a = ends[0];
    for (const [i, s] of segments[j].entries()) {
      const [current, tip, axis] = [xyz(w.pt, s), xyz(w.tip, s), xyz(w.dir, s)];
      const span = straight(current, tip), {owner} = meta.passes[j][i];
      if (!this.scoped(owner, () => this.path(j, profile.tube, [span])))
        return {mode: 'missing', reason: 'blocked-passage', spans, legs};
      spans.push(span);
      legs.push(this.pair(j, a, {at: current, axis: opposite(axis), relief: 0}, profile, depth));
      a = {at: tip, axis, relief: 0};
    }
    legs.push(this.pair(j, a, ends[1], profile, depth));
    return legs.some(leg => leg.mode === 'missing') ? {mode: 'missing', reason: 'passage-departures', spans, legs}
      : {mode: 'passage', spans, legs};
  }

  loop(j, ends, profile, depth) {
    const f = this.field, row = f.meta.loop[j], to = ends[row.reverse ? 0 : 1], from = ends[row.reverse ? 1 : 0];
    const {owner} = row, {center, axis, after} = f.meta.passes[j][0], at = f.transform(owner, center);
    let tail = null;
    for (const local of row.tails) {
      if (Math.abs(local.after - to.relief) > EPS || gap(f.transform(owner, local.point), to.at) > EPS ||
          gap(f.transform(owner, local.origin), at) > EPS) continue;
      const pieces = local.pieces.map(p => f.fromLocal(owner, p));
      if (this.scoped(owner, () => this.path(j, profile.tube, pieces, null, to))) { tail = {mode: 'fixed', pieces}; break; }
    }
    if (!tail) {
      const axisWorld = f.transform(owner, axis, false), tip = shift(at, axisWorld, after), head = straight(at, tip);
      if (this.scoped(owner, () => this.path(j, profile.tube, [head]))) {
        const leg = this.pair(j, {at: tip, axis: axisWorld, relief: 0}, to, profile, depth);
        if (leg.mode !== 'missing') tail = {mode: 'passage', head, leg};
      }
    }
    if (!tail) return {mode: 'missing', reason: 'loop-tail'};
    const variants = row.variants.map(q => ({q, at: f.transform(owner, q.entry)}));
    variants.sort((a, b) => gap(a.at, from.at) - gap(b.at, from.at));
    for (const {q, at: entry} of variants.slice(0, 8)) {
      const pieces = q.pieces.map(p => f.fromLocal(owner, p));
      if (gap(pieces[0].a, entry) > EPS || gap(pieces.at(-1).b, at) > EPS ||
          !this.scoped(owner, () => this.path(j, profile.tube, pieces))) continue;
      const leg = this.pair(j, from, {at: entry, axis: f.transform(owner, q.axis, false), relief: 0}, profile, depth);
      if (leg.mode !== 'missing') return {mode: 'loop', pieces, leg, tail};
    }
    return {mode: 'missing', reason: 'loop-entry', tail};
  }

  witness(j, depth) {
    const {w, meta} = this.field, sizes = this.field.sizes(j);
    const {a, b, s, stock, canSplice} = sizes, ends = [this.field.port(a), this.field.port(b)];
    if (meta.loop[j]?.kind === 'catalogue') return this.loop(j, ends, stock, depth);
    if (this.field.segments[j].length) return this.passages(j, ends, stock, depth);
    const cap = s < 0 ? Infinity : w.cap[s] - w.stock[a] - w.stock[b] - (meta.stockAllowance[j] ?? 0);
    const direct = sizes.direct ? this.pair(j, ...ends, stock, depth, cap) : {mode: 'missing', reason: 'stock-profile'};
    if (direct.mode !== 'missing' || !canSplice) return direct;
    const [from, to] = s === a ? ends : ends.toReversed();
    const splice = this.spliced(j, from, to, sizes, depth);
    return splice.mode === 'missing' ? {...splice, stock: direct} : splice;
  }

  // Evidence for admitting a guided placement, not a replacement for native
  // routing. Independent departures do not assert that the middle is routable.
  check() {
    this.clear.sync();
    const {w} = this.field, {credit} = this, witnesses = {};
    credit.fill(0);
    const missIDs = [];
    let guideMissing = 0;
    for (const {id, j, depth, hard} of this.wires) {
      this.clear.block.fill(0);
      const result = this.witness(j, depth);
      witnesses[id] = {hard, ...result};
      if (result.mode !== 'missing') continue;
      if (hard) missIDs.push(id);
      else guideMissing++;
      const weight = hard ? 4 : 1;
      credit[w.p.landOwner[j*2]] += weight;
      credit[w.p.landOwner[j*2 + 1]] += weight;
      const blockers = [];
      for (let i = 0; i < w.n; i++) if (this.clear.block[i]) blockers.push([i, this.clear.block[i]]);
      blockers.sort((a, b) => b[1] - a[1] || a[0] - b[0]);
      witnesses[id].blockers = blockers.slice(0, 4);
      for (let k = 0; k < Math.min(4, blockers.length); k++) credit[blockers[k][0]] += weight*(4-k)/4;
    }
    return {missing: missIDs.length, missIDs, guideMissing, credit, witnesses};
  }
}
