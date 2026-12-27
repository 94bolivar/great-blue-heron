import { FastSolver } from './heron_layout/engine/ab-search.mjs';
import { compileTraps } from './heron_layout/engine/traps.mjs';

const POSE_TOLERANCE = 1e-7;
const near = (a, b) => Math.abs(a - b) <= POSE_TOLERANCE;
const selectionIs = ([terminal, exit, slot], selection) => selection != null &&
  terminal === selection.terminal_id && exit === selection.exit_option_id && slot === selection.slot;
const pairIs = (a, b) => Array.isArray(b) && b.length === 2 && a[0] === b[0] && a[1] === b[1];

function matchCatalogue(label, entries, matches) {
  if (!entries?.length) return -1;
  const index = entries.findIndex(matches);
  if (index < 0) throw new Error(`placement has no matching ${label} catalogue entry`);
  return index;
}

function restoreBranches(guide, placement, assignments) {
  const branches = {};
  const nodes = new Map();
  for (const [id, defaultPair] of Object.entries(guide.branches)) {
    const pair = placement.branch_pairs[id];
    if (!Array.isArray(pair) || pair.length !== 2 || pair.some(node => typeof node !== 'string')) {
      throw new Error(`missing or invalid branch pair ${id}`);
    }
    branches[id] = pair.slice();
    for (let side = 0; side < 2; side++) nodes.set(defaultPair[side], pair[side]);
  }
  const node = guide.node.map((original, j) => {
    const active = nodes.get(original) ?? original;
    if (active !== null && guide.options[j][assignments[j]][14] !== active) {
      throw new Error(`assignment disagrees with active branch node: ${guide.ids[j]} → ${active}`);
    }
    return active;
  });
  return { branches, node };
}

function assertPlacement(actual, expected) {
  const same = {
    poses: (a, b) => a.mount_id === b.mount_id && a.turn === b.turn && near(a.u_mm, b.u_mm) && near(a.v_mm, b.v_mm),
    assignments: (a, b) => a.terminal_id === b.terminal_id && a.exit_option_id === b.exit_option_id && a.slot === b.slot,
    branch_pairs: pairIs,
  };
  for (const [key, equal] of Object.entries(same)) {
    for (const [id, value] of Object.entries(expected[key])) {
      if (!Object.hasOwn(actual[key], id) || !equal(actual[key][id], value)) {
        throw new Error(`restored placement differs at ${key}.${id}`);
      }
    }
    for (const id of Object.keys(actual[key])) {
      if (!Object.hasOwn(expected[key], id)) throw new Error(`restored placement adds ${key}.${id}`);
    }
  }
}

export function restorePlacement({ guide, field, initialRules = [] }, placement) {
  if (placement.up_side !== guide.up) {
    throw new Error(`placement orientation ${placement.up_side} does not match template ${guide.up}`);
  }
  const mounts = new Map(guide.mount.map(([id], j) => [id, j]));
  const poses = guide.part.map(id => {
    const pose = placement.poses[id];
    if (pose == null) return null;
    const { mount_id, turn, u_mm, v_mm } = pose;
    const mount = mounts.get(mount_id);
    if (mount === undefined) throw new Error(`unknown mount for ${id}: ${mount_id}`);
    if (!Number.isInteger(turn) || turn < 0 || turn > 3 || !Number.isFinite(u_mm) || !Number.isFinite(v_mm)) {
      throw new Error(`invalid pose for ${id}`);
    }
    return [mount, turn, u_mm, v_mm];
  });
  const assignments = guide.ids.map((id, j) => {
    const option = guide.options[j].findIndex(([s]) => selectionIs(s, placement.assignments[id]));
    if (option < 0) throw new Error(`unknown or missing assignment for ${id}`);
    return option;
  });
  const matchesPose = (id, mount, turn, u, v) => {
    const pose = poses[id];
    return pose != null && pose[0] === mount && pose[1] === turn && near(pose[2], u) && near(pose[3], v);
  };
  const matchesAssignments = ([id, option]) => assignments[id] === option;
  const matchesPlate = actor => ([id, mount, turn, u, v]) => {
    if (id === actor) return poses[id] != null;
    const plate = poses[actor];
    if (!plate) return false;
    if (mount !== plate[0]) return matchesPose(id, mount, turn, u, v);
    // Plate entries on the carrier's mount are relative; child-bearing entries aren't.
    const k = 9 * plate[1], T = guide.turns;
    return matchesPose(id, mount, (turn + plate[1]) & 3,
      plate[2] + T[k] * u + T[k + 1] * v, plate[3] + T[k + 3] * u + T[k + 4] * v);
  };
  const battery = matchCatalogue('battery', guide.battery,
    group => group.s.every(matchesAssignments) && group.p.every(row => matchesPose(...row)));
  const board = matchCatalogue('board', guide.board,
    group => group.s.every(matchesAssignments) && group.p.every(matchesPlate(guide.boardActor)));
  const five = matchCatalogue('five-volt', guide.five,
    group => group.s.every(matchesAssignments) && group.p.every(matchesPlate(guide.fiveActor)));
  const stud = matchCatalogue('stud', guide.stud, entry => matchesPose(...entry.p) &&
    Object.entries(entry.s).every(([id, selection]) => selectionIs(selection, placement.assignments[id])));

  let fan = guide.fan[3];
  const [fanId, converterId] = guide.fan;
  if (fanId >= 0) {
    const a = poses[fanId], b = poses[converterId];
    if (!a || !b || a[0] !== b[0] || a[1] !== b[1]) throw new Error('fan pose does not follow its converter');
    const k = 9 * b[1], du = a[2] - b[2], dv = a[3] - b[3], T = guide.turns;
    fan = [T[k] * du + T[k + 3] * dv, T[k + 1] * du + T[k + 4] * dv];
  }

  const p = { ...guide, ...restoreBranches(guide, placement, assignments) };
  if (!p.traps.meta) {
    // compileTraps rewrites these arrays and port rows; the template may be reused.
    for (const key of ['pairs', 'pairActor', 'params', 'caseMask', 'pairCount', 'sweepGroups']) {
      p[key] = guide[key].slice();
    }
    p.traps = { ...guide.traps, ports: guide.traps.ports.map(row => row.slice()) };
    compileTraps(p);
  }
  const solver = new FastSolver(p, field), w = solver.w;
  solver.board = board;
  w.stud = stud;
  w.load(poses, assignments, fan, battery, five, board);
  for (const [family, { variants }] of (solver.leads?.families ?? []).entries()) {
    if (!solver.leads.slotHolds(family)) continue;
    // Bind only a variant already represented by the source; never install new picks here.
    w.leadVariants[family] = variants.findIndex(variant => variant.picks.every(matchesAssignments) &&
      (!variant.branches || Object.entries(variant.branches).every(([id, pair]) => pairIs(pair, p.branches[id]))) &&
      solver.leads.fitsSlots(variant));
  }
  solver.flag = 0;
  solver.layer = false;
  solver.configure(0, -1, false);
  solver.setLearned(initialRules);
  assertPlacement(solver.placement(), placement);
  solver.field?.clear.sync();
  solver.field?.syncGeometry();
  return solver;
}
