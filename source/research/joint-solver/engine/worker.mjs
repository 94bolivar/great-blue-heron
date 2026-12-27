import { createInterface } from 'node:readline';
import { FastSolver } from './ab-search.mjs';
import { compileTraps } from './traps.mjs';
import { restorePlacement } from '../../restore-placement.mjs';
import { encodeJoint } from '../../joint-codec.mjs';

const input = createInterface({ input: process.stdin, crlfDelay: Infinity })[Symbol.asyncIterator]();
const problems = new Map();
const send = body => process.stdout.write(`${JSON.stringify(body)}\n`);

async function receive() {
  const item = await input.next();
  return item.done ? null : JSON.parse(item.value);
}

function seed32(decimal) {
  let n = BigInt(decimal), word = 0;
  while (n) {
    word ^= Number(n & 0xffffffffn);
    n >>= 32n;
  }
  return word >>> 0;
}

function routeWitnesses(solver,derived,template,seed){
  const q=solver.strongAdmission;
  if(!q)return {};
  const f=solver.field;
  const wrap=(value,budget,loops)=>({
    ...encodeJoint(solver,value.rows,value.stats),loop_picks:[...loops],
    fan_hints:[...solver.w.leadVariants.entries()],
    provenance:{mode:'fresh-field',native_input_sha256:null,problem_sha256:template,template_sha256:template,
      seed,budgets:{reroutes:budget}},
  });
  const cold=wrap(q.bank,0,q.loopPicks);
  f.loopPicks.clear();for(const [id,k] of q.loopPicks)f.loopPicks.set(id,k);
  const budget=200;
  const routed=solver.congestion.run(q.bank.rows,{joint:true,rounds:100,maxReroutes:budget,
    seed:(derived^0x91e10da5)>>>0,fixed:[f.meta.batteryUnfused.wire],bankMoves:32000});
  return {cold,negotiated:wrap(routed,budget,f.loopPicks),strong:q.strong,joint:solver.routeScore(routed)};
}

send({ type: 'ready', protocol: 1, node_version: process.version });
while (true) {
  const message = await receive();
  if (!message) break;
  try {
    if (message.type === 'problem') {
      const { guide, field, initialRules, version } = message.problem;
      if (version !== 1) throw new Error('unsupported problem version');
      compileTraps(guide);
      const solver = new FastSolver(guide, field);
      problems.set(message.sha256, { solver, problem:message.problem, initialRules });
      send({ type: 'loaded', sha256: message.sha256 });
      continue;
    }
    if (message.type !== 'generate') throw new Error('expected a generation request');
    const { id, sha256, seed, moves, wireMoves, placement } = message;
    const target = problems.get(sha256);
    if (!target) throw new Error('problem was not loaded');
    const { initialRules } = target;
    if(placement&&!target.solver.p.admissionV2)throw new Error('import requires the strong R33 admission template');
    const solver=placement?restorePlacement(target.problem,placement):target.solver;
    solver.setLearned(initialRules);
    const gate = async (_seed, proposal, placement, _quality, phase) => {
      send({ type: 'candidate', id, proposal, placement, phase });
      const verdict = await receive();
      if (!verdict || verdict.type !== 'verdict' || verdict.id !== id || verdict.proposal !== proposal) {
        throw new Error('candidate verdict is out of sequence');
      }
      return { admitted: verdict.admitted, learn: verdict.learn };
    };
    const derived=seed32(seed);
    const result=placement?await solver.qualifyRestored(derived,wireMoves,gate):
      await solver.runCurrent(derived,moves,gate,4,wireMoves);
    const witnesses=solver.p.admissionV2?routeWitnesses(solver,derived,sha256,seed):{};
    send({ type: 'result', id, placement: solver.placement(), fixed: result.fixed, admission: result.admitted?.first ?? null,
      corridors: result.corridors, hvHint: result.hvHint??null, joint: result.admitted?.current??null,
      fans: solver.leadHints(), proposals: result.proposals, changes: result.changes, maps: result.maps, ...witnesses });
  } catch (error) {
    send({ type: 'error', id: message.id, message: error.message });
    process.exitCode = 1;
    break;
  }
}
