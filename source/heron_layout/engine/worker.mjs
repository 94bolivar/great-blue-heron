import { createInterface } from 'node:readline';
import { FastSolver } from './ab-search.mjs';
import { compileTraps } from './traps.mjs';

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
      problems.set(message.sha256, { solver, initialRules });
      send({ type: 'loaded', sha256: message.sha256 });
      continue;
    }
    if (message.type !== 'generate') throw new Error('expected a generation request');
    const { id, sha256, seed, moves, wireMoves } = message;
    const target = problems.get(sha256);
    if (!target) throw new Error('problem was not loaded');
    const { solver, initialRules } = target;
    solver.setLearned(initialRules);
    const gate = async (_seed, proposal, placement, _quality, phase) => {
      send({ type: 'candidate', id, proposal, placement, phase });
      const verdict = await receive();
      if (!verdict || verdict.type !== 'verdict' || verdict.id !== id || verdict.proposal !== proposal) {
        throw new Error('candidate verdict is out of sequence');
      }
      return { admitted: verdict.admitted, learn: verdict.learn };
    };
    const result = await solver.runCurrent(seed32(seed), moves, gate, 4, wireMoves);
    send({ type: 'result', id, placement: solver.placement(), fixed: result.fixed, admission: result.admitted?.first ?? null });
  } catch (error) {
    send({ type: 'error', id: message.id, message: error.message });
    process.exitCode = 1;
    break;
  }
}
